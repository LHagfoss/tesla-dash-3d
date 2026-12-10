//! Drives published as a dataset instead of raw TeslaCam folders: re-encoded
//! MP4s (no SEI) with Tesla's telemetry exported to Parquet.
//!
//! The layout follows `cfahlgren1/tesla-fsd-drive-5min` on Hugging Face:
//!
//! ```text
//! <folder>/videos/metadata.jsonl        one JSON row per MP4
//! <folder>/videos/clip_NN/<camera>.mp4  may be missing if not downloaded
//! <folder>/data/telemetry.parquet       one row per front-camera frame
//! ```
//!
//! GPS is stripped and heading is relative to the first frame.

use anyhow::{Context, Result, bail};
use parquet::file::reader::{FileReader, SerializedFileReader};
use parquet::record::Field;
use std::collections::BTreeMap;
use std::path::Path;
use tdash_core::{Autopilot, Camera, ClipFile, ClipSet, Drive, Gear, Sample};

const METADATA: &str = "videos/metadata.jsonl";
const TELEMETRY: &str = "data/telemetry.parquet";

/// Whether `folder` holds a dataset drive rather than TeslaCam clips.
pub fn is_dataset(folder: &Path) -> bool {
    folder.join(METADATA).is_file() && folder.join(TELEMETRY).is_file()
}

/// Read the drive manifest and telemetry. The drive id is the folder name.
pub fn load(folder: &Path) -> Result<(Drive, Vec<Sample>)> {
    let folder = std::path::absolute(folder)?;
    let meta = std::fs::read_to_string(folder.join(METADATA))
        .with_context(|| format!("reading {}", folder.join(METADATA).display()))?;
    let mut drive = drive_from_metadata(&meta, &folder.join("videos"))?;
    drive.id = folder
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| "dataset".into());

    let clip_index: BTreeMap<String, usize> = drive
        .clips
        .iter()
        .enumerate()
        .map(|(i, c)| (c.stamp.clone(), i))
        .collect();
    let samples = read_telemetry(&folder.join(TELEMETRY), &clip_index)?;
    let mut summary = crate::summarize(&samples);
    summary.heading_relative = true;
    drive.telemetry = Some(summary);
    Ok((drive, samples))
}

/// Group `metadata.jsonl` rows into clip sets, in clip order.
pub(crate) fn drive_from_metadata(jsonl: &str, videos: &Path) -> Result<Drive> {
    let mut sets: BTreeMap<String, ClipSet> = BTreeMap::new();
    let mut cameras = Vec::new();
    for (n, line) in jsonl
        .lines()
        .enumerate()
        .filter(|(_, l)| !l.trim().is_empty())
    {
        let v: serde_json::Value =
            serde_json::from_str(line).with_context(|| format!("metadata line {}", n + 1))?;
        let get = |k: &str| v.get(k).with_context(|| format!("line {}: no {k}", n + 1));
        let file = get("file_name")?.as_str().context("file_name")?;
        let clip = get("clip_id")?.as_str().context("clip_id")?;
        let cam = get("camera")?.as_str().context("camera")?;
        let start_s = get("start_s")?.as_f64().context("start_s")?;
        let Some(camera) = Camera::from_file_suffix(cam) else {
            bail!("line {}: unknown camera {cam}", n + 1);
        };
        if !cameras.contains(&camera) {
            cameras.push(camera);
        }
        let set = sets.entry(clip.to_string()).or_insert_with(|| ClipSet {
            stamp: clip.to_string(),
            offset_s: start_s,
            files: Vec::new(),
        });
        set.offset_s = set.offset_s.min(start_s);
        set.files.push(ClipFile {
            camera,
            path: videos.join(file).to_string_lossy().into_owned(),
            start_s: Some(start_s),
        });
    }
    if sets.is_empty() {
        bail!("metadata.jsonl lists no videos");
    }
    cameras.sort();
    let mut clips: Vec<ClipSet> = sets.into_values().collect();
    for c in &mut clips {
        c.files.sort_by_key(|f| f.camera);
        // The rear camera counts its own frames 17-19 ahead of the others:
        // every clip ends at the same moment, yet its last frame is
        // numbered 17 later. Points followed through the footage fit only
        // with it starting along with the front camera (0.72 px against
        // 1.09, and twice the points).
        let front = c.files.iter().find(|f| f.camera == Camera::Front);
        if let Some(start) = front.and_then(|f| f.start_s)
            && let Some(back) = c.files.iter_mut().find(|f| f.camera == Camera::Back)
        {
            back.start_s = Some(start);
        }
    }
    Ok(Drive {
        id: String::new(),
        cameras,
        clips,
        telemetry: None,
    })
}

fn read_telemetry(path: &Path, clip_index: &BTreeMap<String, usize>) -> Result<Vec<Sample>> {
    let reader = SerializedFileReader::try_from(path)
        .with_context(|| format!("opening {}", path.display()))?;
    let mut samples = Vec::new();
    for row in reader.get_row_iter(None)? {
        let row = row?;
        let mut s = Sample::default();
        for (name, field) in row.get_column_iter() {
            match name.as_str() {
                "clip_id" => {
                    let id = text(field)?;
                    s.clip = *clip_index
                        .get(id)
                        .with_context(|| format!("telemetry names unknown clip {id}"))?;
                }
                "frame_index" => s.frame = int(field)? as usize,
                "frame_seq_no" => s.seq = int(field)? as u64,
                "t_s" => s.t_s = float(field)?,
                "gear" => s.gear = gear(text(field)?),
                "autopilot_state" => s.autopilot = autopilot(text(field)?),
                "vehicle_speed_mps" => s.speed_mps = float(field)? as f32,
                "accelerator_pedal_position" => s.accelerator = float(field)? as f32,
                "brake_applied" => s.brake = boolean(field)?,
                "steering_wheel_angle_deg" => s.steering_deg = float(field)? as f32,
                "blinker_on_left" => s.blinker_left = boolean(field)?,
                "blinker_on_right" => s.blinker_right = boolean(field)?,
                "heading_change_deg" => s.heading_deg = float(field)?,
                "linear_acceleration_mps2_x" => s.accel_mps2[0] = float(field)?,
                "linear_acceleration_mps2_y" => s.accel_mps2[1] = float(field)?,
                "linear_acceleration_mps2_z" => s.accel_mps2[2] = float(field)?,
                _ => {}
            }
        }
        samples.push(s);
    }
    samples.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
    Ok(samples)
}

fn text(f: &Field) -> Result<&str> {
    match f {
        Field::Str(s) => Ok(s),
        other => bail!("expected text, got {other}"),
    }
}

fn int(f: &Field) -> Result<i64> {
    match *f {
        Field::Long(v) => Ok(v),
        Field::Int(v) => Ok(v.into()),
        ref other => bail!("expected an integer, got {other}"),
    }
}

fn float(f: &Field) -> Result<f64> {
    match *f {
        Field::Double(v) => Ok(v),
        Field::Float(v) => Ok(v.into()),
        Field::Null => Ok(0.0),
        ref other => bail!("expected a number, got {other}"),
    }
}

fn boolean(f: &Field) -> Result<bool> {
    match *f {
        Field::Bool(v) => Ok(v),
        Field::Null => Ok(false),
        ref other => bail!("expected a bool, got {other}"),
    }
}

fn gear(s: &str) -> Gear {
    match s {
        "drive" => Gear::Drive,
        "reverse" => Gear::Reverse,
        "neutral" => Gear::Neutral,
        _ => Gear::Park,
    }
}

fn autopilot(s: &str) -> Autopilot {
    match s {
        "self_driving" => Autopilot::SelfDriving,
        "autosteer" => Autopilot::Autosteer,
        "tacc" => Autopilot::Tacc,
        _ => Autopilot::None,
    }
}
