//! Turn a folder of Tesla dashcam clips into drive folders: `drive.json` and
//! per-frame telemetry parsed from the front camera's SEI messages.

pub mod dataset;
pub mod mp4;
pub mod scan;
pub mod sei;

use anyhow::{Context, Result};
use std::io::{BufRead, BufWriter, Write};
use std::path::Path;
use tdash_core::{
    Autopilot, Camera, DRIVE_FILE, Drive, Sample, TELEMETRY_FILE, TelemetrySummary, haversine_m,
};

/// Find and group every drive under `folder`. Telemetry is not parsed yet.
pub fn scan(folder: &Path) -> Result<Vec<Drive>> {
    Ok(scan::group_drives(scan::find_clips(folder)?))
}

/// A problem with one clip that did not stop the drive from ingesting.
#[derive(Debug)]
pub struct Warning {
    pub clip: String,
    pub message: String,
}

/// Parse the front camera's telemetry for every clip set in `drive` and fill
/// `drive.telemetry`.
pub fn parse_telemetry(drive: &mut Drive) -> (Vec<Sample>, Vec<Warning>) {
    let mut samples = Vec::new();
    let mut warnings = Vec::new();
    let mut without_sei = 0;
    for (ci, set) in drive.clips.iter().enumerate() {
        let Some(front) = set.files.iter().find(|f| f.camera == Camera::Front) else {
            warnings.push(Warning {
                clip: set.stamp.clone(),
                message: "no front camera clip".into(),
            });
            continue;
        };
        let parsed = std::fs::read(&front.path)
            .with_context(|| format!("reading {}", front.path))
            .and_then(|data| sei::parse_clip(&data));
        let clip = match parsed {
            Ok(c) => c,
            Err(e) => {
                warnings.push(Warning {
                    clip: set.stamp.clone(),
                    message: format!("{e:#}"),
                });
                continue;
            }
        };
        if clip.with_sei() == 0 {
            warnings.push(Warning {
                clip: set.stamp.clone(),
                message: format!(
                    "{} frames, no SEI telemetry (phone-app export, firmware before \
                     2025.44.25, or parked)",
                    clip.frames.len()
                ),
            });
        }
        for (fi, frame) in clip.frames.into_iter().enumerate() {
            let Some(m) = frame.sei else {
                without_sei += 1;
                continue;
            };
            samples.push(Sample {
                t_s: set.offset_s + frame.t_s,
                clip: ci,
                frame: fi,
                seq: m.frame_seq_no,
                gear: m.gear(),
                autopilot: m.autopilot(),
                speed_mps: m.vehicle_speed_mps,
                accelerator: m.accelerator_pedal_position,
                steering_deg: m.steering_wheel_angle,
                brake: m.brake_applied,
                blinker_left: m.blinker_on_left,
                blinker_right: m.blinker_on_right,
                lat: m.latitude_deg,
                lon: m.longitude_deg,
                heading_deg: m.heading_deg,
                accel_mps2: [
                    m.linear_acceleration_mps2_x,
                    m.linear_acceleration_mps2_y,
                    m.linear_acceleration_mps2_z,
                ],
            });
        }
    }
    let mut summary = summarize(&samples);
    summary.frames_without_sei = without_sei;
    drive.telemetry = Some(summary);
    (samples, warnings)
}

/// GPS fixes closer together than this are skipped when measuring distance,
/// so per-frame GPS jitter does not add up.
const DISTANCE_STEP_S: f64 = 1.0;

pub fn summarize(samples: &[Sample]) -> TelemetrySummary {
    let mut s = TelemetrySummary {
        samples: samples.len(),
        ..TelemetrySummary::default()
    };
    if samples.is_empty() {
        return s;
    }
    s.duration_s = samples[samples.len() - 1].t_s - samples[0].t_s;
    s.max_speed_mps = samples.iter().map(|x| x.speed_mps).fold(0.0, f32::max);
    let ap = samples
        .iter()
        .filter(|x| x.autopilot != Autopilot::None)
        .count();
    s.autopilot_share = ap as f64 / samples.len() as f64;

    let mut last: Option<&Sample> = None;
    for x in samples.iter().filter(|x| x.has_fix()) {
        let b = s.bounds.get_or_insert([x.lat, x.lon, x.lat, x.lon]);
        b[0] = b[0].min(x.lat);
        b[1] = b[1].min(x.lon);
        b[2] = b[2].max(x.lat);
        b[3] = b[3].max(x.lon);
        match last {
            Some(p) if x.t_s - p.t_s < DISTANCE_STEP_S => {}
            Some(p) => {
                s.distance_m += haversine_m(p.lat, p.lon, x.lat, x.lon);
                last = Some(x);
            }
            None => last = Some(x),
        }
    }
    if s.bounds.is_none() {
        // No GPS: integrate speed over the same steps the track uses.
        s.distance_m = tdash_core::track::Track::from_samples(samples).length_m();
    }
    s
}

pub fn write_drive(dir: &Path, drive: &Drive, samples: &[Sample]) -> Result<()> {
    std::fs::create_dir_all(dir).with_context(|| format!("creating {}", dir.display()))?;
    std::fs::write(dir.join(DRIVE_FILE), serde_json::to_vec_pretty(drive)?)?;
    let mut w = BufWriter::new(std::fs::File::create(dir.join(TELEMETRY_FILE))?);
    for s in samples {
        serde_json::to_writer(&mut w, s)?;
        w.write_all(b"\n")?;
    }
    w.flush()?;
    Ok(())
}

pub fn read_drive(dir: &Path) -> Result<Drive> {
    let path = dir.join(DRIVE_FILE);
    let bytes = std::fs::read(&path).with_context(|| format!("reading {}", path.display()))?;
    Ok(serde_json::from_slice(&bytes)?)
}

pub fn read_telemetry(dir: &Path) -> Result<Vec<Sample>> {
    let path = dir.join(TELEMETRY_FILE);
    let file = std::fs::File::open(&path).with_context(|| format!("reading {}", path.display()))?;
    std::io::BufReader::new(file)
        .lines()
        .filter(|l| l.as_ref().map_or(true, |l| !l.is_empty()))
        .map(|l| Ok(serde_json::from_str(&l?)?))
        .collect()
}

#[cfg(test)]
mod tests;
