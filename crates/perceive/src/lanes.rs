//! The `lanes` stage: openpilot's driving model over a drive's front camera.

use crate::openpilot::{self, Driving, FrontCam, RATE_HZ, Warp};
use anyhow::{Context, Result, bail};
use std::fs;
use std::io::{BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::Instant;
use tdash_core::camera::FrontCalib;
use tdash_core::lanes::{FRAMES_FILE, MANIFEST_FILE, Manifest, STAGE_DIR};
use tdash_core::{Camera, Drive, save};

/// openpilot's narrow view has a 910 px focal length; decoding the front
/// camera at the width that gives it about the same focal length keeps the
/// warp close to a crop.
const MODEL_F: f32 = 910.0;

pub struct Options {
    pub model: PathBuf,
    /// Drive time to start at, and how long to run, seconds.
    pub from: f64,
    pub secs: Option<f64>,
}

/// Runs the stage and returns the number of records written.
pub fn run(drive_dir: &Path, drive: &Drive, opts: &Options) -> Result<usize> {
    let files: Vec<(f64, PathBuf)> = drive
        .clips
        .iter()
        .filter_map(|set| {
            let f = set.files.iter().find(|f| f.camera == Camera::Front)?;
            Some((set.file_start_s(f), PathBuf::from(&f.path)))
        })
        .filter(|(_, p)| p.is_file())
        .collect();
    if files.is_empty() {
        bail!("no front camera files on disk");
    }
    let (src_w, src_h) = probe_size(&files[0].1)?;
    let calib = FrontCalib::for_aspect(src_w as f32 / src_h as f32);
    let width = even((MODEL_F / calib.f_over_w).round() as usize);
    let height = even((src_h as f32 * width as f32 / src_w as f32).round() as usize);
    let cam = FrontCam {
        width,
        height,
        f: calib.f_over_w * width as f32,
        fisheye: calib.fisheye,
        pitch: calib.pitch,
    };
    let warp = Warp::new(&cam);
    let mut model = Driving::load(&opts.model)?;

    let dir = drive_dir.join(STAGE_DIR);
    fs::create_dir_all(&dir)?;
    let frames = dir.join(FRAMES_FILE);
    let mut out = save::Part::new(&frames)?;
    let end = opts.secs.map_or(f64::INFINITY, |s| opts.from + s);
    let frame_len = width * height * 3 / 2;
    let mut written = 0;
    let started = Instant::now();
    let mut model_s = 0.0;
    for (i, (start, path)) in files.iter().enumerate() {
        let next = files.get(i + 1).map_or(f64::INFINITY, |f| f.0);
        if next <= opts.from || *start >= end {
            continue;
        }
        let local = (opts.from - start).max(0.0);
        let mut child = Command::new("ffmpeg")
            .args(["-nostdin", "-v", "error", "-ss"])
            .arg(format!("{local:.3}"))
            .arg("-i")
            .arg(path)
            .args(["-vf"])
            .arg(format!(
                "{},scale={width}:{height}:flags=area",
                tdash_core::video::fps_filter(f64::from(RATE_HZ))
            ))
            .args(["-pix_fmt", "yuv420p", "-f", "rawvideo", "-"])
            .stdout(Stdio::piped())
            .spawn()
            .context("running ffmpeg")?;
        let mut reader =
            BufReader::with_capacity(frame_len * 2, child.stdout.take().expect("piped"));
        let mut buf = vec![0u8; frame_len];
        let mut k = 0usize;
        while reader.read_exact(&mut buf).is_ok() {
            let t_s = start + local + k as f64 / f64::from(RATE_HZ);
            k += 1;
            if t_s >= end || t_s >= next {
                break;
            }
            let t0 = Instant::now();
            let raw = model.step(&warp, &buf)?;
            model_s += t0.elapsed().as_secs_f64();
            let frame = openpilot::parse(&raw, t_s);
            serde_json::to_writer(&mut out, &frame)?;
            out.write_all(b"\n")?;
            written += 1;
            if written % 200 == 0 {
                eprintln!(
                    "lanes: {written} steps, t {t_s:.1} s, {:.1} ms per step",
                    model_s * 1e3 / written as f64
                );
            }
        }
        let _ = child.kill();
        let _ = child.wait();
    }
    save::shrunk("lane steps", written, save::lines(&frames))?;
    out.keep()?;
    let manifest = Manifest {
        model: opts.model.display().to_string(),
        model_sha256: sha256_hex(&opts.model).unwrap_or_default(),
        camera: "front".into(),
        f_over_w: calib.f_over_w,
        fisheye: calib.fisheye,
        pitch_deg: calib.pitch.to_degrees(),
        rate_hz: RATE_HZ,
        frames: written,
    };
    save::write(
        &dir.join(MANIFEST_FILE),
        serde_json::to_vec_pretty(&manifest)?,
    )?;
    eprintln!(
        "lanes: {written} steps in {:.1} s ({:.1} ms per model step)",
        started.elapsed().as_secs_f64(),
        model_s * 1e3 / written.max(1) as f64
    );
    Ok(written)
}

fn even(n: usize) -> usize {
    n & !1
}

fn probe_size(path: &Path) -> Result<(usize, usize)> {
    let out = Command::new("ffprobe")
        .args(["-v", "error", "-select_streams", "v:0"])
        .args(["-show_entries", "stream=width,height", "-of", "csv=p=0"])
        .arg(path)
        .output()
        .context("running ffprobe")?;
    let s = String::from_utf8_lossy(&out.stdout);
    let mut it = s.trim().split(',').map(|v| v.parse::<usize>());
    match (it.next(), it.next()) {
        (Some(Ok(w)), Some(Ok(h))) => Ok((w, h)),
        _ => bail!("ffprobe gave no size for {}", path.display()),
    }
}

/// The model file's SHA-256, via `shasum` to avoid a hashing dependency.
fn sha256_hex(path: &Path) -> Option<String> {
    let out = Command::new("shasum")
        .args(["-a", "256"])
        .arg(path)
        .output()
        .ok()?;
    let s = String::from_utf8_lossy(&out.stdout);
    s.split_whitespace().next().map(str::to_owned)
}
