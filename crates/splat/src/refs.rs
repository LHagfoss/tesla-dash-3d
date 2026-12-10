//! Real photographs to polish renders by: for each frame of the chase
//! view, what the front camera saw when the car was where the chase
//! camera now floats.

use crate::ground::{Cam, Feed};
use anyhow::{Context, Result};
use std::fs;
use std::path::Path;
use tdash_core::track::Track;
use tdash_core::{Camera, Drive};
use tdash_perceive::objects::RIG_FILE;
use tdash_perceive::rig::Fitted;

/// The chase camera is this far behind the car, metres.
const BEHIND_M: f64 = 9.0;
/// A photograph is kept at least this long, seconds: each change shows.
const HOLD_S: f64 = 2.0;

/// Writes `<stem>-NNN.png` into `out` for the frames, `step` seconds apart
/// from `start`, that get a new photograph. Returns how many.
pub fn run(
    drive_dir: &Path,
    drive: &Drive,
    track: &Track,
    (start, step, count): (f64, f64, usize),
    out: &Path,
) -> Result<usize> {
    fs::create_dir_all(out)?;
    let rig: Vec<Fitted> = serde_json::from_slice(
        &fs::read(
            drive_dir
                .join(tdash_core::objects::STAGE_DIR)
                .join(RIG_FILE),
        )
        .context("run `tdash objects` first")?,
    )?;
    let front = rig
        .into_iter()
        .find(|r| r.camera == Camera::Front)
        .context("no front camera")?;
    let mut cam = Cam::new(front);
    let width = count.saturating_sub(1).max(10).ilog10() as usize + 1;
    let (mut n, mut last) = (0, f64::MIN);
    let mut shown = f64::MIN;
    let mut rgb = Vec::new();
    for i in 0..count {
        let t = start + step * i as f64;
        if t - last < HOLD_S {
            continue;
        }
        let back = behind(track, t);
        if (back - shown).abs() < 0.05 {
            continue;
        }
        let Some(set) = drive.clips.iter().rev().find(|s| {
            s.files
                .iter()
                .any(|f| f.camera == Camera::Front && s.file_start_s(f) <= back)
        }) else {
            continue;
        };
        let Some(mut feed) = Feed::open(set, &cam, back)? else {
            continue;
        };
        if feed.next(&mut rgb, &cam)?.is_some() {
            cam.untint(&mut rgb);
            crate::write_png(
                &out.join(format!("c-{i:0width$}.png")),
                cam.w,
                cam.h,
                png::ColorType::Rgb,
                &rgb,
            )?;
            (n, last, shown) = (n + 1, t, back);
        }
        feed.close();
    }
    Ok(n)
}

/// When the car was [`BEHIND_M`] back along its path from where it is at
/// `t`, or at the start.
fn behind(track: &Track, t: f64) -> f64 {
    let (mut at, mut gone, mut p) = (t, 0.0, track.at(t));
    while gone < BEHIND_M && at > 0.5 {
        at -= 0.1;
        let q = track.at(at);
        gone += (p.east - q.east).hypot(p.north - q.north);
        p = q;
    }
    at
}
