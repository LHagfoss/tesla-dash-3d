//! Find dashcam clips in a folder and group them into drives.

use anyhow::Result;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use tdash_core::{Camera, ClipFile, ClipSet, Drive};

/// A new drive starts when two clip sets are further apart than this.
/// Clips are one minute long, so a longer gap means the recording stopped.
pub const MAX_GAP_S: i64 = 90;

/// Every `YYYY-MM-DD_HH-MM-SS-<camera>.mp4` under `root`, any depth.
pub fn find_clips(root: &Path) -> Result<Vec<(String, Camera, PathBuf)>> {
    let mut out = Vec::new();
    let mut dirs = vec![root.to_path_buf()];
    while let Some(dir) = dirs.pop() {
        for entry in std::fs::read_dir(&dir)? {
            let entry = entry?;
            let path = entry.path();
            if entry.file_type()?.is_dir() {
                dirs.push(path);
            } else if let Some((stamp, cam)) = path
                .file_name()
                .and_then(|n| n.to_str())
                .and_then(parse_clip_name)
            {
                out.push((stamp, cam, path));
            }
        }
    }
    out.sort();
    Ok(out)
}

/// `2026-11-24_10-15-30-left_repeater.mp4` -> (`2026-11-24_10-15-30`, LeftRepeater).
pub fn parse_clip_name(name: &str) -> Option<(String, Camera)> {
    let stem = name.strip_suffix(".mp4")?;
    if stem.len() < 21 || !stem.is_char_boundary(19) {
        return None;
    }
    let (stamp, rest) = stem.split_at(19);
    stamp_seconds(stamp)?;
    let cam = Camera::from_file_suffix(rest.strip_prefix('-')?)?;
    Some((stamp.to_string(), cam))
}

/// Seconds since 1970 for a file name timestamp, treating car local time as UTC.
/// Only differences between stamps are used.
pub fn stamp_seconds(stamp: &str) -> Option<i64> {
    let b = stamp.as_bytes();
    if b.len() != 19
        || b[4] != b'-'
        || b[7] != b'-'
        || b[10] != b'_'
        || b[13] != b'-'
        || b[16] != b'-'
    {
        return None;
    }
    let num = |r: std::ops::Range<usize>| stamp.get(r)?.parse::<i64>().ok();
    let (y, mo, d) = (num(0..4)?, num(5..7)?, num(8..10)?);
    let (h, mi, s) = (num(11..13)?, num(14..16)?, num(17..19)?);
    if !(1..=12).contains(&mo) || !(1..=31).contains(&d) || h > 23 || mi > 59 || s > 60 {
        return None;
    }
    Some(days_from_civil(y, mo, d) * 86_400 + h * 3600 + mi * 60 + s)
}

/// Howard Hinnant's days-from-civil.
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (m + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

/// Group clips into drives. The same stamp and camera found twice (a clip in
/// both RecentClips and SavedClips) is kept once.
pub fn group_drives(clips: Vec<(String, Camera, PathBuf)>) -> Vec<Drive> {
    let mut by_stamp: BTreeMap<String, BTreeMap<Camera, PathBuf>> = BTreeMap::new();
    for (stamp, cam, path) in clips {
        by_stamp
            .entry(stamp)
            .or_default()
            .entry(cam)
            .or_insert(path);
    }

    let mut drives: Vec<Drive> = Vec::new();
    let mut start = 0i64;
    let mut last = i64::MIN;
    for (stamp, cams) in by_stamp {
        let t = stamp_seconds(&stamp).expect("validated in parse_clip_name");
        if drives.is_empty() || t - last > MAX_GAP_S {
            drives.push(Drive {
                id: stamp.clone(),
                ..Drive::default()
            });
            start = t;
        }
        last = t;
        let drive = drives.last_mut().unwrap();
        for &cam in cams.keys() {
            if !drive.cameras.contains(&cam) {
                drive.cameras.push(cam);
            }
        }
        drive.clips.push(ClipSet {
            stamp,
            offset_s: (t - start) as f64,
            files: cams
                .into_iter()
                .map(|(camera, path)| ClipFile {
                    camera,
                    path: std::path::absolute(&path)
                        .unwrap_or(path)
                        .to_string_lossy()
                        .into_owned(),
                    start_s: None,
                })
                .collect(),
        });
    }
    for d in &mut drives {
        d.cameras.sort();
    }
    drives
}
