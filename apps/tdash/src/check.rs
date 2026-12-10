//! `tdash check`: whether a drive's results are whole and good enough to
//! render, stage by stage, so a long render never starts on a broken one.

use anyhow::Result;
use std::fs;
use std::path::Path;
use tdash_core::{Drive, lanes, objects, save, track::Track};
use tdash_ingest as ingest;

/// Cameras miss by about half a pixel when all is well.
const MISS_PX: f64 = 1.0;
/// Share of our lane's points within 15 cm of the drawn road.
const ROAD: f64 = 0.8;
/// Fewest splats a window holds.
const SPLATS: usize = 50_000;

/// Prints what it finds; returns how many stages are missing or bad.
pub fn run(dir: &Path) -> Result<usize> {
    let drive = ingest::read_drive(dir)?;
    let track = Track::from_samples(&ingest::read_telemetry(dir)?);
    let end = track.poses.last().map_or(0.0, |p| p.t_s);
    let checks = [
        ("footage", footage(&drive)),
        ("lanes", lanes(dir, end)),
        ("cameras", cameras(dir)),
        ("motion", motion(dir, &track, end)),
        ("cars", cars(dir, end)),
        ("road", ground(dir)),
        ("splats", splats(dir, end)),
    ];
    let mut bad = 0;
    for (name, found) in checks {
        match found {
            Ok(s) => println!("ok   {name:8} {s}"),
            Err(s) => {
                bad += 1;
                println!("BAD  {name:8} {s}");
            }
        }
    }
    Ok(bad)
}

type Found = Result<String, String>;

fn footage(drive: &Drive) -> Found {
    let files: Vec<_> = drive.clips.iter().flat_map(|c| &c.files).collect();
    match files.iter().find(|f| !Path::new(&f.path).is_file()) {
        Some(f) => Err(format!("{} is gone", f.path)),
        None => Ok(format!("{} files", files.len())),
    }
}

/// Parts of 0 to `end` that `have` (from, to) leaves open for over three seconds.
fn gaps(mut have: Vec<(f64, f64)>, end: f64) -> Vec<String> {
    have.sort_by(|a, b| a.0.total_cmp(&b.0));
    have.push((end, end));
    let (mut at, mut open) = (0.0, Vec::new());
    for (from, to) in have {
        if from > at + 3.0 {
            open.push(format!("{at:.0}-{from:.0} s"));
        }
        at = f64::max(at, to);
    }
    open
}

fn covered(what: String, have: Vec<(f64, f64)>, end: f64) -> Found {
    let open = gaps(have, end);
    if open.is_empty() {
        Ok(what)
    } else {
        Err(format!("{what}; nothing at {}", open.join(", ")))
    }
}

fn lanes(dir: &Path, end: f64) -> Found {
    let path = dir.join(lanes::STAGE_DIR).join(lanes::FRAMES_FILE);
    let n = save::lines(&path).ok_or("not run (`tdash lanes`)")?;
    // Twenty steps a second.
    covered(format!("{n} steps"), vec![(0.0, n as f64 / 20.0)], end)
}

fn cameras(dir: &Path) -> Found {
    let (cams, _) = tdash_calib::load(dir).ok_or("not run (`tdash calibrate`)")?;
    let worst = cams.iter().map(|c| c.miss).fold(0.0, f64::max);
    let what = format!("{} cameras, the worst misses by {worst:.2} px", cams.len());
    if worst <= MISS_PX {
        Ok(what)
    } else {
        Err(what)
    }
}

fn motion(dir: &Path, track: &Track, end: f64) -> Found {
    let (_, poses) = tdash_calib::load(dir).ok_or("not run")?;
    let found = tdash_calib::road::check(track, &poses);
    let worst = found
        .iter()
        .filter(|c| c.bands[0].0 > 0)
        .min_by(|a, b| a.close[1].total_cmp(&b.close[1]))
        .ok_or("no window solved (`tdash calibrate --poses-only`)")?;
    let what = format!(
        "{} windows, the road fits {:.0} % at worst ({:.0} s)",
        poses.windows.len(),
        100.0 * worst.close[1],
        worst.from
    );
    if worst.close[1] < ROAD {
        return Err(what);
    }
    let have = poses
        .windows
        .iter()
        .map(|w| (w.from, w.from + w.secs + 2.0 * w.step));
    covered(what, have.collect(), end)
}

fn cars(dir: &Path, end: f64) -> Found {
    let path = dir.join(objects::STAGE_DIR).join(objects::TRACKS_FILE);
    let bytes = fs::read(path).map_err(|_| "not run (`tdash objects`)")?;
    let all: objects::Tracks = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
    let painted = all.tracks.iter().filter(|t| t.paint.is_some()).count();
    let last = all
        .tracks
        .iter()
        .flat_map(|t| t.points.last())
        .map(|p| p.t_s)
        .fold(0.0, f64::max);
    let what = format!(
        "{} tracks to {last:.0} s, {painted} painted",
        all.tracks.len()
    );
    if all.tracks.is_empty() || last < end - 30.0 {
        Err(what)
    } else if painted == 0 {
        Err(format!("{what} (`tdash paint`)"))
    } else {
        Ok(what)
    }
}

fn ground(dir: &Path) -> Found {
    use tdash_splat::ground::{MANIFEST_FILE, Manifest, STAGE_DIR, TILES_DIR, WIDE_DIR};
    let dir = dir.join(STAGE_DIR);
    let bytes = fs::read(dir.join(MANIFEST_FILE)).map_err(|_| "not run (`tdash ground`)")?;
    let m: Manifest = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
    let files = |name: &str| fs::read_dir(dir.join(name)).map_or(0, |d| d.count());
    let (tiles, wide) = (files(TILES_DIR), files(WIDE_DIR));
    let what = format!(
        "{tiles} of {} tiles, {wide} of {} coarse",
        m.tiles.len(),
        m.wide.len()
    );
    if tiles >= m.tiles.len() && wide >= m.wide.len() && tiles > 0 {
        Ok(what)
    } else {
        Err(what)
    }
}

fn splats(dir: &Path, end: f64) -> Found {
    let stage = fs::read_dir(dir.join("stages/splat")).map_err(|_| "not run")?;
    let (mut have, mut total) = (Vec::new(), 0);
    for window in stage.flatten().map(|e| e.path()) {
        if !window.join(".whole").is_file() {
            continue;
        }
        let name = window
            .file_name()
            .unwrap_or_default()
            .to_string_lossy()
            .into_owned();
        let n =
            tdash_splat::vertices(&window.join("splat.ply")).ok_or(format!("{name} is broken"))?;
        if n < SPLATS {
            return Err(format!("{name} holds only {n} splats"));
        }
        total += n;
        if let Some((from, secs)) = name.strip_prefix('w').and_then(|s| s.split_once('-'))
            && let (Ok(from), Ok(secs)) = (from.parse::<f64>(), secs.parse::<f64>())
        {
            have.push((from, from + secs));
        }
    }
    covered(
        format!(
            "{} windows, {:.1} million splats",
            have.len(),
            total as f64 / 1e6
        ),
        have,
        end,
    )
}

#[cfg(test)]
mod tests {
    use super::gaps;

    #[test]
    fn gaps_are_found() {
        assert!(gaps(vec![(30.0, 60.0), (0.0, 30.0)], 60.5).is_empty());
        assert_eq!(
            gaps(vec![(0.0, 30.0), (60.0, 90.0)], 120.0),
            ["30-60 s", "90-120 s"]
        );
    }
}
