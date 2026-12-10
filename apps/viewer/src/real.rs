//! Where the real street is drawn: the stretches whose splats were trained
//! on everything the cameras saw (`.whole` in the window's folder). The
//! guessed scenery (plants, terrain, lights and signs) stays away from it.

use bevy::prelude::*;
use std::collections::HashSet;
use std::fs;
use std::path::Path;
use tdash_core::track::Track;

/// How far from the path the splats show the street, metres.
const REACH_M: f64 = 75.0;
/// Covered ground is looked up in cells this size, metres.
const CELL_M: f64 = 5.0;

#[derive(Resource, Clone, Default)]
pub struct Real(HashSet<(i64, i64)>);

impl Real {
    pub fn load(drive_dir: &Path, track: &Track) -> Real {
        let mut cells = HashSet::new();
        let Ok(dirs) = fs::read_dir(drive_dir.join("stages/splat")) else {
            return Real::default();
        };
        for dir in dirs.flatten().map(|d| d.path()) {
            if !dir.join(".whole").is_file() || !dir.join("splat.ply").is_file() {
                continue;
            }
            let origin = fs::read(dir.join("origin.json"))
                .ok()
                .and_then(|b| serde_json::from_slice::<serde_json::Value>(&b).ok());
            let Some((from, secs)) =
                origin.and_then(|o| Some((o["from"].as_f64()?, o["secs"].as_f64()?)))
            else {
                continue;
            };
            let r = (REACH_M / CELL_M).ceil() as i64;
            for k in 0..=(secs * 2.0) as usize {
                let p = track.at(from + k as f64 / 2.0);
                let (i, j) = cell(p.east, p.north);
                for di in -r..=r {
                    for dj in -r..=r {
                        if di * di + dj * dj <= r * r {
                            cells.insert((i + di, j + dj));
                        }
                    }
                }
            }
        }
        Real(cells)
    }

    pub fn any(&self) -> bool {
        !self.0.is_empty()
    }

    pub fn covers(&self, east: f64, north: f64) -> bool {
        self.0.contains(&cell(east, north))
    }
}

fn cell(east: f64, north: f64) -> (i64, i64) {
    (
        (east / CELL_M).floor() as i64,
        (north / CELL_M).floor() as i64,
    )
}
