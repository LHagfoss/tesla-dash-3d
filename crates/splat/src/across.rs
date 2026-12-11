//! The road across the median, where the oncoming traffic drives.
//!
//! Our cameras see it at a glance, along the top of the grass, so on some
//! stretches the ground shows grass there, and past a bridge's wall nothing
//! at all. But the cars coming the other way were followed, and where they
//! drive there is a road: a strip as wide as they spread, along our path, in
//! our own road's colour. Where the ground does show a road it stays.
//!
//! Traffic drives on the right here, as everywhere in [`crate::ground`].

use crate::ground::{self, Manifest, Past, TILE_M};
use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fs;
use std::path::Path;
use tdash_core::objects::{Class, ObjectTrack, STAGE_DIR as OBJECTS_DIR, TRACKS_FILE, Tracks};
use tdash_core::save;
use tdash_core::track::Track;

pub const STAGE_DIR: &str = "stages/across";
pub const FILE: &str = "across.json";

/// Places along our path, metres apart.
const STEP_M: f64 = 2.0;
/// Oncoming: at least this fast, and this much against our direction (the
/// cosine of the angle between).
const FAST_MPS: f64 = 8.0;
const AGAINST: f64 = -0.85;
/// How far to our left the other road is looked for, metres.
const LEFT_M: std::ops::Range<f64> = 10.0..45.0;
/// Cars this far along either way tell where it is at a place, and at least
/// this many of them, all near the middle one; metres.
const ALONG_M: f64 = 40.0;
const LEAST: usize = 2;
const SPREAD_M: f64 = 5.0;
/// From the middle of the outermost cars to the road's edge, and how wide it
/// is at least and at most, metres.
const EDGE_M: f64 = 2.0;
const WIDE_M: std::ops::Range<f64> = 7.4..10.0;
/// Gaps shorter than this, where no car came by, are bridged; and up to the
/// second where our own road runs straight, its direction at both ends as
/// close as this (the cosine of the angle between). Metres.
const GAP_M: f64 = 120.0;
const LONG_GAP_M: f64 = 450.0;
const STRAIGHT: f64 = 0.9;
/// It is evened out over this far either way, metres.
const EVEN_M: f64 = 40.0;
/// The ground shows a road already where this share of the strip is grey:
/// up to the first nothing is, from the second on all of it.
const SHOWN: [f32; 2] = [0.3, 0.6];
/// Spots looked at across the strip.
const SPOTS: usize = 9;

/// A place along the strip.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Post {
    /// Its edges, the near one and the far one: east, north.
    pub near: [f32; 2],
    pub far: [f32; 2],
    /// Its colour (sRGB).
    pub color: [u8; 3],
    /// How much it is needed, from 0 to 1.
    pub here: f32,
}

#[derive(Debug, Default, Serialize, Deserialize)]
pub struct Across {
    /// Stretches of it, [`STEP_M`] from post to post.
    pub strips: Vec<Vec<Post>>,
}

/// A place of our path, and what lies to its left.
#[derive(Clone, Copy)]
struct Place {
    east: f64,
    north: f64,
    /// Unit vector ahead: east, north.
    fwd: [f64; 2],
}

impl Place {
    fn left(&self, off: f64) -> [f64; 2] {
        [
            self.east - self.fwd[1] * off,
            self.north + self.fwd[0] * off,
        ]
    }
}

fn places(track: &Track) -> Vec<Place> {
    let mut out: Vec<Place> = Vec::new();
    for p in &track.poses {
        let (sin, cos) = p.heading.sin_cos();
        if out
            .last()
            .is_none_or(|l| (l.east - p.east).hypot(l.north - p.north) >= STEP_M)
        {
            out.push(Place {
                east: p.east,
                north: p.north,
                fwd: [sin, cos],
            });
        }
    }
    out
}

/// Where the strip lies at a place: how far left its edges are, metres.
type Edges = (f64, f64);

/// The strips, not yet knowing what the ground shows there.
pub(crate) fn find(track: &Track, cars: &[ObjectTrack]) -> Vec<Vec<Post>> {
    let places = places(track);
    let n = places.len();
    // At each place, the cars that came by it and how far left.
    let mut by: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
    for (id, car) in cars.iter().enumerate() {
        if !matches!(
            car.class,
            Class::Car | Class::Truck | Class::Bus | Class::Motorcycle
        ) {
            continue;
        }
        for w in car.points.windows(2) {
            let (a, b) = (&w[0], &w[1]);
            let dt = (b.t_s - a.t_s).max(1e-3);
            let v = [(b.east - a.east) / dt, (b.north - a.north) / dt];
            let speed = v[0].hypot(v[1]);
            if speed < FAST_MPS {
                continue;
            }
            let near = (0..n).min_by(|&i, &j| {
                let d = |k: usize| (places[k].east - a.east).hypot(places[k].north - a.north);
                d(i).total_cmp(&d(j))
            });
            let Some(i) = near else { continue };
            let p = &places[i];
            let along = (v[0] * p.fwd[0] + v[1] * p.fwd[1]) / speed;
            let off = (a.north - p.north) * p.fwd[0] - (a.east - p.east) * p.fwd[1];
            if along < AGAINST && LEFT_M.contains(&off) {
                by[i].push((id, off));
            }
        }
    }
    let reach = (ALONG_M / STEP_M) as usize;
    let mut edges: Vec<Option<Edges>> = (0..n)
        .map(|i| at_place(&by[i.saturating_sub(reach)..(i + reach + 1).min(n)]))
        .collect();
    bridge(&mut edges, |a, b| {
        let (p, q) = (places[a].fwd, places[b].fwd);
        let long = (b - a) as f64 * STEP_M;
        let straight = p[0] * q[0] + p[1] * q[1] > STRAIGHT;
        long <= GAP_M || (long <= LONG_GAP_M && straight)
    });
    let mut strips = Vec::new();
    let mut i = 0;
    while i < n {
        let end = (i..n).find(|&k| edges[k].is_none()).unwrap_or(n);
        if end > i + reach {
            let run: Vec<Edges> = edges[i..end].iter().flatten().copied().collect();
            let run = even(&run, (EVEN_M / STEP_M) as usize);
            let post = |(k, &(near, far)): (usize, &Edges)| {
                let p = &places[i + k];
                Post {
                    near: p.left(near).map(|v| v as f32),
                    far: p.left(far).map(|v| v as f32),
                    color: [0; 3],
                    here: 1.0,
                }
            };
            strips.push(run.iter().enumerate().map(post).collect());
        }
        i = end.max(i + 1);
    }
    strips
}

/// The strip at a place, from the cars that came by near it.
fn at_place(by: &[Vec<(usize, f64)>]) -> Option<Edges> {
    let mut each: HashMap<usize, (f64, f64)> = HashMap::new();
    for &(id, off) in by.iter().flatten() {
        let e = each.entry(id).or_default();
        *e = (e.0 + off, e.1 + 1.0);
    }
    let mut offs: Vec<f64> = each.values().map(|(s, k)| s / k).collect();
    offs.sort_by(f64::total_cmp);
    let middle = *offs.get(offs.len() / 2)?;
    offs.retain(|o| (o - middle).abs() <= SPREAD_M);
    if offs.len() < LEAST {
        return None;
    }
    let (first, last) = (offs[0] - EDGE_M, offs[offs.len() - 1] + EDGE_M);
    let half = (last - first).clamp(WIDE_M.start, WIDE_M.end) / 2.0;
    let mid = (first + last) / 2.0;
    Some((mid - half, mid + half))
}

/// Fills the gaps that `may` be filled, between two known places.
fn bridge(edges: &mut [Option<Edges>], may: impl Fn(usize, usize) -> bool) {
    let known: Vec<usize> = (0..edges.len()).filter(|&i| edges[i].is_some()).collect();
    for w in known.windows(2) {
        let (a, b) = (w[0], w[1]);
        if b - a <= 1 || !may(a, b) {
            continue;
        }
        let (Some(from), Some(to)) = (edges[a], edges[b]) else {
            continue;
        };
        for k in a + 1..b {
            let f = (k - a) as f64 / (b - a) as f64;
            edges[k] = Some((from.0 + (to.0 - from.0) * f, from.1 + (to.1 - from.1) * f));
        }
    }
}

fn even(run: &[Edges], reach: usize) -> Vec<Edges> {
    (0..run.len())
        .map(|i| {
            let near = &run[i.saturating_sub(reach)..(i + reach + 1).min(run.len())];
            let k = near.len() as f64;
            let sum = near.iter().fold((0.0, 0.0), |s, e| (s.0 + e.0, s.1 + e.1));
            (sum.0 / k, sum.1 / k)
        })
        .collect()
}

/// The coarse ground's colours, read from its tiles as they are asked for.
struct Wide<'a> {
    dir: &'a Path,
    tiles: HashMap<(i32, i32), Option<(usize, Vec<u8>)>>,
}

impl Wide<'_> {
    fn at(&mut self, at: [f64; 2]) -> Option<[f32; 3]> {
        let key = (
            (at[0] / TILE_M).floor() as i32,
            (at[1] / TILE_M).floor() as i32,
        );
        let dir = self.dir;
        let tile = self.tiles.entry(key).or_insert_with(|| {
            let png = crate::read_png(&dir.join(format!("{}_{}.png", key.0, key.1))).ok()?;
            (png.c == 4).then_some((png.w, png.px))
        });
        let (n, px) = tile.as_ref()?;
        let x = ((at[0] / TILE_M - f64::from(key.0)) * *n as f64) as usize;
        let y = ((f64::from(key.1) + 1.0 - at[1] / TILE_M) * *n as f64) as usize;
        let p = &px[(y.min(n - 1) * n + x.min(n - 1)) * 4..][..4];
        (p[3] > 200).then(|| [0, 1, 2].map(|k| f32::from(p[k])))
    }
}

/// Finds the strips of a drive and writes them; returns how many metres of
/// them there are, and of how many the ground shows no road.
pub fn build(drive_dir: &Path, track: &Track) -> Result<(f64, f64)> {
    let ground_dir = drive_dir.join(ground::STAGE_DIR);
    let manifest: Manifest = serde_json::from_slice(
        &fs::read(ground_dir.join(ground::MANIFEST_FILE)).context("run `tdash ground` first")?,
    )?;
    let mut strips = find(
        track,
        &cars(drive_dir).context("run `tdash objects` first")?,
    );
    let past = Past::of(manifest.walls.iter(), &[]);
    let wide_dir = ground_dir.join(ground::WIDE_DIR);
    let mut wide = Wide {
        dir: &wide_dir,
        tiles: HashMap::new(),
    };
    let ours = places(track);
    let (mut all, mut needed) = (0.0, 0.0);
    for strip in &mut strips {
        let road: Vec<Option<[f32; 3]>> = strip
            .iter()
            .map(|p| {
                let d = |q: &&Place| {
                    (q.east - f64::from(p.near[0])).hypot(q.north - f64::from(p.near[1]))
                };
                let q = ours.iter().min_by(|a, b| d(a).total_cmp(&d(b)))?;
                wide.at([q.east, q.north])
            })
            .collect();
        let shown: Vec<f32> = strip
            .iter()
            .map(|p| {
                let mid = [0, 1].map(|k| f64::from(p.near[k] + p.far[k]) / 2.0);
                // Past a wall what the ground shows is a smear.
                if past.at(mid[0], mid[1]) {
                    return 0.0;
                }
                let grey: f32 = (0..SPOTS)
                    .map(|s| {
                        let f = (s as f32 + 0.5) / SPOTS as f32;
                        let at = [0, 1].map(|k| f64::from(p.near[k] + (p.far[k] - p.near[k]) * f));
                        wide.at(at).map_or(0.0, |c| 1.0 - ground::colourful(c))
                    })
                    .sum();
                grey / SPOTS as f32
            })
            .collect();
        let near =
            |k: usize, reach: usize| k.saturating_sub(reach)..(k + reach + 1).min(strip.len());
        let posts: Vec<Post> = strip
            .iter()
            .enumerate()
            .map(|(k, p)| {
                let r = near(k, 5);
                let grey = shown[r.clone()].iter().sum::<f32>() / r.len() as f32;
                // Its ends come and go gently.
                let end = (k.min(strip.len() - 1 - k) as f32 / 8.0).min(1.0);
                let mut color = [100u8; 3];
                for (c, out) in color.iter_mut().enumerate() {
                    let mut v: Vec<f32> =
                        road[near(k, 20)].iter().flatten().map(|r| r[c]).collect();
                    v.sort_by(f32::total_cmp);
                    if let Some(m) = v.get(v.len() / 2) {
                        *out = m.round() as u8;
                    }
                }
                Post {
                    color,
                    here: end * (1.0 - ground::ramp(grey, SHOWN)),
                    ..*p
                }
            })
            .collect();
        all += posts.len() as f64 * STEP_M;
        needed += posts.iter().filter(|p| p.here > 0.5).count() as f64 * STEP_M;
        *strip = posts;
    }
    let dir = drive_dir.join(STAGE_DIR);
    fs::create_dir_all(&dir)?;
    save::write(&dir.join(FILE), serde_json::to_vec(&Across { strips })?)?;
    Ok((all, needed))
}

/// The tracks of a drive, if they have been made.
pub(crate) fn cars(drive_dir: &Path) -> Option<Vec<ObjectTrack>> {
    let bytes = fs::read(drive_dir.join(OBJECTS_DIR).join(TRACKS_FILE)).ok()?;
    Some(serde_json::from_slice::<Tracks>(&bytes).ok()?.tracks)
}

impl Across {
    pub fn load(drive_dir: &Path) -> Across {
        fs::read(drive_dir.join(STAGE_DIR).join(FILE))
            .ok()
            .and_then(|b| serde_json::from_slice(&b).ok())
            .unwrap_or_default()
    }

    /// The cells, `cell_m` a side, that lie on a strip where it is needed.
    pub(crate) fn cells(&self, cell_m: f64) -> std::collections::HashSet<(i32, i32)> {
        let mut out = std::collections::HashSet::new();
        for p in self.strips.iter().flatten().filter(|p| p.here > 0.5) {
            let [near, far] = [p.near, p.far].map(|e| e.map(f64::from));
            let (de, dn) = (far[0] - near[0], far[1] - near[1]);
            let wide = de.hypot(dn).max(1e-6);
            let steps = (wide / cell_m * 2.0).ceil() as usize;
            let half = (STEP_M / cell_m).ceil() as i32;
            for s in 0..=steps {
                let f = s as f64 / steps as f64;
                for a in -half..=half {
                    // Along the strip, half a step either way.
                    let a = f64::from(a) * cell_m / 2.0;
                    let e = near[0] + de * f + dn / wide * a;
                    let n = near[1] + dn * f - de / wide * a;
                    out.insert(((e / cell_m).floor() as i32, (n / cell_m).floor() as i32));
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tdash_core::objects::TrackPoint;
    use tdash_core::track::Pose;

    fn north(n: usize) -> Track {
        Track {
            poses: (0..n)
                .map(|k| Pose {
                    t_s: k as f64 / 10.0,
                    north: k as f64 * 2.0,
                    ..Pose::default()
                })
                .collect(),
            gps: false,
        }
    }

    fn coming(id: u32, east: f64, from: f64, speed: f64) -> ObjectTrack {
        ObjectTrack {
            id,
            class: Class::Car,
            score: 0.9,
            size: None,
            elev: None,
            paint: None,
            points: (0..=10)
                .map(|k| TrackPoint {
                    t_s: f64::from(k) / 5.0,
                    east,
                    north: from + speed * f64::from(k) / 5.0,
                    heading: 0.0,
                })
                .collect(),
        }
    }

    #[test]
    fn a_road_lies_where_the_oncoming_cars_drive() {
        let track = north(150);
        let cars = [
            coming(1, -18.0, 200.0, -20.0),
            coming(2, -22.0, 210.0, -20.0),
            // With us, and one alone far off.
            coming(3, -5.0, 100.0, 20.0),
            coming(4, -40.0, 200.0, -20.0),
        ];
        let strips = find(&track, &cars);
        assert_eq!(strips.len(), 1);
        let p = strips[0][strips[0].len() / 2];
        assert!((p.near[0] + 16.0).abs() < 0.5, "{p:?}");
        assert!((p.far[0] + 24.0).abs() < 0.5, "{p:?}");
        assert!(find(&track, &cars[2..]).is_empty());

        let cells = Across { strips }.cells(0.5);
        assert!(cells.contains(&(-40, 360)));
        assert!(!cells.contains(&(-20, 360)));
    }
}
