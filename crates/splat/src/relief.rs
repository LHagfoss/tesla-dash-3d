//! What stands beside the road, and how high: hedges, walls, banks.
//!
//! The photo road is laid on a flat ground ([`crate::ground`]), which is
//! wrong for whatever stands up: it comes out smeared over the ground behind
//! it. This stage finds out where that is.
//!
//! - Every camera's frames, about once a second, straightened into a plain
//!   pinhole picture and through Depth Anything V2 Small: how near each
//!   pixel is, on a scale of its own.
//! - The scale comes from what is known: the road near the car, and the
//!   points `tdash calibrate` solved.
//! - Every pixel then has a place and a height over the road, and votes
//!   into a 0.5 m grid.
//!
//! Output: `stages/relief/relief.json`: for each cell seen well enough how
//! high what stands there is (0 for bare ground).

use crate::ground::{Cam, Feed, frame_mask, still_mask};
use crate::read_detections;
use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;
use tdash_calib::{Calibrated, PoseWindow, ba, road::Road, see};
use tdash_core::objects::{DETECTIONS_FILE, STAGE_DIR as OBJECTS_DIR};
use tdash_core::track::Track;
use tdash_core::{Camera, Drive, save};
use tdash_perceive::depth::{Depth, IN_H, IN_W};
use tdash_perceive::objects::RIG_FILE;
use tdash_perceive::rig::Fitted;

pub const STAGE_DIR: &str = "stages/relief";
pub const RELIEF_FILE: &str = "relief.json";
const VOTES_FILE: &str = "votes.json";
/// Per cell (east, north): how many frames saw it, and its votes per height.
type Votes = Vec<(i32, i32, u16, Vec<u32>)>;

pub const CELL_M: f64 = 0.5;
/// One frame in this many of the detector's 5 a second.
const EVERY: usize = 4;
/// Which image row's moment stands for the frame's.
const ROW: f64 = 0.6;
/// Pixels are used this near to this far from the camera, metres.
const NEAR_M: f64 = 2.0;
const FAR_M: f64 = 30.0;
/// The road that gives the scale: this far off, and this far to the side of
/// our path.
const ROAD_M: [f64; 2] = [2.5, 20.0];
const ROAD_SIDE_M: f64 = 5.0;
/// Solved points give it too, this far off.
const POINT_FAR_M: f64 = 50.0;
/// A frame's scale needs this many of them, and may miss them by this share.
const FIT_MIN: usize = 150;
const FIT_MISS: f64 = 0.08;
/// Where nearness changes by more than this share from one pixel to the
/// next but one, an edge is crossed and the pixel belongs to neither side.
const EDGE: f32 = 0.10;
/// Heights are counted in steps of this, from the first.
const BIN_M: f64 = 0.25;
const BIN_LOW_M: f64 = -0.5;
const BINS: usize = 24;
/// What is this far over the road stands up.
const STANDS_M: f64 = 0.4;
/// A cell counts once this many frames saw it, and stands up when this
/// share of what they saw does.
/// (At 24 m/s a place beside the road is in one or two.)
const MIN_FRAMES: u16 = 1;
const MIN_SHARE: f32 = 0.4;

/// A cell and those around it: this many must stand, or none does.
const LONE: usize = 3;
/// Low things (up to this high, metres) filling more than this share of
/// what lies within this many cells are no things but ground that rises.
const RISE_M: f64 = 1.5;
const RISE_SHARE: f32 = 0.35;
const RISE_CELLS: usize = 6;
/// Nothing stands this near to our own path, metres.
const OURS_M: f64 = 2.0;

pub struct Options {
    pub model: PathBuf,
    pub from: f64,
    pub secs: Option<f64>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Relief {
    pub cell_m: f64,
    /// Cell (east, north) and height, in decimetres; zero is bare ground.
    pub cells: Vec<[i32; 3]>,
}

/// The cells as a picture to look heights up in.
pub struct Heights {
    east: i32,
    north: i32,
    cols: usize,
    rows: usize,
    /// Decimetres; [`UNSEEN`] where nothing was seen.
    up: Vec<u8>,
    /// Where a wall stands for certain.
    wall: Vec<bool>,
}

const UNSEEN: u8 = 255;
/// Around a camera, what stands hides the ground behind it: directions, and
/// steps outward, metres.
const TURNS: usize = 1440;
const OUT_M: f64 = 0.25;
const OUT_STEPS: usize = 240;
/// How much is made of ground behind what only may stand there: it counts
/// where no other look at it was any better.
const MAYBE: f32 = 0.02;

impl Heights {
    /// Lone cells, and any on the road right under our own path, are left
    /// out: nothing stands there.
    pub fn new(relief: &Relief, track: &Track) -> Heights {
        let span = |k: usize| {
            let v = relief.cells.iter().map(|c| c[k]);
            let lo = v.clone().min().unwrap_or(0);
            (lo, (v.max().unwrap_or(0) - lo + 1) as usize)
        };
        let ((east, cols), (north, rows)) = (span(0), span(1));
        let mut up = vec![UNSEEN; cols * rows];
        let at = |i: i32, j: i32| (j - north) as usize * cols + (i - east) as usize;
        for c in &relief.cells {
            up[at(c[0], c[1])] = c[2].clamp(0, 254) as u8;
        }
        let mut out = Heights {
            east,
            north,
            cols,
            rows,
            wall: vec![false; up.len()],
            up,
        };
        let lone: Vec<usize> = relief
            .cells
            .iter()
            .filter(|c| c[2] > 0)
            .filter(|c| {
                let near = (-1..=1).flat_map(|a| (-1..=1).map(move |b| (a, b)));
                near.filter(|&(a, b)| out.cell(c[0] + a, c[1] + b).is_some_and(|h| h > 0))
                    .count()
                    < LONE
            })
            .map(|c| at(c[0], c[1]))
            .collect();
        for i in lone {
            out.up[i] = 0;
        }
        let reach = (OURS_M / CELL_M) as i32;
        for p in &track.poses {
            let (i, j) = cell_of(p.east, p.north);
            for a in -reach..=reach {
                for b in -reach..=reach {
                    if out.cell(i + a, j + b).is_some() {
                        out.up[at(i + a, j + b)] = 0;
                    }
                }
            }
        }
        out
    }

    /// Takes rising ground for ground.
    pub fn level(&mut self) {
        let low = |h: u8| h > 0 && f64::from(h) / 10.0 <= RISE_M;
        // How many low things there are to the south-west of each cell.
        let w = self.cols + 1;
        let mut sum = vec![0u32; w * (self.rows + 1)];
        for y in 0..self.rows {
            for x in 0..self.cols {
                let here = u32::from(low(self.up[y * self.cols + x]));
                sum[(y + 1) * w + x + 1] =
                    here + sum[y * w + x + 1] + sum[(y + 1) * w + x] - sum[y * w + x];
            }
        }
        let r = RISE_CELLS;
        let full = ((2 * r + 1) * (2 * r + 1)) as f32;
        for y in 0..self.rows {
            let (y0, y1) = (y.saturating_sub(r), (y + r + 1).min(self.rows));
            for x in 0..self.cols {
                let h = &mut self.up[y * self.cols + x];
                if !low(*h) {
                    continue;
                }
                let (x0, x1) = (x.saturating_sub(r), (x + r + 1).min(self.cols));
                let n = sum[y1 * w + x1] + sum[y0 * w + x0] - sum[y0 * w + x1] - sum[y1 * w + x0];
                if n as f32 > RISE_SHARE * full {
                    *h = 0;
                }
            }
        }
    }

    fn cell(&self, i: i32, j: i32) -> Option<u8> {
        let (x, y) = (i - self.east, j - self.north);
        if x < 0 || y < 0 || x as usize >= self.cols || y as usize >= self.rows {
            return None;
        }
        Some(self.up[y as usize * self.cols + x as usize]).filter(|&h| h != UNSEEN)
    }

    /// How high what stands here is, metres; zero on bare or unseen ground.
    pub fn at(&self, e: f64, n: f64) -> f64 {
        self.seen(e, n).unwrap_or(0.0)
    }

    /// The same, or nothing where nothing was seen.
    pub fn seen(&self, e: f64, n: f64) -> Option<f64> {
        let (i, j) = cell_of(e, n);
        self.cell(i, j).map(|h| f64::from(h) / 10.0)
    }

    /// Takes what stands here away, or stands a wall there.
    pub fn set(&mut self, e: f64, n: f64, wall: Option<f64>) {
        let (i, j) = cell_of(e, n);
        let (x, y) = (i - self.east, j - self.north);
        if x >= 0 && y >= 0 && (x as usize) < self.cols && (y as usize) < self.rows {
            let k = y as usize * self.cols + x as usize;
            self.up[k] = (wall.unwrap_or(0.0) * 10.0) as u8;
            self.wall[k] = wall.is_some();
        }
    }

    fn is_wall(&self, e: f64, n: f64) -> bool {
        let (i, j) = cell_of(e, n);
        self.cell(i, j).is_some()
            && self.wall[(j - self.north) as usize * self.cols + (i - self.east) as usize]
    }

    /// What a camera this high over the road at a spot cannot see.
    pub fn shadow(&self, e: f64, n: f64, over: f64) -> Shadow {
        let mut clear = vec![1.0; TURNS * OUT_STEPS];
        for (k, row) in clear.chunks_mut(OUT_STEPS).enumerate() {
            let (s, c) = (k as f64 / TURNS as f64 * std::f64::consts::TAU).sin_cos();
            let (mut until, mut walled) = (0.0f64, 0.0f64);
            for (o, clear) in row.iter_mut().enumerate() {
                let r = (o as f64 + 0.5) * OUT_M;
                let (here_e, here_n) = (e + r * s, n + r * c);
                let up = self.at(here_e, here_n);
                if up > 0.0 {
                    let to = if up < over - 0.05 {
                        r * over / (over - up)
                    } else {
                        f64::MAX
                    };
                    until = until.max(to);
                    if self.is_wall(here_e, here_n) {
                        walled = walled.max(to);
                    }
                }
                if r <= walled {
                    *clear = 0.0;
                } else if r <= until {
                    *clear = MAYBE;
                }
            }
        }
        Shadow {
            east: e,
            north: n,
            clear,
        }
    }
}

fn cell_of(e: f64, n: f64) -> (i32, i32) {
    ((e / CELL_M).floor() as i32, (n / CELL_M).floor() as i32)
}

/// How well one camera sees the ground around it in one frame.
pub struct Shadow {
    east: f64,
    north: f64,
    clear: Vec<f32>,
}

impl Shadow {
    /// One in the clear, nothing behind a wall, little behind what may stand.
    pub fn clear(&self, e: f64, n: f64) -> f32 {
        let (de, dn) = (e - self.east, n - self.north);
        let o = (de.hypot(dn) / OUT_M) as usize;
        let turn = de.atan2(dn).rem_euclid(std::f64::consts::TAU) / std::f64::consts::TAU;
        let k = (turn * TURNS as f64).round() as usize % TURNS;
        if o < OUT_STEPS {
            self.clear[k * OUT_STEPS + o]
        } else {
            1.0
        }
    }
}

impl Relief {
    pub fn load(drive_dir: &Path) -> Option<Relief> {
        let path = drive_dir.join(STAGE_DIR).join(RELIEF_FILE);
        serde_json::from_slice(&fs::read(path).ok()?).ok()
    }
}

#[derive(Clone)]
struct Cell {
    votes: [f32; BINS],
    frames: u16,
    last: u32,
}

/// One camera's straightened picture.
struct Plain {
    /// Per pixel where it lies in the working image, if inside it.
    from: Vec<Option<(f32, f32)>>,
    /// Pixels per unit of slope.
    focal: f64,
}

impl Plain {
    fn new(cal: &Calibrated, cam: &Cam) -> Plain {
        let hfov: f64 = match cal.camera {
            Camera::Front => 43.0,
            Camera::Back => 105.0,
            _ => 80.0,
        };
        let focal = IN_W as f64 / 2.0 / (hfov.to_radians() / 2.0).tan();
        let p = cal.cam().p;
        let z = f64::from(cam.w) / see::W as f64;
        let from = (0..IN_W * IN_H)
            .map(|i| {
                let [x, y] = slope(i, focal);
                let [u, v] = ba::lens(&p, [x, y, 1.0])?.map(|c| c * z);
                (u >= 1.0 && v >= 1.0 && u < f64::from(cam.w) - 2.0 && v < f64::from(cam.h) - 2.0)
                    .then_some((u as f32, v as f32))
            })
            .collect();
        Plain { from, focal }
    }

    fn picture(&self, rgb: &[u8], w: usize) -> Vec<u8> {
        let mut out = vec![0u8; IN_W * IN_H * 3];
        for (o, at) in out.as_chunks_mut::<3>().0.iter_mut().zip(&self.from) {
            let Some((u, v)) = at else { continue };
            let i = (*v as usize * w + *u as usize) * 3;
            for (k, o) in o.iter_mut().enumerate() {
                let sum: u32 = [0, 3, w * 3, w * 3 + 3]
                    .iter()
                    .map(|d| u32::from(rgb[i + d + k]))
                    .sum();
                *o = (sum / 4) as u8;
            }
        }
        out
    }
}

/// Right and down per metre ahead, at the straightened picture's pixel.
fn slope(i: usize, focal: f64) -> [f64; 2] {
    let (u, v) = ((i % IN_W) as f64 + 0.5, (i / IN_W) as f64 + 0.5);
    [
        (u - IN_W as f64 / 2.0) / focal,
        (v - IN_H as f64 / 2.0) / focal,
    ]
}

pub fn run(drive_dir: &Path, drive: &Drive, track: &Track, opts: &Options) -> Result<()> {
    let rig_path = drive_dir.join(OBJECTS_DIR).join(RIG_FILE);
    let rig: Vec<Fitted> = serde_json::from_slice(
        &fs::read(&rig_path)
            .with_context(|| format!("{} (run `tdash objects` first)", rig_path.display()))?,
    )?;
    let Some((cals, poses)) = tdash_calib::load(drive_dir) else {
        bail!("cameras not calibrated (run `tdash calibrate` first)");
    };
    let mut dets = read_detections(&drive_dir.join(OBJECTS_DIR).join(DETECTIONS_FILE))?;
    dets.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
    let roads: Vec<Road> = poses.windows.iter().map(|w| Road::new(track, w)).collect();
    let mut model = Depth::load(&opts.model)?;
    let end = opts.secs.map_or(f64::INFINITY, |s| opts.from + s);

    let mut cams: Vec<(Cam, Calibrated, Plain)> = Vec::new();
    for f in rig {
        let Some(cal) = cals.iter().find(|c| c.camera == f.camera) else {
            continue;
        };
        let mut cam = Cam::new(f);
        cam.still = still_mask(drive, &cam)?;
        let plain = Plain::new(cal, &cam);
        cams.push((cam, cal.clone(), plain));
    }

    let started = Instant::now();
    let mut grid: HashMap<(i32, i32), Cell> = HashMap::new();
    let (mut frames, mut scaled) = (0u32, 0usize);
    let mut rgb = Vec::new();
    for (si, set) in drive.clips.iter().enumerate() {
        let next = drive
            .clips
            .get(si + 1)
            .map_or(f64::INFINITY, |s| s.offset_s);
        if next <= opts.from || set.offset_s >= end {
            continue;
        }
        for (cam, cal, plain) in &cams {
            let Some(mut feed) = Feed::open(set, cam, opts.from)? else {
                continue;
            };
            let (mut k, mut misses) = (0usize, Vec::new());
            while let Some(t) = feed.next(&mut rgb, cam)? {
                if t >= end || t >= next {
                    break;
                }
                k += 1;
                if (k - 1) % EVERY != 0 {
                    continue;
                }
                let Some(wi) = poses.index(t) else { continue };
                frames += 1;
                let mask = frame_mask(cam, &dets, t);
                let (near, dw, dh) = model.run(&plain.picture(&rgb, cam.w as usize))?;
                if (dw, dh) != (IN_W, IN_H) {
                    bail!("depth model gave {dw} x {dh}, not {IN_W} x {IN_H}");
                }
                let view = cal.at(track, Some(&poses.windows[wi]), t, ROW);
                let shot = Shot {
                    plain,
                    near: &near,
                    mask: &mask,
                    w: cam.w as usize,
                    view,
                    road: &roads[wi],
                };
                let Some((scale, miss)) = shot.scale(&poses.windows[wi]) else {
                    continue;
                };
                misses.push(miss);
                if miss > FIT_MISS {
                    continue;
                }
                scaled += 1;
                shot.vote(scale, frames, &mut grid);
            }
            feed.close();
            misses.sort_by(f64::total_cmp);
            eprintln!(
                "relief: {:.0}-{:.0} s {}: {} scaled, missing by {:.1} % (worst tenth {:.1} %), {:.0} s",
                set.offset_s,
                next.min(end),
                crate::cam_name(cam.fitted.camera),
                misses.len(),
                100.0 * misses.get(misses.len() / 2).unwrap_or(&f64::NAN),
                100.0 * misses.get(misses.len() * 9 / 10).unwrap_or(&f64::NAN),
                started.elapsed().as_secs_f64()
            );
        }
    }

    let out = drive_dir.join(STAGE_DIR);
    fs::create_dir_all(&out)?;
    // What was seen of every cell, for choosing the limits above anew.
    let votes: Votes = grid
        .iter()
        .map(|(&(i, j), c)| {
            let votes = c.votes.iter().map(|v| (v * 10.0).round() as u32);
            (i, j, c.frames, votes.collect())
        })
        .collect();
    save::write(&out.join(VOTES_FILE), serde_json::to_vec(&votes)?)?;
    eprintln!(
        "relief: {scaled} of {frames} frames, {:.0} s",
        started.elapsed().as_secs_f64()
    );
    let relief = count(&out, &grid)?;
    if let Some(path) = std::env::var_os("TDASH_RELIEF_MAP") {
        map(&relief, track, opts.from, end, Path::new(&path))?;
    }
    Ok(())
}

/// Counts the votes of the last run again, by the limits as they are now.
pub fn again(drive_dir: &Path, track: &Track) -> Result<()> {
    let out = drive_dir.join(STAGE_DIR);
    let votes: Votes = serde_json::from_slice(&fs::read(out.join(VOTES_FILE))?)?;
    let grid = votes
        .into_iter()
        .map(|(i, j, frames, v)| {
            let mut votes = [0.0; BINS];
            for (a, b) in votes.iter_mut().zip(v) {
                *a = b as f32 / 10.0;
            }
            let last = 0;
            (
                (i, j),
                Cell {
                    votes,
                    frames,
                    last,
                },
            )
        })
        .collect();
    let relief = count(&out, &grid)?;
    if let Some(path) = std::env::var_os("TDASH_RELIEF_MAP") {
        map(&relief, track, 0.0, f64::INFINITY, Path::new(&path))?;
    }
    Ok(())
}

/// What the votes say, written down.
fn count(out: &Path, grid: &HashMap<(i32, i32), Cell>) -> Result<Relief> {
    let mut cells: Vec<[i32; 3]> = grid
        .iter()
        .filter_map(|(&(i, j), c)| Some([i, j, (c.height()? * 10.0).round() as i32]))
        .collect();
    cells.sort_unstable();
    let stand = cells.iter().filter(|c| c[2] > 0).count();
    eprintln!(
        "relief: {} cells, {stand} with something standing",
        cells.len()
    );
    let relief = Relief {
        cell_m: CELL_M,
        cells,
    };
    save::write(&out.join(RELIEF_FILE), serde_json::to_vec(&relief)?)?;
    Ok(relief)
}

/// One frame and what the model made of it.
struct Shot<'a> {
    plain: &'a Plain,
    near: &'a [f32],
    mask: &'a [bool],
    w: usize,
    view: (ba::V3, ba::M3),
    road: &'a Road,
}

impl Shot<'_> {
    fn free(&self, i: usize) -> bool {
        self.plain.from[i].is_some_and(|(u, v)| !self.mask[v as usize * self.w + u as usize])
    }

    /// The ray through a pixel, one metre ahead of the lens.
    fn ray(&self, i: usize) -> ba::V3 {
        let [x, y] = slope(i, self.plain.focal);
        ba::apply(&self.view.1, [x, y, 1.0])
    }

    /// Where the ray of a pixel meets the road, metres ahead of the lens.
    fn road_at(&self, d: ba::V3) -> Option<f64> {
        let p = self.view.0;
        let mut z = (p[2] - self.road.height(p[0], p[1])) / -d[2];
        for _ in 0..4 {
            if !(0.5..=60.0).contains(&z) {
                return None;
            }
            let up = self.road.height(p[0] + z * d[0], p[1] + z * d[1]);
            z = (p[2] - up) / -d[2];
        }
        Some(z)
    }

    /// `1 / metres ahead = a * nearness + b`, and how far that misses what
    /// is known, as a share.
    fn scale(&self, window: &PoseWindow) -> Option<([f64; 2], f64)> {
        let mut known: Vec<(f64, f64, f64)> = Vec::new();
        for i in (0..IN_W * IN_H).filter(|i| i % 7 == 0 && i / IN_W % 6 == 0) {
            if !self.free(i) {
                continue;
            }
            let d = self.ray(i);
            if d[2] > -0.04 {
                continue;
            }
            let Some(z) = self.road_at(d) else { continue };
            let p = self.view.0;
            let far = z * d[0].hypot(d[1]);
            if !(ROAD_M[0]..=ROAD_M[1]).contains(&far) {
                continue;
            }
            let (_, left) = self.road.beside(p[0] + z * d[0], p[1] + z * d[1]);
            if left.abs() < ROAD_SIDE_M {
                known.push((f64::from(self.near[i]), 1.0 / z, 1.0));
            }
        }
        let (p, axes) = &self.view;
        for pt in &window.points {
            let [e, n, u] = pt.map(f64::from);
            let q = ba::apply_t(axes, [e - p[0], n - p[1], u - p[2]]);
            if q[2] < NEAR_M || q[2] > POINT_FAR_M {
                continue;
            }
            let x = q[0] / q[2] * self.plain.focal + IN_W as f64 / 2.0;
            let y = q[1] / q[2] * self.plain.focal + IN_H as f64 / 2.0;
            if x < 0.0 || y < 0.0 || x >= IN_W as f64 || y >= IN_H as f64 {
                continue;
            }
            let i = y as usize * IN_W + x as usize;
            if self.free(i) {
                known.push((f64::from(self.near[i]), 1.0 / q[2], 0.5));
            }
        }
        fit(&known)
    }

    fn vote(&self, [a, b]: [f64; 2], frame: u32, grid: &mut HashMap<(i32, i32), Cell>) {
        let p = self.view.0;
        for v in 1..IN_H - 1 {
            for u in 1..IN_W - 1 {
                let i = v * IN_W + u;
                if !self.free(i) {
                    continue;
                }
                let at = self.near[i];
                if (self.near[i + 1] - self.near[i - 1]).abs() > EDGE * at {
                    continue;
                }
                let inv = a * f64::from(at) + b;
                if inv * FAR_M < 1.0 || inv * NEAR_M > 1.0 {
                    continue;
                }
                let z = 1.0 / inv;
                let d = self.ray(i);
                let (e, n) = (p[0] + z * d[0], p[1] + z * d[1]);
                let over = p[2] + z * d[2] - self.road.height(e, n);
                let bin = ((over - BIN_LOW_M) / BIN_M).floor();
                let bin = bin.clamp(0.0, BINS as f64 - 1.0) as usize;
                let key = ((e / CELL_M).floor() as i32, (n / CELL_M).floor() as i32);
                let cell = grid.entry(key).or_insert(Cell {
                    votes: [0.0; BINS],
                    frames: 0,
                    last: 0,
                });
                // As much of the cell as a pixel sees at this distance.
                cell.votes[bin] += (z * z / 100.0) as f32;
                if cell.last != frame {
                    cell.last = frame;
                    cell.frames = cell.frames.saturating_add(1);
                }
            }
        }
    }
}

impl Cell {
    /// How high what stands here is, or zero; none if it was hardly seen.
    fn height(&self) -> Option<f64> {
        if self.frames < MIN_FRAMES {
            return None;
        }
        let first = ((STANDS_M - BIN_LOW_M) / BIN_M).round() as usize;
        let sum = |v: &[f32]| v.iter().sum::<f32>();
        let up = sum(&self.votes[first..]);
        if up < MIN_SHARE * sum(&self.votes) {
            return Some(0.0);
        }
        // Nine tenths of what stands is below its top.
        let mut left = 0.1 * up;
        for k in (first..BINS).rev() {
            left -= self.votes[k];
            if left <= 0.0 {
                return Some(BIN_LOW_M + (k as f64 + 1.0) * BIN_M);
            }
        }
        Some(STANDS_M)
    }
}

/// A line through (x, y, weight) that a few wrong ones do not pull off.
fn fit(known: &[(f64, f64, f64)]) -> Option<([f64; 2], f64)> {
    if known.len() < FIT_MIN {
        return None;
    }
    let mut trust = vec![1.0f64; known.len()];
    let mut out = ([0.0; 2], f64::MAX);
    for _ in 0..12 {
        let mut s = [0.0f64; 5];
        for (&(x, y, w), t) in known.iter().zip(&trust) {
            // Misses count by their share of the distance.
            let w = w * t / (y * y);
            for (s, v) in s.iter_mut().zip([1.0, x, y, x * x, x * y]) {
                *s += w * v;
            }
        }
        let det = s[0] * s[3] - s[1] * s[1];
        if det.abs() < 1e-12 * s[0] * s[3] {
            return None;
        }
        let a = (s[0] * s[4] - s[1] * s[2]) / det;
        let b = (s[2] - a * s[1]) / s[0];
        let miss: Vec<f64> = known
            .iter()
            .map(|&(x, y, _)| ((a * x + b) / y - 1.0).abs())
            .collect();
        let mut sorted = miss.clone();
        sorted.sort_by(f64::total_cmp);
        let mid = sorted[sorted.len() / 2];
        let reach = (3.0 * mid).max(0.02);
        for (t, m) in trust.iter_mut().zip(&miss) {
            let x = (m / reach).min(1.0);
            *t = (1.0 - x * x).powi(2);
        }
        out = ([a, b], mid);
    }
    (out.0[0] > 0.0).then_some(out)
}

/// A picture of it along the path, for looking at: 2 pixels a metre, 30 m
/// to either side, the way we drove running right.
fn map(relief: &Relief, track: &Track, from: f64, end: f64, path: &Path) -> Result<()> {
    let cells: HashMap<(i32, i32), i32> =
        relief.cells.iter().map(|c| ((c[0], c[1]), c[2])).collect();
    let mut steps: Vec<(f64, f64, f64)> = Vec::new();
    for p in track.poses.iter().filter(|p| p.t_s >= from && p.t_s < end) {
        if steps
            .last()
            .is_none_or(|s| (s.0 - p.east).hypot(s.1 - p.north) >= 0.5)
        {
            steps.push((p.east, p.north, p.heading));
        }
    }
    let (w, h) = (steps.len().min(4000), 121);
    let mut rgb = vec![0u8; w * h * 3];
    for (x, &(e, n, hd)) in steps.iter().take(w).enumerate() {
        let (s, c) = hd.sin_cos();
        for y in 0..h {
            let left = 30.0 - y as f64 / 2.0;
            let key = (
                ((e - left * c) / CELL_M).floor() as i32,
                ((n + left * s) / CELL_M).floor() as i32,
            );
            let px = match cells.get(&key) {
                None => [0, 0, 0],
                Some(0) => [60, 60, 60],
                Some(&v) if v < 8 => [60, 60, 220],
                Some(&v) if v < 12 => [60, 180, 220],
                Some(&v) if v < 20 => [60, 200, 60],
                Some(&v) if v < 35 => [220, 180, 40],
                Some(_) => [220, 60, 40],
            };
            rgb[(y * w + x) * 3..][..3].copy_from_slice(&px);
        }
    }
    crate::write_png(path, w as u32, h as u32, png::ColorType::Rgb, &rgb)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_scale_shrugs_off_wrong_points() {
        let mut known: Vec<(f64, f64, f64)> = (0..300)
            .map(|i| {
                let x = 1.0 + f64::from(i) * 0.02;
                (x, 0.03 * x + 0.01, 1.0)
            })
            .collect();
        for k in known.iter_mut().step_by(5) {
            k.1 *= 2.0;
        }
        let ([a, b], miss) = fit(&known).expect("fits");
        assert!(
            (a - 0.03).abs() < 1e-4 && (b - 0.01).abs() < 1e-4,
            "{a} {b}"
        );
        assert!(miss < 0.01);
    }

    #[test]
    fn a_wall_hides_the_ground_behind_it() {
        // A wall 0.7 m high 6 m to the east of a camera 1.4 m up.
        let cells = (-20..20)
            .flat_map(|j| (0..40).map(move |i| [i, j, if i == 12 { 7 } else { 0 }]))
            .chain((-20..20).map(|j| [13, j, 7]));
        let relief = Relief {
            cell_m: CELL_M,
            cells: cells.collect(),
        };
        let track = Track {
            poses: Vec::new(),
            gps: false,
        };
        let mut heights = Heights::new(&relief, &track);
        let s = heights.shadow(0.0, 0.0, 1.4);
        assert_eq!(s.clear(5.5, 0.0), 1.0);
        assert_eq!(s.clear(8.0, 0.0), MAYBE);
        assert_eq!(s.clear(11.0, 2.0), MAYBE);
        assert_eq!(s.clear(15.0, 0.0), 1.0, "over the top");
        assert_eq!(s.clear(-8.0, 0.0), 1.0);
        assert_eq!(s.clear(0.0, 8.0), 1.0);
        heights.set(6.1, 0.0, Some(0.7));
        assert_eq!(heights.shadow(0.0, 0.0, 1.4).clear(8.0, 0.1), 0.0);
    }

    #[test]
    fn rising_ground_is_ground() {
        let mut cells: Vec<[i32; 3]> = Vec::new();
        for i in 0..80 {
            for j in 0..40 {
                // A bank 8 m wide, and a wall two cells thick.
                let up = match i {
                    20..36 => 8,
                    60..62 => 10,
                    _ => 0,
                };
                cells.push([i, j, up]);
            }
        }
        let relief = Relief { cell_m: 0.5, cells };
        let track = Track {
            poses: Vec::new(),
            gps: false,
        };
        let mut h = Heights::new(&relief, &track);
        h.level();
        assert_eq!(h.at(14.1, 10.1), 0.0);
        assert_eq!(h.at(30.1, 10.1), 1.0);
    }

    #[test]
    fn a_wall_stands_and_grass_does_not() {
        let mut c = Cell {
            votes: [0.0; BINS],
            frames: 5,
            last: 0,
        };
        c.votes[2] = 10.0;
        assert_eq!(c.height(), Some(0.0));
        c.votes[4] = 10.0;
        c.votes[5] = 10.0;
        assert_eq!(c.height(), Some(1.0));
        c.frames = 0;
        assert_eq!(c.height(), None);
    }
}
