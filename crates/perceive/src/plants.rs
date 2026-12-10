//! The `plants` stage: trees and bushes along the road, placed in the world
//! so the viewer can stand a tree or a bush where each one grows.
//!
//! - The pillar cameras (they look sideways, at the verges) and the front
//!   camera, once a second, through Depth Anything V2 Small (Apache-2.0,
//!   ONNX): relative inverse depth per pixel.
//! - Each frame's depth is put in metres by the road: pixels whose ray meets
//!   the flat road 3-20 m away give their true distance, and a line through
//!   (model output, 1 / distance) fitted to them scales the rest.
//! - Green pixels that then stand more than 0.6 m above the road, 3-40 m
//!   from the car and outside every road user's box, vote into a 1 m world
//!   grid: how often seen, how tall, what colour.
//! - Cells seen often enough become plants, tallest first, each taking the
//!   cells within its crown: over 3 m a tree, under it a bush.
//!
//! - The same pass gives the surroundings: every scaled pixel (not only
//!   green ones, not sky) from 3 to 50 m votes into a second 1 m grid of
//!   height and colour, which the viewer draws as a coloured height
//!   surface (tree lines, buildings, verges, embankments). All six
//!   cameras are used, so both sides and behind are covered.
//!
//! Output: `stages/plants/plants.json` and
//! `stages/surround/surround.json`, world metres as `track::Pose`.

use crate::objects::RIG_FILE;
use crate::rig::Fitted;
use anyhow::{Context, Result, bail};
use ort::session::Session;
use ort::value::TensorRef;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fs;
use std::io::{BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::Instant;
use tdash_core::objects::{DETECTIONS_FILE, Placed, STAGE_DIR as OBJECTS_DIR, TRACKS_FILE, Tracks};
use tdash_core::track::Track;
use tdash_core::{Camera, Drive, save};

pub const STAGE_DIR: &str = "stages/plants";
pub const PLANTS_FILE: &str = "plants.json";
pub const SURROUND_DIR: &str = "stages/surround";
pub const SURROUND_FILE: &str = "surround.json";
/// Surroundings: pixels this far from the car, metres, count; a cell needs
/// this many votes.
const SURROUND_FAR_M: f32 = 50.0;
const SURROUND_MIN_VOTES: f32 = 3.0;
/// A pixel is not trusted when its model output is below this share of the
/// road's mean (sky and the far distance, where the scale fit is weakest).
const MIN_REL_DEPTH: f64 = 0.15;

/// Model input: the image scaled to this, both multiples of 14.
const IN_W: usize = 518;
const IN_H: usize = 336;
const MEAN: [f32; 3] = [0.485, 0.456, 0.406];
const STD: [f32; 3] = [0.229, 0.224, 0.225];
/// Frames a second per camera.
const RATE_HZ: f64 = 1.0;
/// Road pixels used to scale the depth, metres from the camera.
const SCALE_NEAR_M: f32 = 3.0;
const SCALE_FAR_M: f32 = 20.0;
const SCALE_MIN_PIXELS: usize = 300;
/// A plant pixel: this far from the car, metres, and standing this high.
const NEAR_M: f32 = 3.0;
const FAR_M: f32 = 40.0;
const MIN_HEIGHT_M: f32 = 0.6;
/// Pixels sampled every this many pixels of the model's grid.
const STEP: usize = 2;
/// World grid cell, metres, and the votes a cell needs (from at least two
/// frames, as one frame's votes are capped).
const CELL_M: f64 = 1.0;
const MIN_VOTES: f32 = 6.0;
const MAX_VOTES_PER_FRAME: f32 = 4.0;
/// Trees are taller than this; crowns are this share of the height wide,
/// within limits, metres.
const TREE_M: f32 = 3.0;
const CROWN_SHARE: f32 = 0.35;
const CROWN_MIN_M: f32 = 0.8;
const CROWN_MAX_M: f32 = 4.5;
/// Heights are capped here, metres (far depth is least sure).
const MAX_HEIGHT_M: f32 = 25.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Tree,
    Bush,
}

/// One tree or bush.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Plant {
    pub kind: Kind,
    pub east: f64,
    pub north: f64,
    /// Top above the road, metres.
    pub height: f32,
    /// Crown radius, metres.
    pub radius: f32,
    /// Mean colour of its pixels, sRGB.
    pub colour: [u8; 3],
}

pub struct Options {
    pub model: PathBuf,
    pub from: f64,
    pub secs: Option<f64>,
}

#[derive(Default, Clone, Copy)]
struct Cell {
    votes: f32,
    /// Heights seen, for a high quantile: kept as the sum of the top few.
    top: [f32; 4],
    colour: [f32; 3],
    n: f32,
}

impl Cell {
    fn add(&mut self, h: f32, c: [f32; 3], w: f32) {
        self.votes += w;
        // Keep the four tallest; the plant's height is their median, so
        // one wild depth does not make a 25 m tree.
        if let Some(min) = self
            .top
            .iter_mut()
            .min_by(|a, b| a.total_cmp(b))
            .filter(|m| h > **m)
        {
            *min = h;
        }
        for k in 0..3 {
            self.colour[k] += c[k];
        }
        self.n += 1.0;
    }

    fn height(&self) -> f32 {
        let mut t = self.top;
        t.sort_by(f32::total_cmp);
        (t[1] + t[2]) / 2.0
    }
}

/// Finds the plants and writes them; returns how many.
pub fn run(drive_dir: &Path, drive: &Drive, track: &Track, opts: &Options) -> Result<usize> {
    let rig_path = drive_dir.join(OBJECTS_DIR).join(RIG_FILE);
    let rig: Vec<Fitted> = serde_json::from_slice(
        &fs::read(&rig_path)
            .with_context(|| format!("{} (run `tdash objects` first)", rig_path.display()))?,
    )?;
    let mut dets: Vec<Placed> =
        fs::read_to_string(drive_dir.join(OBJECTS_DIR).join(DETECTIONS_FILE))
            .map(|t| {
                t.lines()
                    .filter_map(|l| serde_json::from_str(l).ok())
                    .collect()
            })
            .unwrap_or_default();
    dets.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
    let cams: Vec<&Fitted> = rig.iter().collect();
    if cams.is_empty() {
        bail!("no camera in the rig");
    }
    let mut session = load(&opts.model)?;
    let end = opts.secs.map_or(f64::INFINITY, |s| opts.from + s);
    let started = Instant::now();
    let mut grid: HashMap<(i64, i64), Cell> = HashMap::new();
    let mut around: HashMap<(i64, i64), Cell> = HashMap::new();
    let (mut frames, mut scaled) = (0usize, 0usize);
    let mut rgb = vec![0u8; IN_W * IN_H * 3];
    let mut input = vec![0f32; 3 * IN_W * IN_H];

    for (si, set) in drive.clips.iter().enumerate() {
        let next = drive
            .clips
            .get(si + 1)
            .map_or(f64::INFINITY, |s| s.offset_s);
        if next <= opts.from || set.offset_s >= end {
            continue;
        }
        for cam in &cams {
            let Some(file) = set.files.iter().find(|f| f.camera == cam.camera) else {
                continue;
            };
            let start = set.file_start_s(file);
            let local = (opts.from - start).max(0.0);
            let mut child = Command::new("ffmpeg")
                .args([
                    "-nostdin",
                    "-v",
                    "error",
                    "-hwaccel",
                    tdash_core::video::HWACCEL,
                    "-ss",
                ])
                .arg(format!("{local:.3}"))
                .arg("-i")
                .arg(&file.path)
                .arg("-vf")
                .arg(format!(
                    "{},scale={IN_W}:{IN_H}:flags=bicubic",
                    tdash_core::video::fps_filter(RATE_HZ)
                ))
                .args(["-pix_fmt", "rgb24", "-f", "rawvideo", "-"])
                .stdout(Stdio::piped())
                .spawn()
                .context("running ffmpeg")?;
            let mut out = BufReader::new(child.stdout.take().expect("piped"));
            let mut k = 0usize;
            while out.read_exact(&mut rgb).is_ok() {
                let t = start + local + k as f64 / RATE_HZ;
                k += 1;
                if t >= end || t >= next {
                    break;
                }
                for (i, px) in rgb.as_chunks::<3>().0.iter().enumerate() {
                    for c in 0..3 {
                        input[c * IN_W * IN_H + i] = (f32::from(px[c]) / 255.0 - MEAN[c]) / STD[c];
                    }
                }
                let outputs = session.run(ort::inputs![
                    "pixel_values" => TensorRef::from_array_view(([1usize, 3, IN_H, IN_W], &input[..]))?,
                ])?;
                let (shape, depth) = outputs[0].try_extract_tensor::<f32>()?;
                let (dh, dw) = (
                    shape[shape.len() - 2] as usize,
                    shape[shape.len() - 1] as usize,
                );
                frames += 1;
                let boxes = boxes_at(&dets, cam, t);
                let grids = (&mut grid, &mut around);
                if vote(cam, &rgb, depth, (dw, dh), &boxes, &track.at(t), grids) {
                    scaled += 1;
                }
            }
            let _ = child.kill();
            let _ = child.wait();
        }
        eprintln!(
            "plants: to {:.0} s, {frames} frames ({scaled} scaled by the road), {} cells, {:.0} s",
            next.min(end),
            grid.len(),
            started.elapsed().as_secs_f64()
        );
    }
    let road = Road::new(drive_dir, track);
    let surround = road.clear_cells(surround_cells(&around));
    let sdir = drive_dir.join(SURROUND_DIR);
    fs::create_dir_all(&sdir)?;
    save::write(
        &sdir.join(SURROUND_FILE),
        serde_json::to_vec(&serde_json::json!({ "cell_m": CELL_M, "cells": surround }))?,
    )?;
    eprintln!(
        "plants: {} surrounding cells into {}",
        surround.len(),
        sdir.display()
    );
    let plants = road.clear_plants(pick(&grid));
    let dir = drive_dir.join(STAGE_DIR);
    fs::create_dir_all(&dir)?;
    save::write(&dir.join(PLANTS_FILE), serde_json::to_vec_pretty(&plants)?)?;
    let trees = plants.iter().filter(|p| p.kind == Kind::Tree).count();
    eprintln!(
        "plants: {trees} trees and {} bushes from {frames} frames in {:.0} s, into {}",
        plants.len() - trees,
        started.elapsed().as_secs_f64(),
        dir.display()
    );
    Ok(plants.len())
}

fn load(path: &Path) -> Result<Session> {
    let env = ort::init()
        .with_name("tdash")
        .build()
        .context("starting ONNX Runtime")?;
    #[cfg_attr(not(target_os = "macos"), allow(unused_mut))]
    let mut builder = Session::builder(&env)?
        .with_intra_threads(6)
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    #[cfg(target_os = "macos")]
    if std::env::var_os("TDASH_COREML").is_some() {
        // GPU and Neural Engine through CoreML, compiled model cached next
        // to the weights (see crates/perceive/REPORT.md for the timing).
        let cache = path.with_extension("coreml-cache");
        builder = builder
            .with_execution_providers([ort::ep::CoreML::default()
                .with_model_format(ort::ep::coreml::ModelFormat::MLProgram)
                .with_compute_units(ort::ep::coreml::ComputeUnits::All)
                .with_static_input_shapes(true)
                .with_model_cache_dir(cache.display())
                .build()])
            .map_err(|e| anyhow::anyhow!("{e}"))?;
    }
    builder
        .commit_from_file(path)
        .with_context(|| format!("loading {}", path.display()))
}

/// Road-user boxes in this camera at `t`, in model-grid fractions.
fn boxes_at(dets: &[Placed], cam: &Fitted, t: f64) -> Vec<[f32; 4]> {
    let lo = dets.partition_point(|d| d.t_s < t - 0.11);
    dets[lo..]
        .iter()
        .take_while(|d| d.t_s <= t + 0.11)
        .filter(|d| d.camera == cam.camera && !d.class.is_prop())
        .map(|d| {
            let [x0, y0, x1, y1] = d.bbox;
            let (gw, gh) = ((x1 - x0) * 0.1, (y1 - y0) * 0.1);
            [
                (x0 - gw) / cam.width,
                (y0 - gh) / cam.height,
                (x1 + gw) / cam.width,
                (y1 + gh) / cam.height,
            ]
        })
        .collect()
}

/// Whether a pixel looks like open sky: bright, and blue or colourless.
fn sky(c: [f32; 3]) -> bool {
    let [r, g, b] = c;
    let lo = r.min(g).min(b);
    let hi = r.max(g).max(b);
    lo > 150.0 && (b >= r && b >= g || hi - lo < 18.0)
}

/// Surrounding cells seen often enough: `[i, j, height dm, r, g, b]`.
fn surround_cells(around: &HashMap<(i64, i64), Cell>) -> Vec<[i64; 6]> {
    let mut out: Vec<[i64; 6]> = around
        .iter()
        .filter(|(_, c)| c.votes >= SURROUND_MIN_VOTES)
        .map(|(&(i, j), c)| {
            let rgb = c.colour.map(|v| (v / c.n).round() as i64);
            let h = (c.height() * 10.0).round() as i64;
            [i, j, h, rgb[0], rgb[1], rgb[2]]
        })
        .collect();
    out.sort_unstable();
    out
}

/// Our own path is kept clear this far to each side, metres.
const CLEAR_M: f64 = 4.5;
/// Other cars' paths: this far around each point, seen within this range
/// of us, and driven by at least two cars (one may be misplaced).
const CLEAR_CAR_M: f64 = 1.5;
const CLEAR_CAR_RANGE_M: f64 = 35.0;

/// Where cars drive: nothing grows there.
struct Road(std::collections::HashSet<(i64, i64)>);

impl Road {
    fn new(drive_dir: &Path, track: &Track) -> Road {
        let mut set = std::collections::HashSet::new();
        let mark = |e: f64, n: f64, r: f64| {
            let k = (r / CELL_M).ceil() as i64;
            let (i, j) = ((e / CELL_M).floor() as i64, (n / CELL_M).floor() as i64);
            let mut out = Vec::new();
            for di in -k..=k {
                for dj in -k..=k {
                    let (ce, cn) = (
                        ((i + di) as f64 + 0.5) * CELL_M,
                        ((j + dj) as f64 + 0.5) * CELL_M,
                    );
                    if (ce - e).hypot(cn - n) <= r {
                        out.push((i + di, j + dj));
                    }
                }
            }
            out
        };
        for p in track.poses.iter().step_by(4) {
            set.extend(mark(p.east, p.north, CLEAR_M));
        }
        let tracks: Tracks = fs::read(drive_dir.join(OBJECTS_DIR).join(TRACKS_FILE))
            .ok()
            .and_then(|b| serde_json::from_slice(&b).ok())
            .unwrap_or_default();
        let mut by: HashMap<(i64, i64), u32> = HashMap::new();
        for t in tracks.tracks.iter().filter(|t| t.class.family() == 2) {
            let mut mine = std::collections::HashSet::new();
            for p in &t.points {
                let us = track.at(p.t_s);
                if (p.east - us.east).hypot(p.north - us.north) < CLEAR_CAR_RANGE_M {
                    mine.extend(mark(p.east, p.north, CLEAR_CAR_M));
                }
            }
            for c in mine {
                *by.entry(c).or_default() += 1;
            }
        }
        set.extend(by.into_iter().filter(|(_, n)| *n >= 2).map(|(c, _)| c));
        Road(set)
    }

    fn on(&self, e: f64, n: f64) -> bool {
        self.0
            .contains(&((e / CELL_M).floor() as i64, (n / CELL_M).floor() as i64))
    }

    /// Plants off the road, their crowns not over it.
    fn clear_plants(&self, plants: Vec<Plant>) -> Vec<Plant> {
        plants
            .into_iter()
            .filter_map(|mut p| {
                if self.on(p.east, p.north) {
                    return None;
                }
                let over = |r: f64| {
                    (0..16).any(|k| {
                        let (s, c) = (f64::from(k) * std::f64::consts::PI / 8.0).sin_cos();
                        self.on(p.east + r * c, p.north + r * s)
                    })
                };
                let mut r = f64::from(p.radius);
                while r > f64::from(CROWN_MIN_M) && over(r) {
                    r -= 0.3;
                }
                p.radius = r.max(f64::from(CROWN_MIN_M)) as f32;
                Some(p)
            })
            .collect()
    }

    fn clear_cells(&self, cells: Vec<[i64; 6]>) -> Vec<[i64; 6]> {
        cells
            .into_iter()
            .filter(|c| !self.0.contains(&(c[0], c[1])))
            .collect()
    }
}

/// Takes plants and terrain off the road in what an earlier run wrote.
pub fn tidy(drive_dir: &Path, track: &Track) -> Result<()> {
    let road = Road::new(drive_dir, track);
    let path = drive_dir.join(STAGE_DIR).join(PLANTS_FILE);
    let plants: Vec<Plant> = serde_json::from_slice(&fs::read(&path)?)?;
    let before = plants.len();
    let plants = road.clear_plants(plants);
    save::write(&path, serde_json::to_vec_pretty(&plants)?)?;
    let path = drive_dir.join(SURROUND_DIR).join(SURROUND_FILE);
    let mut doc: serde_json::Value = serde_json::from_slice(&fs::read(&path)?)?;
    let cells: Vec<[i64; 6]> = serde_json::from_value(doc["cells"].take())?;
    let cells_before = cells.len();
    let cells = road.clear_cells(cells);
    eprintln!(
        "plants: took {} of {before} plants and {} of {cells_before} terrain cells off the road",
        before - plants.len(),
        cells_before - cells.len()
    );
    doc["cells"] = serde_json::to_value(cells)?;
    save::write(&path, serde_json::to_vec(&doc)?)?;
    Ok(())
}

/// Whether a pixel looks like leaves or grass: green over red and blue.
fn green(c: [f32; 3]) -> bool {
    let [r, g, b] = c;
    g > r * 1.03 && g > b * 1.08 && g - b > 8.0
}

/// Scales one frame's depth by the road and votes its plant pixels into
/// the grid. False when too little road was seen to scale it.
fn vote(
    cam: &Fitted,
    rgb: &[u8],
    depth: &[f32],
    (dw, dh): (usize, usize),
    boxes: &[[f32; 4]],
    pose: &tdash_core::track::Pose,
    (grid, around): (
        &mut HashMap<(i64, i64), Cell>,
        &mut HashMap<(i64, i64), Cell>,
    ),
) -> bool {
    let mount = cam.mount();
    let (w, h) = (dw as f32, dh as f32);
    let focal = cam.focal * w / cam.width;
    let colour = |u: usize, v: usize| {
        // The depth grid and the image share their size here (both are the
        // model input); map defensively all the same.
        let x = (u * IN_W / dw).min(IN_W - 1);
        let y = (v * IN_H / dh).min(IN_H - 1);
        let i = (y * IN_W + x) * 3;
        [
            f32::from(rgb[i]),
            f32::from(rgb[i + 1]),
            f32::from(rgb[i + 2]),
        ]
    };
    let boxed = |u: usize, v: usize| {
        let (x, y) = (u as f32 / w, v as f32 / h);
        boxes
            .iter()
            .any(|b| x >= b[0] && x <= b[2] && y >= b[1] && y <= b[3])
    };
    let hood = if cam.camera == Camera::Front {
        0.9
    } else {
        1.0
    };

    // Road pixels: (model output, 1 / true distance).
    let mut fit = [0.0f64; 5];
    let mut n = 0usize;
    for v in (0..dh).step_by(STEP) {
        if (v as f32) > hood * h {
            break;
        }
        for u in (0..dw).step_by(STEP) {
            let Some(g) = mount.ground(u as f32, v as f32, w, h, focal) else {
                continue;
            };
            let d =
                ((g.x - mount.pos.x).powi(2) + (g.y - mount.pos.y).powi(2) + mount.pos.z.powi(2))
                    .sqrt();
            if !(SCALE_NEAR_M..=SCALE_FAR_M).contains(&d) || boxed(u, v) {
                continue;
            }
            let c = colour(u, v);
            // Grass and asphalt alike; skip only what is plainly not road
            // (bright sky-like greys come from kerbs and cars).
            if c.iter().sum::<f32>() > 660.0 {
                continue;
            }
            let (x, y) = (f64::from(depth[v * dw + u]), 1.0 / f64::from(d));
            fit[0] += x;
            fit[1] += y;
            fit[2] += x * x;
            fit[3] += x * y;
            fit[4] += 1.0;
            n += 1;
        }
    }
    if n < SCALE_MIN_PIXELS {
        return false;
    }
    let (mx, my) = (fit[0] / fit[4], fit[1] / fit[4]);
    let var = fit[2] / fit[4] - mx * mx;
    if var <= 1e-9 {
        return false;
    }
    let s = (fit[3] / fit[4] - mx * my) / var;
    let t0 = my - s * mx;
    if s <= 0.0 {
        return false;
    }

    let (sh, ch) = pose.heading.sin_cos();
    let mut frame_votes: HashMap<(i64, i64), f32> = HashMap::new();
    let mut frame_around: HashMap<(i64, i64), f32> = HashMap::new();
    for v in (0..dh).step_by(STEP) {
        if (v as f32) > hood * h {
            break;
        }
        for u in (0..dw).step_by(STEP) {
            let c = colour(u, v);
            if boxed(u, v) {
                continue;
            }
            let raw = f64::from(depth[v * dw + u]);
            if raw < MIN_REL_DEPTH * mx || sky(c) {
                continue;
            }
            let is_green = green(c);
            let inv = s * raw + t0;
            if inv <= 1.0 / f64::from(SURROUND_FAR_M) {
                continue;
            }
            let dist = (1.0 / inv) as f32;
            let ray = mount.ray(u as f32, v as f32, w, h, focal);
            let p = mount.pos + ray * dist;
            let flat = p.x.hypot(p.y);
            if flat < NEAR_M {
                continue;
            }
            let (x, y) = (f64::from(p.x), f64::from(p.y));
            let east = pose.east + x * sh - y * ch;
            let north = pose.north + x * ch + y * sh;
            let key = (
                (east / CELL_M).floor() as i64,
                (north / CELL_M).floor() as i64,
            );
            let fa = frame_around.entry(key).or_insert(0.0);
            if *fa < MAX_VOTES_PER_FRAME {
                *fa += 1.0;
                around
                    .entry(key)
                    .or_default()
                    .add(p.z.clamp(0.0, MAX_HEIGHT_M), c, 1.0);
            }
            if !is_green || p.z < MIN_HEIGHT_M || flat > FAR_M {
                continue;
            }
            // Each frame gives a cell at most a few votes, so one close
            // bush filling the view is not "seen often".
            let fv = frame_votes.entry(key).or_insert(0.0);
            if *fv >= MAX_VOTES_PER_FRAME {
                continue;
            }
            *fv += 1.0;
            grid.entry(key)
                .or_default()
                .add(p.z.min(MAX_HEIGHT_M), c, 1.0);
        }
    }
    true
}

/// Plants from the grid: tallest well-seen cell first, each claiming the
/// cells under its crown.
fn pick(grid: &HashMap<(i64, i64), Cell>) -> Vec<Plant> {
    let mut cells: Vec<((i64, i64), Cell)> = grid
        .iter()
        .filter(|(_, c)| c.votes >= MIN_VOTES)
        .map(|(k, c)| (*k, *c))
        .collect();
    cells.sort_by(|a, b| b.1.height().total_cmp(&a.1.height()).then(a.0.cmp(&b.0)));
    let mut taken: HashMap<(i64, i64), ()> = HashMap::new();
    let mut out = Vec::new();
    for (key, cell) in &cells {
        if taken.contains_key(key) {
            continue;
        }
        let height = cell.height();
        let radius = (height * CROWN_SHARE).clamp(CROWN_MIN_M, CROWN_MAX_M);
        let r = (radius / CELL_M as f32).ceil() as i64;
        // Colour and position from the cells under the crown.
        let (mut e, mut n, mut wsum) = (0.0f64, 0.0f64, 0.0f64);
        let mut col = [0.0f32; 3];
        let mut cn = 0.0f32;
        for di in -r..=r {
            for dj in -r..=r {
                let k = (key.0 + di, key.1 + dj);
                if (di * di + dj * dj) as f32 > (radius / CELL_M as f32).powi(2) + 0.5 {
                    continue;
                }
                let Some(c) = grid.get(&k) else { continue };
                if c.votes < MIN_VOTES || taken.contains_key(&k) {
                    continue;
                }
                taken.insert(k, ());
                let wgt = f64::from(c.votes);
                e += (k.0 as f64 + 0.5) * CELL_M * wgt;
                n += (k.1 as f64 + 0.5) * CELL_M * wgt;
                wsum += wgt;
                for ch in 0..3 {
                    col[ch] += c.colour[ch];
                }
                cn += c.n;
            }
        }
        if wsum <= 0.0 {
            continue;
        }
        out.push(Plant {
            kind: if height > TREE_M {
                Kind::Tree
            } else {
                Kind::Bush
            },
            east: e / wsum,
            north: n / wsum,
            height,
            radius,
            colour: col.map(|v| (v / cn.max(1.0)).round().clamp(0.0, 255.0) as u8),
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_tall_cell_claims_its_crown() {
        let mut grid = HashMap::new();
        for i in 0..5 {
            let mut c = Cell::default();
            for _ in 0..8 {
                c.add(if i == 2 { 8.0 } else { 5.0 }, [40.0, 90.0, 30.0], 1.0);
            }
            grid.insert((i, 0), c);
        }
        // A lone low bush far off.
        let mut b = Cell::default();
        for _ in 0..8 {
            b.add(1.2, [60.0, 100.0, 40.0], 1.0);
        }
        grid.insert((30, 0), b);
        let plants = pick(&grid);
        assert_eq!(plants.len(), 2, "{plants:?}");
        assert_eq!(plants[0].kind, Kind::Tree);
        assert!((plants[0].east - 2.5).abs() < 0.6, "{plants:?}");
        assert_eq!(plants[1].kind, Kind::Bush);
    }

    #[test]
    fn nothing_grows_on_our_path() {
        let track = Track {
            poses: (0..100)
                .map(|i| tdash_core::track::Pose {
                    t_s: f64::from(i),
                    east: 0.0,
                    north: f64::from(i) * 0.5,
                    heading: 0.0,
                })
                .collect(),
            gps: false,
        };
        let road = Road::new(Path::new("/nonexistent"), &track);
        let plant = |east: f64| Plant {
            kind: Kind::Tree,
            east,
            north: 20.0,
            height: 8.0,
            radius: 2.8,
            colour: [0; 3],
        };
        let left = road.clear_plants(vec![plant(1.0), plant(6.0), plant(15.0)]);
        assert_eq!(left.len(), 2, "{left:?}");
        assert!(left[0].radius < 2.0, "crown pulled in: {left:?}");
        assert_eq!(left[1].radius, 2.8);
    }

    #[test]
    fn green_is_leaves_not_asphalt() {
        assert!(green([40.0, 90.0, 30.0]));
        assert!(!green([100.0, 100.0, 100.0]));
        assert!(!green([120.0, 110.0, 90.0]));
    }
}
