//! A photographic road atlas from all six cameras: every camera's frames
//! laid on a flat ground grid in world metres, so the road beside and
//! behind the car is the real one too, not only what the front camera saw.
//! Hills and banked bends come out flat: see `tdash_calib::road`.
//!
//! - Frames at the detection rate (`tdash objects`, 5 Hz), so each frame
//!   has its own road-user boxes to mask out; our own car is masked by its
//!   footprint, dark pixels that never change, and the repeaters' flank.
//! - Each ground cell takes every observation weighted by how sharp it is
//!   there (pixels per metre, cubed) and how far from the image border, so
//!   the nearest clear view wins and seams are soft rather than ghosted.
//! - The front camera is trusted most (sharpest, cleanest colour); the
//!   others fill in beside and behind, and fade out toward their reach.
//! - Other cameras are matched to the front camera's exposure and colour
//!   (a gain per channel), per frame from the cells the atlas already
//!   holds, smoothed over time.
//!
//! Output: `stages/ground/tiles/<i>_<j>.png` (RGBA, alpha is how well the
//! cell was seen) and `stages/ground/ground.json`. Tile (i, j) covers east
//! `[i, i+1) * TILE_M` and north `[j, j+1) * TILE_M`; row 0 is its north
//! edge, column 0 its west edge.

use crate::across::{self, Post};
use crate::relief::{Heights, Relief, Shadow};
use crate::walls::{self, Canvas, Wall};
use crate::{read_detections, write_png};
use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fs;
use std::io::{BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdout, Command, Stdio};
use std::time::Instant;
use tdash_calib::{Calibrated, road::Road};
use tdash_core::objects::{DETECTIONS_FILE, Placed, STAGE_DIR as OBJECTS_DIR};
use tdash_core::track::{Pose, Track};
use tdash_core::{Camera, Drive, save};
use tdash_perceive::objects::RIG_FILE;
use tdash_perceive::rig::{Fitted, Mount};

pub const STAGE_DIR: &str = "stages/ground";
pub const MANIFEST_FILE: &str = "ground.json";
pub const TILES_DIR: &str = "tiles";
/// The coarse ground that lies under the sharp one (see [`Grid`]).
pub const WIDE_DIR: &str = "wide";
/// Cells per tile side and cell size: 512 x 5 cm = 25.6 m tiles.
pub const TILE_PX: usize = 512;
pub const CELL_M: f64 = 0.05;
pub const TILE_M: f64 = TILE_PX as f64 * CELL_M;

/// Frames per second read from each camera (the detection rate, so the
/// boxes line up with the frames).
const RATE_HZ: f64 = 5.0;
/// Width every camera is read at, pixels (the side cameras' own width; the
/// front at half its width is still sharper than a 5 cm cell out to 13 m).
const WIDTH: u32 = 1448;
const FRONT_NEAR_M: f64 = 3.0;

/// A ground to lay frames on: how fine, and how far from each camera it is
/// taken (what stands up, and a road that is not flat, show up further from
/// their place the further away they are).
pub(crate) struct Grid {
    px: usize,
    front_far_m: f64,
    front_half_w_m: f64,
    side_far_m: f64,
    /// Pixels per metre a cell needs for full weight, and the least kept.
    sharp_ppm: f32,
    min_ppm: f32,
    /// Weight fades to nothing over the last this many metres of a reach.
    fade_m: f64,
    min_weight: f32,
    /// What dark ground that may be hidden weighs besides.
    hidden_dark: f32,
}

impl Grid {
    fn cell_m(&self) -> f64 {
        TILE_M / self.px as f64
    }
}

/// The road, sharp.
const SHARP: Grid = Grid {
    px: TILE_PX,
    front_far_m: 32.0,
    front_half_w_m: 18.0,
    side_far_m: 16.0,
    sharp_ppm: 20.0,
    min_ppm: 3.0,
    fade_m: 5.0,
    min_weight: 1e-5,
    hidden_dark: 1.0,
};

/// The verges and what lies past them, coarse (20 cm cells): the right
/// colours where the sharp road ends, for the splats to stand on.
const WIDE: Grid = Grid {
    px: 128,
    front_far_m: 50.0,
    front_half_w_m: 36.0,
    side_far_m: 36.0,
    sharp_ppm: 6.0,
    min_ppm: 0.4,
    fade_m: 10.0,
    min_weight: 1e-8,
    hidden_dark: 1e-4,
};
/// A coarse cell is sure of its colour at this total weight; below it, it
/// takes some of its neighbourhood's.
const WIDE_SURE: f32 = 0.004;
/// What stands up (hedges, trees, fences) is smeared over the ground behind
/// it, and under a grey sky it is darker than any ground: colours up to the
/// first brightness count for nothing, from the second in full.
const SMEAR_LUMA: [f32; 2] = [64.0, 96.0];
/// The same for ground that something may hide.
const HIDDEN_LUMA: [f32; 2] = [90.0, 120.0];
/// Sharp cells of at least this weight were seen from near by, where there
/// is no smear.
const NEAR_WEIGHT: f32 = 0.3;
/// How far past the last cell seen the coarse ground goes on, and over how
/// much of that it fades, metres.
const WIDE_GROW_M: f32 = 24.0;
const WIDE_FADE_M: f32 = 14.0;

/// Ground is hidden by a wall from this far behind its line on, metres.
const WALL_BACK_M: f64 = 0.35;
/// Past a wall the cameras see ground at a glance, over its top, and lower
/// than the road's: streaks. From this near to this far behind its line only
/// the colour of that is used, not the picture.
const PAST_M: std::ops::Range<f64> = 0.6..80.0;
/// Past a bridge's left side lies the other carriageway, where traffic
/// drives on the right: the coarse ground stays over that far, then fades.
/// Past its right side there is none at all: what shows is the land far off.
const PAST_LEFT_M: std::ops::Range<f64> = 24.0..30.0;
/// Unless it is known, this near to the wall, from the cars on it
/// ([`crate::across`]), metres.
const ACROSS_M: f32 = 40.0;
/// What such a cell counts for in the coarse ground.
const PAST_SURE: f32 = 0.01;
/// Side of the cells in which what lies past a wall is kept, metres.
const PAST_CELL_M: f64 = 0.5;

/// Sharper views win this steeply (power of the pixels per metre, which
/// counts only up to `Grid::sharp_ppm`: more pixels than cells add nothing, and
/// the side cameras' view right beside the car shows its shadow).
const SHARP_POWER: i32 = 3;
/// Weight per camera: the side and rear lenses are softer and their colour
/// noisier, so where the front saw the road well it wins.
const TRUST_SIDE: f32 = 0.25;
const TRUST_BACK: f32 = 0.15;
/// The front image's lowest rows above the bonnet catch the dashboard's
/// reflection in the windscreen: their weight fades in over this share of
/// the height.
const HOOD_FADE: f32 = 0.12;
/// The image row (0 top, 1 bottom) whose moment stands for the road's.
const GROUND_ROW: f64 = 0.75;
/// Front image rows below this share of the height show the bonnet.
const HOOD_V: f32 = 0.91;
/// Our own car's footprint around its middle: half length, half width.
const CAR_HALF_L: f64 = 2.6;
const CAR_HALF_W: f64 = 1.15;
/// Observations fade out over this share of the image width at its border.
const BORDER: f32 = 0.06;
/// Road-user boxes: grown by this share, and a little more downward for
/// wheels and shadow; detections this close in time belong to a frame.
const GROW: f32 = 0.12;
const GROW_DOWN: f32 = 0.02;
const DET_DT_S: f64 = 0.06;
/// Our car in the side and rear images: dark pixels that never change.
const STILL_DARK: f32 = 45.0;
const STILL_STD: f32 = 7.0;
const FLANK: f32 = 0.06;
/// Colour matching: cells the atlas holds with at least this weight count,
/// a frame needs this many of them, and the fit moves this far toward each
/// new frame's estimate.
const GAIN_MIN_WEIGHT: f32 = 0.5;
const GAIN_MIN_CELLS: usize = 3000;
const GAIN_RATE: f32 = 0.3;
const GAIN_MAX: f32 = 1.5;
/// Alpha reaches 1 at this total weight.
const FULL_WEIGHT: f32 = 0.03;
/// Over this many cells what was seen fades out at its edge.
const SOFT_CELLS: f32 = 14.0;
/// Colour weaker than this (strongest less weakest channel) is tint.
const TINT_MAX: f32 = 18.0;
/// On ground at least this bright; on darker, weaker colour is still some.
const TINT_LUMA: f32 = 100.0;
/// What a grey coarse cell adds to the colour of the unseen ground around
/// it, next to a green one: past the verge there is seldom more road.
const GREY_FILLS: f32 = 0.15;
/// Tiles this far from the car, and not touched for a while, are written.
const FLUSH_M: f64 = 90.0;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Manifest {
    pub cell_m: f64,
    pub tile_px: usize,
    pub tile_m: f64,
    /// Tile indices (east, north) that have a file.
    pub tiles: Vec<[i32; 2]>,
    /// The same of the coarse ground.
    #[serde(default)]
    pub wide: Vec<[i32; 2]>,
    /// What stands along the road, one picture each in `walls/`.
    #[serde(default)]
    pub walls: Vec<Wall>,
}

pub struct Options {
    pub from: f64,
    pub secs: Option<f64>,
}

/// One camera ready for projection at the working width.
pub(crate) struct Cam {
    pub(crate) fitted: Fitted,
    mount: Mount,
    /// Camera axes (right, down, forward) in the car frame.
    axes: [[f64; 3]; 3],
    pos: [f64; 3],
    pub(crate) focal: f64,
    pub(crate) w: u32,
    pub(crate) h: u32,
    /// Source pixels to working pixels.
    pub(crate) k: f32,
    /// Our own car in this camera's image, at 1/8 size.
    pub(crate) still: Vec<bool>,
    /// Gain per channel that matches this camera to the front.
    pub(crate) gain: [f32; 3],
    pub(crate) trust: f32,
    /// The measured camera (`tdash calibrate`), and where it was and how it
    /// was turned for the frame at hand.
    pub(crate) exact: Option<Calibrated>,
    pub(crate) view: Option<([f64; 3], [[f64; 3]; 3])>,
    /// How well it sees the ground in that frame.
    shadow: Option<Shadow>,
    /// Gain per channel that takes this camera's own tint out, once enough
    /// grey sky was seen.
    white: crate::White,
    /// How far above the horizon each pixel looks (sine of the angle).
    pub(crate) rise: Vec<f32>,
}

struct Tile {
    /// Weighted colour sums and the weight, per cell.
    acc: Vec<[f32; 4]>,
    touched: f64,
}

impl Tile {
    fn new(px: usize) -> Tile {
        Tile {
            acc: vec![[0.0; 4]; px * px],
            touched: f64::MIN,
        }
    }
}

/// Builds the atlas and returns how many tiles it wrote.
pub fn build(drive_dir: &Path, drive: &Drive, track: &Track, opts: &Options) -> Result<usize> {
    let rig_path = drive_dir.join(OBJECTS_DIR).join(RIG_FILE);
    let rig: Vec<Fitted> = serde_json::from_slice(
        &fs::read(&rig_path)
            .with_context(|| format!("{} (run `tdash objects` first)", rig_path.display()))?,
    )?;
    let mut dets = read_detections(&drive_dir.join(OBJECTS_DIR).join(DETECTIONS_FILE))?;
    dets.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
    let out = drive_dir.join(STAGE_DIR);
    // Built beside the old one, which it replaces when it is whole.
    let part = out.join("part");
    let tiles_dir = part.join(TILES_DIR);
    let wide_dir = part.join(WIDE_DIR);
    for dir in [&tiles_dir, &wide_dir] {
        if dir.is_dir() {
            fs::remove_dir_all(dir)?;
        }
        fs::create_dir_all(dir)?;
    }
    let end = opts.secs.map_or(f64::INFINITY, |s| opts.from + s);

    // Front first: the others are matched to what it laid down.
    let mut cams: Vec<Cam> = rig.into_iter().map(Cam::new).collect();
    cams.sort_by_key(|c| c.fitted.camera != Camera::Front);
    let found = tdash_calib::load(drive_dir);
    let roads: Vec<Road> = found
        .iter()
        .flat_map(|(_, p)| &p.windows)
        .map(|w| Road::new(track, w))
        .collect();
    for cam in &mut cams {
        cam.still = still_mask(drive, cam)?;
        cam.exact = found
            .iter()
            .flat_map(|(c, _)| c)
            .find(|c| c.camera == cam.fitted.camera)
            .cloned();
    }
    if found.is_none() {
        eprintln!("ground: cameras not calibrated (`tdash calibrate`)");
    }

    let mut stands = Relief::load(drive_dir).map(|r| Heights::new(&r, track));
    if stands.is_none() {
        eprintln!("ground: what stands up is not known (`tdash relief`)");
    }
    let mut canvases = Vec::new();
    if let (Some(s), Some((_, poses))) = (&mut stands, &found) {
        for w in walls::find(s, track, poses, opts.from, end) {
            canvases.push(Canvas::new(w));
        }
        s.level();
        // Their line is finer than the cells: what those have around it
        // gives way to it, set back so that no cell of it lies before it.
        for c in &canvases {
            for k in -4..=4 {
                let spots = c.wall.spots(f64::from(k) * 0.25);
                spots.for_each(|[e, n, _]| s.set(e, n, None));
            }
        }
        for c in &canvases {
            let spots = c.wall.spots(WALL_BACK_M);
            spots.for_each(|[e, n, up]| s.set(e, n, Some(up)));
        }
        eprintln!("ground: {} stretches of wall", canvases.len());
    }

    let cars = across::cars(drive_dir).unwrap_or_default();
    let past = Past::of(
        canvases.iter().map(|c| &c.wall),
        &across::find(track, &cars),
    );

    let started = Instant::now();
    let mut tiles: HashMap<(i32, i32), Tile> = HashMap::new();
    let mut wide: HashMap<(i32, i32), Tile> = HashMap::new();
    let mut written: HashMap<(i32, i32), ()> = HashMap::new();
    let (mut frames, mut cells) = (0usize, 0usize);
    let mut rgb = Vec::new();
    for (si, set) in drive.clips.iter().enumerate() {
        let next = drive
            .clips
            .get(si + 1)
            .map_or(f64::INFINITY, |s| s.offset_s);
        if next <= opts.from || set.offset_s >= end {
            continue;
        }
        let mut feeds: Vec<Option<Feed>> = Vec::new();
        for cam in &cams {
            feeds.push(Feed::open(set, cam, opts.from)?);
        }
        let mut last_log = f64::MIN;
        loop {
            let mut alive = false;
            let mut now = f64::NAN;
            for (cam, feed) in cams.iter_mut().zip(&mut feeds) {
                let Some(feed) = feed else { continue };
                let Some(t) = feed.next(&mut rgb, cam)? else {
                    continue;
                };
                if t >= end || t >= next {
                    continue;
                }
                alive = true;
                now = t;
                let pose = track.at(t);
                let mask = frame_mask(cam, &dets, t);
                let window = found.as_ref().and_then(|(_, p)| p.window(t));
                cam.view = match (&cam.exact, window) {
                    (Some(c), Some(_)) => Some(c.at(track, window, t, GROUND_ROW)),
                    _ => None,
                };
                let road = found
                    .as_ref()
                    .and_then(|(_, p)| p.index(t))
                    .map(|i| &roads[i]);
                cam.shadow = match (&stands, &cam.view, road) {
                    (Some(s), Some((p, _)), Some(r)) => {
                        Some(s.shadow(p[0], p[1], p[2] - r.height(p[0], p[1])))
                    }
                    _ => None,
                };
                cam.untint(&mut rgb);
                cells += lay(cam, &rgb, &mask, road, &pose, t, &SHARP, &mut tiles);
                lay(cam, &rgb, &mask, road, &pose, t, &WIDE, &mut wide);
                for c in &mut canvases {
                    c.lay(cam, &rgb, &mask, road);
                }
                frames += 1;
            }
            if !alive {
                break;
            }
            if now - last_log >= 10.0 {
                last_log = now;
                let gains: Vec<String> = cams
                    .iter()
                    .filter(|c| c.fitted.camera != Camera::Front)
                    .map(|c| {
                        format!(
                            "{} x{:.2}/{:.2}/{:.2}",
                            crate::cam_name(c.fitted.camera),
                            c.gain[0],
                            c.gain[1],
                            c.gain[2]
                        )
                    })
                    .collect();
                eprintln!(
                    "ground: t {now:.0} s, {frames} frames, {} tiles open, {} written, {:.0} s; gains {}",
                    tiles.len(),
                    written.len(),
                    started.elapsed().as_secs_f64(),
                    gains.join(", ")
                );
            }
            let here = track.at(now);
            flush(&mut tiles, &mut written, &tiles_dir, &past, |key, tile| {
                tile.touched < now - 2.0 && tile_distance(key, &here) > FLUSH_M
            })?;
        }
        for f in feeds.iter_mut().flatten() {
            f.close();
        }
    }
    flush(&mut tiles, &mut written, &tiles_dir, &past, |_, _| true)?;
    if written.is_empty() {
        bail!("no ground was seen");
    }
    let mut list: Vec<[i32; 2]> = written.keys().map(|&(i, j)| [i, j]).collect();
    list.sort();
    let manifest = Manifest {
        cell_m: CELL_M,
        tile_px: TILE_PX,
        tile_m: TILE_M,
        tiles: list,
        wide: write_wide(&wide, &wide_dir, &past)?,
        walls: walls::write(&canvases, &part.join(walls::DIR))?,
    };
    let old = fs::read(out.join(MANIFEST_FILE))
        .ok()
        .and_then(|b| serde_json::from_slice::<Manifest>(&b).ok());
    save::shrunk("road tiles", written.len(), old.map(|o| o.tiles.len()))?;
    for name in [TILES_DIR, WIDE_DIR, walls::DIR] {
        let dir = out.join(name);
        if dir.is_dir() {
            fs::remove_dir_all(&dir)?;
        }
        fs::rename(part.join(name), dir)?;
    }
    fs::remove_dir_all(&part)?;
    save::write(
        &out.join(MANIFEST_FILE),
        serde_json::to_vec_pretty(&manifest)?,
    )?;
    eprintln!(
        "ground: {frames} frames, {:.1} M cell samples, {} tiles and {} coarse ones in {:.0} s, into {}",
        cells as f64 / 1e6,
        written.len(),
        manifest.wide.len(),
        started.elapsed().as_secs_f64(),
        out.display()
    );
    Ok(written.len())
}

impl Cam {
    pub(crate) fn new(fitted: Fitted) -> Cam {
        let k = WIDTH as f32 / fitted.width;
        let (w, h) = (WIDTH, (fitted.height * k / 2.0).round() as u32 * 2);
        let mount = fitted.mount();
        let ax = mount.axes();
        let axes = ax.map(|a| [f64::from(a.x), f64::from(a.y), f64::from(a.z)]);
        let camera = fitted.camera;
        let rise = (0..h)
            .flat_map(|v| (0..w).map(move |u| (u, v)))
            .map(|(u, v)| {
                let f = fitted.focal * k;
                mount.ray(u as f32, v as f32, w as f32, h as f32, f).z
            })
            .collect();
        Cam {
            exact: None,
            view: None,
            shadow: None,
            white: crate::White::default(),
            rise,
            pos: fitted.pos.map(f64::from),
            focal: f64::from(fitted.focal * k),
            axes,
            mount,
            w,
            h,
            k,
            fitted,
            still: Vec::new(),
            gain: [1.0; 3],
            trust: match camera {
                Camera::Front => 1.0,
                Camera::Back => TRUST_BACK,
                _ => TRUST_SIDE,
            },
        }
    }

    /// Takes the camera's own tint out of a frame: an overcast sky is grey,
    /// so what it is tinted with is the camera's.
    pub(crate) fn untint(&mut self, rgb: &mut [u8]) {
        if !self.white.settled() {
            let sky = crate::open_sky(rgb, &self.rise, self.w as usize);
            self.white.learn(rgb, &sky);
        }
        let Some(gain) = self.white.gain() else {
            return;
        };
        for p in rgb.as_chunks_mut::<3>().0 {
            *p = std::array::from_fn(|i| (f32::from(p[i]) * gain[i]).min(255.0) as u8);
        }
    }

    /// Where a spot on the road (metres east, north and up) lands in the
    /// working image, by the measured camera and motion.
    pub(crate) fn seen(&self, e: f64, n: f64, up: f64) -> Option<(f32, f32)> {
        let (p, a) = self.view.as_ref()?;
        let c = self.exact.as_ref()?;
        let q = tdash_calib::ba::apply_t(a, [e - p[0], n - p[1], up - p[2]]);
        let z = f64::from(self.w) / tdash_calib::see::W as f64;
        let [u, v] = tdash_calib::ba::lens(&c.cam().p, q)?.map(|x| x * z);
        (u >= 0.0 && v >= 0.0 && u < f64::from(self.w) - 1.0 && v < f64::from(self.h) - 1.0)
            .then_some((u as f32, v as f32))
    }

    /// How far a pixel is trusted, by where in the image it is.
    pub(crate) fn border(&self, u: f32, v: f32) -> f32 {
        let (w, h) = (self.w as f32, self.h as f32);
        let edge = (u.min(w - u).min(v).min(h - v) / (BORDER * w)).min(1.0);
        let low = if self.fitted.camera == Camera::Front {
            ((HOOD_V - v / h) / HOOD_FADE).clamp(0.05, 1.0)
        } else {
            1.0
        };
        edge * edge * low
    }

    /// Where the car-frame point (forward, left, up) lands in the working
    /// image, if in front of the lens.
    fn project(&self, p: [f64; 3]) -> Option<(f32, f32)> {
        let d = [p[0] - self.pos[0], p[1] - self.pos[1], p[2] - self.pos[2]];
        let dot = |a: [f64; 3]| a[0] * d[0] + a[1] * d[1] + a[2] * d[2];
        let (x, y, z) = (dot(self.axes[0]), dot(self.axes[1]), dot(self.axes[2]));
        let rho = x.hypot(y);
        let theta = rho.atan2(z);
        // Past the lens's half field of view (plus a little): behind it.
        if theta > f64::from(self.mount.hfov) * 0.5 + 0.35 {
            return None;
        }
        let lens = &self.mount.lens;
        let r = self.focal * f64::from(lens.radius(theta as f32)) / rho.max(1e-9);
        let [cx, cy] = lens.centre.map(|c| f64::from(c) * f64::from(self.w));
        let u = f64::from(self.w) / 2.0 + cx + x * r;
        let v = f64::from(self.h) / 2.0 + cy + y * r;
        (u >= 0.0 && v >= 0.0 && u < f64::from(self.w) - 1.0 && v < f64::from(self.h) - 1.0)
            .then_some((u as f32, v as f32))
    }

    /// Ground the camera may see, as a box in the car frame (forward
    /// min/max, left min/max).
    fn reach(&self, grid: &Grid) -> [f64; 4] {
        if self.fitted.camera == Camera::Front {
            [
                self.pos[0] + FRONT_NEAR_M,
                self.pos[0] + grid.front_far_m,
                -grid.front_half_w_m,
                grid.front_half_w_m,
            ]
        } else {
            [
                self.pos[0] - grid.side_far_m,
                self.pos[0] + grid.side_far_m,
                self.pos[1] - grid.side_far_m,
                self.pos[1] + grid.side_far_m,
            ]
        }
    }
}

pub(crate) struct Feed {
    child: Child,
    out: BufReader<ChildStdout>,
    start: f64,
    k: usize,
}

impl Feed {
    pub(crate) fn open(set: &tdash_core::ClipSet, cam: &Cam, from: f64) -> Result<Option<Feed>> {
        let Some(file) = set.files.iter().find(|f| f.camera == cam.fitted.camera) else {
            return Ok(None);
        };
        let path = PathBuf::from(&file.path);
        if !path.is_file() {
            return Ok(None);
        }
        // The same frames `tdash objects` detected on: the file's start,
        // or the first step at or after `from`.
        let start = set.file_start_s(file);
        let local = ((from - start) * RATE_HZ - 1e-6).ceil().max(0.0) / RATE_HZ;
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
            .arg(&path)
            .arg("-vf")
            .arg(format!(
                "{},scale={}:{}:flags=bicubic",
                tdash_core::video::fps_filter(RATE_HZ),
                cam.w,
                cam.h
            ))
            .args(["-pix_fmt", "rgb24", "-f", "rawvideo", "-"])
            .stdout(Stdio::piped())
            .spawn()
            .context("running ffmpeg")?;
        let out = BufReader::with_capacity(1 << 22, child.stdout.take().expect("piped"));
        Ok(Some(Feed {
            child,
            out,
            start: start + local,
            k: 0,
        }))
    }

    pub(crate) fn close(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }

    /// The next frame into `rgb` and its drive time.
    pub(crate) fn next(&mut self, rgb: &mut Vec<u8>, cam: &Cam) -> Result<Option<f64>> {
        rgb.resize((cam.w * cam.h * 3) as usize, 0);
        if self.out.read_exact(rgb).is_err() {
            return Ok(None);
        }
        let t = self.start + self.k as f64 / RATE_HZ;
        self.k += 1;
        Ok(Some(t))
    }
}

/// Our own car in a side or rear camera: dark pixels that never change,
/// from key frames spread over the whole drive, and the repeaters' flank.
pub(crate) fn still_mask(drive: &Drive, cam: &Cam) -> Result<Vec<bool>> {
    let (sw, sh) = (cam.w / 8, cam.h / 8);
    if cam.fitted.camera == Camera::Front {
        return Ok(vec![false; (sw * sh) as usize]);
    }
    let mut small: Vec<Vec<u8>> = Vec::new();
    let mut buf = vec![0u8; (sw * sh) as usize];
    for set in &drive.clips {
        let Some(file) = set.files.iter().find(|f| f.camera == cam.fitted.camera) else {
            continue;
        };
        let mut child = Command::new("ffmpeg")
            .args(["-nostdin", "-v", "error", "-skip_frame", "nokey", "-i"])
            .arg(&file.path)
            .args([
                "-vf",
                &format!("scale={sw}:{sh}"),
                "-fps_mode",
                "passthrough",
            ])
            .args(["-pix_fmt", "gray", "-f", "rawvideo", "-"])
            .stdout(Stdio::piped())
            .spawn()
            .context("running ffmpeg")?;
        let mut out = BufReader::new(child.stdout.take().expect("piped"));
        while out.read_exact(&mut buf).is_ok() {
            small.push(buf.clone());
        }
        let _ = child.wait();
    }
    let n = small.len().max(1) as f32;
    let flank = (FLANK * sw as f32).ceil() as u32;
    let mask: Vec<bool> = (0..(sw * sh) as usize)
        .map(|i| {
            let x = i as u32 % sw;
            match cam.fitted.camera {
                Camera::LeftRepeater if x < flank => return true,
                Camera::RightRepeater if x >= sw - flank => return true,
                _ => {}
            }
            if small.len() < 5 {
                return false;
            }
            let mean = small.iter().map(|f| f32::from(f[i])).sum::<f32>() / n;
            let var = small
                .iter()
                .map(|f| (f32::from(f[i]) - mean).powi(2))
                .sum::<f32>()
                / n;
            mean < STILL_DARK && var.sqrt() < STILL_STD
        })
        .collect();
    eprintln!(
        "ground: {} own car {:.0} % of the image ({} key frames)",
        crate::cam_name(cam.fitted.camera),
        100.0 * mask.iter().filter(|&&m| m).count() as f64 / mask.len().max(1) as f64,
        small.len()
    );
    Ok(mask)
}

/// Pixels not to use in this frame: road users (grown boxes) and our car.
pub(crate) fn frame_mask(cam: &Cam, dets: &[Placed], t: f64) -> Vec<bool> {
    let (w, h) = (cam.w as usize, cam.h as usize);
    let sw = (cam.w / 8) as usize;
    let sh = (cam.h / 8) as usize;
    let mut mask = vec![false; w * h];
    let hood = if cam.fitted.camera == Camera::Front {
        (HOOD_V * h as f32) as usize
    } else {
        h
    };
    for v in 0..h {
        for u in 0..w {
            let s = (v / 8).min(sh - 1) * sw + (u / 8).min(sw - 1);
            mask[v * w + u] = v >= hood || cam.still[s];
        }
    }
    let lo = dets.partition_point(|d| d.t_s < t - DET_DT_S);
    for d in dets[lo..].iter().take_while(|d| d.t_s <= t + DET_DT_S) {
        if d.camera != cam.fitted.camera || d.class.is_prop() {
            continue;
        }
        let [x0, y0, x1, y1] = d.bbox.map(|c| c * cam.k);
        let (gw, gh) = ((x1 - x0) * GROW, (y1 - y0) * GROW);
        let u0 = (x0 - gw).max(0.0) as usize;
        let u1 = ((x1 + gw).min(w as f32 - 1.0)) as usize;
        let v0 = (y0 - gh).max(0.0) as usize;
        let v1 = ((y1 + gh + GROW_DOWN * h as f32).min(h as f32 - 1.0)) as usize;
        for v in v0..=v1 {
            mask[v * w + u0..=v * w + u1].fill(true);
        }
    }
    mask
}

/// One cell's view in one frame: its index in the tile, colour and weight.
type Obs = (u32, [f32; 3], f32);

/// Lays one frame onto the tiles it sees; returns how many cells it fed.
#[allow(clippy::too_many_arguments)]
fn lay(
    cam: &mut Cam,
    rgb: &[u8],
    mask: &[bool],
    road: Option<&Road>,
    pose: &Pose,
    t: f64,
    grid: &Grid,
    tiles: &mut HashMap<(i32, i32), Tile>,
) -> usize {
    let (sh, ch) = pose.heading.sin_cos();
    // The reach box's corners in the world, and the tiles they cover.
    let [x0, x1, y0, y1] = cam.reach(grid);
    let corners = [(x0, y0), (x0, y1), (x1, y0), (x1, y1)]
        .map(|(x, y)| (pose.east + x * sh - y * ch, pose.north + x * ch + y * sh));
    let (emin, emax) = corners
        .iter()
        .fold((f64::MAX, f64::MIN), |a, c| (a.0.min(c.0), a.1.max(c.0)));
    let (nmin, nmax) = corners
        .iter()
        .fold((f64::MAX, f64::MIN), |a, c| (a.0.min(c.1), a.1.max(c.1)));
    let ti = |x: f64| (x / TILE_M).floor() as i32;
    let mut keys = Vec::new();
    for i in ti(emin)..=ti(emax) {
        for j in ti(nmin)..=ti(nmax) {
            keys.push((i, j));
        }
    }
    let cam_ref = &*cam;
    let bounds = (emin, emax, nmin, nmax);
    let work: Vec<((i32, i32), Vec<Obs>)> = std::thread::scope(|s| {
        let handles: Vec<_> = keys
            .iter()
            .map(|&key| {
                s.spawn(move || {
                    (
                        key,
                        observe(
                            cam_ref,
                            rgb,
                            mask,
                            road,
                            pose,
                            grid,
                            key,
                            bounds,
                            [x0, x1, y0, y1],
                        ),
                    )
                })
            })
            .collect();
        handles.into_iter().filter_map(|h| h.join().ok()).collect()
    });

    // Match this frame's colour to what the atlas already holds: a gain per
    // channel from the cells both saw. (A gain and offset fitted by least
    // squares, or by matching spreads, swung wildly: the overlaps mix grass
    // and road a little out of register.)
    if cam.fitted.camera != Camera::Front && grid.px == TILE_PX {
        let (mut a, mut o, mut n) = ([0.0f64; 3], [0.0f64; 3], 0usize);
        for (key, obs) in &work {
            let Some(tile) = tiles.get(key) else { continue };
            for &(i, c, w) in obs {
                let cell = tile.acc[i as usize];
                // Only sharp views of well-seen, unsaturated cells.
                if cell[3] < GAIN_MIN_WEIGHT || w < 0.05 * cam.trust || c.iter().any(|&v| v > 245.0)
                {
                    continue;
                }
                for k in 0..3 {
                    a[k] += f64::from(cell[k] / cell[3]);
                    o[k] += f64::from(c[k]);
                }
                n += 1;
            }
        }
        if n >= GAIN_MIN_CELLS {
            for k in 0..3 {
                let g = ((a[k] / o[k].max(1.0)) as f32).clamp(1.0 / GAIN_MAX, GAIN_MAX);
                cam.gain[k] += (g - cam.gain[k]) * GAIN_RATE;
            }
        }
    }
    let gain = cam.gain;

    let mut fed = 0;
    for (key, obs) in work {
        if obs.is_empty() {
            continue;
        }
        let tile = tiles.entry(key).or_insert_with(|| Tile::new(grid.px));
        tile.touched = t;
        fed += obs.len();
        for (i, c, w) in obs {
            let cell = &mut tile.acc[i as usize];
            for k in 0..3 {
                cell[k] += (c[k] * gain[k]).min(255.0) * w;
            }
            cell[3] += w;
        }
    }
    fed
}

/// The cells of tile `key` this frame sees well enough.
#[allow(clippy::too_many_arguments)]
fn observe(
    cam: &Cam,
    rgb: &[u8],
    mask: &[bool],
    road: Option<&Road>,
    pose: &Pose,
    grid: &Grid,
    key: (i32, i32),
    (emin, emax, nmin, nmax): (f64, f64, f64, f64),
    [x0, x1, y0, y1]: [f64; 4],
) -> Vec<Obs> {
    let (sh, ch) = pose.heading.sin_cos();
    let (px, cell) = (grid.px, grid.cell_m());
    let te = f64::from(key.0) * TILE_M;
    let tn = f64::from(key.1) * TILE_M;
    // Columns and rows of the tile inside the reach's world box.
    let col = |e: f64| ((e - te) / cell).floor();
    let row = |n: f64| ((tn + TILE_M - n) / cell).floor();
    let c0 = col(emin).clamp(0.0, px as f64) as usize;
    let c1 = (col(emax) + 1.0).clamp(0.0, px as f64) as usize;
    let r0 = row(nmax).clamp(0.0, px as f64) as usize;
    let r1 = (row(nmin) + 1.0).clamp(0.0, px as f64) as usize;
    let mut out = Vec::new();
    let (w, h) = (cam.w as usize, cam.h as usize);
    let height = cam.pos[2] as f32;
    for r in r0..r1 {
        let n = tn + TILE_M - (r as f64 + 0.5) * cell;
        for c in c0..c1 {
            let e = te + (c as f64 + 0.5) * cell;
            let (de, dn) = (e - pose.east, n - pose.north);
            let x = de * sh + dn * ch;
            let y = -de * ch + dn * sh;
            if x < x0 || x > x1 || y < y0 || y > y1 {
                continue;
            }
            if x.abs() < CAR_HALF_L && y.abs() < CAR_HALF_W {
                continue;
            }
            let dist = (x - cam.pos[0]).hypot(y - cam.pos[1]);
            let far = if cam.fitted.camera == Camera::Front {
                grid.front_far_m
            } else {
                grid.side_far_m
            };
            if dist > far {
                continue;
            }
            let clear = cam.shadow.as_ref().map_or(1.0, |s| s.clear(e, n));
            if clear == 0.0 {
                continue;
            }
            let fade = ((far - dist) / grid.fade_m).min(1.0) as f32;
            let spot = if cam.view.is_some() {
                cam.seen(e, n, road.map_or(0.0, |r| r.height(e, n)))
            } else {
                cam.project([x, y, 0.0])
            };
            let Some((u, v)) = spot else {
                continue;
            };
            let (ui, vi) = (u as usize, v as usize);
            if mask[vi * w + ui] || mask[(vi + 1).min(h - 1) * w + ui] {
                continue;
            }
            // Pixels per metre along the view, the coarser direction.
            let d2 = (dist * dist) as f32 + height * height;
            let ppm = cam.focal as f32 * height / d2;
            if ppm < grid.min_ppm {
                continue;
            }
            let weight = (ppm.min(grid.sharp_ppm) / grid.sharp_ppm).powi(SHARP_POWER)
                * cam.border(u, v)
                * fade
                * fade
                * cam.trust;
            if weight < grid.min_weight {
                continue;
            }
            let colour = bilinear(rgb, w, u, v);
            let weight = if clear < 1.0 {
                let lit = ramp(luma(colour), HIDDEN_LUMA);
                weight * clear * (grid.hidden_dark + (1.0 - grid.hidden_dark) * lit)
            } else {
                weight
            };
            out.push(((r * px + c) as u32, colour, weight));
        }
    }
    out
}

pub(crate) fn bilinear(rgb: &[u8], w: usize, u: f32, v: f32) -> [f32; 3] {
    let (x, y) = (u.floor(), v.floor());
    let (fx, fy) = (u - x, v - y);
    let (x, y) = (x as usize, y as usize);
    let px = |xx: usize, yy: usize, k: usize| f32::from(rgb[(yy * w + xx) * 3 + k]);
    let mut out = [0.0; 3];
    for (k, o) in out.iter_mut().enumerate() {
        let top = px(x, y, k) * (1.0 - fx) + px(x + 1, y, k) * fx;
        let bot = px(x, y + 1, k) * (1.0 - fx) + px(x + 1, y + 1, k) * fx;
        *o = top * (1.0 - fy) + bot * fy;
    }
    out
}

fn tile_distance(key: &(i32, i32), pose: &Pose) -> f64 {
    let e = (f64::from(key.0) + 0.5) * TILE_M;
    let n = (f64::from(key.1) + 0.5) * TILE_M;
    (e - pose.east).hypot(n - pose.north)
}

/// The ground past walls, and how much of the coarse ground stays there.
#[derive(Default)]
pub(crate) struct Past(HashMap<(i32, i32), f32>);

impl Past {
    pub(crate) fn of<'a>(walls: impl Iterator<Item = &'a Wall>, across: &[Vec<Post>]) -> Past {
        let mut cells = HashMap::new();
        for wall in walls {
            // The road over there is known: that is drawn, and no more.
            let known = wall.left
                && wall.posts.first().is_some_and(|w| {
                    let far = |p: &Post| (p.near[0] - w[0]).hypot(p.near[1] - w[1]);
                    across.iter().flatten().any(|p| far(p) < ACROSS_M)
                });
            let mut back = PAST_M.start;
            while back < PAST_M.end {
                let stays = if wall.left && !known {
                    let fade = PAST_LEFT_M.end - PAST_LEFT_M.start;
                    ((PAST_LEFT_M.end - back) / fade).clamp(0.0, 1.0) as f32
                } else {
                    0.0
                };
                for [e, n, _] in wall.spots(back) {
                    let cell = cells.entry(Past::cell(e, n)).or_insert(stays);
                    *cell = cell.max(stays);
                }
                back += PAST_CELL_M / 2.0;
            }
        }
        Past(cells)
    }

    fn cell(east: f64, north: f64) -> (i32, i32) {
        (
            (east / PAST_CELL_M).floor() as i32,
            (north / PAST_CELL_M).floor() as i32,
        )
    }

    /// Whether a place, metres, is.
    pub(crate) fn at(&self, east: f64, north: f64) -> bool {
        self.0.contains_key(&Past::cell(east, north))
    }

    /// The same of a tile's cell, of `px` a side: how much stays there.
    fn tile(&self, key: (i32, i32), i: usize, px: usize) -> Option<f32> {
        if self.0.is_empty() {
            return None;
        }
        let at = |k: usize| (k as f64 + 0.5) / px as f64;
        let east = (f64::from(key.0) + at(i % px)) * TILE_M;
        let north = (f64::from(key.1) + 1.0 - at(i / px)) * TILE_M;
        self.0.get(&Past::cell(east, north)).copied()
    }
}

/// Writes and drops the tiles `done` picks. A tile written before (the path
/// came back past it) keeps whichever of the two saw each cell better.
fn flush(
    tiles: &mut HashMap<(i32, i32), Tile>,
    written: &mut HashMap<(i32, i32), ()>,
    dir: &Path,
    past: &Past,
    done: impl Fn(&(i32, i32), &Tile) -> bool,
) -> Result<()> {
    let keys: Vec<(i32, i32)> = tiles
        .iter()
        .filter(|(k, t)| done(k, t))
        .map(|(k, _)| *k)
        .collect();
    for key in keys {
        let mut tile = tiles.remove(&key).expect("listed");
        for (i, a) in tile.acc.iter_mut().enumerate() {
            if a[3] > 0.0 && past.tile(key, i, TILE_PX).is_some() {
                *a = [0.0; 4];
            }
        }
        let path = dir.join(format!("{}_{}.png", key.0, key.1));
        let mut rgba = to_rgba(&tile.acc);
        if written.contains_key(&key)
            && let Ok(old) = read_rgba(&path)
        {
            for (new, old) in rgba
                .as_chunks_mut::<4>()
                .0
                .iter_mut()
                .zip(old.as_chunks::<4>().0)
            {
                if old[3] > new[3] {
                    *new = *old;
                }
            }
        }
        if rgba.as_chunks::<4>().0.iter().all(|p| p[3] == 0) {
            continue;
        }
        write_png(
            &path,
            TILE_PX as u32,
            TILE_PX as u32,
            png::ColorType::Rgba,
            &rgba,
        )?;
        written.insert(key, ());
    }
    Ok(())
}

/// The coarse ground as tiles without holes: what no camera saw, or saw
/// badly, takes the colour of what lies around it, and past the last cell
/// seen it fades out. Returns the tiles written.
fn write_wide(tiles: &HashMap<(i32, i32), Tile>, dir: &Path, past: &Past) -> Result<Vec<[i32; 2]>> {
    let mut keys: Vec<(i32, i32)> = tiles
        .keys()
        .flat_map(|&(i, j)| (-1..=1).flat_map(move |a| (-1..=1).map(move |b| (i + a, j + b))))
        .collect();
    keys.sort_unstable();
    keys.dedup();
    let mut out = Vec::new();
    for key in keys {
        let rgba = wide_tile(key, tiles, past);
        if rgba.as_chunks::<4>().0.iter().all(|p| p[3] == 0) {
            continue;
        }
        let side = WIDE.px as u32;
        let path = dir.join(format!("{}_{}.png", key.0, key.1));
        write_png(&path, side, side, png::ColorType::Rgba, &rgba)?;
        out.push([key.0, key.1]);
    }
    Ok(out)
}

fn wide_tile(key: (i32, i32), tiles: &HashMap<(i32, i32), Tile>, past: &Past) -> Vec<u8> {
    let n = WIDE.px;
    let side = 3 * n;
    // This tile and its neighbours, rows north first: colour times how sure
    // it is, and that.
    let mut base = vec![[0.0f32; 4]; side * side];
    let mut fill = base.clone();
    for di in 0..3usize {
        for dj in 0..3usize {
            let k = (key.0 + di as i32 - 1, key.1 + 1 - dj as i32);
            let Some(tile) = tiles.get(&k) else { continue };
            for (i, a) in tile.acc.iter().enumerate().filter(|(_, a)| a[3] > 0.0) {
                let c = [0, 1, 2].map(|k| a[k] / a[3]);
                let mut sure = ((a[3] / WIDE_SURE).min(1.0) * ground_like(c)).max(0.004);
                if past.tile(k, i, n).is_some() {
                    sure *= PAST_SURE;
                }
                let fills = GREY_FILLS + (1.0 - GREY_FILLS) * colourful(c);
                let c = asphalt(c);
                let k = (dj * n + i / n) * side + di * n + i % n;
                base[k] = [c[0] * sure, c[1] * sure, c[2] * sure, sure];
                fill[k] = base[k].map(|v| v * fills);
            }
        }
    }
    // How far each 3.2 m block is from one with something seen in it.
    const BLOCK: usize = 16;
    let bs = side / BLOCK;
    let seen: Vec<(usize, usize)> = (0..bs * bs)
        .map(|b| (b % bs, b / bs))
        .filter(|&(x, y)| {
            (0..BLOCK * BLOCK)
                .any(|i| base[(y * BLOCK + i / BLOCK) * side + x * BLOCK + i % BLOCK][3] > 0.0)
        })
        .collect();
    let block_m = (BLOCK as f64 * WIDE.cell_m()) as f32;
    let reach: Vec<f32> = (0..bs * bs)
        .map(|b| {
            let (x, y) = ((b % bs) as f32, (b / bs) as f32);
            let d = seen
                .iter()
                .map(|&(u, v)| (u as f32 - x).hypot(v as f32 - y))
                .fold(f32::MAX, f32::min);
            ((WIDE_GROW_M - d * block_m) / WIDE_FADE_M).clamp(0.0, 1.0)
        })
        .collect();

    // Averages of ever larger squares, then back down: a cell not sure of
    // its colour takes the rest from the square it lies in.
    let mut levels = vec![(side, fill)];
    while levels.last().is_some_and(|l| l.0 % 2 == 0) {
        let (s, l) = levels.last().expect("at least the first");
        let h = s / 2;
        let next = (0..h * h)
            .map(|i| {
                let (x, y) = (2 * (i % h), 2 * (i / h));
                let mut a = [0.0f32; 4];
                for j in [
                    y * s + x,
                    y * s + x + 1,
                    (y + 1) * s + x,
                    (y + 1) * s + x + 1,
                ] {
                    for (a, v) in a.iter_mut().zip(l[j]) {
                        *a += v;
                    }
                }
                // Four sure cells make a sure square; one makes a half.
                let k = (a[3] / 2.0).min(1.0) / a[3].max(1e-9);
                a.map(|v| v * k)
            })
            .collect();
        levels.push((h, next));
    }
    levels[0].1 = base;
    let (mut s, mut below) = {
        let (s, l) = levels.pop().expect("at least the first");
        let mut sum = [0.0f32; 4];
        for c in &l {
            for (a, v) in sum.iter_mut().zip(c) {
                *a += v;
            }
        }
        let mean = [0, 1, 2].map(|k| sum[k] / sum[3].max(1e-9));
        let full: Vec<[f32; 3]> = l
            .iter()
            .map(|c| [0, 1, 2].map(|k| c[k] + (1.0 - c[3]) * mean[k]))
            .collect();
        (s, full)
    };
    while let Some((t, l)) = levels.pop() {
        below = (0..t * t)
            .map(|i| {
                let under = smooth(&below, s, i % t, i / t);
                [0, 1, 2].map(|k| l[i][k] + (1.0 - l[i][3]) * under[k])
            })
            .collect();
        s = t;
    }
    let alpha: Vec<[f32; 3]> = reach.iter().map(|&r| [r; 3]).collect();
    let alpha = (0..side.ilog2() as usize - bs.ilog2() as usize).fold((bs, alpha), |(s, l), _| {
        let t = 2 * s;
        let next = (0..t * t).map(|i| smooth(&l, s, i % t, i / t)).collect();
        (t, next)
    });
    (0..n * n)
        .flat_map(|i| {
            let at = (n + i / n) * side + n + i % n;
            let c = below[at].map(|v| v.round().clamp(0.0, 255.0) as u8);
            let stays = alpha.1[at][0] * past.tile(key, i, n).unwrap_or(1.0);
            [c[0], c[1], c[2], (stays * 255.0).round() as u8]
        })
        .collect()
}

/// A picture of side `s` at a pixel of one twice as large.
fn smooth(l: &[[f32; 3]], s: usize, x: usize, y: usize) -> [f32; 3] {
    let at = |v: usize| {
        let c = (v as f32 + 0.5) / 2.0 - 0.5;
        let lo = c.floor();
        let clamp = |q: f32| q.clamp(0.0, s as f32 - 1.0) as usize;
        (clamp(lo), clamp(lo + 1.0), c - lo)
    };
    let ((x0, x1, fx), (y0, y1, fy)) = (at(x), at(y));
    [0, 1, 2].map(|k| {
        let top = l[y0 * s + x0][k] * (1.0 - fx) + l[y0 * s + x1][k] * fx;
        let low = l[y1 * s + x0][k] * (1.0 - fx) + l[y1 * s + x1][k] * fx;
        top * (1.0 - fy) + low * fy
    })
}

/// Colour and coverage per cell; empty cells take a neighbour's colour (at
/// zero alpha) so filtering does not pull dark fringes in.
/// Faint colour is the lenses' tint, which changes across the picture, on a
/// grey road: it goes. Grass, kerb stones and yellow paint keep theirs.
fn asphalt(c: [f32; 3]) -> [f32; 3] {
    let luma = luma(c);
    let keep = 0.2 + 0.8 * colourful(c);
    c.map(|v| luma + (v - luma) * keep)
}

/// From nothing for greys to one for grass and paint; the darker, the less
/// colour it takes.
pub(crate) fn colourful(c: [f32; 3]) -> f32 {
    let luma = luma(c);
    let chroma = c[0].max(c[1]).max(c[2]) - c[0].min(c[1]).min(c[2]);
    // Blue in the dark is the sky's on a shadowed road.
    let least = if c[1] > c[2] {
        TINT_MAX * (luma / TINT_LUMA).clamp(0.4, 1.0)
    } else {
        TINT_MAX
    };
    let u = ((chroma - least) / least).clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

/// How far a colour is from being a smear of something that stands up.
fn ground_like(c: [f32; 3]) -> f32 {
    ramp(luma(c), SMEAR_LUMA)
}

fn luma(c: [f32; 3]) -> f32 {
    (c[0] + 2.0 * c[1] + c[2]) / 4.0
}

pub(crate) fn ramp(v: f32, [from, to]: [f32; 2]) -> f32 {
    ((v - from) / (to - from)).clamp(0.0, 1.0)
}

/// How many cells each is from the nearest that was not seen.
fn from_hole(have: &[bool], n: usize) -> Vec<f32> {
    let mut d: Vec<f32> = have.iter().map(|&h| if h { 1e9 } else { 0.0 }).collect();
    let mut pass = |i: usize, near: [(bool, isize, f32); 4]| {
        for (ok, off, far) in near {
            if ok {
                d[i] = d[i].min(d[i.wrapping_add_signed(off)] + far);
            }
        }
    };
    let (s, diag) = (n as isize, std::f32::consts::SQRT_2);
    for i in 0..n * n {
        let (x, y) = (i % n, i / n);
        pass(
            i,
            [
                (x > 0, -1, 1.0),
                (y > 0, -s, 1.0),
                (x > 0 && y > 0, -s - 1, diag),
                (x + 1 < n && y > 0, -s + 1, diag),
            ],
        );
    }
    for i in (0..n * n).rev() {
        let (x, y) = (i % n, i / n);
        pass(
            i,
            [
                (x + 1 < n, 1, 1.0),
                (y + 1 < n, s, 1.0),
                (x + 1 < n && y + 1 < n, s + 1, diag),
                (x > 0 && y + 1 < n, s - 1, diag),
            ],
        );
    }
    d
}

fn to_rgba(acc: &[[f32; 4]]) -> Vec<u8> {
    let n = TILE_PX;
    let mut out = vec![0u8; n * n * 4];
    let mut have = vec![false; n * n];
    for (i, a) in acc.iter().enumerate() {
        if a[3] <= 0.0 {
            continue;
        }
        let c = [0, 1, 2].map(|k| a[k] / a[3]);
        let near = (a[3] / NEAR_WEIGHT).min(1.0);
        let ground = near + (1.0 - near) * ground_like(c);
        let c = asphalt(c);
        for k in 0..3 {
            out[i * 4 + k] = c[k].round().clamp(0.0, 255.0) as u8;
        }
        out[i * 4 + 3] = ((a[3] / FULL_WEIGHT).min(1.0) * ground * 255.0).round() as u8;
        have[i] = true;
    }
    let solid: Vec<bool> = out.as_chunks::<4>().0.iter().map(|p| p[3] > 40).collect();
    let edge = from_hole(&solid, n);
    for (p, d) in out.as_chunks_mut::<4>().0.iter_mut().zip(edge) {
        let a = (d / SOFT_CELLS).min(1.0);
        p[3] = (f32::from(p[3]) * a * a * (3.0 - 2.0 * a)) as u8;
    }
    for _ in 0..4 {
        let prev = have.clone();
        for r in 0..n {
            for c in 0..n {
                let i = r * n + c;
                if prev[i] {
                    continue;
                }
                let near = [
                    (r > 0).then(|| i - n),
                    (r + 1 < n).then(|| i + n),
                    (c > 0).then(|| i - 1),
                    (c + 1 < n).then(|| i + 1),
                ];
                if let Some(j) = near.into_iter().flatten().find(|&j| prev[j]) {
                    out.copy_within(j * 4..j * 4 + 3, i * 4);
                    have[i] = true;
                }
            }
        }
    }
    out
}

fn read_rgba(path: &Path) -> Result<Vec<u8>> {
    let dec = png::Decoder::new(BufReader::new(fs::File::open(path)?));
    let mut reader = dec.read_info()?;
    let mut buf = vec![0; reader.output_buffer_size().context("png size")?];
    let info = reader.next_frame(&mut buf)?;
    buf.truncate(info.buffer_size());
    if info.color_type != png::ColorType::Rgba || buf.len() != TILE_PX * TILE_PX * 4 {
        bail!("{}: not a {TILE_PX} px RGBA tile", path.display());
    }
    Ok(buf)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ground_past_a_wall() {
        // A wall going north at 2 m east, on our right.
        let wall = Wall {
            posts: (0..17).map(|k| [2.0, k as f32, 0.9]).collect(),
            left: false,
        };
        let past = Past::of([wall].iter(), &[]);
        let cell = |east: f64, north: f64| {
            let px = WIDE.px as f64;
            let at = |v: f64| ((v / TILE_M).rem_euclid(1.0) * px) as usize;
            let key = (
                (east / TILE_M).floor() as i32,
                (north / TILE_M).floor() as i32,
            );
            past.tile(key, (WIDE.px - 1 - at(north)) * WIDE.px + at(east), WIDE.px)
        };
        assert_eq!((cell(5.0, 8.0), cell(30.0, 8.0)), (Some(0.0), Some(0.0)));
        for east in [1.0, -5.0, 90.0] {
            assert_eq!(cell(east, 8.0), None);
        }
    }
    use tdash_perceive::rig::Lens;

    fn front() -> Cam {
        Cam::new(Fitted {
            camera: Camera::Front,
            pos: [0.35, 0.0, 1.42],
            yaw: 0.0,
            pitch: 0.0,
            roll: 0.0,
            hfov: 0.806,
            focal: 3638.0,
            width: 2896.0,
            height: 1876.0,
            lens: Lens::default(),
        })
    }

    #[test]
    fn projection_inverts_the_rig_ray() {
        for cam in [front(), {
            let mut c = front();
            c.fitted.camera = Camera::LeftPillar;
            c.fitted.yaw = 1.2;
            c.fitted.pitch = -0.1;
            c.fitted.roll = 0.02;
            c.fitted.hfov = 1.45;
            c.fitted.focal = 1000.0;
            c.fitted.width = 1448.0;
            c.fitted.height = 938.0;
            c.fitted.lens = Lens {
                k: [-0.07, -0.02],
                centre: [0.01, -0.005],
            };
            Cam::new(c.fitted)
        }] {
            let (w, h) = (cam.w as f32, cam.h as f32);
            for (u, v) in [(w * 0.5, h * 0.7), (w * 0.2, h * 0.9), (w * 0.8, h * 0.6)] {
                let g = cam.mount.ground(u, v, w, h, cam.focal as f32).unwrap();
                let (pu, pv) = cam.project([f64::from(g.x), f64::from(g.y), 0.0]).unwrap();
                assert!(
                    (pu - u).abs() < 0.5 && (pv - v).abs() < 0.5,
                    "{u} {v} -> {pu} {pv}"
                );
            }
        }
    }

    #[test]
    fn empty_cells_take_a_neighbours_colour() {
        let mut acc = vec![[0.0f32; 4]; TILE_PX * TILE_PX];
        acc[0] = [100.0, 50.0, 25.0, 1.0];
        let rgba = to_rgba(&acc);
        assert_eq!(&rgba[0..3], &[100, 50, 25]);
        assert_eq!(&rgba[4..8], &[100, 50, 25, 0]);
    }

    #[test]
    fn what_was_seen_fades_out_at_its_edge() {
        // The left half of the tile was seen.
        let seen = |i: usize| i % TILE_PX < TILE_PX / 2;
        let acc: Vec<[f32; 4]> = (0..TILE_PX * TILE_PX)
            .map(|i| [100.0, 50.0, 25.0, if seen(i) { 1.0 } else { 0.0 }])
            .collect();
        let rgba = to_rgba(&acc);
        let alpha = |x: usize| rgba[(TILE_PX * 9 + x) * 4 + 3];
        assert_eq!(alpha(0), 255);
        assert_eq!(alpha(TILE_PX / 2), 0);
        let edge: Vec<u8> = (TILE_PX / 2 - 14..TILE_PX / 2).map(alpha).collect();
        assert!(edge.is_sorted_by(|a, b| a >= b), "{edge:?}");
        assert!(edge[13] < 20, "{edge:?}");
    }

    #[test]
    fn the_coarse_ground_has_no_holes() {
        // One cell seen well, in the middle of its tile.
        let mut tile = Tile::new(WIDE.px);
        let c = [40.0, 120.0, 60.0].map(|v: f32| v * 2.0);
        tile.acc[WIDE.px * WIDE.px / 2 + WIDE.px / 2] = [c[0], c[1], c[2], 2.0];
        let tiles = HashMap::from([((0, 0), tile)]);
        let rgba = wide_tile((0, 0), &tiles, &Past::default());
        let (px, _) = rgba.as_chunks::<4>();
        // Around it: its colour, opaque.
        for p in px.iter().filter(|p| p[3] > 0) {
            assert!(p[0].abs_diff(40) < 2 && p[1].abs_diff(120) < 2, "{p:?}");
        }
        assert_eq!(px[WIDE.px * WIDE.px / 2 + WIDE.px / 2][3], 255);
        // A neighbour takes the colour over the border, and fades.
        let next = wide_tile((1, 0), &tiles, &Past::default());
        let (px, _) = next.as_chunks::<4>();
        assert!(px.iter().any(|p| p[3] > 0) && px.iter().any(|p| p[3] == 0));
    }
}
