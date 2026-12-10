//! A photographic road atlas from all six cameras: every camera's frames
//! laid on a flat ground grid in world metres, so the road beside and
//! behind the car is the real one too, not only what the front camera saw.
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

use crate::{read_detections, write_png};
use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fs;
use std::io::{BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdout, Command, Stdio};
use std::time::Instant;
use tdash_calib::Calibrated;
use tdash_core::objects::{DETECTIONS_FILE, Placed, STAGE_DIR as OBJECTS_DIR};
use tdash_core::track::{Pose, Track};
use tdash_core::{Camera, Drive};
use tdash_perceive::objects::RIG_FILE;
use tdash_perceive::rig::{Fitted, Mount};

pub const STAGE_DIR: &str = "stages/ground";
pub const MANIFEST_FILE: &str = "ground.json";
pub const TILES_DIR: &str = "tiles";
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
/// How far from each camera the ground is taken, metres (flat-road error
/// grows with distance), and how far ahead the front camera starts.
const FRONT_FAR_M: f64 = 32.0;
const FRONT_NEAR_M: f64 = 3.0;
const FRONT_HALF_W_M: f64 = 18.0;
const SIDE_FAR_M: f64 = 16.0;
/// Pixels per metre a cell needs for full weight, and the least kept.
const SHARP_PPM: f32 = 20.0;
const MIN_PPM: f32 = 3.0;
/// Sharper views win this steeply (power of the pixels per metre, which
/// counts only up to `SHARP_PPM`: more pixels than cells add nothing, and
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
/// Weight fades to nothing over the last this many metres of a reach.
const REACH_FADE_M: f64 = 5.0;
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
/// Colour weaker than this (strongest less weakest channel) is tint.
const TINT_MAX: f32 = 18.0;
/// Tiles this far from the car, and not touched for a while, are written.
const FLUSH_M: f64 = 90.0;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Manifest {
    pub cell_m: f64,
    pub tile_px: usize,
    pub tile_m: f64,
    /// Tile indices (east, north) that have a file.
    pub tiles: Vec<[i32; 2]>,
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
    focal: f64,
    pub(crate) w: u32,
    pub(crate) h: u32,
    /// Source pixels to working pixels.
    pub(crate) k: f32,
    /// Our own car in this camera's image, at 1/8 size.
    still: Vec<bool>,
    /// Gain per channel that matches this camera to the front.
    gain: [f32; 3],
    trust: f32,
    /// The measured camera (`tdash calibrate`), and where it was and how it
    /// was turned for the frame at hand.
    exact: Option<Calibrated>,
    view: Option<([f64; 3], [[f64; 3]; 3])>,
    /// Gain per channel that takes this camera's own tint out, once enough
    /// grey sky was seen.
    white: Option<[f32; 3]>,
    /// How far above the horizon each pixel looks (sine of the angle).
    rise: Vec<f32>,
}

struct Tile {
    /// Weighted colour sums and the weight, per cell.
    acc: Vec<[f32; 4]>,
    touched: f64,
}

impl Tile {
    fn new() -> Tile {
        Tile {
            acc: vec![[0.0; 4]; TILE_PX * TILE_PX],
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
    let tiles_dir = out.join(TILES_DIR);
    if tiles_dir.is_dir() {
        fs::remove_dir_all(&tiles_dir)?;
    }
    fs::create_dir_all(&tiles_dir)?;
    let end = opts.secs.map_or(f64::INFINITY, |s| opts.from + s);

    // Front first: the others are matched to what it laid down.
    let mut cams: Vec<Cam> = rig.into_iter().map(Cam::new).collect();
    cams.sort_by_key(|c| c.fitted.camera != Camera::Front);
    let found = tdash_calib::load(drive_dir);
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

    let started = Instant::now();
    let mut tiles: HashMap<(i32, i32), Tile> = HashMap::new();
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
                cam.untint(&mut rgb);
                cells += lay(cam, &rgb, &mask, &pose, t, &mut tiles);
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
            flush(&mut tiles, &mut written, &tiles_dir, |key, tile| {
                tile.touched < now - 2.0 && tile_distance(key, &here) > FLUSH_M
            })?;
        }
        for f in feeds.iter_mut().flatten() {
            f.close();
        }
    }
    flush(&mut tiles, &mut written, &tiles_dir, |_, _| true)?;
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
    };
    fs::write(
        out.join(MANIFEST_FILE),
        serde_json::to_vec_pretty(&manifest)?,
    )?;
    eprintln!(
        "ground: {frames} frames, {:.1} M cell samples, {} tiles in {:.0} s, into {}",
        cells as f64 / 1e6,
        written.len(),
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
            white: None,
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
        if self.white.is_none() {
            let sky = crate::open_sky(rgb, &self.rise, self.w as usize);
            self.white = crate::mean_of(rgb, &sky).map(crate::grey_gain);
        }
        let Some(gain) = self.white else { return };
        for p in rgb.as_chunks_mut::<3>().0 {
            *p = std::array::from_fn(|i| (f32::from(p[i]) * gain[i]).min(255.0) as u8);
        }
    }

    /// Where a spot on the road (metres east and north) lands in the
    /// working image, by the measured camera and motion.
    fn seen(&self, e: f64, n: f64) -> Option<(f32, f32)> {
        let (p, a) = self.view.as_ref()?;
        let c = self.exact.as_ref()?;
        let q = tdash_calib::ba::apply_t(a, [e - p[0], n - p[1], -p[2]]);
        let z = f64::from(self.w) / tdash_calib::see::W as f64;
        let [u, v] = tdash_calib::ba::lens(&c.cam().p, q)?.map(|x| x * z);
        (u >= 0.0 && v >= 0.0 && u < f64::from(self.w) - 1.0 && v < f64::from(self.h) - 1.0)
            .then_some((u as f32, v as f32))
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
    fn reach(&self) -> [f64; 4] {
        if self.fitted.camera == Camera::Front {
            [
                self.pos[0] + FRONT_NEAR_M,
                self.pos[0] + FRONT_FAR_M,
                -FRONT_HALF_W_M,
                FRONT_HALF_W_M,
            ]
        } else {
            [
                self.pos[0] - SIDE_FAR_M,
                self.pos[0] + SIDE_FAR_M,
                self.pos[1] - SIDE_FAR_M,
                self.pos[1] + SIDE_FAR_M,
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
        let local = (from - start).max(0.0);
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
fn still_mask(drive: &Drive, cam: &Cam) -> Result<Vec<bool>> {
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
fn frame_mask(cam: &Cam, dets: &[Placed], t: f64) -> Vec<bool> {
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
fn lay(
    cam: &mut Cam,
    rgb: &[u8],
    mask: &[bool],
    pose: &Pose,
    t: f64,
    tiles: &mut HashMap<(i32, i32), Tile>,
) -> usize {
    let (sh, ch) = pose.heading.sin_cos();
    // The reach box's corners in the world, and the tiles they cover.
    let [x0, x1, y0, y1] = cam.reach();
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
                        observe(cam_ref, rgb, mask, pose, key, bounds, [x0, x1, y0, y1]),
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
    if cam.fitted.camera != Camera::Front {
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
        let tile = tiles.entry(key).or_insert_with(Tile::new);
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
fn observe(
    cam: &Cam,
    rgb: &[u8],
    mask: &[bool],
    pose: &Pose,
    key: (i32, i32),
    (emin, emax, nmin, nmax): (f64, f64, f64, f64),
    [x0, x1, y0, y1]: [f64; 4],
) -> Vec<Obs> {
    let (sh, ch) = pose.heading.sin_cos();
    let te = f64::from(key.0) * TILE_M;
    let tn = f64::from(key.1) * TILE_M;
    // Columns and rows of the tile inside the reach's world box.
    let col = |e: f64| ((e - te) / CELL_M).floor();
    let row = |n: f64| ((tn + TILE_M - n) / CELL_M).floor();
    let c0 = col(emin).clamp(0.0, TILE_PX as f64) as usize;
    let c1 = (col(emax) + 1.0).clamp(0.0, TILE_PX as f64) as usize;
    let r0 = row(nmax).clamp(0.0, TILE_PX as f64) as usize;
    let r1 = (row(nmin) + 1.0).clamp(0.0, TILE_PX as f64) as usize;
    let mut out = Vec::new();
    let (w, h) = (cam.w as usize, cam.h as usize);
    let border = BORDER * cam.w as f32;
    let height = cam.pos[2] as f32;
    for r in r0..r1 {
        let n = tn + TILE_M - (r as f64 + 0.5) * CELL_M;
        for c in c0..c1 {
            let e = te + (c as f64 + 0.5) * CELL_M;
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
                FRONT_FAR_M
            } else {
                SIDE_FAR_M
            };
            if dist > far {
                continue;
            }
            let fade = ((far - dist) / REACH_FADE_M).min(1.0) as f32;
            let spot = if cam.view.is_some() {
                cam.seen(e, n)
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
            if ppm < MIN_PPM {
                continue;
            }
            let edge = (u.min(cam.w as f32 - u).min(v).min(cam.h as f32 - v) / border).min(1.0);
            let low = if cam.fitted.camera == Camera::Front {
                ((HOOD_V - v / cam.h as f32) / HOOD_FADE).clamp(0.05, 1.0)
            } else {
                1.0
            };
            let weight = (ppm.min(SHARP_PPM) / SHARP_PPM).powi(SHARP_POWER)
                * edge
                * edge
                * fade
                * fade
                * low
                * cam.trust;
            if weight < 1e-5 {
                continue;
            }
            out.push(((r * TILE_PX + c) as u32, bilinear(rgb, w, u, v), weight));
        }
    }
    out
}

fn bilinear(rgb: &[u8], w: usize, u: f32, v: f32) -> [f32; 3] {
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

/// Writes and drops the tiles `done` picks. A tile written before (the path
/// came back past it) keeps whichever of the two saw each cell better.
fn flush(
    tiles: &mut HashMap<(i32, i32), Tile>,
    written: &mut HashMap<(i32, i32), ()>,
    dir: &Path,
    done: impl Fn(&(i32, i32), &Tile) -> bool,
) -> Result<()> {
    let keys: Vec<(i32, i32)> = tiles
        .iter()
        .filter(|(k, t)| done(k, t))
        .map(|(k, _)| *k)
        .collect();
    for key in keys {
        let tile = tiles.remove(&key).expect("listed");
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

/// Colour and coverage per cell; empty cells take a neighbour's colour (at
/// zero alpha) so filtering does not pull dark fringes in.
/// Faint colour is the lenses' tint, which changes across the picture, on a
/// grey road: it goes. Grass, kerb stones and yellow paint keep theirs.
fn asphalt(c: [f32; 3]) -> [f32; 3] {
    let luma = (c[0] + 2.0 * c[1] + c[2]) / 4.0;
    let chroma = c[0].max(c[1]).max(c[2]) - c[0].min(c[1]).min(c[2]);
    let u = ((chroma - TINT_MAX) / TINT_MAX).clamp(0.0, 1.0);
    let keep = 0.2 + 0.8 * u * u * (3.0 - 2.0 * u);
    c.map(|v| luma + (v - luma) * keep)
}

fn to_rgba(acc: &[[f32; 4]]) -> Vec<u8> {
    let n = TILE_PX;
    let mut out = vec![0u8; n * n * 4];
    let mut have = vec![false; n * n];
    for (i, a) in acc.iter().enumerate() {
        if a[3] <= 0.0 {
            continue;
        }
        let c = asphalt([0, 1, 2].map(|k| a[k] / a[3]));
        for k in 0..3 {
            out[i * 4 + k] = c[k].round().clamp(0.0, 255.0) as u8;
        }
        out[i * 4 + 3] = ((a[3] / FULL_WEIGHT).min(1.0) * 255.0).round() as u8;
        have[i] = true;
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
        assert_eq!(&rgba[0..4], &[100, 50, 25, 255]);
        assert_eq!(&rgba[4..8], &[100, 50, 25, 0]);
    }
}
