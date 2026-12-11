//! Gaussian splats of the surroundings (M5): turns a short window of a
//! drive into a training set for Brush (Rust, wgpu; Apache-2.0), and
//! reads back where it sits in the world.
//!
//! The set is a nerfstudio `transforms.json`:
//! - every camera at `rate` frames per second, scaled to `width` pixels;
//! - poses from the ego path (flat road) and the rig fitted to the drive
//!   (`stages/objects/rig.json`, written by `tdash objects`);
//! - each camera as an equidistant fisheye (`OPENCV_FISHEYE`, k = 0), the
//!   model the rig was fitted with;
//! - masks over road users (detection boxes, grown) and over our own car
//!   (dark pixels that barely change, and the flank in the repeaters);
//! - a starting point cloud: road points coloured from the images, and
//!   points 15 m out along rays above the horizon.
//!
//! World frame: the viewer's (x east, y up, z south), relative to `origin`
//! (east, north of the window's first pose), so numbers stay small.

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use std::fs::{self, File};
use std::io::{BufRead, BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use tdash_calib::road::Road;
use tdash_core::objects::{DETECTIONS_FILE, Placed, STAGE_DIR as OBJECTS_DIR, TRACKS_FILE, Tracks};
use tdash_core::track::{Pose, Track};
use tdash_core::{Camera, Drive, save};
use tdash_perceive::objects::RIG_FILE;
use tdash_perceive::rig::Fitted;

pub mod across;
pub mod ground;
pub mod horizon;
pub mod lights;
pub mod paint;
pub mod pairs;
pub mod refs;
pub mod relief;
pub mod walls;

pub const STAGE_DIR: &str = "stages/splat";
/// Where a window sits in the world, next to its `transforms.json`.
pub const ORIGIN_FILE: &str = "origin.json";

pub struct Options {
    pub from: f64,
    pub secs: f64,
    /// Frames per second, per camera.
    pub rate: f64,
    /// Image width written, pixels.
    pub width: u32,
    /// Cut the side cameras' frames into this many strips, each with the
    /// pose of its own moment (the sensor reads top to bottom over 16 ms,
    /// 0.45 m at 28 m/s). Needs `tdash calibrate`.
    pub strips: u32,
    /// Ignore what `tdash calibrate` found (to compare).
    pub uncalibrated: bool,
    /// Only these cameras (all if empty).
    pub cameras: Vec<Camera>,
    /// Folder name, if not the window's own.
    pub name: Option<String>,
    /// Train on the road and the sky too; only what moves is masked.
    pub whole: bool,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Origin {
    pub east: f64,
    pub north: f64,
    pub from: f64,
    pub secs: f64,
}

impl Origin {
    /// The road's height at a spot of the window's frame.
    fn height(&self, road: Option<&Road>, at: [f32; 3]) -> f64 {
        road.map_or(0.0, |r| {
            r.height(self.east + f64::from(at[0]), self.north - f64::from(at[2]))
        })
    }
}

/// Grow detection boxes by this much on each side (fraction of the box).
const GROW: f32 = 0.12;
/// Our own car and the lens border: dark pixels (mean under `STILL_DARK`,
/// 0-255) changing less than `STILL_STD` through the window. Plain asphalt
/// also barely changes, so brightness is what tells them apart.
const STILL_STD: f32 = 6.0;
const STILL_DARK: f32 = 40.0;
/// The car's flank fills this much of the repeaters' inner edge.
const FLANK: f32 = 0.06;
/// Sky: above the horizon, bright and nearly grey. Left out of training so
/// the viewer's own sky shows instead of a fog of grey splats.
const SKY_MIN_RISE: f32 = 0.02;
const SKY_MIN_LUMA: f32 = 95.0;
const SKY_MAX_CHROMA: f32 = 28.0;
/// Starting points: grid step in pixels, road points out to this far,
/// metres, and the distance used above the horizon.
const SEED_STEP: u32 = 24;
const SEED_GROUND_M: f32 = 40.0;
const SEED_FAR_M: f32 = 15.0;

/// Frames closer together than this along our path are left out, metres,
/// but one is kept at least this often, seconds.
const STEP_M: f64 = 0.3;
const WAIT_S: f64 = 3.0;

/// The window's folder name.
pub fn window_name(from: f64, secs: f64) -> String {
    format!("w{from:.0}-{secs:.0}")
}

/// Writes the training set for one window and returns its folder.
pub fn prep(drive_dir: &Path, drive: &Drive, track: &Track, opts: &Options) -> Result<PathBuf> {
    let rig_path = drive_dir.join(OBJECTS_DIR).join(RIG_FILE);
    let rig: Vec<Fitted> = serde_json::from_slice(
        &fs::read(&rig_path)
            .with_context(|| format!("{} (run `tdash objects` first)", rig_path.display()))?,
    )?;
    let mut dets = read_detections(&drive_dir.join(OBJECTS_DIR).join(DETECTIONS_FILE))?;
    if opts.whole {
        // Parked cars are part of the street.
        let tracks: Option<Tracks> = fs::read(drive_dir.join(OBJECTS_DIR).join(TRACKS_FILE))
            .ok()
            .and_then(|b| serde_json::from_slice(&b).ok());
        let tracks = tracks.unwrap_or_default().tracks;
        let parked: std::collections::HashSet<u32> = tracks
            .iter()
            .filter(|t| t.parked_aside(track))
            .map(|t| t.id)
            .collect();
        let all = dets.len();
        dets.retain(|d| {
            !(paint::vehicle(d.class)
                && !d.unplaced
                && (opts.from - 1.0..opts.from + opts.secs + 1.0).contains(&d.t_s)
                && paint::owner(&tracks, d).is_some_and(|id| parked.contains(&id)))
        });
        eprintln!("splat: {} boxes of parked cars left in", all - dets.len());
    }
    let out = drive_dir.join(STAGE_DIR).join(
        opts.name
            .clone()
            .unwrap_or_else(|| window_name(opts.from, opts.secs)),
    );
    let found = (!opts.uncalibrated)
        .then(|| tdash_calib::load(drive_dir))
        .flatten();
    if found.is_none() {
        eprintln!("splat: cameras not calibrated (`tdash calibrate`)");
    }
    fs::create_dir_all(out.join("images"))?;
    fs::create_dir_all(out.join("masks"))?;
    let o = track.at(opts.from);
    let origin = Origin {
        east: o.east,
        north: o.north,
        from: opts.from,
        secs: opts.secs,
    };
    fs::write(out.join(ORIGIN_FILE), serde_json::to_vec_pretty(&origin)?)?;

    let mut frames = Vec::new();
    let mut seeds: Vec<([f32; 3], [u8; 3])> = Vec::new();
    let mut guessed = 0usize;
    // The middle of the stretch tells which solved motion is its own: the
    // one before and after reach a moment into it, at another height.
    let middle = opts.from + opts.secs / 2.0;
    let hills = found
        .as_ref()
        .and_then(|(_, poses)| poses.window(middle))
        .map(|w| Road::new(track, w));
    let height = |e: f64, n: f64| hills.as_ref().map_or(0.0, |r| r.height(e, n));
    // The points the calibration followed, coloured as the frames go by.
    let mut dots: Vec<Dot> = found
        .iter()
        .flat_map(|(_, poses)| &poses.windows)
        .filter(|w| w.from + 0.5 < opts.from + opts.secs && w.from + w.secs > opts.from + 0.5)
        .flat_map(|w| &w.points)
        .map(|p| Dot {
            at: p.map(f64::from),
            sum: [0.0; 3],
            n: 0,
        })
        .collect();
    for cam in &rig {
        if !opts.cameras.is_empty() && !opts.cameras.contains(&cam.camera) {
            continue;
        }
        let segs = segments(drive, cam.camera, opts.from, opts.secs);
        if segs.is_empty() {
            eprintln!("splat: no {:?} file at {:.1} s", cam.camera, opts.from);
            continue;
        }
        let k = opts.width as f32 / cam.width;
        let (w, h) = (opts.width, (cam.height * k / 2.0).round() as u32 * 2);
        let focal = cam.focal * k;
        let mount = cam.mount();
        let exact = found
            .as_ref()
            .and_then(|(cams, poses)| Some((cams.iter().find(|c| c.camera == cam.camera)?, poses)));
        let strips = match (cam.camera, exact) {
            (Camera::Front, _) | (_, None) => 1,
            _ => opts.strips.max(1),
        };
        let road = road_pixels(&mount, (w, h), focal);
        let mut rgb = vec![0u8; (w * h * 3) as usize];
        // Small grey copies for the still-pixel test.
        let (sw, sh) = (w / 8, h / 8);
        let mut small: Vec<Vec<u8>> = Vec::new();
        let mut skies: Vec<Vec<bool>> = Vec::new();
        // How far above the horizon each pixel looks (sine of the angle).
        let rise: Vec<f32> = (0..h)
            .flat_map(|v| (0..w).map(move |u| (u, v)))
            .map(|(u, v)| mount.ray(u as f32, v as f32, w as f32, h as f32, focal).z)
            .collect();
        let mut names = Vec::new();
        let mut white = White::default();
        let mut n = 0usize;
        let mut last: Option<(f64, f64, f64)> = None;
        // A window can span clips: read each clip's part in turn.
        for seg in &segs {
            let mut child = Command::new("ffmpeg")
                .args([
                    "-nostdin",
                    "-v",
                    "error",
                    "-ss",
                    &format!("{:.3}", seg.local),
                ])
                .arg("-i")
                .arg(&seg.file)
                .args(["-t", &format!("{:.3}", seg.secs)])
                .args([
                    "-vf",
                    &format!("{},scale={w}:{h}", tdash_core::video::fps_filter(opts.rate)),
                ])
                .args(["-pix_fmt", "rgb24", "-f", "rawvideo", "-"])
                .stdout(Stdio::piped())
                .spawn()
                .context("running ffmpeg")?;
            let mut pipe = BufReader::new(child.stdout.take().expect("piped"));
            let mut k = 0usize;
            while pipe.read_exact(&mut rgb).is_ok() {
                let t = seg.t0 + k as f64 / opts.rate;
                k += 1;
                // Waiting at a light shows the same street again and again,
                // and the cars waiting with us.
                let here = track.at(t);
                if last.is_some_and(|(e, n, s)| {
                    (here.east - e).hypot(here.north - n) < STEP_M && t - s < WAIT_S
                }) {
                    continue;
                }
                last = Some((here.east, here.north, t));
                n += 1;
                let name = format!("{}_{n:04}", cam_name(cam.camera));
                if opts.whole {
                    let sky = open_sky(&rgb, &rise, w as usize);
                    white.learn(&rgb, &sky);
                    let gain = white.gain().unwrap_or([1.0; 3]);
                    for (p, &s) in rgb.as_chunks_mut::<3>().0.iter_mut().zip(&sky) {
                        *p = if s {
                            SKY_PAINT
                        } else {
                            std::array::from_fn(|i| (f32::from(p[i]) * gain[i]).min(255.0) as u8)
                        };
                    }
                }
                let window = exact.and_then(|(_, p)| p.window(t));
                guessed += usize::from(exact.is_some() && window.is_none());
                for s in 0..strips {
                    let (y0, y1) = (h * s / strips, h * (s + 1) / strips);
                    let part = strip_name(&name, s, strips);
                    write_png(
                        &out.join("images").join(format!("{part}.png")),
                        w,
                        y1 - y0,
                        png::ColorType::Rgb,
                        &rgb[(y0 * w * 3) as usize..(y1 * w * 3) as usize],
                    )?;
                    let pose = track.at(t);
                    let (c2w, f, kk, cx, cy) = match exact {
                        Some((c, _)) => {
                            let row = f64::from(y0 + y1) / 2.0 / f64::from(h);
                            let (p, a) = c.at(track, window, t, row);
                            let z = f64::from(w) / tdash_calib::see::W as f64;
                            (
                                gl_pose(p, &a, &origin),
                                c.focal * z,
                                c.k,
                                c.centre[0] * z,
                                c.centre[1] * z - f64::from(y0),
                            )
                        }
                        None => (
                            cam_to_world(cam, &pose, &origin).map(|r| r.map(f64::from)),
                            f64::from(focal),
                            [0.0; 2],
                            f64::from(w) / 2.0,
                            f64::from(h) / 2.0,
                        ),
                    };
                    frames.push(serde_json::json!({
                        "file_path": format!("images/{part}.png"),
                        "transform_matrix": c2w,
                        "w": w, "h": y1 - y0,
                        "fl_x": f, "fl_y": f,
                        "cx": cx, "cy": cy,
                        "camera_model": "OPENCV_FISHEYE",
                        "k1": kk[0], "k2": kk[1], "k3": 0.0, "k4": 0.0,
                    }));
                }
                small.push(shrink(&rgb, w, h, 8));
                skies.push(sky(&rgb, &rise));
                let pose = track.at(t);
                if n % 3 == 1 {
                    seed(
                        &mut seeds,
                        &rgb,
                        (w, h),
                        focal,
                        &mount,
                        &pose,
                        &origin,
                        hills.as_ref(),
                        opts.whole,
                    );
                    if let (true, Some((c, _))) = (opts.whole, exact) {
                        let (p, a) = c.at(track, window, t, 0.5);
                        colour(&mut dots, &rgb, (w, h), c, p, &a);
                    }
                }
                names.push((name, t));
            }
            let _ = child.wait();
        }
        let still = if cam.camera == Camera::Front {
            vec![false; (sw * sh) as usize]
        } else {
            still_pixels(&small, sw, sh, cam.camera)
        };
        let mut masked = 0usize;
        for ((name, t), sky) in names.iter().zip(&skies) {
            let mut mask = mask_for(&dets, cam, *t, k, (w, h), &still, sw);
            if opts.whole {
                if cam.camera == Camera::Front {
                    // The bonnet, and the dashboard reflected above it.
                    let from = (f64::from(h) * BONNET) as usize * w as usize;
                    mask[from..].fill(0);
                }
            } else {
                for ((m, &s), &r) in mask.iter_mut().zip(sky).zip(&road) {
                    if s || r {
                        *m = 0;
                    }
                }
            }
            masked += mask.iter().filter(|&&v| v == 0).count();
            for s in 0..strips {
                let (y0, y1) = (h * s / strips, h * (s + 1) / strips);
                write_png(
                    &out.join("masks")
                        .join(format!("{}.png", strip_name(name, s, strips))),
                    w,
                    y1 - y0,
                    png::ColorType::Grayscale,
                    &mask[(y0 * w) as usize..(y1 * w) as usize],
                )?;
            }
        }
        eprintln!(
            "splat: {:?} {} frames at {w}x{h}, {:.0} % masked",
            cam.camera,
            names.len(),
            100.0 * masked as f64 / (names.len().max(1) as f64 * f64::from(w * h))
        );
    }
    if guessed > 0 {
        eprintln!(
            "splat: {guessed} frames without a refined pose (`tdash calibrate --poses-only`)"
        );
    }
    if frames.is_empty() {
        bail!("no frames in the window");
    }
    if opts.whole {
        let known = dots.len();
        seeds.extend(
            dots.iter()
                .filter(|d| d.n > 0 && d.at[2] - height(d.at[0], d.at[1]) > SUNK_M)
                .map(|d| {
                    let p = [
                        (d.at[0] - origin.east) as f32,
                        d.at[2] as f32,
                        -(d.at[1] - origin.north) as f32,
                    ];
                    (p, d.sum.map(|c| (c / f64::from(d.n)) as u8))
                }),
        );
        eprintln!("splat: {known} followed points among the starting points");
    }
    write_points(&out.join("points.ply"), &seeds)?;
    let doc = serde_json::json!({
        "ply_file_path": "points.ply",
        "frames": frames,
    });
    fs::write(
        out.join("transforms.json"),
        serde_json::to_vec_pretty(&doc)?,
    )?;
    eprintln!(
        "splat: {} frames, {} starting points, into {}",
        frames.len(),
        seeds.len(),
        out.display()
    );
    Ok(out)
}

fn strip_name(name: &str, s: u32, of: u32) -> String {
    if of > 1 {
        format!("{name}_{s}")
    } else {
        name.to_string()
    }
}

/// Camera-to-world matrix, OpenGL camera axes, in the window's frame, from
/// a place and axes (right, down, forward by column) in east, north, up.
fn gl_pose(p: [f64; 3], a: &[[f64; 3]; 3], o: &Origin) -> [[f64; 4]; 4] {
    // East, north, up to x east, y up, z south.
    let turn = |v: [f64; 3]| [v[0], v[2], -v[1]];
    let col = |j: usize| turn([a[0][j], a[1][j], a[2][j]]);
    let (r, d, f) = (col(0), col(1), col(2));
    let p = turn([p[0] - o.east, p[1] - o.north, p[2]]);
    let mut m = [[0.0; 4]; 4];
    for i in 0..3 {
        m[i] = [r[i], -d[i], -f[i], p[i]];
    }
    m[3][3] = 1.0;
    m
}

fn cam_name(c: Camera) -> &'static str {
    match c {
        Camera::Front => "front",
        Camera::Back => "back",
        Camera::LeftPillar => "left_pillar",
        Camera::RightPillar => "right_pillar",
        Camera::LeftRepeater => "left_repeater",
        Camera::RightRepeater => "right_repeater",
    }
}

/// The file showing `camera` at drive time `t`, and the time into it.
/// One clip's share of a window: read `secs` from `local` seconds into
/// `file`, whose frames start at drive time `t0`.
struct Segment {
    file: PathBuf,
    local: f64,
    secs: f64,
    t0: f64,
}

/// The parts of [from, from + secs) in each clip, in order.
fn segments(drive: &Drive, camera: Camera, from: f64, secs: f64) -> Vec<Segment> {
    let end = from + secs;
    let mut out = Vec::new();
    for (i, set) in drive.clips.iter().enumerate() {
        let next = drive.clips.get(i + 1).map_or(f64::INFINITY, |s| s.offset_s);
        let (a, b) = (from.max(set.offset_s), end.min(next));
        if b - a < 0.05 {
            continue;
        }
        let Some(file) = set.files.iter().find(|f| f.camera == camera) else {
            continue;
        };
        let start = set.file_start_s(file);
        // The file may start a little after the clip; skip its missing part.
        let local = (a - start).max(0.0);
        out.push(Segment {
            file: PathBuf::from(&file.path),
            local,
            secs: b - (start + local),
            t0: start + local,
        });
    }
    out
}

fn read_detections(path: &Path) -> Result<Vec<Placed>> {
    let text = fs::read_to_string(path).with_context(|| format!("{}", path.display()))?;
    Ok(text
        .lines()
        .filter_map(|l| serde_json::from_str::<Placed>(l).ok())
        .collect())
}

/// Car frame (forward, left, up) to the window's world (x east, y up,
/// z south), at `pose`.
fn to_world(v: [f32; 3], pose: &Pose, origin: &Origin, point: bool) -> [f32; 3] {
    let (sh, ch) = pose.heading.sin_cos();
    let (sh, ch) = (sh as f32, ch as f32);
    let e = v[0] * sh - v[1] * ch;
    let n = v[0] * ch + v[1] * sh;
    if point {
        let pe = (pose.east - origin.east) as f32 + e;
        let pn = (pose.north - origin.north) as f32 + n;
        [pe, v[2], -pn]
    } else {
        [e, v[2], -n]
    }
}

/// Camera-to-world matrix, OpenGL camera axes (x right, y up, z back),
/// rows of a 4x4.
fn cam_to_world(cam: &Fitted, pose: &Pose, origin: &Origin) -> [[f32; 4]; 4] {
    let m = cam.mount();
    let [r, d, f] = m.axes();
    let r = to_world([r.x, r.y, r.z], pose, origin, false);
    let d = to_world([d.x, d.y, d.z], pose, origin, false);
    let f = to_world([f.x, f.y, f.z], pose, origin, false);
    let p = to_world(cam.pos, pose, origin, true);
    let up = [-d[0], -d[1], -d[2]];
    let back = [-f[0], -f[1], -f[2]];
    [
        [r[0], up[0], back[0], p[0]],
        [r[1], up[1], back[1], p[1]],
        [r[2], up[2], back[2], p[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// Front image rows below this share of the height show the bonnet.
const BONNET: f64 = 0.91;
/// How far out the road is guessed when training the whole street, metres.
const NEAR_M: f32 = 20.0;
/// Followed points lower than this under the road are mistakes, metres.
const SUNK_M: f64 = -1.5;
/// Followed points are coloured from at most this far, metres.
const SEE_M: f64 = 120.0;
/// What the sky is painted before training. Brush is given the same colour
/// as its background, so the sky needs no splats at all; left in, it trains
/// into grey mist close by (nothing in it says how far away it is).
pub const SKY_PAINT: [u8; 3] = [166, 171, 174];

/// A followed point and the colours it was seen in.
struct Dot {
    at: [f64; 3],
    sum: [f64; 3],
    n: u32,
}

/// Adds this frame's colour to every followed point it shows.
fn colour(
    dots: &mut [Dot],
    rgb: &[u8],
    (w, h): (u32, u32),
    c: &tdash_calib::Calibrated,
    p: [f64; 3],
    a: &[[f64; 3]; 3],
) {
    let z = f64::from(w) / tdash_calib::see::W as f64;
    let cam = c.cam();
    for d in dots.iter_mut().filter(|d| d.n < 3) {
        let v: [f64; 3] = std::array::from_fn(|i| d.at[i] - p[i]);
        let q = tdash_calib::ba::apply_t(a, v);
        let far = q.iter().map(|x| x * x).sum::<f64>().sqrt();
        let Some(uv) = tdash_calib::ba::lens(&cam.p, q) else {
            continue;
        };
        let (x, y) = (uv[0] * z, uv[1] * z);
        if far > SEE_M || x < 1.0 || y < 1.0 || x >= f64::from(w) - 1.0 || y >= f64::from(h) - 1.0 {
            continue;
        }
        let i = ((y as u32 * w + x as u32) * 3) as usize;
        for k in 0..3 {
            d.sum[k] += f64::from(rgb[i + k]);
        }
        d.n += 1;
    }
}

/// Adds starting points seen in one frame: the road where rays meet it,
/// and, without followed points (`whole`), points `SEED_FAR_M` out along
/// rays that do not.
#[allow(clippy::too_many_arguments)]
fn seed(
    seeds: &mut Vec<([f32; 3], [u8; 3])>,
    rgb: &[u8],
    (w, h): (u32, u32),
    focal: f32,
    mount: &tdash_perceive::rig::Mount,
    pose: &Pose,
    origin: &Origin,
    road: Option<&Road>,
    whole: bool,
) {
    let (wf, hf) = (w as f32, h as f32);
    let reach = if whole { NEAR_M } else { SEED_GROUND_M };
    for v in (SEED_STEP / 2..h).step_by(SEED_STEP as usize) {
        for u in (SEED_STEP / 2..w).step_by(SEED_STEP as usize) {
            let i = ((v * w + u) * 3) as usize;
            let colour = [rgb[i], rgb[i + 1], rgb[i + 2]];
            let ray = mount.ray(u as f32, v as f32, wf, hf, focal);
            let p = match mount.ground(u as f32, v as f32, wf, hf, focal) {
                Some(g) if !whole && on_road(g.x, g.y) => continue,
                Some(g) if g.x.hypot(g.y) < reach => [g.x, g.y, 0.0],
                Some(_) => continue,
                // A followed point says where trees and buildings stand. A
                // guess there starts a wall of fog that training fits each
                // picture with and never gets rid of.
                None if whole => continue,
                // Above the horizon: low down it is trees and buildings;
                // higher up mostly sky, which is not trained.
                None if ray.z < 0.18 => {
                    let p = mount.pos + ray * SEED_FAR_M;
                    [p.x, p.y, p.z]
                }
                None => continue,
            };
            let mut at = to_world(p, pose, origin, true);
            at[1] += origin.height(road, at) as f32;
            seeds.push((at, colour));
        }
    }
}

/// The road corridor around the car, car frame (x ahead, y left), metres:
/// the photo atlas draws it, and `clean` drops splats this low anyway, so
/// training there only grows splats that are thrown away.
const ROAD_HALF_M: f32 = 7.0;
const ROAD_REACH_M: f32 = 30.0;

fn on_road(x: f32, y: f32) -> bool {
    y.abs() < ROAD_HALF_M && x.abs() < ROAD_REACH_M
}

/// Pixels of one camera whose ray meets the ground inside the corridor
/// (the same for every frame: it only depends on the mount).
fn road_pixels(mount: &tdash_perceive::rig::Mount, (w, h): (u32, u32), focal: f32) -> Vec<bool> {
    let (wf, hf) = (w as f32, h as f32);
    let mut out = Vec::with_capacity((w * h) as usize);
    for v in 0..h {
        for u in 0..w {
            out.push(
                mount
                    .ground(u as f32, v as f32, wf, hf, focal)
                    .is_some_and(|g| on_road(g.x, g.y)),
            );
        }
    }
    out
}

/// Mask for one frame: 0 where training should ignore the image.
fn mask_for(
    dets: &[Placed],
    cam: &Fitted,
    t: f64,
    k: f32,
    (w, h): (u32, u32),
    still: &[bool],
    sw: u32,
) -> Vec<u8> {
    let mut mask = vec![255u8; (w * h) as usize];
    for v in 0..h {
        for u in 0..w {
            let s = ((v / 8).min(still.len() as u32 / sw - 1) * sw + (u / 8).min(sw - 1)) as usize;
            if still.get(s).copied().unwrap_or(false) {
                mask[(v * w + u) as usize] = 0;
            }
        }
    }
    for d in dets {
        if d.camera != cam.camera || (d.t_s - t).abs() > 0.11 || d.class.is_prop() {
            continue;
        }
        let [x0, y0, x1, y1] = d.bbox.map(|c| c * k);
        let (gw, gh) = ((x1 - x0) * GROW, (y1 - y0) * GROW);
        let u0 = (x0 - gw).max(0.0) as u32;
        let u1 = ((x1 + gw).min(w as f32 - 1.0)) as u32;
        let v0 = (y0 - gh).max(0.0) as u32;
        let v1 = ((y1 + gh).min(h as f32 - 1.0)) as u32;
        for v in v0..=v1 {
            for u in u0..=u1 {
                mask[(v * w + u) as usize] = 0;
            }
        }
    }
    mask
}

/// The open sky: everything smooth and fairly bright that can be reached
/// from the image's top or sides above the horizon. Edges stop it, so a
/// grey pole or a white wall against a grey sky stays.
fn open_sky(rgb: &[u8], rise: &[f32], w: usize) -> Vec<bool> {
    let luma: Vec<f32> = rgb
        .as_chunks::<3>()
        .0
        .iter()
        .map(|p| (f32::from(p[0]) + 2.0 * f32::from(p[1]) + f32::from(p[2])) / 4.0)
        .collect();
    let h = luma.len() / w;
    let may = |i: usize| -> bool {
        if rise[i] < SKY_MIN_RISE || luma[i] < 85.0 {
            return false;
        }
        let p = &rgb[i * 3..i * 3 + 3];
        // Leaves and signs are coloured; the tint makes the sky greenish.
        let (lo, hi) = (p.iter().min().copied(), p.iter().max().copied());
        if hi.unwrap_or(0) - lo.unwrap_or(0) > 60 {
            return false;
        }
        let (x, y) = (i % w, i / w);
        let (l, r) = (x.saturating_sub(2), (x + 2).min(w - 1));
        let (t, b) = (y.saturating_sub(2), (y + 2).min(h - 1));
        (luma[y * w + l] - luma[y * w + r]).abs() < 11.0
            && (luma[t * w + x] - luma[b * w + x]).abs() < 11.0
    };
    let mut sky = vec![false; luma.len()];
    let mut todo: Vec<usize> = (0..w)
        .chain((0..h).flat_map(|y| [y * w, y * w + w - 1]))
        .collect();
    while let Some(i) = todo.pop() {
        if sky[i] || !may(i) {
            continue;
        }
        sky[i] = true;
        let (x, y) = (i % w, i / w);
        if x > 0 {
            todo.push(i - 1);
        }
        if x + 1 < w {
            todo.push(i + 1);
        }
        if y > 0 {
            todo.push(i - w);
        }
        if y + 1 < h {
            todo.push(i + w);
        }
    }
    // The edge test stops two pixels short of everything: take those back
    // where they are as bright as the sky beside them.
    for _ in 0..3 {
        let was = sky.clone();
        for i in w..luma.len() - w {
            if was[i] || rise[i] < SKY_MIN_RISE {
                continue;
            }
            let near = [i - 1, i + 1, i - w, i + w];
            if let Some(&j) = near.iter().find(|&&j| was[j])
                && (luma[i] - luma[j]).abs() < 9.0
                && luma[i] > 85.0
            {
                sky[i] = true;
            }
        }
    }
    sky
}

/// A camera's own tint, from the sky: overcast, it is grey, so what it is
/// tinted with is the camera's.
#[derive(Default)]
pub(crate) struct White {
    gain: Option<[f32; 3]>,
    /// How much of the picture the sky it came from filled, 0 to 1.
    share: f32,
}

/// Less sky than this, and it may be leaves with light behind them.
const WHITE_SHARE: f32 = 0.06;
/// A picture with this much sky settles the tint.
const WHITE_SETTLED: f32 = 0.2;

impl White {
    pub(crate) fn settled(&self) -> bool {
        self.share >= WHITE_SETTLED
    }

    pub(crate) fn gain(&self) -> Option<[f32; 3]> {
        self.gain
    }

    /// Learns from one picture, if it shows clearly more sky than the last
    /// one learned from.
    pub(crate) fn learn(&mut self, rgb: &[u8], sky: &[bool]) {
        if self.settled() {
            return;
        }
        let (mut sum, mut n) = ([0.0f64; 3], 0usize);
        for (p, _) in rgb.as_chunks::<3>().0.iter().zip(sky).filter(|(_, o)| **o) {
            for k in 0..3 {
                sum[k] += f64::from(p[k]);
            }
            n += 1;
        }
        let share = n as f32 / sky.len().max(1) as f32;
        if share < WHITE_SHARE.max(1.5 * self.share) {
            return;
        }
        self.share = share;
        self.gain = Some(grey_gain(sum.map(|s| (s / n as f64) as f32)));
    }
}

/// Gain per channel that turns colour `m` grey.
fn grey_gain(m: [f32; 3]) -> [f32; 3] {
    let luma = (m[0] + 2.0 * m[1] + m[2]) / 4.0;
    m.map(|c| (luma / c).clamp(0.7, 1.4))
}

/// Sky pixels: above the horizon, bright and nearly grey (overcast or
/// clear-day haze; a blue sky would need a hue test too).
fn sky(rgb: &[u8], rise: &[f32]) -> Vec<bool> {
    rgb.as_chunks::<3>()
        .0
        .iter()
        .zip(rise)
        .map(|(p, &r)| {
            let [r8, g8, b8] = p.map(f32::from);
            let luma = (r8 + 2.0 * g8 + b8) / 4.0;
            let chroma = r8.max(g8).max(b8) - r8.min(g8).min(b8);
            r > SKY_MIN_RISE && luma > SKY_MIN_LUMA && chroma < SKY_MAX_CHROMA
        })
        .collect()
}

/// Grey image shrunk by `f`.
fn shrink(rgb: &[u8], w: u32, h: u32, f: u32) -> Vec<u8> {
    let (sw, sh) = (w / f, h / f);
    let mut out = Vec::with_capacity((sw * sh) as usize);
    for y in 0..sh {
        for x in 0..sw {
            let i = (((y * f + f / 2) * w + x * f + f / 2) * 3) as usize;
            let g = (u16::from(rgb[i]) + u16::from(rgb[i + 1]) * 2 + u16::from(rgb[i + 2])) / 4;
            out.push(g as u8);
        }
    }
    out
}

/// Our own car and the lens border, seen by the side and rear cameras:
/// dark pixels that barely change through the window, and the strip of
/// flank at the repeaters' inner edge.
fn still_pixels(small: &[Vec<u8>], sw: u32, sh: u32, camera: Camera) -> Vec<bool> {
    let n = small.len().max(1) as f32;
    let flank = (FLANK * sw as f32).ceil() as u32;
    (0..(sw * sh) as usize)
        .map(|i| {
            let x = i as u32 % sw;
            match camera {
                Camera::LeftRepeater if x < flank => return true,
                Camera::RightRepeater if x >= sw - flank => return true,
                _ => {}
            }
            if small.len() < 5 {
                return false;
            }
            let mean = small.iter().map(|f| f32::from(f[i])).sum::<f32>() / n;
            if mean > STILL_DARK {
                return false;
            }
            let var = small
                .iter()
                .map(|f| (f32::from(f[i]) - mean).powi(2))
                .sum::<f32>()
                / n;
            var.sqrt() < STILL_STD
        })
        .collect()
}

fn write_png(path: &Path, w: u32, h: u32, colour: png::ColorType, data: &[u8]) -> Result<()> {
    let mut enc = png::Encoder::new(BufWriter::new(File::create(path)?), w, h);
    enc.set_color(colour);
    enc.set_depth(png::BitDepth::Eight);
    enc.set_compression(png::Compression::Fast);
    enc.write_header()?.write_image_data(data)?;
    Ok(())
}

fn write_points(path: &Path, pts: &[([f32; 3], [u8; 3])]) -> Result<()> {
    let mut f = BufWriter::new(File::create(path)?);
    write!(
        f,
        "ply\nformat binary_little_endian 1.0\nelement vertex {}\n\
         property float x\nproperty float y\nproperty float z\n\
         property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n",
        pts.len()
    )?;
    for (p, c) in pts {
        for v in p {
            f.write_all(&v.to_le_bytes())?;
        }
        f.write_all(c)?;
    }
    f.flush()?;
    Ok(())
}

/// What `clean` keeps of a trained splat.
pub struct CleanOptions {
    /// Drop splats fainter than this (0-1).
    pub min_opacity: f32,
    /// Drop splats wider than this along any axis, metres (fog).
    pub max_scale: f32,
    /// Drop splats closer than this to our path and above `corridor_top`:
    /// floaters over our own road, where no camera looked from.
    pub corridor: f32,
    pub corridor_top: f32,
    /// Above this, solid splats over our road stay (signal arms), metres.
    pub hang: f32,
    /// Drop splats further than this from our path, metres.
    pub max_dist: f32,
    /// Drop splats lower than this within `road` metres of our path: the
    /// camera road texture shows the road better than splats seen only at
    /// grazing angles. Verges and kerbs further out stay.
    pub min_height: f32,
    pub road: f32,
    /// Drop streaks: longest axis over this many times the middle one
    /// (motion blur in the side cameras) and longer than 0.5 m.
    pub max_stretch: f32,
}

impl Default for CleanOptions {
    fn default() -> CleanOptions {
        CleanOptions {
            min_opacity: 0.08,
            max_scale: 3.0,
            corridor: 6.0,
            // No gap above `min_height`: what is left there hovers as specks.
            corridor_top: 0.3,
            hang: 4.2,
            max_dist: 120.0,
            min_height: 0.3,
            road: 14.0,
            max_stretch: 8.0,
        }
    }
}

/// Nothing this low is kept past a wall, metres.
const PAST_WALL_M: f32 = 2.5;
/// Nor this low on the road across the median, where the ground shows none
/// ([`across`]); the side of the cells in which that is kept, metres.
const ACROSS_TOP_M: f32 = 2.0;
const ACROSS_CELL_M: f64 = 0.5;

/// Filters a trained splat (Brush's PLY, all-float properties) and brings it
/// down to the flat road the rest of the scene stands on, into the
/// window's `splat.ply` and returns (kept, total).
pub fn clean(
    window: &Path,
    input: &Path,
    track: &Track,
    poses: Option<&tdash_calib::Poses>,
    walls: &[walls::Wall],
    across: &across::Across,
    opts: &CleanOptions,
) -> Result<(usize, usize)> {
    let past = ground::Past::of(walls.iter(), &[]);
    let road_across = across.cells(ACROSS_CELL_M);
    let origin: Origin = serde_json::from_slice(&fs::read(window.join(ORIGIN_FILE))?)?;
    let road = poses
        .and_then(|p| p.window(origin.from + origin.secs / 2.0))
        .map(|w| Road::new(track, w));
    if road.is_none() {
        eprintln!("splat: no solved motion here, the road is taken as flat");
    }
    let bytes = fs::read(input).with_context(|| format!("{}", input.display()))?;
    let end = b"end_header\n";
    let head_len = bytes
        .windows(end.len())
        .position(|w| w == end)
        .context("no PLY header")?
        + end.len();
    let header = std::str::from_utf8(&bytes[..head_len])?;
    let mut props = Vec::new();
    let mut count = 0usize;
    for line in header.lines() {
        let words: Vec<&str> = line.split_whitespace().collect();
        match words.as_slice() {
            ["element", "vertex", n] => count = n.parse()?,
            ["property", "float", name] => props.push(name.to_string()),
            ["property", ..] => bail!("only float properties are handled: {line}"),
            _ => {}
        }
    }
    let ix = |name: &str| {
        props
            .iter()
            .position(|p| p == name)
            .context(name.to_string())
    };
    let (x, y, z, op) = (ix("x")?, ix("y")?, ix("z")?, ix("opacity")?);
    let dc = [ix("f_dc_0")?, ix("f_dc_1")?, ix("f_dc_2")?];
    let scales = [ix("scale_0")?, ix("scale_1")?, ix("scale_2")?];
    let stride = props.len() * 4;
    let body = &bytes[head_len..];
    if body.len() < count * stride {
        bail!("PLY body is short");
    }
    // Our path through the window, every 2 m, in the window's frame.
    let mut path: Vec<[f32; 2]> = Vec::new();
    let mut t = origin.from;
    while t <= origin.from + origin.secs {
        let p = track.at(t);
        let q = [
            (p.east - origin.east) as f32,
            -((p.north - origin.north) as f32),
        ];
        if path
            .last()
            .is_none_or(|l| (l[0] - q[0]).hypot(l[1] - q[1]) >= 2.0)
        {
            path.push(q);
        }
        t += 0.05;
    }
    let f =
        |s: &[u8], k: usize| f32::from_le_bytes(s[k * 4..k * 4 + 4].try_into().expect("4 bytes"));
    let mut out = Vec::with_capacity(body.len());
    let mut kept = 0usize;
    for s in body[..count * stride].chunks_exact(stride) {
        let opacity = 1.0 / (1.0 + (-f(s, op)).exp());
        if opacity < opts.min_opacity {
            continue;
        }
        let (px, py, pz) = (f(s, x), f(s, y), f(s, z));
        let py = py - origin.height(road.as_ref(), [px, py, pz]) as f32;
        let d = path
            .iter()
            .map(|q| (q[0] - px).hypot(q[1] - pz))
            .fold(f32::INFINITY, f32::min);
        let mut sc = scales.map(|k| f(s, k).exp());
        // Far off, one splat may stand for a lot of wall or tree.
        if sc.iter().any(|&v| v > opts.max_scale.max(d * 0.06)) {
            continue;
        }
        sc.sort_by(f32::total_cmp);
        if sc[2] > 0.5 && sc[2] > opts.max_stretch * sc[1] {
            continue;
        }
        if !(-1.0..30.0).contains(&py) {
            continue;
        }
        // What the sky was painted bleeds into the edges of trees.
        if py > 2.0 && opacity < 0.9 {
            let sky = (0..3).all(|k| {
                let c = 0.5 + 0.282_094_8 * f(s, dc[k]);
                (c - f32::from(SKY_PAINT[k]) / 255.0).abs() < 0.06
            });
            if sky {
                continue;
            }
        }
        // Past a bridge's side wall: what the cameras saw over its top, far
        // below, floats where it was never seen from two places.
        let low = py < PAST_WALL_M;
        if low && past.at(origin.east + f64::from(px), origin.north - f64::from(pz)) {
            continue;
        }
        // On the road across the median, as on our own.
        if py < ACROSS_TOP_M {
            let cell = |v: f64| (v / ACROSS_CELL_M).floor() as i32;
            let at = (
                cell(origin.east + f64::from(px)),
                cell(origin.north - f64::from(pz)),
            );
            if road_across.contains(&at) {
                continue;
            }
        }
        if d < opts.road && py < opts.min_height {
            continue;
        }
        // Over our own road only what hangs there stays: signal arms, wires.
        let hangs = py > opts.hang && opacity > 0.5;
        if d > opts.max_dist || (d < opts.corridor && py > opts.corridor_top && !hangs) {
            continue;
        }
        let row = out.len();
        out.extend_from_slice(s);
        out[row + y * 4..row + y * 4 + 4].copy_from_slice(&py.to_le_bytes());
        kept += 1;
    }
    let header = header.replace(
        &format!("element vertex {count}\n"),
        &format!("element vertex {kept}\n"),
    );
    let done = window.join("splat.ply");
    save::shrunk("splats", kept, vertices(&done))?;
    let mut file = save::Part::new(&done)?;
    file.write_all(header.as_bytes())?;
    file.write_all(&out)?;
    file.keep()?;
    Ok((kept, count))
}

/// How many splats a PLY says it holds, if it is whole.
pub fn vertices(ply: &Path) -> Option<usize> {
    let mut file = BufReader::new(File::open(ply).ok()?);
    let (mut count, mut props, mut head) = (None, 0, 0);
    loop {
        let mut line = String::new();
        let n = file.read_line(&mut line).ok()?;
        head += n as u64;
        match line.split_whitespace().collect::<Vec<_>>().as_slice() {
            ["element", "vertex", n] => count = n.parse::<usize>().ok(),
            ["property", ..] => props += 4,
            ["end_header"] => break,
            _ if n == 0 => return None,
            _ => {}
        }
    }
    let count = count?;
    let size = fs::metadata(ply).ok()?.len();
    (size >= head + (count * props) as u64).then_some(count)
}

/// How closely a trained splat matches the views kept back from training
/// (Brush's `--eval-save-to-disk` folder against the window's own images,
/// unmasked pixels only): mean PSNR per camera, dB.
pub fn score(window: &Path, eval: &Path) -> Result<Vec<(String, f64, usize)>> {
    let mut by: std::collections::BTreeMap<String, (f64, usize)> = Default::default();
    let mut todo = vec![eval.to_path_buf()];
    while let Some(dir) = todo.pop() {
        for e in fs::read_dir(&dir)?.flatten() {
            let path = e.path();
            if path.is_dir() {
                todo.push(path);
                continue;
            }
            let Some(name) = path.file_name().and_then(|n| n.to_str()) else {
                continue;
            };
            let (real, mask) = (
                window.join("images").join(name),
                window.join("masks").join(name),
            );
            if !real.is_file() || path.extension().is_none_or(|x| x != "png") {
                continue;
            }
            let a = read_png(&path)?;
            // Trained at a lower resolution: compare at that one.
            let (b, m) = (read_png(&real)?.shrunk(a.w), read_png(&mask)?.shrunk(a.w));
            let (mut sum, mut n) = (0.0f64, 0usize);
            for ((x, y), k) in a.pixels().zip(b.pixels()).zip(m.pixels()) {
                // The painted sky is Brush's background, which its eval
                // renders leave black.
                let sky = (0..3).all(|c| y[c].abs_diff(SKY_PAINT[c]) <= 2);
                if k[0] > 127 && !sky {
                    for c in 0..3 {
                        sum += (f64::from(x[c]) - f64::from(y[c])).powi(2);
                    }
                    n += 3;
                }
            }
            if n < 3000 {
                continue;
            }
            let psnr = 10.0 * (255.0f64 * 255.0 / (sum / n as f64).max(1e-6)).log10();
            let cam = name.split("_0").next().unwrap_or(name).to_string();
            let s = by.entry(cam).or_default();
            *s = (s.0 + psnr, s.1 + 1);
        }
    }
    Ok(by
        .into_iter()
        .map(|(c, (s, n))| (c, s / n as f64, n))
        .collect())
}

/// An 8-bit picture, `c` channels a pixel.
struct Png {
    px: Vec<u8>,
    w: usize,
    h: usize,
    c: usize,
}

impl Png {
    fn pixels(&self) -> std::slice::Chunks<'_, u8> {
        self.px.chunks(self.c)
    }

    /// At width `w`, when ours is a whole number of times that, by the mean
    /// of each block of pixels.
    fn shrunk(self, w: usize) -> Png {
        let f = self.w / w.max(1);
        if f < 2 {
            return self;
        }
        let h = self.h / f;
        let mut px = Vec::with_capacity(w * h * self.c);
        for y in 0..h {
            for x in 0..w {
                for c in 0..self.c {
                    let sum: usize = (0..f * f)
                        .map(|k| {
                            let at = (y * f + k / f) * self.w + x * f + k % f;
                            usize::from(self.px[at * self.c + c])
                        })
                        .sum();
                    px.push((sum / (f * f)) as u8);
                }
            }
        }
        Png {
            px,
            w,
            h,
            c: self.c,
        }
    }
}

fn read_png(path: &Path) -> Result<Png> {
    let mut r = png::Decoder::new(BufReader::new(
        File::open(path).with_context(|| format!("{}", path.display()))?,
    ))
    .read_info()?;
    let mut buf = vec![0; r.output_buffer_size().context("image too large")?];
    let info = r.next_frame(&mut buf)?;
    buf.truncate(info.buffer_size());
    Ok(Png {
        px: buf,
        w: info.width as usize,
        h: info.height as usize,
        c: info.color_type.samples(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use tdash_perceive::rig::hw4;

    /// On a hill 4 m up, what stands on the road stays, as high above the
    /// flat road as it stood above the hill; the road itself goes.
    #[test]
    fn a_sliver_of_sky_does_not_set_the_cameras_tint() {
        let rgb: Vec<u8> = [140, 150, 90].repeat(100);
        let mut white = White::default();
        white.learn(&rgb, &(0..100).map(|i| i < 4).collect::<Vec<_>>());
        assert!(white.gain().is_none());
        let sky: Vec<u8> = [150, 160, 150].repeat(100);
        white.learn(&sky, &(0..100).map(|i| i < 30).collect::<Vec<_>>());
        let g = white.gain().unwrap();
        assert!(g[0] > 1.0 && g[1] < 1.0 && white.settled());
        white.learn(&rgb, &[true; 100]);
        assert_eq!(white.gain(), Some(g));
    }

    #[test]
    fn cleaning_brings_a_hill_down() {
        let dir = std::env::temp_dir().join(format!("tdash-hill-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let origin = Origin {
            east: 100.0,
            north: 50.0,
            from: 0.0,
            secs: 10.0,
        };
        fs::write(dir.join(ORIGIN_FILE), serde_json::to_vec(&origin).unwrap()).unwrap();
        let track = Track {
            poses: (0..=110)
                .map(|i| Pose {
                    t_s: f64::from(i) * 0.1,
                    east: 100.0,
                    north: 50.0 + f64::from(i),
                    heading: 0.0,
                })
                .collect(),
            gps: false,
        };
        let poses = tdash_calib::Poses {
            windows: vec![tdash_calib::PoseWindow {
                from: -0.1,
                secs: 10.0,
                step: 0.1,
                knots: vec![[0.0, 0.0, 4.0, 0.0, 0.0, 0.0]; 103],
                points: Vec::new(),
                clocks: Default::default(),
            }],
        };
        let names = [
            "x", "y", "z", "opacity", "f_dc_0", "f_dc_1", "f_dc_2", "scale_0", "scale_1", "scale_2",
        ];
        let mut ply = String::from("ply\nformat binary_little_endian 1.0\nelement vertex 2\n");
        names
            .iter()
            .for_each(|n| ply += &format!("property float {n}\n"));
        let mut ply = (ply + "end_header\n").into_bytes();
        for height in [4.05f32, 5.0] {
            for v in [10.0, height, -20.0, 5.0, 0.0, 0.0, 0.0, -3.0, -3.0, -3.0] {
                ply.extend((v as f32).to_le_bytes());
            }
        }
        fs::write(dir.join("raw.ply"), ply).unwrap();
        let opts = CleanOptions::default();
        let got = clean(
            &dir,
            &dir.join("raw.ply"),
            &track,
            Some(&poses),
            &[],
            &across::Across::default(),
            &opts,
        )
        .unwrap();
        let out = fs::read(dir.join("splat.ply")).unwrap();
        let _ = fs::remove_dir_all(&dir);
        assert_eq!(got, (1, 2));
        let row = &out[out.len() - names.len() * 4..];
        let up = f32::from_le_bytes(row[4..8].try_into().unwrap());
        assert!((up - 1.0).abs() < 1e-3, "{up}");
    }

    #[test]
    fn front_camera_looks_along_the_heading() {
        let front = tdash_core::camera::FrontCalib::for_aspect(2896.0 / 1876.0);
        let m = hw4(Camera::Front, &front);
        let cam = Fitted {
            camera: Camera::Front,
            pos: [m.pos.x, m.pos.y, m.pos.z],
            yaw: 0.0,
            pitch: 0.0,
            roll: 0.0,
            hfov: m.hfov,
            focal: 1000.0,
            width: 2896.0,
            height: 1876.0,
            lens: Default::default(),
        };
        let origin = Origin {
            east: 0.0,
            north: 0.0,
            from: 0.0,
            secs: 1.0,
        };
        // Heading east (90 deg): the camera looks along +x, so its back
        // axis (third column) points to -x; up is +y.
        let pose = Pose {
            t_s: 0.0,
            east: 0.0,
            north: 0.0,
            heading: std::f64::consts::FRAC_PI_2,
        };
        let c = cam_to_world(&cam, &pose, &origin);
        assert!((c[0][2] + 1.0).abs() < 1e-4, "{c:?}");
        assert!((c[1][1] - 1.0).abs() < 1e-4, "{c:?}");
        // The camera sits ahead of the car's middle, so east of it.
        assert!((c[0][3] - m.pos.x).abs() < 1e-4, "{c:?}");
        assert!((c[1][3] - m.pos.z).abs() < 1e-4, "{c:?}");
    }
}
