//! Training pairs for our own picture model (`docs/decisions/0006`): what a
//! real camera saw, straightened to an ordinary lens, and where the viewer
//! has to stand to draw the same view (`tdash-viewer --eyes`).
//!
//! The drawn scene is flat (`docs/decisions/0004`), so each camera is
//! brought down to it: its height over the road, and its axes turned so the
//! road's slope is gone. Every frame gets its own heading, tilt and opening
//! angle within what its lens saw, so the model does not learn six views.

use crate::{BONNET, White, cam_name, open_sky, segments, shrink, still_pixels, write_png};
use anyhow::{Context, Result, bail};
use serde::Serialize;
use std::fs;
use std::io::{BufReader, Read};
use std::path::Path;
use std::process::{Command, Stdio};
use tdash_calib::{ba, road::Road, see};
use tdash_core::track::Track;
use tdash_core::{Camera, Drive};

pub struct Options {
    pub from: f64,
    pub secs: f64,
    /// Frames per second, per camera.
    pub rate: f64,
}

/// Where the viewer stands for one picture, in its world (x east, y up, z
/// south).
#[derive(Serialize)]
struct Eye {
    name: String,
    /// Drive time, seconds.
    t: f64,
    at: [f64; 3],
    ahead: [f64; 3],
    /// Opening angle, top to bottom, radians.
    fov: f64,
}

const W: u32 = 1024;
const H: u32 = 576;
/// The lens's own size, pixels (`tdash calibrate`'s).
const LW: u32 = see::W as u32;
const LH: u32 = see::H as u32;
/// Opening angle left to right, at most: the chase camera's.
const WIDEST: f64 = 1.28;
/// How far the view is turned from where the camera points, at most, and
/// how far down it tilts, radians.
const TURN: f64 = 0.3;
const TILT: [f64; 2] = [-0.35, 0.08];
/// A stretch of road this long tells its slope, metres.
const SLOPE_M: f64 = 12.0;
/// Frames closer together than this along the path are left out unless
/// this long has passed: others move while we wait.
const STEP_M: f64 = 1.0;
const WAIT_S: f64 = 1.5;

/// A small random number generator: the same pictures every run.
struct Dice(u64);

impl Dice {
    /// 0 to 1.
    fn roll(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn between(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.roll()
    }
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn unit(v: [f64; 3]) -> [f64; 3] {
    let n = v.iter().map(|x| x * x).sum::<f64>().sqrt().max(1e-9);
    v.map(|x| x / n)
}

/// A straight picture's axes (right, down, forward by column): level.
fn view(azimuth: f64, tilt: f64) -> ba::M3 {
    let f = [
        azimuth.sin() * tilt.cos(),
        azimuth.cos() * tilt.cos(),
        tilt.sin(),
    ];
    let r = unit(cross(f, [0.0, 0.0, 1.0]));
    let d = cross(f, r);
    std::array::from_fn(|i| [r[i], d[i], f[i]])
}

/// Turns the road's slope at a spot level.
fn level(road: &Road, at: [f64; 3], ahead: [f64; 2]) -> ba::M3 {
    let h = |k: f64, s: f64| {
        road.height(
            at[0] + ahead[0] * k + ahead[1] * s,
            at[1] + ahead[1] * k - ahead[0] * s,
        )
    };
    let up = (h(SLOPE_M, 0.0) - h(-SLOPE_M / 3.0, 0.0)) / (SLOPE_M * 4.0 / 3.0);
    let aside = (h(0.0, 3.0) - h(0.0, -3.0)) / 6.0;
    // The road's normal, and the turn that stands it upright.
    let n = unit([
        -(up * ahead[0] + aside * ahead[1]),
        -(up * ahead[1] - aside * ahead[0]),
        1.0,
    ]);
    let axis = cross(n, [0.0, 0.0, 1.0]);
    ba::rot(axis)
}

/// Writes `<out>/real/<name>.png`, `<out>/mask/<name>.png` (white where the
/// camera saw the street) and `<out>/eyes.json`; returns how many.
pub fn run(
    drive_dir: &Path,
    drive: &Drive,
    track: &Track,
    opts: &Options,
    out: &Path,
) -> Result<usize> {
    let Some((cams, poses)) = tdash_calib::load(drive_dir) else {
        bail!("cameras not calibrated (`tdash calibrate`)");
    };
    let roads: Vec<Road> = poses.windows.iter().map(|w| Road::new(track, w)).collect();
    for dir in ["real", "mask"] {
        fs::create_dir_all(out.join(dir))?;
    }
    let mut eyes: Vec<Eye> = Vec::new();
    for cam in &cams {
        let mut dice = Dice(0x9e37_79b9 ^ (opts.from as u64 + 1) << 8 ^ cam.camera as u64);
        let lens = cam.cam();
        // How far above the horizon each pixel of the lens looks.
        let rise: Vec<f32> = (0..LH)
            .flat_map(|v| (0..LW).map(move |u| [f64::from(u), f64::from(v)]))
            .map(|uv| ba::apply(&cam.axes, see::unlens(&lens.p, uv))[2] as f32)
            .collect();
        let mut rgb = vec![0u8; (LW * LH * 3) as usize];
        let mut white = White::default();
        let mut small = Vec::new();
        let mut shots: Vec<(String, Vec<Option<[f32; 2]>>)> = Vec::new();
        let mut last: Option<(f64, f64, f64)> = None;
        for seg in &segments(drive, cam.camera, opts.from, opts.secs) {
            let mut child = Command::new("ffmpeg")
                .args(["-nostdin", "-v", "error", "-ss"])
                .arg(format!("{:.3}", seg.local))
                .arg("-i")
                .arg(&seg.file)
                .args(["-t", &format!("{:.3}", seg.secs), "-vf"])
                .arg(format!(
                    "{},scale={LW}:{LH}",
                    tdash_core::video::fps_filter(opts.rate)
                ))
                .args(["-pix_fmt", "rgb24", "-f", "rawvideo", "-"])
                .stdout(Stdio::piped())
                .spawn()
                .context("running ffmpeg")?;
            let mut pipe = BufReader::new(child.stdout.take().expect("piped"));
            let mut k = 0usize;
            while pipe.read_exact(&mut rgb).is_ok() {
                let t = seg.t0 + k as f64 / opts.rate;
                k += 1;
                small.push(shrink(&rgb, LW, LH, 8));
                let here = track.at(t);
                if last.is_some_and(|(e, n, s)| {
                    (here.east - e).hypot(here.north - n) < STEP_M && t - s < WAIT_S
                }) {
                    continue;
                }
                let Some(w) = poses.index(t) else { continue };
                last = Some((here.east, here.north, t));
                white.learn(&rgb, &open_sky(&rgb, &rise, LW as usize));
                let gain = white.gain().unwrap_or([1.0; 3]);
                let window = &poses.windows[w];
                let (at, axes) = cam.at(track, Some(window), t, 0.5);
                let ahead = unit([axes[0][2], axes[1][2], 0.0]);
                let flat = ba::mul(&level(&roads[w], at, [ahead[0], ahead[1]]), &axes);
                let Some((view, fov)) = look(&mut dice, &lens.p, &flat, cam.camera) else {
                    continue;
                };
                // Each pixel's place in the lens.
                let z = f64::from(W) / 2.0 / (fov / 2.0).tan();
                let spots: Vec<Option<[f32; 2]>> = (0..W * H)
                    .map(|i| {
                        let d = [
                            f64::from(i % W) + 0.5 - f64::from(W) / 2.0,
                            f64::from(i / W) + 0.5 - f64::from(H) / 2.0,
                            z,
                        ];
                        saw(&lens.p, &flat, &view, d, cam.camera).map(|p| p.map(|x| x as f32))
                    })
                    .collect();
                let mut pic = vec![0u8; (W * H * 3) as usize];
                for (p, s) in pic.as_chunks_mut::<3>().0.iter_mut().zip(&spots) {
                    if let Some(s) = s {
                        *p = sample(&rgb, *s, gain);
                    }
                }
                let name = format!("{}-{t:07.3}", cam_name(cam.camera));
                write_png(
                    &out.join("real").join(format!("{name}.png")),
                    W,
                    H,
                    png::ColorType::Rgb,
                    &pic,
                )?;
                let clock = window.clocks.get(&cam.camera).copied().unwrap_or(cam.clock);
                let turn = |v: [f64; 3]| [v[0], v[2], -v[1]];
                eyes.push(Eye {
                    name: name.clone(),
                    t: t + clock,
                    at: turn([at[0], at[1], at[2] - roads[w].height(at[0], at[1])]),
                    ahead: turn([view[0][2], view[1][2], view[2][2]]),
                    fov: 2.0 * ((fov / 2.0).tan() * f64::from(H) / f64::from(W)).atan(),
                });
                shots.push((name, spots));
            }
            let _ = child.wait();
        }
        let (sw, sh) = (LW / 8, LH / 8);
        let still = if cam.camera == Camera::Front {
            vec![false; (sw * sh) as usize]
        } else {
            still_pixels(&small, sw, sh, cam.camera)
        };
        for (name, spots) in &shots {
            let mask: Vec<u8> = spots
                .iter()
                .map(|s| {
                    let own = s.is_none_or(|[x, y]| {
                        let (x, y) = ((x as u32 / 8).min(sw - 1), (y as u32 / 8).min(sh - 1));
                        still[(y * sw + x) as usize]
                    });
                    if own { 0 } else { 255 }
                })
                .collect();
            write_png(
                &out.join("mask").join(format!("{name}.png")),
                W,
                H,
                png::ColorType::Grayscale,
                &mask,
            )?;
        }
        eprintln!("pairs: {:?} {} pictures", cam.camera, shots.len());
    }
    // In the order of the drive: the viewer loads the street as it goes.
    eyes.sort_by(|a, b| a.t.total_cmp(&b.t));
    fs::write(out.join("eyes.json"), serde_json::to_vec_pretty(&eyes)?)?;
    Ok(eyes.len())
}

/// Where in the lens the direction `d` of a straight picture is, if there.
fn saw(
    p: &[f64; ba::C],
    cam: &ba::M3,
    view: &ba::M3,
    d: [f64; 3],
    camera: Camera,
) -> Option<[f64; 2]> {
    let c = ba::apply_t(cam, ba::apply(view, d));
    let [x, y] = ba::lens(p, c)?;
    let low = f64::from(LH) * if camera == Camera::Front { BONNET } else { 1.0 };
    (x >= 1.0 && y >= 1.0 && x < f64::from(LW) - 2.0 && y < low - 2.0).then_some([x, y])
}

/// A view the lens saw nearly all of: its axes, and how wide it opens.
fn look(dice: &mut Dice, p: &[f64; ba::C], cam: &ba::M3, camera: Camera) -> Option<(ba::M3, f64)> {
    let centre = cam[0][2].atan2(cam[1][2]);
    let widest = (f64::from(LW) / p[6]).min(WIDEST);
    (0..60).find_map(|_| {
        let fov = dice.between(0.62, 1.0) * widest;
        let v = view(
            centre + dice.between(-TURN, TURN),
            dice.between(TILT[0], TILT[1]),
        );
        let z = 0.5 / (fov / 2.0).tan();
        let tall = f64::from(H) / f64::from(W);
        let missed = (0..17 * 10)
            .filter(|i| {
                let d = [
                    f64::from(i % 17) / 16.0 - 0.5,
                    (f64::from(i / 17) / 9.0 - 0.5) * tall,
                    z,
                ];
                saw(p, cam, &v, d, camera).is_none()
            })
            .count();
        (missed <= 5).then_some((v, fov))
    })
}

fn sample(rgb: &[u8], [x, y]: [f32; 2], gain: [f32; 3]) -> [u8; 3] {
    let (i, j) = (x as usize, y as usize);
    let (a, b) = (x.fract(), y.fract());
    std::array::from_fn(|c| {
        let at = |i: usize, j: usize| f32::from(rgb[(j * LW as usize + i) * 3 + c]);
        let top = at(i, j) * (1.0 - a) + at(i + 1, j) * a;
        let low = at(i, j + 1) * (1.0 - a) + at(i + 1, j + 1) * a;
        ((top * (1.0 - b) + low * b) * gain[c] + 0.5).min(255.0) as u8
    })
}
