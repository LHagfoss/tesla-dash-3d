//! What lies beyond the splats: the line of trees, buildings and clouds all
//! round, as the cameras saw it, in one picture for every stretch of the
//! drive. The viewer hangs it behind everything else.
//!
//! Each picture is the middle value of many frames taken along the way, so
//! whatever is close by, and slides past, drops out of it, and what is far
//! off, and stays put, comes out sharp.

use crate::SKY_PAINT;
use crate::ground::{Cam, Feed, bilinear, frame_mask, still_mask};
use anyhow::{Context, Result};
use serde::Serialize;
use std::collections::BTreeMap;
use std::fs;
use std::io::{BufReader, Read};
use std::path::Path;
use std::process::{Command, Stdio};
use tdash_core::objects::{DETECTIONS_FILE, STAGE_DIR as OBJECTS_DIR};
use tdash_core::track::Track;
use tdash_core::{Camera, Drive, save};
use tdash_perceive::objects::RIG_FILE;
use tdash_perceive::rig::Fitted;

pub const STAGE_DIR: &str = "stages/horizon";
pub const MANIFEST_FILE: &str = "horizon.json";

/// A picture every so many metres, made of frames up to this far either
/// way, one every so often.
const EVERY_M: f64 = 60.0;
const REACH_M: f64 = 100.0;
const FRAME_M: f64 = 10.0;
/// How far off things are taken to be, metres: there the frames agree.
const FAR_M: f64 = 500.0;
/// Pixels per degree; the width goes all the way round, from north
/// clockwise.
const PER_DEG: usize = 8;
const W: usize = 360 * PER_DEG;
/// From how far below the horizon to how far above it, degrees, and from
/// where on it fades into the plain sky.
const BOTTOM_DEG: f64 = -4.0;
const TOP_DEG: f64 = 22.0;
const FADE_DEG: f64 = 12.0;
const H: usize = (TOP_DEG - BOTTOM_DEG) as usize * PER_DEG;
/// The lens is worked out at the corners of blocks this big, pixels.
const BLOCK: usize = 8;
/// Frames kept of one spot.
const KEPT: usize = 40;
/// The front camera sees the sharpest.
const FRONT_WORTH: f32 = 4.0;
/// Over how much of a picture's width, from its edges, one camera gives way
/// to the next.
const EDGE: f32 = 0.1;
/// A camera's tint of the sky is taken out up to this much.
const TINT: f32 = 0.12;
/// The lens's shading is worked out in spots this big, pixels, from at least
/// this many pictures, and is at most this much.
const SPOT: usize = 16;
const SHADE_MIN: f32 = 3.0;
const SHADE: f32 = 0.4;
/// How far a picture may be tilted, degrees; how much of the horizon must
/// lie on a line for that, and how close to it.
const TILT_DEG: f64 = 4.0;
const LEVEL_SHARE: f64 = 0.5;
const LEVEL_DEG: f64 = 0.8;
/// As much is enough for a tilt this close to the last picture's, degrees.
const LIKE_SHARE: f64 = 0.45;
const LIKE_DEG: f64 = 1.0;
/// A frame shows the sky's brightness if this share of it is open sky.
const SKY_SHARE: f32 = 0.03;

#[derive(Serialize)]
struct Manifest {
    top_deg: f64,
    bottom_deg: f64,
    pictures: Vec<Picture>,
}

#[derive(Serialize)]
struct Picture {
    /// When the car was in the middle of it, drive seconds.
    t_s: f64,
    file: String,
}

/// A picture being made: what the frames so far saw, a few per pixel.
struct Open {
    t: f64,
    east: f64,
    north: f64,
    /// Red, green, blue, and the camera with what it is worth ([`pack`]).
    seen: Vec<[u8; 4]>,
    count: Vec<u8>,
}

/// Makes the pictures; returns how many.
pub fn build(drive_dir: &Path, drive: &Drive, track: &Track) -> Result<usize> {
    let rig: Vec<Fitted> = serde_json::from_slice(
        &fs::read(drive_dir.join(OBJECTS_DIR).join(RIG_FILE))
            .context("run `tdash objects` first")?,
    )?;
    let mut dets = crate::read_detections(&drive_dir.join(OBJECTS_DIR).join(DETECTIONS_FILE))?;
    dets.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
    let (exact, poses) = tdash_calib::load(drive_dir).context("run `tdash calibrate` first")?;
    let mut cams: Vec<Cam> = rig.into_iter().map(Cam::new).collect();
    for cam in &mut cams {
        cam.still = still_mask(drive, cam)?;
        cam.exact = exact
            .iter()
            .find(|c| c.camera == cam.fitted.camera)
            .cloned();
    }

    let way = along(track);
    let keys: Vec<f64> = {
        let end = way.last().map_or(0.0, |w| w.1);
        let n = (end / EVERY_M).round().max(1.0) as usize;
        (0..=n)
            .map(|i| time_at(&way, end * i as f64 / n as f64))
            .collect()
    };
    let out = drive_dir.join(STAGE_DIR);
    fs::create_dir_all(&out)?;
    let mut manifest = Manifest {
        top_deg: TOP_DEG,
        bottom_deg: BOTTOM_DEG,
        pictures: Vec::new(),
    };
    let mut open: BTreeMap<usize, Open> = BTreeMap::new();
    let mut rgb = Vec::new();
    let mut tilt = [0.0; 2];
    // How far along each camera's last frame was taken, and how much
    // brighter its sky must be to be the viewer's.
    let mut shades = Vec::new();
    for cam in &cams {
        shades.push(shading(drive, cam)?);
    }
    let mut last = vec![f64::MIN; cams.len()];
    let mut bright = vec![None::<[f32; 3]>; cams.len()];
    for (si, set) in drive.clips.iter().enumerate() {
        let next = drive
            .clips
            .get(si + 1)
            .map_or(f64::INFINITY, |s| s.offset_s);
        let mut feeds = Vec::new();
        for cam in &cams {
            feeds.push(Feed::open(set, cam, 0.0)?);
        }
        loop {
            let (mut alive, mut here) = (false, 0.0);
            for (i, (cam, feed)) in cams.iter_mut().zip(&mut feeds).enumerate() {
                let Some(feed) = feed else { continue };
                let Some(t) = feed.next(&mut rgb, cam)? else {
                    continue;
                };
                if t >= next {
                    continue;
                }
                alive = true;
                here = dist_at(&way, t);
                if here - last[i] < FRAME_M {
                    continue;
                }
                let window = poses.window(t);
                cam.view = match (&cam.exact, window) {
                    (Some(c), Some(_)) => Some(c.at(track, window, t, 0.5)),
                    _ => continue,
                };
                last[i] = here;
                cam.untint(&mut rgb);
                shades[i].undo(&mut rgb, cam.w as usize);
                let sky = crate::open_sky(&rgb, &cam.rise, cam.w as usize);
                if let Some(c) = colour(&rgb, &sky) {
                    let grey = SKY_PAINT.map(f32::from);
                    let all = luma(grey) / luma(c);
                    let g: [f32; 3] = std::array::from_fn(|k| {
                        (grey[k] / c[k]).clamp(all * (1.0 - TINT), all * (1.0 + TINT))
                    });
                    bright[i] = Some(
                        bright[i].map_or(g, |was| std::array::from_fn(|k| (was[k] + g[k]) / 2.0)),
                    );
                }
                let gain = bright[i].unwrap_or([1.0; 3]);
                let mask = frame_mask(cam, &dets, t);
                for (k, &tk) in keys.iter().enumerate() {
                    if (dist_at(&way, tk) - here).abs() > REACH_M {
                        continue;
                    }
                    let pic = open.entry(k).or_insert_with(|| {
                        let p = track.at(tk);
                        Open {
                            t: tk,
                            east: p.east,
                            north: p.north,
                            seen: vec![[0; 4]; W * H * KEPT],
                            count: vec![0; W * H],
                        }
                    });
                    pic.look(i, cam, &rgb, &mask, gain);
                }
            }
            if !alive {
                break;
            }
            let done: Vec<usize> = open
                .iter()
                .filter(|(_, p)| dist_at(&way, p.t) + REACH_M < here - FRAME_M)
                .map(|(k, _)| *k)
                .collect();
            for k in done {
                if let Some(p) = open.remove(&k) {
                    finish(&out, k, &p, &mut tilt, &mut manifest)?;
                }
            }
        }
        for feed in feeds.iter_mut().flatten() {
            feed.close();
        }
        eprintln!("horizon: {} pictures", manifest.pictures.len());
    }
    for (k, p) in open {
        finish(&out, k, &p, &mut tilt, &mut manifest)?;
    }
    manifest.pictures.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
    save::write(
        &out.join(MANIFEST_FILE),
        serde_json::to_vec_pretty(&manifest)?,
    )?;
    Ok(manifest.pictures.len())
}

/// Writes a picture; `tilt` is the last one's, and then its own.
fn finish(
    out: &Path,
    k: usize,
    p: &Open,
    tilt: &mut [f64; 2],
    manifest: &mut Manifest,
) -> Result<()> {
    let file = format!("{k:03}.png");
    let path = out.join(&file);
    let rgb;
    (rgb, *tilt) = p.picture(*tilt);
    crate::write_png(&path, W as u32, H as u32, png::ColorType::Rgb, &rgb)?;
    manifest.pictures.push(Picture { t_s: p.t, file });
    Ok(())
}

/// Drive time and metres driven by then.
fn along(track: &Track) -> Vec<(f64, f64)> {
    let mut far = 0.0;
    let mut out: Vec<(f64, f64)> = Vec::new();
    let mut was: Option<(f64, f64)> = None;
    for p in &track.poses {
        if let Some((e, n)) = was {
            far += (p.east - e).hypot(p.north - n);
        }
        was = Some((p.east, p.north));
        out.push((p.t_s, far));
    }
    out
}

fn dist_at(way: &[(f64, f64)], t: f64) -> f64 {
    between(way, t, |w| w.0, |w| w.1)
}

fn time_at(way: &[(f64, f64)], dist: f64) -> f64 {
    between(way, dist, |w| w.1, |w| w.0)
}

fn between(
    way: &[(f64, f64)],
    at: f64,
    x: impl Fn(&(f64, f64)) -> f64,
    y: impl Fn(&(f64, f64)) -> f64,
) -> f64 {
    let i = way.partition_point(|w| x(w) < at);
    match (way.get(i.wrapping_sub(1)), way.get(i)) {
        (Some(a), Some(b)) => {
            let f = (at - x(a)) / (x(b) - x(a)).max(1e-9);
            y(a) + (y(b) - y(a)) * f
        }
        (Some(a), None) => y(a),
        (_, b) => b.map_or(0.0, y),
    }
}

fn luma(c: [f32; 3]) -> f32 {
    (c[0] + 2.0 * c[1] + c[2]) / 4.0
}

/// The open sky's colour, if there is enough of it.
fn colour(rgb: &[u8], sky: &[bool]) -> Option<[f32; 3]> {
    let seen: Vec<&[u8; 3]> = rgb
        .as_chunks::<3>()
        .0
        .iter()
        .zip(sky)
        .filter(|(_, s)| **s)
        .map(|(p, _)| p)
        .collect();
    if seen.len() < (SKY_SHARE * sky.len() as f32) as usize {
        return None;
    }
    Some(std::array::from_fn(|k| {
        let mut v: Vec<u8> = seen.iter().map(|p| p[k]).collect();
        let mid = v.len() / 2;
        f32::from(*v.select_nth_unstable(mid).1)
    }))
}

/// Camera and worth (0 to 1) in a byte.
fn pack(cam: usize, worth: f32) -> u8 {
    ((cam as u8) << 5) | (worth * 31.0).round().clamp(1.0, 31.0) as u8
}

fn unpack(b: u8) -> (usize, f32) {
    (usize::from(b >> 5), f32::from(b & 31) / 31.0)
}

/// How a camera shades its picture: darker and tinted towards the corners.
struct Shading {
    cols: usize,
    /// Gain per channel that evens it out, per spot.
    gain: Vec<[f32; 3]>,
}

/// A camera's shading, from what it made of the sky all along the drive:
/// the clouds even out, the lens does not.
fn shading(drive: &Drive, cam: &Cam) -> Result<Shading> {
    let (w, h) = (cam.w as usize, cam.h as usize);
    let (cols, rows) = (w.div_ceil(SPOT), h.div_ceil(SPOT));
    let mut sum = vec![[0.0f32; 3]; cols * rows];
    let mut much = vec![0.0f32; cols * rows];
    let mut rgb = vec![0u8; w * h * 3];
    for set in &drive.clips {
        let Some(file) = set.files.iter().find(|f| f.camera == cam.fitted.camera) else {
            continue;
        };
        let mut child = Command::new("ffmpeg")
            .args(["-nostdin", "-v", "error", "-skip_frame", "nokey", "-i"])
            .arg(&file.path)
            .args(["-vf", &format!("scale={w}:{h}"), "-fps_mode", "passthrough"])
            .args(["-pix_fmt", "rgb24", "-f", "rawvideo", "-"])
            .stdout(Stdio::piped())
            .spawn()
            .context("running ffmpeg")?;
        let mut out = BufReader::new(child.stdout.take().expect("piped"));
        while out.read_exact(&mut rgb).is_ok() {
            let sky = crate::open_sky(&rgb, &cam.rise, w);
            let Some(mid) = colour(&rgb, &sky) else {
                continue;
            };
            for (i, (p, s)) in rgb.as_chunks::<3>().0.iter().zip(&sky).enumerate() {
                if !s {
                    continue;
                }
                let spot = i / w / SPOT * cols + i % w / SPOT;
                much[spot] += 1.0;
                for k in 0..3 {
                    sum[spot][k] += f32::from(p[k]) / mid[k];
                }
            }
        }
        let _ = child.wait();
    }
    let mut seen: Vec<Option<[f32; 3]>> = sum
        .iter()
        .zip(&much)
        .map(|(s, n)| {
            (*n >= SHADE_MIN * (SPOT * SPOT) as f32)
                .then(|| s.map(|v| (n / v).clamp(1.0 - SHADE, 1.0 + SHADE)))
        })
        .collect();
    // Where there never was sky, as next to it.
    for _ in 0..cols + rows {
        let was = seen.clone();
        for r in 0..rows {
            for c in 0..cols {
                if was[r * cols + c].is_some() {
                    continue;
                }
                let near: Vec<[f32; 3]> = [(0, 1), (2, 1), (1, 0), (1, 2)]
                    .iter()
                    .filter_map(|(dr, dc)| {
                        let (y, x) = ((r + dr).checked_sub(1)?, (c + dc).checked_sub(1)?);
                        (y < rows && x < cols).then(|| was[y * cols + x])?
                    })
                    .collect();
                if !near.is_empty() {
                    let n = near.len() as f32;
                    seen[r * cols + c] = Some(std::array::from_fn(|k| {
                        near.iter().map(|g| g[k]).sum::<f32>() / n
                    }));
                }
            }
        }
    }
    let gain = (0..rows * cols)
        .map(|i| {
            // Smoothed over the spots around.
            let (r, c) = (i / cols, i % cols);
            let (mut sum, mut n) = ([0.0; 3], 0.0);
            for y in r.saturating_sub(2)..(r + 3).min(rows) {
                for x in c.saturating_sub(2)..(c + 3).min(cols) {
                    let g = seen[y * cols + x].unwrap_or([1.0; 3]);
                    n += 1.0;
                    for k in 0..3 {
                        sum[k] += g[k];
                    }
                }
            }
            sum.map(|s| s / n)
        })
        .collect();
    Ok(Shading { cols, gain })
}

impl Shading {
    fn undo(&self, rgb: &mut [u8], w: usize) {
        let rows = self.gain.len() / self.cols;
        for (i, p) in rgb.as_chunks_mut::<3>().0.iter_mut().enumerate() {
            let x = ((i % w) as f32 / SPOT as f32 - 0.5).max(0.0);
            let y = ((i / w) as f32 / SPOT as f32 - 0.5).max(0.0);
            let (c, r) = (x as usize, y as usize);
            let (fx, fy) = (x - c as f32, y - r as f32);
            let (c1, r1) = ((c + 1).min(self.cols - 1), (r + 1).min(rows - 1));
            let g = |r: usize, c: usize, k: usize| self.gain[r * self.cols + c][k];
            for (k, v) in p.iter_mut().enumerate() {
                let top = g(r, c, k) * (1.0 - fx) + g(r, c1, k) * fx;
                let low = g(r1, c, k) * (1.0 - fx) + g(r1, c1, k) * fx;
                *v = (f32::from(*v) * (top * (1.0 - fy) + low * fy)).min(255.0) as u8;
            }
        }
    }
}

/// How the horizon is tilted in a picture (the road it was taken from may
/// bank): by how many degrees it is raised to the north and to the east.
/// Trees stand above it, so it is sought along the lower of what there is.
/// `was` is the last picture's.
fn tilt(rows: &[Vec<Option<[f32; 3]>>], was: [f64; 2]) -> Option<[f64; 2]> {
    let grey = luma(SKY_PAINT.map(f32::from));
    // How high the land reaches, every degree.
    let land: Vec<(f64, f64)> = (0..W)
        .step_by(PER_DEG)
        .filter_map(|x| {
            let y = (0..H).find(|&y| {
                (y..(y + PER_DEG).min(H)).all(|y| rows[y][x].is_some_and(|c| luma(c) < 0.72 * grey))
            })?;
            let el = TOP_DEG - y as f64 / PER_DEG as f64;
            Some(((x as f64 / PER_DEG as f64).to_radians(), el))
        })
        .collect();
    let flat = |t: [f64; 2]| t[0].hypot(t[1]);
    let like = |t: [f64; 2]| flat([t[0] - was[0], t[1] - was[1]]) <= LIKE_DEG;
    let mut best: Option<(usize, [f64; 2])> = None;
    let mut near = best;
    let steps = (TILT_DEG / 0.25) as i32;
    for n in -steps..=steps {
        for e in -steps..=steps {
            let t = [f64::from(n) * 0.25, f64::from(e) * 0.25];
            if flat(t) > TILT_DEG {
                continue;
            }
            // Land a little above the level line.
            let on = land
                .iter()
                .filter(|(az, el)| {
                    let up = el - t[0] * az.cos() - t[1] * az.sin();
                    (up - 0.6).abs() < LEVEL_DEG
                })
                .count();
            let better = |best: Option<(usize, [f64; 2])>| {
                best.is_none_or(|(b, was)| on > b || (on == b && flat(t) < flat(was)))
            };
            if better(best) {
                best = Some((on, t));
            }
            if like(t) && better(near) {
                near = Some((on, t));
            }
        }
    }
    let enough = |on: usize, share: f64| on as f64 > share * 360.0;
    // One that would be tilted further still is no horizon.
    best.filter(|(on, t)| flat(*t) < TILT_DEG - 0.5 && enough(*on, LEVEL_SHARE))
        .or(near.filter(|(on, _)| flat(was) > 0.0 && enough(*on, LIKE_SHARE)))
        .map(|(_, t)| t)
}

impl Open {
    /// Takes in what one frame shows of it.
    fn look(&mut self, which: usize, cam: &Cam, rgb: &[u8], mask: &[bool], gain: [f32; 3]) {
        let Some((at, _)) = cam.view else { return };
        let (w, worth) = (
            cam.w as usize,
            if cam.fitted.camera == Camera::Front {
                1.0
            } else {
                1.0 / FRONT_WORTH
            },
        );
        let spot = |x: usize, y: usize| {
            let az = (x as f64 / PER_DEG as f64).to_radians();
            let el = (TOP_DEG - y as f64 / PER_DEG as f64).to_radians();
            cam.seen(
                self.east + FAR_M * az.sin(),
                self.north + FAR_M * az.cos(),
                at[2] + FAR_M * el.tan(),
            )
        };
        let (cols, rows) = (W / BLOCK, H / BLOCK);
        let corners: Vec<Option<(f32, f32)>> = (0..=rows)
            .flat_map(|r| (0..=cols).map(move |c| (c * BLOCK, r * BLOCK)))
            .map(|(x, y)| spot(x, y))
            .collect();
        for r in 0..rows {
            for c in 0..cols {
                let i = r * (cols + 1) + c;
                let (Some(a), Some(b), Some(d), Some(e)) = (
                    corners[i],
                    corners[i + 1],
                    corners[i + cols + 1],
                    corners[i + cols + 2],
                ) else {
                    continue;
                };
                for y in 0..BLOCK {
                    let fy = y as f32 / BLOCK as f32;
                    for x in 0..BLOCK {
                        let fx = x as f32 / BLOCK as f32;
                        let mix = |a: f32, b: f32, d: f32, e: f32| {
                            (a + (b - a) * fx) * (1.0 - fy) + (d + (e - d) * fx) * fy
                        };
                        let u = mix(a.0, b.0, d.0, e.0);
                        let v = mix(a.1, b.1, d.1, e.1);
                        if mask[v as usize * w + u as usize] {
                            continue;
                        }
                        let (cw, ch) = (cam.w as f32, cam.h as f32);
                        let edge = u.min(cw - u).min(v).min(ch - v) / (EDGE * cw);
                        let much = edge.min(1.0).powi(2) * worth;
                        let px = (r * BLOCK + y) * W + c * BLOCK + x;
                        let n = usize::from(self.count[px]);
                        if much < 0.01 || n >= KEPT {
                            continue;
                        }
                        let c = bilinear(rgb, w, u, v);
                        let [r, g, b]: [u8; 3] =
                            std::array::from_fn(|k| (c[k] * gain[k]).min(255.0) as u8);
                        self.seen[px * KEPT + n] = [r, g, b, pack(which, much)];
                        self.count[px] += 1;
                    }
                }
            }
        }
    }

    /// The middle of what was seen, filled in along the rows where nothing
    /// was.
    fn picture(&self, was: [f64; 2]) -> (Vec<u8>, [f64; 2]) {
        let sky = SKY_PAINT.map(f32::from);
        let mut out = vec![0u8; W * H * 3];
        let mut rows: Vec<Vec<Option<[f32; 3]>>> = (0..H)
            .map(|y| (0..W).map(|x| self.middle(y * W + x)).collect())
            .collect();
        for row in &mut rows {
            fill(row);
        }
        let tilt = tilt(&rows, was).unwrap_or_default();
        eprintln!("horizon: t {:.0} s, tilted {tilt:.2?}", self.t);
        for y in 0..H {
            let row: Vec<Option<[f32; 3]>> = (0..W)
                .map(|x| {
                    let az = (x as f64 / PER_DEG as f64).to_radians();
                    let up = (tilt[0] * az.cos() + tilt[1] * az.sin()) * PER_DEG as f64;
                    rows[(y as f64 - up).round().clamp(0.0, H as f64 - 1.0) as usize][x]
                })
                .collect();
            let el = TOP_DEG - y as f64 / PER_DEG as f64;
            let f = ((el - FADE_DEG) / (TOP_DEG - 1.0 - FADE_DEG)).clamp(0.0, 1.0) as f32;
            let f = f * f * (3.0 - 2.0 * f);
            for (x, c) in row.iter().enumerate() {
                let c = c.unwrap_or(sky);
                for k in 0..3 {
                    let v = c[k] * (1.0 - f) + sky[k] * f;
                    out[(y * W + x) * 3 + k] = v.round().clamp(0.0, 255.0) as u8;
                }
            }
        }
        (out, tilt)
    }

    /// What the cameras that saw a pixel make of it, one giving way to the
    /// next.
    fn middle(&self, px: usize) -> Option<[f32; 3]> {
        let n = usize::from(self.count[px]);
        let seen = &self.seen[px * KEPT..px * KEPT + n];
        let (mut sum, mut all) = ([0.0; 3], 0.0);
        for cam in 0..8 {
            let of: Vec<([f32; 3], f32)> = seen
                .iter()
                .map(|s| (s, unpack(s[3])))
                .filter(|(_, (c, _))| *c == cam)
                .map(|(s, (_, w))| ([s[0], s[1], s[2]].map(f32::from), w))
                .collect();
            let much: f32 = of.iter().map(|s| s.1).sum();
            if let Some(c) = middle_of(of) {
                all += much;
                for k in 0..3 {
                    sum[k] += c[k] * much;
                }
            }
        }
        (all > 0.0).then(|| sum.map(|s| s / all))
    }
}

/// The mean of the middle third by brightness, which is smoother than the
/// middle one.
fn middle_of(mut seen: Vec<([f32; 3], f32)>) -> Option<[f32; 3]> {
    seen.sort_by(|a, b| luma(a.0).total_cmp(&luma(b.0)));
    let all: f32 = seen.iter().map(|s| s.1).sum();
    let (mut at, mut sum, mut much) = (0.0, [0.0; 3], 0.0);
    for (c, w) in seen {
        let part = (at + w).min(all * 2.0 / 3.0) - f32::max(at, all / 3.0);
        at += w;
        if part > 0.0 {
            much += part;
            for k in 0..3 {
                sum[k] += c[k] * part;
            }
        }
    }
    (much > 0.0).then(|| sum.map(|s| s / much))
}

/// Blends over the gaps of a row that closes on itself.
fn fill(row: &mut [Option<[f32; 3]>]) {
    let n = row.len();
    let Some(first) = row.iter().position(Option::is_some) else {
        return;
    };
    let was = row.to_vec();
    let (mut a, mut k) = (first, 1);
    while k <= n {
        let i = (first + k) % n;
        if let (Some(cb), Some(ca)) = (was[i], was[a % n]) {
            let gap = first + k - a;
            for j in 1..gap {
                let f = j as f32 / gap as f32;
                row[(a + j) % n] = Some(std::array::from_fn(|c| ca[c] + (cb[c] - ca[c]) * f));
            }
            a = first + k;
        }
        k += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gaps_are_blended_over_all_round() {
        let mut row = vec![None, Some([10.0; 3]), None, Some([30.0; 3]), None, None];
        fill(&mut row);
        assert_eq!(row[2], Some([20.0; 3]));
        // From 30 round the end to 10.
        assert!((row[4].expect("filled")[0] - (30.0 - 5.0)).abs() < 6.0);
        assert!(row.iter().all(Option::is_some));
        let mut none = vec![None; 3];
        fill(&mut none);
        assert!(none.iter().all(Option::is_none));
    }

    #[test]
    fn what_slides_past_drops_out() {
        let mut p = Open {
            t: 0.0,
            east: 0.0,
            north: 0.0,
            seen: vec![[0; 4]; W * H * KEPT],
            count: vec![0; W * H],
        };
        for k in 0..9 {
            let c = if k < 2 { 10 } else { 150 };
            p.seen[k] = [c, c, c, pack(5, 0.5)];
        }
        p.count[0] = 9;
        let c = p.middle(0).expect("seen");
        assert!((c[0] - 150.0).abs() < 0.1, "{c:?}");
        assert_eq!(p.middle(1), None);
    }

    /// A horizon tilted so, over this share of the way round; trees over
    /// the rest.
    fn scene(t: [f64; 2], share: f64) -> Vec<Vec<Option<[f32; 3]>>> {
        let height = |x: usize| {
            let az = (x as f64 / PER_DEG as f64).to_radians();
            if (x as f64) < share * W as f64 {
                0.6 + t[0] * az.cos() + t[1] * az.sin()
            } else {
                10.0 + (x / 80 % 7) as f64
            }
        };
        (0..H)
            .map(|y| {
                let el = TOP_DEG - y as f64 / PER_DEG as f64;
                (0..W)
                    .map(|x| {
                        Some(if el > height(x) {
                            [160.0; 3]
                        } else {
                            [60.0; 3]
                        })
                    })
                    .collect()
            })
            .collect()
    }

    #[test]
    fn only_a_horizon_is_levelled() {
        let t = [2.0, -1.5];
        let near =
            |got: Option<[f64; 2]>| got.is_some_and(|g| (g[0] - t[0]).hypot(g[1] - t[1]) < 1.1);
        assert!(near(tilt(&scene(t, 0.9), [0.0; 2])));
        // Too little of it, unless the last picture was tilted alike.
        assert_eq!(tilt(&scene(t, 0.47), [0.0; 2]), None);
        assert!(near(tilt(&scene(t, 0.47), [2.25, -1.5])));
    }

    #[test]
    fn time_and_distance_go_both_ways() {
        let way = [(0.0, 0.0), (1.0, 10.0), (2.0, 10.0), (3.0, 20.0)];
        assert!((dist_at(&way, 2.5) - 15.0).abs() < 1e-9);
        assert!((time_at(&way, 15.0) - 2.5).abs() < 1e-9);
        assert!((time_at(&way, 5.0) - 0.5).abs() < 1e-9);
    }
}
