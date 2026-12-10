//! Traffic lights: where each one hangs and what it showed when.
//!
//! Every sighting in the front camera is a ray (`tdash calibrate` knows the
//! camera and the car's motion); rays to the same light, from different
//! spots along the road, cross where it hangs. The lit lamp's colour is
//! then read in each sighting. The splats cannot tell: they are trained on
//! half a minute at once, so a light in them shows every colour it had.

use crate::ground::{Cam, Feed};
use anyhow::{Context, Result, bail};
use std::fs;
use std::path::Path;
use tdash_calib::ba;
use tdash_calib::see::{H, W};
use tdash_core::objects::{
    Class, DETECTIONS_FILE, LIGHTS_FILE, Lamp, Light, STAGE_DIR as OBJECTS_DIR,
};
use tdash_core::track::Track;
use tdash_core::{Camera, Drive, save};
use tdash_perceive::objects::RIG_FILE;
use tdash_perceive::rig::Fitted;

/// Two sightings to cross: at most this far apart in time, and their rays
/// at least this far apart in angle (radians).
const PAIR_S: f64 = 3.0;
const PAIR_RAD: f64 = 0.008;
/// How far ahead and how high a light can hang, metres.
const FAR_M: f64 = 110.0;
const UP_M: (f64, f64) = (2.0, 10.0);
/// A sighting is of a light when it lies within this share of its box's
/// height, and the box is as tall as a light there would be, about.
const MISS: f64 = 0.5;
const HEAD_M: (f64, f64) = (0.6, 1.9);
/// A light is seen in at least this many frames, over this much driving.
const MIN_SEEN: usize = 6;
const MIN_DRIVE_M: f64 = 5.0;
/// Lights for cars hang higher than this, metres.
const LOW_M: f64 = 4.0;
/// Two found this close are one, metres.
const SAME_M: f64 = 0.8;
/// Its colour is the usual one this long around each sighting, seconds.
const AROUND_S: f64 = 0.5;

struct Sight {
    t: f64,
    /// Middle and height of the box, pixels at [`W`] x [`H`].
    uv: [f64; 2],
    tall: f64,
    bbox: [f64; 4],
    from: ba::V3,
    ray: ba::V3,
    /// World to camera, for the moment it was seen.
    axes: ba::M3,
    heading: f64,
    taken: bool,
}

/// Finds the drive's traffic lights; returns how many.
pub fn run(drive_dir: &Path, drive: &Drive, track: &Track) -> Result<usize> {
    let dir = drive_dir.join(OBJECTS_DIR);
    let Some((cams, poses)) = tdash_calib::load(drive_dir) else {
        bail!("run `tdash calibrate` first");
    };
    let cal = cams
        .iter()
        .find(|c| c.camera == Camera::Front)
        .context("no calibrated front camera")?;
    let rig: Vec<Fitted> = serde_json::from_slice(
        &fs::read(dir.join(RIG_FILE)).context("run `tdash objects` first")?,
    )?;
    let front = rig
        .into_iter()
        .find(|r| r.camera == Camera::Front)
        .context("no front camera")?;
    let k = W as f64 / f64::from(front.width);
    let mut sights: Vec<Sight> = Vec::new();
    for d in crate::read_detections(&dir.join(DETECTIONS_FILE))? {
        if d.class != Class::TrafficLight || d.camera != Camera::Front || d.score < 0.4 {
            continue;
        }
        let window = poses.window(d.t_s);
        if window.is_none() {
            continue;
        }
        let b = d.bbox.map(|c| f64::from(c) * k);
        let uv = [(b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0];
        let (from, axes) = cal.at(track, window, d.t_s, uv[1] / H as f64);
        sights.push(Sight {
            t: d.t_s,
            uv,
            tall: b[3] - b[1],
            bbox: b,
            from,
            ray: ba::apply(&axes, ray(cal, uv)),
            axes,
            heading: track.at(d.t_s).heading,
            taken: false,
        });
    }
    sights.sort_by(|a, b| a.t.total_cmp(&b.t));
    let mut found: Vec<(ba::V3, Vec<usize>)> = Vec::new();
    loop {
        let mut best: Option<(ba::V3, Vec<usize>)> = None;
        for i in 0..sights.len() {
            if sights[i].taken {
                continue;
            }
            for j in i + 1..sights.len() {
                if sights[j].t - sights[i].t > PAIR_S {
                    break;
                }
                if sights[j].taken || angle(sights[i].ray, sights[j].ray) < PAIR_RAD {
                    continue;
                }
                let Some(x) = cross(&sights, &[i, j]) else {
                    continue;
                };
                if !likely(cal.focal, &sights[i], x) || !likely(cal.focal, &sights[j], x) {
                    continue;
                }
                let of = sightings(cal, &sights, x);
                if best.as_ref().is_none_or(|b| of.len() > b.1.len()) {
                    best = Some((x, of));
                }
            }
        }
        let Some((mut x, mut of)) = best else { break };
        for _ in 0..4 {
            let Some(y) = cross(&sights, &of) else { break };
            let again = sightings(cal, &sights, y);
            if again.len() < of.len() * 9 / 10 {
                break;
            }
            (x, of) = (y, again);
        }
        let mut times: Vec<f64> = of.iter().map(|&i| sights[i].t).collect();
        times.dedup_by(|a, b| (*a - *b).abs() < 0.05);
        if times.len() < MIN_SEEN {
            break;
        }
        for &i in &of {
            sights[i].taken = true;
        }
        let (a, b) = (sights[of[0]].from, sights[*of.last().expect("seen")].from);
        if (a[0] - b[0]).hypot(a[1] - b[1]) < MIN_DRIVE_M {
            continue;
        }
        match found.iter_mut().find(|f| dist(f.0, x) < SAME_M) {
            Some(f) => f.1.extend(of),
            None => found.push((x, of)),
        }
    }

    // The colours.
    let mut read: Vec<Option<Lamp>> = vec![None; sights.len()];
    let cam = Cam::new(front);
    let mut rgb = Vec::new();
    for set in &drive.clips {
        let Some(mut feed) = Feed::open(set, &cam, 0.0)? else {
            continue;
        };
        while let Some(t) = feed.next(&mut rgb, &cam)? {
            let lo = sights.partition_point(|s| s.t < t - 0.06);
            let z = f64::from(cam.w) / W as f64;
            for (i, s) in sights.iter().enumerate().skip(lo) {
                if s.t > t + 0.06 {
                    break;
                }
                read[i] = lit(&rgb, (cam.w, cam.h), s.bbox.map(|v| v * z));
            }
        }
        feed.close();
    }
    let mut lights = Vec::new();
    for (x, mut of) in found {
        of.sort_by(|&a, &b| sights[a].t.total_cmp(&sights[b].t));
        let seen: Vec<(f64, Lamp)> = of
            .iter()
            .filter_map(|&i| Some((sights[i].t, read[i]?)))
            .collect();
        println!(
            "light at {:.1} east {:.1} north, {:.1} up: seen {} times from {:.0} s, colour {} times",
            x[0],
            x[1],
            x[2],
            of.len(),
            sights[of[0]].t,
            seen.len()
        );
        // One that never shows a colour faces another road; a low one is
        // for people on foot.
        if seen.len() * 4 < of.len() || x[2] < LOW_M {
            continue;
        }
        let mut states: Vec<(f64, Lamp)> = Vec::new();
        for &(t, _) in &seen {
            let n = |l: Lamp| {
                seen.iter()
                    .filter(|s| (s.0 - t).abs() <= AROUND_S && s.1 == l)
                    .count()
            };
            let l = [Lamp::Red, Lamp::Yellow, Lamp::Green]
                .into_iter()
                .max_by_key(|&l| n(l))
                .expect("three");
            if states.last().is_none_or(|s| s.1 != l) {
                states.push((t, l));
            }
        }
        let h = sights[of[of.len() / 2]].heading;
        lights.push(Light {
            east: x[0],
            north: x[1],
            up: x[2],
            heading: h,
            from: sights[of[0]].t,
            to: sights[*of.last().expect("seen")].t,
            states,
        });
    }
    save::write(&dir.join(LIGHTS_FILE), serde_json::to_vec_pretty(&lights)?)?;
    Ok(lights.len())
}

/// The direction of a pixel in the camera's axes (right, down, forward).
fn ray(cal: &tdash_calib::Calibrated, uv: [f64; 2]) -> ba::V3 {
    let (x, y) = (uv[0] - cal.centre[0], uv[1] - cal.centre[1]);
    let r = x.hypot(y);
    let want = r / cal.focal;
    let mut th = want;
    for _ in 0..8 {
        let t2 = th * th;
        let f = th * (1.0 + cal.k[0] * t2 + cal.k[1] * t2 * t2) - want;
        let df = 1.0 + 3.0 * cal.k[0] * t2 + 5.0 * cal.k[1] * t2 * t2;
        th -= f / df;
    }
    if r < 1e-9 {
        return [0.0, 0.0, 1.0];
    }
    [th.sin() * x / r, th.sin() * y / r, th.cos()]
}

/// Where rays come closest to crossing, the near ones counting more.
fn cross(sights: &[Sight], of: &[usize]) -> Option<ba::V3> {
    let mut x: Option<ba::V3> = None;
    for _ in 0..3 {
        let (mut a, mut b) = ([[0.0; 3]; 3], [0.0; 3]);
        for s in of.iter().map(|&i| &sights[i]) {
            let w = x.map_or(1.0, |x| 1.0 / dist(x, s.from).max(5.0).powi(2));
            for i in 0..3 {
                for j in 0..3 {
                    let m = w * (f64::from(u8::from(i == j)) - s.ray[i] * s.ray[j]);
                    a[i][j] += m;
                    b[i] += m * s.from[j];
                }
            }
        }
        let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
        if det.abs() < 1e-14 {
            return None;
        }
        x = Some(ba::apply(&ba::inv3(&a), b));
        if of.len() == 2 {
            break;
        }
    }
    x
}

/// Whether a light could hang at `x`, going by how tall it was seen.
fn likely(focal: f64, s: &Sight, x: ba::V3) -> bool {
    let ahead: f64 = (0..3).map(|i| (x[i] - s.from[i]) * s.ray[i]).sum();
    let head = s.tall / focal * ahead;
    (3.0..FAR_M).contains(&ahead)
        && (UP_M.0..UP_M.1).contains(&x[2])
        && (HEAD_M.0..HEAD_M.1).contains(&head)
}

/// The sightings of a light at `x`, one a frame at most.
fn sightings(cal: &tdash_calib::Calibrated, sights: &[Sight], x: ba::V3) -> Vec<usize> {
    let p = cal.cam().p;
    let mut out: Vec<usize> = Vec::new();
    let mut last = (f64::MIN, f64::MAX);
    for (i, s) in sights.iter().enumerate() {
        if s.taken || !likely(cal.focal, s, x) {
            continue;
        }
        let q = ba::apply_t(&s.axes, std::array::from_fn(|k| x[k] - s.from[k]));
        let Some(uv) = ba::lens(&p, q) else { continue };
        let miss = (uv[0] - s.uv[0]).hypot(uv[1] - s.uv[1]) / s.tall;
        if miss > MISS {
            continue;
        }
        if s.t - last.0 < 0.05 {
            if miss < last.1 {
                out.pop();
                out.push(i);
                last.1 = miss;
            }
        } else {
            out.push(i);
            last = (s.t, miss);
        }
    }
    out
}

/// Which lamp is lit in a box: bright, strongly coloured pixels, each
/// colour where its lamp is.
fn lit(rgb: &[u8], (w, h): (u32, u32), [x0, y0, x1, y1]: [f64; 4]) -> Option<Lamp> {
    let mut n = [0usize; 3];
    let mut all = 0usize;
    for v in y0.max(0.0) as u32..(y1.min(f64::from(h)) as u32) {
        let y = (f64::from(v) + 0.5 - y0) / (y1 - y0);
        for u in x0.max(0.0) as u32..(x1.min(f64::from(w)) as u32) {
            let i = ((v * w + u) * 3) as usize;
            let [r, g, b] = [rgb[i], rgb[i + 1], rgb[i + 2]].map(f32::from);
            all += 1;
            if r.max(g) < 120.0 {
                continue;
            }
            if y < 0.5 && r > 1.5 * b && g < 0.6 * r {
                n[0] += 1;
            } else if (0.2..0.8).contains(&y) && r > 1.6 * b && g > 0.6 * r && g < r {
                n[1] += 1;
            } else if y > 0.5 && g > 1.35 * r && b > 0.55 * g {
                n[2] += 1;
            }
        }
    }
    let i = (0..3).max_by_key(|&i| n[i])?;
    (n[i] >= 3 && n[i] * 100 >= all).then_some([Lamp::Red, Lamp::Yellow, Lamp::Green][i])
}

fn angle(a: ba::V3, b: ba::V3) -> f64 {
    let c = [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];
    (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt()
}

fn dist(a: ba::V3, b: ba::V3) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}
