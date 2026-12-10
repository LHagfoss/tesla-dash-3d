//! Finds how the cameras sit on the car, their lenses and the car's true
//! motion (pitch, roll, bumps) from the footage itself.
//!
//! `tdash calibrate <drive>` follows thousands of points through a few
//! stretches where the car turns and the street is close, then moves the
//! cameras, the car and the points together until each point lands where it
//! was seen (`ba.rs`). Points are also matched from one camera to the next
//! (a tree the pillar saw shows up in the repeater a second later), which
//! ties the cameras to each other.

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fs;
use std::path::Path;
use tdash_core::objects::{DETECTIONS_FILE, Placed, STAGE_DIR as OBJECTS_DIR};
use tdash_core::track::Track;
use tdash_core::{Camera, Drive, save};
use tdash_perceive::objects::RIG_FILE;
use tdash_perceive::rig::{Fitted, Lens};

pub mod ba;
pub mod klt;
pub mod road;
pub mod see;
pub mod sight;

use ba::{C, Cam, K, Obs, Problem, V3};
use see::{H, KeyFrame, Movers, Trail, W};

pub const STAGE_DIR: &str = "stages/calib";
pub const CAMS_FILE: &str = "cams.json";
pub const POSES_FILE: &str = "poses.json";
/// A camera that misses by more than this, pixels, spoils what follows.
const MISS_MAX: f64 = 1.5;
/// Seconds between pose corrections.
const KNOT_S: f64 = 0.1;

/// One calibrated camera, at 1448x938.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Calibrated {
    pub camera: Camera,
    /// Camera axes (right, down, forward) in the car frame (forward, left,
    /// up), by column.
    pub axes: ba::M3,
    /// From the pose (the car's middle on the ground), metres.
    pub pos: V3,
    /// Pixels; r = focal (θ + k1 θ³ + k2 θ⁵).
    pub focal: f64,
    pub k: [f64; 2],
    pub centre: [f64; 2],
    /// Seconds after its label the middle row was taken, and from the top
    /// row to the bottom one.
    pub clock: f64,
    pub readout: f64,
    /// Median miss, pixels, and how many sightings it rests on.
    pub miss: f64,
    pub seen: usize,
}

impl Calibrated {
    pub fn cam(&self) -> Cam {
        let mut p = [0.0; C];
        p[3..6].copy_from_slice(&self.pos);
        p[6] = self.focal;
        p[7..9].copy_from_slice(&self.k);
        p[9..11].copy_from_slice(&self.centre);
        p[11] = self.clock;
        p[12] = self.readout;
        Cam {
            base: self.axes,
            p,
            h: H as f64,
        }
    }
}

impl Calibrated {
    /// Where the camera is and its axes (right, down, forward, by column)
    /// in the world (east, north, up), for a frame labelled `t`, as its
    /// image row `row` (0 top, 1 bottom) saw it.
    pub fn at(&self, track: &Track, window: Option<&PoseWindow>, t: f64, row: f64) -> (V3, ba::M3) {
        let d = window.map_or([0.0; K], |w| w.at(t));
        let clock = window
            .and_then(|w| w.clocks.get(&self.camera).copied())
            .unwrap_or(self.clock);
        let base = see::base_at(track, t);
        let (pos, ego) = ba::ego(&base, clock + (row - 0.5) * self.readout, &d);
        let o = ba::apply(&ego, self.pos);
        (
            std::array::from_fn(|i| pos[i] + o[i]),
            ba::mul(&ego, &self.axes),
        )
    }
}

/// What `calibrate` found for a drive, if it has been run.
pub fn load(drive_dir: &Path) -> Option<(Vec<Calibrated>, Poses)> {
    let dir = drive_dir.join(STAGE_DIR);
    let cams = serde_json::from_slice(&fs::read(dir.join(CAMS_FILE)).ok()?).ok()?;
    let poses = fs::read(dir.join(POSES_FILE))
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok())
        .unwrap_or_default();
    Some((cams, poses))
}

impl Poses {
    /// Which window covers a moment. Where one ends and the next begins
    /// both have it, each at its own height: it is the next one's.
    pub fn index(&self, t: f64) -> Option<usize> {
        let find = |slack: f64| {
            self.windows.iter().position(|w| {
                let from = w.from + w.step;
                t >= from - slack * w.step && t < from + w.secs + slack * w.step
            })
        };
        find(0.0).or_else(|| find(1.0))
    }

    pub fn window(&self, t: f64) -> Option<&PoseWindow> {
        self.index(t).map(|i| &self.windows[i])
    }
}

/// Corrections to the telemetry path over some stretches of a drive.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Poses {
    pub windows: Vec<PoseWindow>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct PoseWindow {
    pub from: f64,
    pub secs: f64,
    pub step: f64,
    /// Shift east, north, up (m); roll, pitch, yaw (rad).
    pub knots: Vec<[f64; K]>,
    /// Points seen along it: east, north, up.
    #[serde(default)]
    pub points: Vec<[f32; 3]>,
    /// Each camera's clock over this stretch, seconds.
    #[serde(default)]
    pub clocks: HashMap<Camera, f64>,
}

impl PoseWindow {
    pub fn at(&self, t: f64) -> [f64; K] {
        let x = ((t - self.from) / self.step).clamp(0.0, self.knots.len() as f64 - 1.001);
        let (i, a) = (x as usize, x.fract());
        let (p, q) = (&self.knots[i], &self.knots[i + 1]);
        std::array::from_fn(|j| p[j] + (q[j] - p[j]) * a)
    }
}

/// A first guess of the cameras, from the rig the detector was placed with.
fn start(rig: &[Fitted]) -> Vec<Cam> {
    rig.iter()
        .map(|r| {
            let [x, y, z] = r.mount().axes();
            let col = [x, y, z].map(|v| [f64::from(v.x), f64::from(v.y), f64::from(v.z)]);
            let mut base = [[0.0; 3]; 3];
            for i in 0..3 {
                for j in 0..3 {
                    base[i][j] = col[j][i];
                }
            }
            let mut p = [0.0; C];
            for i in 0..3 {
                p[3 + i] = f64::from(r.pos[i]);
            }
            p[6] = f64::from(r.focal) * W as f64 / f64::from(r.width);
            p[9] = W as f64 / 2.0;
            p[10] = H as f64 / 2.0;
            // dashsplat measured 14-18 ms on its car.
            p[12] = if r.camera == Camera::Front {
                0.014
            } else {
                0.0163
            };
            Cam {
                base,
                p,
                h: H as f64,
            }
        })
        .collect()
}

struct World<'a> {
    track: &'a Track,
    windows: Vec<(f64, f64)>,
    /// First knot of each window.
    first: Vec<usize>,
    n: usize,
}

impl<'a> World<'a> {
    fn new(track: &'a Track, windows: &[(f64, f64)]) -> World<'a> {
        let mut first = Vec::new();
        let mut n = 0;
        for w in windows {
            first.push(n);
            n += (w.1 / KNOT_S).ceil() as usize + 3;
        }
        World {
            track,
            windows: windows.to_vec(),
            first,
            n,
        }
    }

    fn knot(&self, t: f64) -> Option<(usize, f64)> {
        let i = self
            .windows
            .iter()
            .position(|w| t >= w.0 - KNOT_S && t < w.0 + w.1 + KNOT_S)?;
        let x = ((t - self.windows[i].0) / KNOT_S + 1.0).max(0.0);
        Some((self.first[i] + x as usize, x.fract()))
    }

    fn obs(&self, cam: usize, point: usize, t: f64, uv: [f64; 2]) -> Option<Obs> {
        let (knot, a) = self.knot(t)?;
        Some(Obs {
            cam,
            point,
            uv,
            base: see::base_at(self.track, t),
            knot,
            a,
            t,
        })
    }
}

fn mix(p: &Problem, o: &Obs) -> [f64; K] {
    let (a, b) = (&p.knots[o.knot], &p.knots[o.knot + 1]);
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * o.a)
}

/// Drops sightings that miss by more than `px`, and points left with fewer
/// than four.
fn prune(p: &mut Problem, px: f64) {
    let e = p.errors();
    let mut i = 0;
    p.obs.retain(|_| {
        i += 1;
        e[i - 1] < px
    });
    let mut n = vec![0usize; p.points.len()];
    p.obs.iter().for_each(|o| n[o.point] += 1);
    p.obs.retain(|o| n[o.point] >= 4);
}

pub struct Options {
    pub windows: Vec<(f64, f64)>,
    /// Keep the cameras as they are and only refine the car's motion.
    pub poses_only: bool,
    /// Most points kept per camera and window.
    pub points: usize,
}

pub fn run(drive_dir: &Path, drive: &Drive, track: &Track, opts: &Options) -> Result<()> {
    let objs = drive_dir.join(OBJECTS_DIR);
    let rig: Vec<Fitted> = serde_json::from_slice(
        &fs::read(objs.join(RIG_FILE)).context("no rig.json; run `tdash objects` first")?,
    )?;
    let dets: Vec<Placed> = fs::read_to_string(objs.join(DETECTIONS_FILE))?
        .lines()
        .filter_map(|l| serde_json::from_str(l).ok())
        .collect();
    let movers = Movers::new(&dets, |c| {
        rig.iter()
            .find(|r| r.camera == c)
            .map_or(1448.0, |r| r.width)
    });
    let out = drive_dir.join(STAGE_DIR);
    fs::create_dir_all(&out)?;
    let names: Vec<Camera> = rig.iter().map(|r| r.camera).collect();
    let saved: Option<Vec<Calibrated>> = fs::read(out.join(CAMS_FILE))
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok());
    let cams = match (&saved, opts.poses_only) {
        (Some(s), true) => names
            .iter()
            .map(|n| s.iter().find(|c| c.camera == *n).map(Calibrated::cam))
            .collect::<Option<Vec<_>>>()
            .context("cams.json misses a camera")?,
        (None, true) => bail!("no {CAMS_FILE}; calibrate first"),
        _ => start(&rig),
    };
    // A stretch over the end of a clip is done in parts.
    let mut windows = Vec::new();
    for &(from, secs) in &opts.windows {
        let mut a = from;
        for set in drive.clips.iter().skip(1) {
            let cut = set.offset_s - 0.35;
            if cut > a + 1.0 && cut < from + secs {
                windows.push((a, cut - a));
                a = set.offset_s + 0.1;
            } else if cut <= a + 1.0 && set.offset_s + 0.1 > a {
                // Only a moment before the clip: start with it.
                a = set.offset_s + 0.1;
            }
        }
        if from + secs - a > 1.0 {
            windows.push((a, from + secs - a));
        }
    }
    // The car's motion runs on over the gap between clips.
    let world = World::new(track, &opts.windows);

    // Follow points, one thread per camera.
    let mut trails: Vec<Trail> = Vec::new();
    let mut keys: Vec<KeyFrame> = Vec::new();
    for &w in &windows {
        let parts: Vec<Result<(Vec<Trail>, Vec<KeyFrame>)>> = std::thread::scope(|sc| {
            let hs: Vec<_> = names
                .iter()
                .enumerate()
                .map(|(i, &n)| {
                    let (cams, movers) = (&cams, &movers);
                    sc.spawn(move || {
                        see::watch(drive, track, movers, n, i, &cams[i], w, &|_| [0.0; K])
                    })
                })
                .collect();
            hs.into_iter().map(|h| h.join().expect("watch")).collect()
        });
        for (i, p) in parts.into_iter().enumerate() {
            let (mut t, k) = p?;
            let all = t.len();
            // The longest-followed ones say most.
            t.sort_by_key(|t| std::cmp::Reverse(t.seen.len()));
            t.truncate(opts.points * 3);
            eprintln!(
                "calib: {:.0}-{:.0} s {:?}: {all} points followed, {} frames kept",
                w.0,
                w.0 + w.1,
                names[i],
                k.len()
            );
            trails.extend(t);
            if !opts.poses_only {
                keys.extend(k);
            }
        }
    }

    let mut starts = vec![false; world.n];
    world.first.iter().for_each(|&f| starts[f] = true);
    let mut pb = Problem {
        cam0: cams.iter().map(|c| c.p).collect(),
        cams,
        cam_sd: [0.0; C],
        knots: vec![[0.0; K]; world.n],
        starts,
        points: Vec::new(),
        obs: Vec::new(),
    };
    let (mut pos, mut clk) = (0.0, 0.0);
    if opts.poses_only {
        // Cameras may drift by a frame or so from clip to clip.
        pb.cam_sd[11] = 0.02;
    }
    if !opts.poses_only {
        // Turn, place, focal length and distortion; then the rest.
        // The mounts come from a measured car; the footage says little
        // about them (moving a lens by a metre costs under 0.02 px).
        pos = 0.005;
        clk = 0.03;
        pb.cam_sd = [
            0.05, 0.05, 0.05, 0.0, 0.0, 0.0, 30.0, 0.06, 0.03, 0.0, 0.0, clk, 0.0,
        ];
    }
    place(&mut pb, &world, &trails, opts.points, 60.0);
    report(&pb, &names, "before");
    pb.solve(25, false);
    report(&pb, &names, "first fit");
    prune(&mut pb, 8.0);
    pb.solve(15, false);

    // Once the cameras are about right, points that looked wrong may fit.
    if !opts.poses_only {
        pb.cam_sd = [
            0.1, 0.1, 0.1, pos, pos, pos, 60.0, 0.1, 0.05, 10.0, 10.0, clk, 0.001,
        ];
    }
    place(&mut pb, &world, &trails, opts.points, 12.0);
    pb.solve(20, false);
    prune(&mut pb, 5.0);
    report(&pb, &names, "each camera alone");
    for reach in if opts.poses_only {
        &[][..]
    } else {
        &[40, 12, 6][..]
    } {
        let reach = *reach;
        let n = cross(&mut pb, &world, &names, &movers, &keys, reach);
        pb.solve(20, false);
        prune(&mut pb, 5.0);
        eprintln!("calib: {n} sightings matched between cameras within {reach} px");
        report(&pb, &names, "tied together");
    }
    prune(&mut pb, 3.0);
    pb.solve(15, false);
    let miss = report(&pb, &names, "final");
    if let Some(i) = miss.iter().position(|m| m.1 > 0 && !(m.0 <= MISS_MAX)) {
        bail!(
            "{:?} misses by {:.2} px, over {MISS_MAX}: nothing is written",
            names[i],
            miss[i].0
        );
    }

    let (_, up, n) = lean(&pb, &world);
    road(&pb, &world);
    if !opts.poses_only {
        // The road under the car is the ground. Its lean is only printed:
        // levelling the cameras by it (0.57 deg on the day drive) made car
        // boxes agree less in range, and turned the front camera to 1.8 deg
        // of roll, more than the mounts allow.
        if n >= 100 {
            for cam in &mut pb.cams {
                cam.p[5] -= up;
            }
        }
        let done: Vec<Calibrated> = pb
            .cams
            .iter()
            .enumerate()
            .map(|(i, c)| Calibrated {
                camera: names[i],
                axes: ba::mul(&c.base, &ba::rot([c.p[0], c.p[1], c.p[2]])),
                pos: [c.p[3], c.p[4], c.p[5]],
                focal: c.p[6],
                k: [c.p[7], c.p[8]],
                centre: [c.p[9], c.p[10]],
                clock: c.p[11],
                readout: c.p[12],
                miss: miss[i].0,
                seen: miss[i].1,
            })
            .collect();
        for (c, r) in done.iter().zip(&rig) {
            eprintln!(
                "calib: {:?}: at {:.2} {:.2} {:.2} (was {:.2} {:.2} {:.2}), turned {:.2}°, \
                 focal {:.0} (was {:.0}), k {:.4} {:.4}, centre {:.1} {:.1}, clock {:.1} ms, readout {:.1} ms",
                c.camera,
                c.pos[0],
                c.pos[1],
                c.pos[2],
                r.pos[0],
                r.pos[1],
                r.pos[2],
                turned(&start(std::slice::from_ref(r))[0].base, &c.axes),
                c.focal,
                r.focal * W as f32 / r.width,
                c.k[0],
                c.k[1],
                c.centre[0] - W as f64 / 2.0,
                c.centre[1] - H as f64 / 2.0,
                c.clock * 1e3,
                c.readout * 1e3,
            );
        }
        save::write(&out.join(CAMS_FILE), serde_json::to_vec_pretty(&done)?)?;
        let fitted: Vec<Fitted> = done
            .iter()
            .zip(&rig)
            .map(|(c, r)| as_fitted(c, r))
            .collect();
        save::write(
            &drive_dir.join(tdash_perceive::objects::MEASURED_RIG),
            serde_json::to_vec_pretty(&fitted)?,
        )?;
    }
    if !opts.poses_only {
        eprintln!("calib: now refine the car's motion where splats go (--poses-only)");
        // Found with the old cameras, so no use with these.
        let old = out.join(POSES_FILE);
        let _ = fs::rename(&old, old.with_extension("json.prev"));
        return Ok(());
    }
    let mut poses: Poses = fs::read(out.join(POSES_FILE))
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok())
        .unwrap_or_default();
    for (i, w) in world.windows.iter().enumerate() {
        let end = world.first.get(i + 1).copied().unwrap_or(world.n);
        poses
            .windows
            .retain(|p| (p.from + p.step - w.0).abs() > 0.01);
        poses.windows.push(PoseWindow {
            from: w.0 - KNOT_S,
            secs: w.1,
            step: KNOT_S,
            knots: pb.knots[world.first[i]..end].to_vec(),
            points: seen_between(&pb, w.0, w.0 + w.1),
            clocks: names
                .iter()
                .copied()
                .zip(pb.cams.iter().map(|c| c.p[11]))
                .collect(),
        });
    }
    poses.windows.sort_by(|a, b| a.from.total_cmp(&b.from));
    save::write(&out.join(POSES_FILE), serde_json::to_vec(&poses)?)?;
    Ok(())
}

/// The camera as the other stages take it, at its own image size.
fn as_fitted(c: &Calibrated, like: &Fitted) -> Fitted {
    let col = |j: usize| [c.axes[0][j], c.axes[1][j], c.axes[2][j]];
    let (right, fwd) = (col(0), col(2));
    let (yaw, pitch) = (fwd[1].atan2(fwd[0]), fwd[2].asin());
    // The same camera without roll: its right and down axes.
    let (sy, cy) = yaw.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let flat_right = [sy, -cy, 0.0];
    let flat_down = [sp * cy, sp * sy, -cp];
    let dot = |a: V3, b: V3| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let roll = dot(right, flat_down).atan2(dot(right, flat_right));
    let k = f64::from(like.width) / W as f64;
    Fitted {
        camera: c.camera,
        pos: c.pos.map(|v| v as f32),
        yaw: yaw as f32,
        pitch: pitch as f32,
        roll: roll as f32,
        focal: (c.focal * k) as f32,
        lens: Lens {
            k: c.k.map(|v| v as f32),
            centre: [
                ((c.centre[0] - W as f64 / 2.0) / W as f64) as f32,
                ((c.centre[1] - H as f64 / 2.0) / W as f64) as f32,
            ],
        },
        ..like.clone()
    }
}

/// Points with a good fit seen between two times.
fn seen_between(pb: &Problem, from: f64, to: f64) -> Vec<[f32; 3]> {
    let e = pb.errors();
    let mut sum: HashMap<usize, (f64, usize)> = HashMap::new();
    for (o, e) in pb.obs.iter().zip(&e) {
        if o.t >= from - 0.1 && o.t <= to + 0.1 {
            let s = sum.entry(o.point).or_default();
            *s = (s.0 + e, s.1 + 1);
        }
    }
    let mut ids: Vec<usize> = sum
        .into_iter()
        .filter(|(_, (s, n))| *n >= 4 && s / (*n as f64) < 1.5)
        .map(|(i, _)| i)
        .collect();
    ids.sort_unstable();
    ids.iter()
        .map(|&i| pb.points[i].map(|v| v as f32))
        .collect()
}

/// Angle between two sets of axes, degrees.
fn turned(a: &ba::M3, b: &ba::M3) -> f64 {
    let tr: f64 = (0..3)
        .map(|j| (0..3).map(|i| a[i][j] * b[i][j]).sum::<f64>())
        .sum();
    ((tr - 1.0) / 2.0).clamp(-1.0, 1.0).acos().to_degrees()
}

/// Puts every followed point in the world with the cameras as they are.
fn place(pb: &mut Problem, world: &World, trails: &[Trail], most: usize, px: f64) {
    pb.points.clear();
    pb.obs.clear();
    let mut count: HashMap<(usize, usize), usize> = HashMap::new();
    for tr in trails {
        let Some((k0, _)) = world.knot(tr.seen[0].0) else {
            continue;
        };
        let win = world.first.partition_point(|&f| f <= k0);
        let n = count.entry((tr.cam, win)).or_default();
        if *n >= most {
            continue;
        }
        let pi = pb.points.len();
        let obs: Vec<Obs> = tr
            .seen
            .iter()
            .filter_map(|&(t, uv)| world.obs(tr.cam, pi, t, uv))
            .collect();
        if obs.len() < 4 {
            continue;
        }
        let rays: Vec<(V3, V3)> = obs
            .iter()
            .map(|o| see::ray(&pb.cams[o.cam], &o.base, &mix(pb, o), o.uv))
            .collect();
        let Some(x) = see::meet(&rays, 2.0) else {
            continue;
        };
        let miss = obs
            .iter()
            .filter_map(|o| {
                let q = see::pixel(&pb.cams[o.cam], &o.base, &mix(pb, o), x, o.uv[1])?;
                Some((q[0] - o.uv[0]).hypot(q[1] - o.uv[1]))
            })
            .fold(0.0, f64::max);
        if miss > px {
            continue;
        }
        *n += 1;
        pb.points.push(x);
        pb.obs.extend(obs);
    }
}

/// Finds points of one camera in the frames of the others, within `reach`
/// pixels of where they should be, and adds the sightings.
fn cross(
    pb: &mut Problem,
    world: &World,
    names: &[Camera],
    movers: &Movers,
    keys: &[KeyFrame],
    reach: i32,
) -> usize {
    // Start over from each point's own camera.
    let mut own: HashMap<usize, usize> = HashMap::new();
    pb.obs.iter().for_each(|o| {
        own.entry(o.point).or_insert(o.cam);
    });
    pb.obs.retain(|o| own[&o.point] == o.cam);
    let errs = pb.errors();
    let mut by: HashMap<usize, Vec<usize>> = HashMap::new();
    for (i, o) in pb.obs.iter().enumerate() {
        by.entry(o.point).or_default().push(i);
    }
    let jobs: Vec<(&usize, &Vec<usize>)> = by.iter().filter(|(_, v)| v.len() >= 5).collect();
    let pb_ref = &*pb;
    let part = jobs.len().div_ceil(6).max(1);
    let found: Vec<Obs> = std::thread::scope(|sc| {
        let hs: Vec<_> = jobs
            .chunks(part)
            .map(|js| {
                let errs = &errs;
                sc.spawn(move || {
                    let mut out = Vec::new();
                    for &(&pt, v) in js {
                        let mean = v.iter().map(|&i| errs[i]).sum::<f64>() / v.len() as f64;
                        if mean > 2.5 {
                            continue;
                        }
                        out.extend(elsewhere(pb_ref, world, names, movers, keys, pt, v, reach));
                    }
                    out
                })
            })
            .collect();
        hs.into_iter()
            .flat_map(|h| h.join().expect("match"))
            .collect()
    });
    let n = found.len();
    pb.obs.extend(found);
    pb.obs.sort_by_key(|o| o.point);
    n
}

#[allow(clippy::too_many_arguments)]
fn elsewhere(
    pb: &Problem,
    world: &World,
    names: &[Camera],
    movers: &Movers,
    keys: &[KeyFrame],
    pt: usize,
    mine: &[usize],
    reach: i32,
) -> Vec<Obs> {
    let x = pb.points[pt];
    let view = |o: &Obs| {
        let (c, _) = see::ray(&pb.cams[o.cam], &o.base, &mix(pb, o), o.uv);
        let d = [0, 1, 2].map(|i| x[i] - c[i]);
        let l = d.iter().map(|v| v * v).sum::<f64>().sqrt();
        (d.map(|v| v / l), l)
    };
    // Sightings whose whole frame was kept.
    let refs: Vec<(&Obs, &KeyFrame, V3, f64)> = mine
        .iter()
        .filter_map(|&i| {
            let o = &pb.obs[i];
            let k = keys
                .iter()
                .find(|k| k.cam == o.cam && (k.t - o.t).abs() < 1e-3)?;
            let (d, l) = view(o);
            Some((o, k, d, l))
        })
        .collect();
    let mut out = Vec::new();
    for cam in (0..names.len()).filter(|&c| refs.first().is_some_and(|r| r.0.cam != c)) {
        // The frame that sees the point most like a kept sighting did.
        let mut best: Option<(f64, &KeyFrame, usize)> = None;
        for k in keys
            .iter()
            .filter(|k| k.cam == cam && (k.t - refs[0].0.t).abs() < 8.0)
        {
            let Some(mut o) = world.obs(cam, pt, k.t, [0.0, H as f64 / 2.0]) else {
                continue;
            };
            let Some(q) = see::pixel(&pb.cams[cam], &o.base, &mix(pb, &o), x, H as f64 / 2.0)
            else {
                continue;
            };
            let m = f64::from(reach) + 24.0;
            if q[0] < m || q[1] < m || q[0] > W as f64 - m || q[1] > H as f64 - m {
                continue;
            }
            o.uv = q;
            if movers.hit(names[cam], k.t, q[0] as f32, q[1] as f32) {
                continue;
            }
            let (d, l) = view(&o);
            for (ri, r) in refs.iter().enumerate() {
                let ang = (d[0] * r.2[0] + d[1] * r.2[1] + d[2] * r.2[2])
                    .clamp(-1.0, 1.0)
                    .acos();
                let cost = ang + 0.5 * (l / r.3).ln().abs();
                if cost < 0.6 && best.is_none_or(|b| cost < b.0) {
                    best = Some((cost, k, ri));
                }
            }
        }
        let Some((_, k, ri)) = best else { continue };
        let (ro, rk, ..) = refs[ri];
        let Some(mut o) = world.obs(cam, pt, k.t, [0.0, 0.0]) else {
            continue;
        };
        if let Some((uv, _)) = see::spot(
            (&pb.cams[ro.cam], &ro.base, &mix(pb, ro), ro.uv, &rk.grey),
            (&pb.cams[cam], &o.base, &mix(pb, &o), &k.grey),
            x,
            reach,
        ) {
            o.uv = uv;
            out.push(o);
        }
    }
    out
}

/// Prints the misses per camera; returns (median, count) for each.
fn report(pb: &Problem, names: &[Camera], what: &str) -> Vec<(f64, usize)> {
    let e = pb.errors();
    let mut own: HashMap<usize, usize> = HashMap::new();
    for o in &pb.obs {
        *own.entry(o.point).or_default() |= 1 << o.cam;
    }
    let pc = |v: &mut Vec<f64>, q: f64| -> f64 {
        v.sort_by(f64::total_cmp);
        v.get(((v.len() as f64 - 1.0) * q).max(0.0) as usize)
            .copied()
            .unwrap_or(0.0)
    };
    let mut all = Vec::new();
    let mut line = String::new();
    for (i, n) in names.iter().enumerate() {
        let mut v: Vec<f64> = pb
            .obs
            .iter()
            .zip(&e)
            .filter(|(o, _)| o.cam == i)
            .map(|(_, e)| *e)
            .collect();
        let (m, p) = (pc(&mut v, 0.5), pc(&mut v, 0.9));
        line += &format!(" {n:?} {m:.2}/{p:.1} ({})", v.len());
        all.push((m, v.len()));
    }
    let shared = own.values().filter(|m| m.count_ones() > 1).count();
    eprintln!(
        "calib: {what}: miss median/p90 px (sightings):{line}; {shared} points in two cameras"
    );
    all
}

/// How the road next to the car leans against the car's own frame: height
/// per metre to the left, by the points up to 5 m to the side.
fn lean(pb: &Problem, world: &World) -> (f64, f64, usize) {
    let mut v: Vec<(f64, f64)> = Vec::new();
    let mut best: HashMap<usize, (f64, f64, f64)> = HashMap::new();
    for w in &world.windows {
        for i in 0..(w.1 * 10.0) as usize {
            let t = w.0 + i as f64 / 10.0;
            let Some((k, a)) = world.knot(t) else {
                continue;
            };
            let d: [f64; K] =
                std::array::from_fn(|j| pb.knots[k][j] + (pb.knots[k + 1][j] - pb.knots[k][j]) * a);
            let base = see::base_at(world.track, t);
            // The body leans in turns.
            if base[5].abs() > 0.02 || base[3].hypot(base[4]) < 3.0 {
                continue;
            }
            let (pos, ax) = ba::ego(&base, 0.0, &d);
            for (pi, x) in pb.points.iter().enumerate() {
                let e = ba::apply_t(&ax, [x[0] - pos[0], x[1] - pos[1], x[2] - pos[2]]);
                if e[0].abs() < 1.5 && e[1].abs() < 5.0 && e[2].abs() < 0.5 {
                    let b = best.entry(pi).or_insert((9.0, 0.0, 0.0));
                    if e[0].abs() < b.0 {
                        *b = (e[0].abs(), e[1], e[2]);
                    }
                }
            }
        }
    }
    v.extend(best.values().map(|b| (b.1, b.2)));
    // The line most points lie near (kerbs and grass stand above it).
    let mut top = (0.0, 0.0, 0usize);
    for i in -80..=80 {
        for j in -60..=60 {
            let (m, c) = (f64::from(i) * 0.001, f64::from(j) * 0.005);
            let n = v
                .iter()
                .filter(|(y, z)| (z - m * y - c).abs() < 0.03)
                .count();
            if n > top.2 {
                top = (m, c, n);
            }
        }
    }
    eprintln!(
        "calib: road leans {:.2}° to the left against the car, {:.3} m up, {} of {} points ({} left)",
        top.0.atan().to_degrees(),
        top.1,
        top.2,
        v.len(),
        v.iter().filter(|p| p.0 > 0.0).count()
    );
    (top.0.atan(), top.1, top.2)
}

/// How high the road comes out next to the car, for checking.
fn road(pb: &Problem, world: &World) {
    let mut z: Vec<f64> = Vec::new();
    let mut done = std::collections::HashSet::new();
    for o in &pb.obs {
        if !done.insert(o.point) {
            continue;
        }
        let x = pb.points[o.point];
        let near = world.windows.iter().any(|w| {
            (0..=(w.1 * 5.0) as usize).any(|i| {
                let p = world.track.at(w.0 + i as f64 / 5.0);
                (p.east - x[0]).hypot(p.north - x[1]) < 2.0
            })
        });
        if near && x[2].abs() < 0.8 {
            z.push(x[2]);
        }
    }
    z.sort_by(f64::total_cmp);
    if z.len() > 10 {
        eprintln!(
            "calib: road under the path at {:.3} m (p16 {:.3}, p84 {:.3}; {} points)",
            z[z.len() / 2],
            z[z.len() * 16 / 100],
            z[z.len() * 84 / 100],
            z.len()
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_window_starts_where_the_one_before_ends() {
        let window = |from: f64| PoseWindow {
            from: from - KNOT_S,
            secs: 30.0,
            step: KNOT_S,
            knots: vec![[0.0; K]; 303],
            points: Vec::new(),
            clocks: HashMap::new(),
        };
        let poses = Poses {
            windows: vec![window(150.0), window(180.0)],
        };
        let at = |t: f64| poses.index(t);
        assert_eq!(at(149.95), Some(0));
        assert_eq!(at(179.9), Some(0));
        assert_eq!(at(180.0), Some(1));
        assert_eq!(at(210.05), Some(1));
        assert_eq!((at(149.8), at(210.2)), (None, None));
    }

    #[test]
    fn a_camera_survives_the_trip_to_the_rig_file() {
        let like = Fitted {
            camera: Camera::LeftRepeater,
            pos: [0.9, 0.9, 0.8],
            yaw: 2.4,
            pitch: -0.1,
            roll: 0.05,
            hfov: 1.45,
            focal: 1000.0,
            width: 1448.0,
            height: 938.0,
            lens: Lens::default(),
        };
        let c = start(std::slice::from_ref(&like)).remove(0);
        let cal = Calibrated {
            camera: like.camera,
            axes: c.base,
            pos: [0.9, 0.9, 0.8],
            focal: 1040.0,
            k: [-0.07, -0.02],
            centre: [730.0, 460.0],
            clock: 0.0,
            readout: 0.0,
            miss: 0.0,
            seen: 0,
        };
        let f = as_fitted(&cal, &like);
        assert!((f.yaw - 2.4).abs() < 1e-5 && (f.pitch + 0.1).abs() < 1e-5);
        assert!((f.roll - 0.05).abs() < 1e-5, "{}", f.roll);
        // The same pixel looks the same way in both.
        let a = f.mount().ray(300.0, 200.0, 1448.0, 938.0, f.focal);
        let b = ba::apply(&cal.axes, see::unlens(&cal.cam().p, [300.0, 200.0]));
        for (x, y) in [a.x, a.y, a.z].iter().zip(b) {
            assert!((f64::from(*x) - y).abs() < 1e-4, "{a:?} {b:?}");
        }
    }
}
