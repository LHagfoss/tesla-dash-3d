//! The `objects` stage: RF-DETR on every camera, boxes placed on the flat
//! road through the rig, merged across cameras, tracked in world space and
//! smoothed (the replay is offline, so smoothing looks both ways).

use crate::detect::{Det, Detector};
use crate::kalman::{Cue, Meas, Tracker};
use crate::rig::{self, Mount};
use anyhow::{Context, Result, bail};
use std::fs;
use std::io::{BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdout, Command, Stdio};
use std::time::Instant;
use tdash_core::camera::FrontCalib;
use tdash_core::objects::{
    Class, DETECTIONS_FILE, Placed, STAGE_DIR, TRACKS_FILE, Tracks, one_each,
};
use tdash_core::track::{Pose, Track};
use tdash_core::{Camera, Drive, save};

pub struct Options {
    pub model: PathBuf,
    pub from: f64,
    pub secs: Option<f64>,
    /// Detection steps per second, per camera.
    pub rate_hz: f32,
    pub min_score: f32,
}

/// The cameras as fitted to the drive, for later stages.
pub const RIG_FILE: &str = "rig.json";

/// Further than this from the car, flat-road placement is too rough. From
/// 80 m to here puts a fifth more cars in view with no more ghosts; at 130
/// they start to jump.
const MAX_RANGE_M: f32 = 115.0;

/// Where a pixel looks, from the car as it stood at that moment.
#[derive(Clone, Copy, Debug)]
pub struct Look {
    /// Unit direction over the ground in the car's frame (forward, left).
    pub dir: (f32, f32),
    /// Climb per metre over the ground.
    pub rise: f32,
    /// How far away it meets the road, metres over the ground.
    pub ground: Option<f32>,
    /// How far to the side of our path that is, metres.
    pub aside: f32,
}

/// The cameras and the road as `tdash calibrate` measured them: the car
/// pitches and leans, the road climbs, and a degree of either moves a car
/// 30 m away by a dozen metres.
pub trait Sight {
    /// When and where the car was as `camera` took its frame labelled `t`.
    fn pose(&self, camera: Camera, t: f64) -> Option<Pose>;
    /// Through a pixel, as a share of the picture's width and height.
    fn look(&self, camera: Camera, t: f64, at: [f64; 2]) -> Option<Look>;
}

#[derive(Clone, Copy)]
struct Cam<'a> {
    camera: Camera,
    mount: Mount,
    width: f32,
    height: f32,
    focal: f32,
    /// Range correction found by checking against trusted cameras.
    scale: f32,
    /// Below 1, the camera's range counts for less (its uncertainty is
    /// divided by this); its bearing still counts in full.
    trust: f32,
    /// How far off the road-contact cue's tilt is, radians (fitted).
    tilt_sd: f32,
    sight: Option<&'a dyn Sight>,
}

impl Cam<'_> {
    /// Where pixel (u, v) of the frame labelled `t` looks: as measured, or
    /// over a flat road.
    fn look(&self, t: f64, u: f32, v: f32) -> Look {
        let share = [f64::from(u / self.width), f64::from(v / self.height)];
        if let Some(l) = self.sight.and_then(|s| s.look(self.camera, t, share)) {
            return l;
        }
        let m = &self.mount;
        let r = m.ray(u, v, self.width, self.height, self.focal);
        let flat = r.x.hypot(r.y).max(1e-4);
        let rise = r.z / flat;
        Look {
            dir: (r.x / flat, r.y / flat),
            rise,
            ground: (rise < -(0.2f32.to_radians())).then(|| -m.pos.z / rise),
            aside: (r.y / flat * m.pos.z / -rise.min(-1e-3)).abs(),
        }
    }

    /// When and where the car was for this camera's frame labelled `t`.
    fn pose(&self, track: &Track, t: f64) -> Pose {
        self.sight
            .and_then(|s| s.pose(self.camera, t))
            .unwrap_or_else(|| track.at(t))
    }
}

struct Feed {
    cam: usize,
    start: f64,
    child: Child,
    out: BufReader<ChildStdout>,
    k: usize,
}

pub fn run(
    drive_dir: &Path,
    drive: &Drive,
    track: &Track,
    sight: Option<&dyn Sight>,
    opts: &Options,
) -> Result<usize> {
    let mut det = Detector::load(&opts.model)?;
    let side = det.side;
    let end = opts.secs.map_or(f64::INFINITY, |s| opts.from + s);

    let mut cams = cams_of(drive, sight)?;
    let measured = use_measured(drive_dir, &mut cams);
    eprintln!(
        "objects: {} cameras, {} at {side} px, {} Hz",
        cams.len(),
        opts.model.display(),
        opts.rate_hz
    );

    let dir = drive_dir.join(STAGE_DIR);
    fs::create_dir_all(&dir)?;
    let dets_path = dir.join(DETECTIONS_FILE);
    let mut raw = save::Part::new(&dets_path)?;
    let mut boxes_n = 0;
    let mut placed: Vec<Placed> = Vec::new();
    let frame_len = side * side * 3;
    let mut buf = vec![0u8; frame_len];
    let started = Instant::now();
    let (mut images, mut placed_n, mut model_s) = (0usize, 0usize, 0.0f64);

    for (si, set) in drive.clips.iter().enumerate() {
        let next = drive
            .clips
            .get(si + 1)
            .map_or(f64::INFINITY, |s| s.offset_s);
        if next <= opts.from || set.offset_s >= end {
            continue;
        }
        let mut feeds: Vec<Feed> = Vec::new();
        for (ci, cam) in cams.iter().enumerate() {
            let Some(file) = set.files.iter().find(|f| f.camera == cam.camera) else {
                continue;
            };
            let path = PathBuf::from(&file.path);
            if !path.is_file() {
                continue;
            }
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
                .arg(&path)
                .arg("-vf")
                .arg(format!(
                    "{},scale={side}:{side}:flags=bilinear",
                    tdash_core::video::fps_filter(f64::from(opts.rate_hz))
                ))
                .args(["-pix_fmt", "rgb24", "-f", "rawvideo", "-"])
                .stdout(Stdio::piped())
                .spawn()
                .context("running ffmpeg")?;
            let out = BufReader::with_capacity(frame_len * 2, child.stdout.take().expect("piped"));
            feeds.push(Feed {
                cam: ci,
                start: start + local,
                child,
                out,
                k: 0,
            });
        }
        'steps: loop {
            let mut step: Vec<Placed> = Vec::new();
            let mut alive = 0;
            let mut step_t = f64::NAN;
            for feed in &mut feeds {
                if feed.out.read_exact(&mut buf).is_err() {
                    continue;
                }
                alive += 1;
                let t = feed.start + feed.k as f64 / f64::from(opts.rate_hz);
                feed.k += 1;
                if t >= end || t >= next {
                    break 'steps;
                }
                step_t = t;
                let cam = &cams[feed.cam];
                let t0 = Instant::now();
                let dets = det.detect(&[&buf], &[(cam.width, cam.height)], opts.min_score)?;
                model_s += t0.elapsed().as_secs_f64();
                images += 1;
                let pose = track.at(t);
                for d in &dets[0] {
                    if driver(d, &dets[0]) {
                        continue;
                    }
                    let mut p = Placed {
                        t_s: t,
                        camera: cam.camera,
                        class: d.class,
                        score: d.score,
                        bbox: [d.x0, d.y0, d.x1, d.y1],
                        east: 0.0,
                        north: 0.0,
                        range: 0.0,
                        unplaced: false,
                    };
                    // First placement, before the tilt fit, for checking.
                    let m = measure(cam, feed.cam, &p, &cam.pose(track, t));
                    if let Some(m) = m {
                        (p.east, p.north) = (m.east, m.north);
                        p.range = (m.east - pose.east).hypot(m.north - pose.north) as f32;
                    } else {
                        p.unplaced = true;
                    }
                    serde_json::to_writer(&mut raw, &p)?;
                    raw.write_all(b"\n")?;
                    boxes_n += 1;
                    if !p.unplaced {
                        step.push(p);
                    }
                }
            }
            if alive == 0 {
                break;
            }
            placed_n += step.len();
            placed.append(&mut step);
            if (step_t * 0.1).floor() != ((step_t - 1.0 / f64::from(opts.rate_hz)) * 0.1).floor() {
                eprintln!(
                    "objects: t {step_t:.1} s, {images} images, {:.0} ms each, {placed_n} boxes",
                    model_s * 1e3 / images.max(1) as f64,
                );
            }
        }
        for mut f in feeds {
            let _ = f.child.kill();
            let _ = f.child.wait();
        }
    }
    save::shrunk("boxes", boxes_n, save::lines(&dets_path))?;
    raw.keep()?;
    eprintln!(
        "objects: {images} images in {:.0} s ({:.0} ms each), {placed_n} placed boxes",
        started.elapsed().as_secs_f64(),
        model_s * 1e3 / images.max(1) as f64
    );
    write_tracks(&dir, placed, &mut cams, measured, track, opts)
}

/// Redoes calibration, placement and tracking from the saved detections,
/// without running the detector again (seconds instead of minutes).
pub fn retrack(
    drive_dir: &Path,
    drive: &Drive,
    track: &Track,
    sight: Option<&dyn Sight>,
    opts: &Options,
) -> Result<usize> {
    let dir = drive_dir.join(STAGE_DIR);
    let text = fs::read_to_string(dir.join(DETECTIONS_FILE))
        .context("no saved detections; run `tdash objects` first")?;
    let placed: Vec<Placed> = text
        .lines()
        .filter_map(|l| serde_json::from_str(l).ok())
        .filter(|p: &Placed| p.score >= opts.min_score)
        .collect();
    let mut cams = cams_of(drive, sight)?;
    let measured = use_measured(drive_dir, &mut cams);
    write_tracks(&dir, placed, &mut cams, measured, track, opts)
}

/// Fits each camera's tilt, places every box again with it, tracks and
/// writes the tracks.
fn write_tracks(
    dir: &Path,
    placed: Vec<Placed>,
    cams: &mut [Cam<'_>],
    measured: bool,
    track: &Track,
    opts: &Options,
) -> Result<usize> {
    let mut placed = one_each(placed);
    for cam in cams.iter_mut() {
        let boxes: Vec<&Placed> = placed.iter().filter(|p| p.camera == cam.camera).collect();
        let (fix, roll, n) = calibrate_tilt(
            &Cam {
                sight: None,
                ..*cam
            },
            &boxes,
        );
        // Measured from the footage: the boxes only say how far to trust
        // where a box meets the road.
        let (fix, roll) = if measured { (0.0, 0.0) } else { (fix, roll) };
        cam.mount.pitch += fix;
        cam.mount.roll += roll;
        if n >= CALIB_MIN {
            cam.tilt_sd = tilt_spread(cam, &boxes);
        }
        let note = if n < CALIB_MIN {
            " (too few, kept)"
        } else {
            ""
        };
        if std::env::var_os("TDASH_CUES").is_some() {
            for (lo, hi) in [
                (4.0, 10.0),
                (10.0, 20.0),
                (20.0, 30.0),
                (30.0, 45.0),
                (45.0, 70.0),
            ] {
                let mut v: Vec<f32> = boxes
                    .iter()
                    .filter(|p| p.class == Class::Car && p.score > 0.6)
                    .filter(|p| p.bbox[0] > 3.0 && p.bbox[2] < cam.width - 3.0)
                    .filter(|p| p.bbox[3] < cam.height * 0.985)
                    .filter_map(|p| cues(cam, p.t_s, p.bbox, Class::Car))
                    .filter(|q| q.size.is_some_and(|s| s > lo && s < hi))
                    .map(|q| q.ground.map_or(9.0, |g| (g / q.size.unwrap()).ln()))
                    .collect();
                v.sort_by(f32::total_cmp);
                if v.len() > 20 {
                    let q = |f: f32| v[(f * (v.len() - 1) as f32) as usize].exp();
                    eprintln!(
                        "   {lo:2}-{hi:2} m, {:4} boxes: road over size {:.2} {:.2} {:.2}",
                        v.len(),
                        q(0.16),
                        q(0.5),
                        q(0.84)
                    );
                }
            }
        }
        eprintln!(
            "objects: {:?} tilt {:+.2}°, roll {:+.2}°, ± {:.2}° from {n} cars{note}",
            cam.camera,
            fix.to_degrees(),
            roll.to_degrees(),
            cam.tilt_sd.to_degrees(),
        );
    }

    let cam_ix = |c: Camera| cams.iter().position(|k| k.camera == c);
    placed.sort_by(|a, b| {
        a.t_s
            .total_cmp(&b.t_s)
            .then(cam_ix(a.camera).cmp(&cam_ix(b.camera)))
    });

    // Range from each camera, checked against cameras already trusted:
    // the front first (its tilt and focal length are checked against lane
    // widths), then the pillars it overlaps, then the rest.
    let stages: [&[Camera]; 2] = [
        &[Camera::LeftPillar, Camera::RightPillar],
        &[Camera::LeftRepeater, Camera::RightRepeater, Camera::Back],
    ];
    let mut trusted = vec![Camera::Front];
    for stage in stages {
        for cam in cams.iter_mut() {
            cam.trust = if trusted.contains(&cam.camera) {
                1.0
            } else {
                0.15
            };
        }
        let (_, res) = run_tracker(&placed, cams, track).finish(track, cams.len());
        for (cam, r) in cams.iter_mut().zip(&res) {
            if !stage.contains(&cam.camera) {
                continue;
            }
            let (k, n) = r.range_ratio();
            // The rig's yaw is another car's: turn the camera so its boxes
            // sit where the trusted cameras put the same cars.
            let (yaw_err, _) = r.bearing_error();
            if n >= SCALE_MIN && !measured {
                cam.scale = (cam.scale / k as f32).clamp(0.5, 2.5);
                cam.mount.yaw -= (yaw_err as f32).clamp(-YAW_MAX, YAW_MAX);
            }
            eprintln!(
                "objects: {:?} range x{:.2}, yaw {:+.2}° from {n} boxes near trusted ones{}",
                cam.camera,
                cam.scale,
                -yaw_err.to_degrees(),
                if n < SCALE_MIN {
                    " (too few, kept)"
                } else {
                    ""
                }
            );
        }
        trusted.extend_from_slice(stage);
    }
    for cam in cams.iter_mut() {
        cam.trust = 1.0;
    }

    let fitted: Vec<rig::Fitted> = cams
        .iter()
        .map(|c| rig::Fitted {
            camera: c.camera,
            pos: [c.mount.pos.x, c.mount.pos.y, c.mount.pos.z],
            yaw: c.mount.yaw,
            pitch: c.mount.pitch,
            roll: c.mount.roll,
            hfov: c.mount.hfov,
            focal: c.focal,
            width: c.width,
            height: c.height,
            lens: c.mount.lens,
        })
        .collect();
    save::write(&dir.join(RIG_FILE), serde_json::to_vec_pretty(&fitted)?)?;

    let tracker = run_tracker(&placed, cams, track);
    if let Some(path) = std::env::var_os("TDASH_DUMP_TRACKING") {
        fs::write(path, tracker.dump())?;
    }
    let (ranged, seen) = (std::cell::Cell::new(0), std::cell::Cell::new(0));
    let own = |boxes: &[Meas]| {
        let better = own_height(cams, boxes);
        if boxes[0].cue.is_some() {
            seen.set(seen.get() + 1);
            ranged.set(ranged.get() + usize::from(better.is_some()));
        }
        better
    };
    let (tracks, res) = tracker.finish_with(track, cams.len(), Some(&own));
    let found = tracks.len();
    let tracks = crate::audit::prune(track, &fitted, &placed, tracks);
    eprintln!(
        "objects: {} of {found} tracks backed up by their own boxes",
        tracks.len()
    );
    eprintln!(
        "objects: {} of {} road-user tracks ranged from their own height",
        ranged.get(),
        seen.get()
    );
    for (cam, r) in cams.iter().zip(&res) {
        let (med, p90) = r.spread();
        eprintln!(
            "objects: {:?} {} boxes on tracks, {med:.1} m from the smoothed path median, {p90:.1} m p90",
            cam.camera, r.n
        );
    }
    let n = tracks.len();
    let mut durations: Vec<f64> = tracks
        .iter()
        .map(|t| t.points.last().map_or(0.0, |p| p.t_s) - t.points[0].t_s)
        .collect();
    durations.sort_by(f64::total_cmp);
    let out = Tracks {
        model: opts.model.display().to_string(),
        rate_hz: opts.rate_hz,
        tracks,
    };
    let path = dir.join(TRACKS_FILE);
    let old = fs::read(&path)
        .ok()
        .and_then(|b| serde_json::from_slice::<Tracks>(&b).ok());
    save::shrunk("tracks", n, old.map(|o| o.tracks.len()))?;
    save::write(&path, serde_json::to_vec(&out)?)?;
    if !durations.is_empty() {
        eprintln!(
            "objects: {n} tracks, lasting {:.1} s median, {:.1} s at p90",
            durations[durations.len() / 2],
            durations[durations.len() * 9 / 10]
        );
    }
    Ok(n)
}

/// Where `tdash calibrate` leaves the cameras it measured.
pub const MEASURED_RIG: &str = "stages/calib/rig.json";

/// Takes the cameras from `tdash calibrate` when it has been run.
fn use_measured(drive_dir: &Path, cams: &mut [Cam<'_>]) -> bool {
    let Some(rig) = fs::read(drive_dir.join(MEASURED_RIG))
        .ok()
        .and_then(|b| serde_json::from_slice::<Vec<rig::Fitted>>(&b).ok())
    else {
        return false;
    };
    let all = cams
        .iter()
        .all(|c| rig.iter().any(|r| r.camera == c.camera));
    if !all {
        return false;
    }
    for c in cams.iter_mut() {
        if let Some(r) = rig.iter().find(|r| r.camera == c.camera) {
            c.mount = r.mount();
            c.focal = r.focal * c.width / r.width;
        }
    }
    eprintln!("objects: cameras as measured by `tdash calibrate`");
    true
}

/// Boxes needed to correct a camera's range.
const SCALE_MIN: usize = 40;

/// Feeds the boxes (sorted by time) to a fresh tracker, one camera frame at
/// a time at that frame's own time.
fn run_tracker(placed: &[Placed], cams: &[Cam], track: &Track) -> Tracker {
    // Every camera frame: when it was really taken, and its boxes.
    let mut frames: Vec<(Pose, Vec<Meas>)> = Vec::new();
    let mut i = 0;
    while i < placed.len() {
        let (t, camera) = (placed[i].t_s, placed[i].camera);
        let mut j = i;
        while j < placed.len() && placed[j].t_s == t && placed[j].camera == camera {
            j += 1;
        }
        if let Some(ci) = cams.iter().position(|k| k.camera == camera) {
            let pose = cams[ci].pose(track, t);
            let boxes = placed[i..j]
                .iter()
                .filter_map(|p| measure(&cams[ci], ci, p, &pose))
                .collect();
            frames.push((pose, boxes));
        }
        i = j;
    }
    frames.sort_by(|a, b| a.0.t_s.total_cmp(&b.0.t_s));
    let mut tracker = Tracker::default();
    for (pose, boxes) in &frames {
        tracker.frame(pose, boxes);
    }
    tracker
}

/// Typical height and how much it varies (fraction), for range from size.
fn height_of(c: Class) -> (f32, f32) {
    match c {
        Class::Car => (1.5, 0.15),
        Class::Person => (1.7, 0.15),
        Class::Bicycle | Class::Motorcycle => (1.6, 0.2),
        Class::Truck => (2.2, 0.4),
        Class::Bus => (3.2, 0.15),
        // Housings run 0.75 to 1.3 m (8 or 12 inch lenses, backplates).
        Class::TrafficLight => (1.0, 0.3),
        Class::StopSign => (0.8, 0.15),
        Class::FireHydrant => (0.75, 0.2),
    }
}

/// The two range cues for one box, from the camera: where its bottom meets
/// the road, and its height. Also the bearing of the bottom middle.
struct Cues {
    /// Unit direction across the road plane (forward, left).
    dir: (f32, f32),
    ground: Option<f32>,
    /// How far from our path that is, metres.
    aside: f32,
    size: Option<f32>,
    /// Metres the box spans top to bottom per metre away, if its top is in
    /// view.
    span: Option<f32>,
    /// Angle between the box's sides, radians.
    wide: f32,
    /// Height of the box's middle above the road, metres, for objects up
    /// on poles.
    elev: Option<f32>,
}

fn cues(cam: &Cam, t: f64, b: [f32; 4], class: Class) -> Option<Cues> {
    if !class.on_ground() {
        return cues_up(cam, t, b, class);
    }
    let [x0, y0, x1, y1] = b;
    let u = (x0 + x1) / 2.0;
    let bottom = cam.look(t, u, y1);
    let span = (y0 > 3.0)
        .then(|| cam.look(t, u, y0).rise - bottom.rise)
        .filter(|s| *s > 1e-3);
    Some(Cues {
        dir: bottom.dir,
        ground: bottom.ground,
        aside: bottom.aside,
        size: span.map(|s| height_of(class).0 / s),
        span,
        wide: {
            let v = (y0 + y1) / 2.0;
            let (l, r) = (cam.look(t, x0, v).dir, cam.look(t, x1, v).dir);
            (l.0 * r.0 + l.1 * r.1).clamp(-1.0, 1.0).acos()
        },
        elev: None,
    })
}

/// Cues for a light or sign up on a pole: its bottom is not on the road,
/// so range comes from its size alone (the longer side of the box, which
/// also covers lights mounted sideways), and its middle gives its height.
fn cues_up(cam: &Cam, t: f64, b: [f32; 4], class: Class) -> Option<Cues> {
    let [x0, y0, x1, y1] = b;
    // Cut by the image edge: the size is not the object's.
    if x0 < 3.0 || y0 < 3.0 || x1 > cam.width - 3.0 {
        return None;
    }
    let (u, v) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
    let mid = cam.look(t, u, v);
    let (left, right) = (cam.look(t, x0, v).dir, cam.look(t, x1, v).dir);
    let wide = (left.0 * right.0 + left.1 * right.1)
        .clamp(-1.0, 1.0)
        .acos();
    let span = (cam.look(t, u, y0).rise - cam.look(t, u, y1).rise).max(wide);
    let range = height_of(class).0 / span.max(1e-4);
    Some(Cues {
        dir: mid.dir,
        ground: None,
        aside: 0.0,
        size: Some(range),
        span: None,
        wide,
        elev: Some(cam.mount.pos.z + range * mid.rise),
    })
}

/// Cars needed to fit a camera's tilt.
const CALIB_MIN: usize = 60;
/// Largest tilt correction allowed, radians.
const CALIB_MAX: f32 = 6.0 * std::f32::consts::PI / 180.0;

/// Largest yaw correction allowed, radians.
const YAW_MAX: f32 = 5.0 * std::f32::consts::PI / 180.0;

/// Largest roll correction allowed, radians.
const ROLL_MAX: f32 = 8.0 * std::f32::consts::PI / 180.0;

/// The tilt and roll corrections that make the road-contact range agree
/// with the range from car height, over all whole, confident car boxes:
/// the rig comes from another car, and a degree of tilt moves a car 20 m
/// away by several metres; roll tilts the horizon across the image, so
/// cars on one side come out too near and on the other too far. Returns
/// the corrections (radians) and the cars used.
fn calibrate_tilt(cam: &Cam, boxes: &[&Placed]) -> (f32, f32, usize) {
    let whole: Vec<[f32; 4]> = boxes
        .iter()
        .filter(|p| p.class == Class::Car && p.score >= 0.6)
        .map(|p| p.bbox)
        .filter(|b| b[0] > 3.0 && b[1] > 3.0 && b[2] < cam.width - 3.0 && b[3] < cam.height * 0.985)
        .collect();
    let n = whole.len();
    if n < CALIB_MIN {
        return (0.0, 0.0, n);
    }
    // At most about 600 boxes, spread over the drive.
    let sample: Vec<[f32; 4]> = whole.iter().step_by(n.div_ceil(600)).copied().collect();
    // Median disagreement |log(ground / size)|.
    let cost = |pitch: f32, roll: f32| {
        let mut c = *cam;
        c.mount.pitch += pitch;
        c.mount.roll += roll;
        let mut v: Vec<f32> = sample
            .iter()
            .filter_map(|b| {
                let q = cues(&c, 0.0, *b, Class::Car)?;
                let s = q.size?;
                // A ray at or above the horizon: the road says "far".
                Some(q.ground.map_or(5.0, |g| (g / s).ln().abs()))
            })
            .collect();
        if v.len() * 2 < sample.len() {
            return f32::INFINITY;
        }
        v.sort_by(f32::total_cmp);
        v[v.len() / 2]
    };
    // Coarse grid, then finer around the best.
    let deg = std::f32::consts::PI / 180.0;
    let mut best = (cost(0.0, 0.0), 0.0f32, 0.0f32);
    for (step_p, step_r, span_p, span_r) in [
        (0.5 * deg, 1.0 * deg, CALIB_MAX, ROLL_MAX),
        (0.1 * deg, 0.25 * deg, 0.5 * deg, 1.0 * deg),
    ] {
        let (cp, cr) = (best.1, best.2);
        let np = (span_p / step_p).round() as i32;
        let nr = (span_r / step_r).round() as i32;
        for i in -np..=np {
            for j in -nr..=nr {
                let (p, r) = (cp + i as f32 * step_p, cr + j as f32 * step_r);
                if p.abs() > CALIB_MAX || r.abs() > ROLL_MAX {
                    continue;
                }
                let c = cost(p, r);
                if c < best.0 {
                    best = (c, p, r);
                }
            }
        }
    }
    (best.1, best.2, n)
}

/// The rear camera only places objects within this angle of straight back.
const BACK_CONE: f32 = 30.0 * std::f32::consts::PI / 180.0;

/// Smallest tilt uncertainty assumed, radians.
const TILT_SD_MIN: f32 = 0.15 * std::f32::consts::PI / 180.0;

/// How well the ground's height is known, metres: on the road we drove, and
/// how much worse for every metre past `ASIDE_M` beside it (the far
/// carriageway and the yards lie higher or lower).
const ROAD_UP_SD_M: f32 = 0.05;
const ASIDE_M: f32 = 4.5;
const ASIDE_UP_SD: f32 = 0.04;

/// Uncertainty of a road-contact range `g` found `aside` metres from our
/// path, metres: a tilt error moves it by about g² / height per radian, a
/// height error by g / height per metre, plus two pixels of box edge.
fn ground_sd(cam: &Cam, g: f32, aside: f32) -> f32 {
    let angle = cam.tilt_sd + 2.0 / cam.focal;
    let up = ROAD_UP_SD_M + ASIDE_UP_SD * (aside - ASIDE_M).clamp(0.0, 20.0);
    let h = cam.mount.pos.z;
    (g * g / h * angle).hypot(g / h * up).max(0.1)
}

/// How much to trust a camera's road-contact cue: the tilt uncertainty at
/// which its disagreements with the size cue look like chance. Lens
/// errors away from the image centre, slopes and bumps all show up here.
fn tilt_spread(cam: &Cam, boxes: &[&Placed]) -> f32 {
    let size_rel = height_of(Class::Car).1;
    let pairs: Vec<(f32, f32, f32)> = boxes
        .iter()
        .filter(|p| p.class == Class::Car && p.score >= 0.6)
        .filter(|p| {
            let b = p.bbox;
            b[0] > 3.0 && b[1] > 3.0 && b[2] < cam.width - 3.0 && b[3] < cam.height * 0.985
        })
        .filter_map(|p| {
            let q = cues(cam, p.t_s, p.bbox, Class::Car)?;
            Some((q.ground?, q.size?, q.aside))
        })
        .collect();
    if pairs.len() < CALIB_MIN {
        return TILT_SD_MIN;
    }
    // Median normalised disagreement; 0.674 for a unit normal.
    let median_z = |tilt: f32| {
        let c = Cam {
            tilt_sd: tilt,
            ..*cam
        };
        let mut z: Vec<f32> = pairs
            .iter()
            .map(|&(g, s, aside)| {
                let rel_g = ground_sd(&c, g, aside) / g;
                ((g / s).ln() / rel_g.hypot(size_rel)).abs()
            })
            .collect();
        z.sort_by(f32::total_cmp);
        z[z.len() / 2]
    };
    let (mut lo, mut hi) = (TILT_SD_MIN, 8.0f32.to_radians());
    if median_z(lo) <= 0.674 {
        return lo;
    }
    for _ in 0..30 {
        let mid = 0.5 * (lo + hi);
        if median_z(mid) > 0.674 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    hi
}

/// Someone seen inside a vehicle, not out on the street: most of the box
/// lies in the vehicle's, well above its wheels.
fn driver(d: &Det, all: &[Det]) -> bool {
    d.class == Class::Person
        && all.iter().any(|v| {
            let (w, h) = (d.x1 - d.x0, d.y1 - d.y0);
            let x = d.x1.min(v.x1) - d.x0.max(v.x0);
            let y = d.y1.min(v.y1) - d.y0.max(v.y0);
            matches!(v.class, Class::Car | Class::Truck | Class::Bus)
                && x > 0.0
                && y > 0.0
                && x * y > 0.8 * w * h
                && d.y1 < v.y1 - 0.2 * (v.y1 - v.y0)
        })
}

/// Sideways from our middle to the middle of a car in the next lane, and
/// to its near side, metres.
const BESIDE_M: f32 = 3.6;
const BESIDE_NEAR_M: f32 = 2.65;
/// How far off that may be, metres.
const BESIDE_SD_M: f32 = 0.7;
/// A box at least this share of the image wide is right beside us.
const BESIDE_WIDE: f32 = 0.15;

/// A box this near the picture's edge is cut off by it, pixels.
const EDGE_PX: f32 = 3.0;
/// Sideways to the visible wheels of a car in the next lane, metres.
const NEXT_LANE_M: std::ops::Range<f32> = 1.2..4.6;

/// A vehicle so close beside us that it is cut off by the picture, its
/// wheels below it or one end beside it: it is in the next lane, and the
/// box's left and right ends say how far along. One end is out of the picture as often as not; the car's length
/// then gives the other.
fn beside(cam: &Cam, ci: usize, p: &Placed, pose: &Pose) -> Option<Meas> {
    let side = match cam.camera {
        Camera::LeftPillar | Camera::LeftRepeater => 1.0f32,
        Camera::RightPillar | Camera::RightRepeater => -1.0,
        // From the front, the side it is leaving the picture on.
        Camera::Front if p.bbox[0] < EDGE_PX => 1.0,
        Camera::Front if p.bbox[2] > cam.width - EDGE_PX => -1.0,
        _ => return None,
    };
    let [x0, y0, x1, y1] = p.bbox;
    if !matches!(p.class, Class::Car | Class::Truck | Class::Bus) {
        return None;
    }
    let m = &cam.mount;
    let ray = |u: f32| m.ray(u, (y0 + y1) / 2.0, cam.width, cam.height, cam.focal);
    // How far round from straight ahead a column looks.
    let round = |u: f32| (ray(u).y * side).atan2(ray(u).x);
    // How far ahead the ray through a column meets the car's rear or front
    // end: the corner seen outermost is on the car's near side, unless the
    // whole car is beyond the camera that way, when it is on the far side.
    let reach = |u: f32, rear: bool| {
        let r = ray(u);
        let at = |y: f32| {
            let t = (side * y - m.pos.y) / r.y;
            (r.y * side > 0.15 && t > 0.0).then_some(m.pos.x + t * r.x)
        };
        let near = at(BESIDE_NEAR_M)?;
        if (near > m.pos.x) == rear {
            at(2.0 * BESIDE_M - BESIDE_NEAR_M)
        } else {
            Some(near)
        }
    };
    let len = p.class.size().0;
    let cut = |u: f32| u < EDGE_PX || u > cam.width - EDGE_PX;
    let (rear, front) = if round(x0) > round(x1) {
        (x0, x1)
    } else {
        (x1, x0)
    };
    let end = |u: f32, rear: bool| reach(u, rear).filter(|_| !cut(u));
    let (x, sd) = match [end(rear, true), end(front, false)] {
        [Some(a), Some(b)] => ((a + b) / 2.0, 0.8),
        [Some(a), None] => (a + len / 2.0, 1.2),
        [None, Some(b)] => (b - len / 2.0, 1.2),
        [None, None] => {
            let mid = ray((x0 + x1) / 2.0);
            let t = (side * BESIDE_M - m.pos.y) / mid.y;
            if mid.y * side < 0.15 || t <= 0.0 {
                return None;
            }
            (m.pos.x + t * mid.x, 2.0)
        }
    };
    if x.abs() > 15.0 {
        return None;
    }
    let y = side * BESIDE_M;
    let (sh, ch) = pose.heading.sin_cos();
    let (fx, fy) = (f64::from(x), f64::from(y));
    let (along, across) = (f64::from(sd * sd), f64::from(BESIDE_SD_M * BESIDE_SD_M));
    let (cx, cy) = (f64::from(m.pos.x), f64::from(m.pos.y));
    Some(Meas {
        from: [
            pose.east + cx * sh - cy * ch,
            pose.north + cx * ch + cy * sh,
        ],
        trusted: cam.trust >= 1.0,
        height: None,
        elev: None,
        cue: None,
        t: pose.t_s,
        cam: ci,
        class: p.class,
        score: p.score,
        east: pose.east + fx * sh - fy * ch,
        north: pose.north + fx * ch + fy * sh,
        // Forward is (sin h, cos h) in (east, north), left (-cos h, sin h).
        cov: [
            [
                along * sh * sh + across * ch * ch,
                (along - across) * sh * ch,
            ],
            [
                (along - across) * sh * ch,
                along * ch * ch + across * sh * sh,
            ],
        ],
    })
}

/// Puts a box on the road. Range blends two cues by their uncertainty:
/// where the box's bottom meets the flat road (sharp close by, poor far
/// away, where a small tilt error moves it a lot) and the object's typical
/// height (about as good at any range). The centre is then half the
/// object's depth further along the line of sight. The covariance is long
/// along the line of sight and narrow across it.
fn measure(cam: &Cam, ci: usize, p: &Placed, pose: &Pose) -> Option<Meas> {
    let b = p.bbox;
    // Boxes cut off by the image bottom have no ground contact or height.
    if b[3] > cam.height * 0.985 {
        let wide = b[2] - b[0] >= BESIDE_WIDE * cam.width;
        return wide.then(|| beside(cam, ci, p, pose)).flatten();
    }
    let mut q = cues(cam, p.t_s, b, p.class)?;
    let m = &cam.mount;
    // Boxes cut by an image side: the middle is not the object's middle.
    let cut = b[0] < EDGE_PX || b[2] > cam.width - EDGE_PX;
    let mut is_beside = None;
    if cut && p.class.on_ground() {
        // Part of a car, or a bumper for its wheels, both look too far
        // away, so the nearer of the two is closer to the truth.
        let near = q.ground.into_iter().chain(q.size).reduce(f32::min)?;
        let lane = NEXT_LANE_M.contains(&(m.pos.y + q.dir.1 * near).abs());
        if lane && let Some(x) = beside(cam, ci, p, pose) {
            let ahead = rear_seen(cam, p);
            if ahead <= 0.0 {
                return Some(x);
            }
            is_beside = Some((x, 1.0 - f64::from(ahead)));
        }
        q.ground = q.ground.filter(|g| *g <= near);
        q.size = q.size.filter(|s| *s <= near);
        q.span = None;
    }
    // The rear fisheye is poor away from its axis (near the horizon at
    // its top corners); the repeaters see those directions better.
    if cam.camera == Camera::Back && q.dir.0 > -(BACK_CONE.cos()) {
        return None;
    }
    let ground = q.ground.map(|g| (g, ground_sd(cam, g, q.aside)));
    let size = q.size.map(|s| (s, s * height_of(p.class).1));
    let (range, range_sd) = match (ground, size) {
        (Some((g, gs)), Some((s, ss))) => {
            let (wg, ws) = (1.0 / (gs * gs), 1.0 / (ss * ss));
            ((g * wg + s * ws) / (wg + ws), (1.0 / (wg + ws)).sqrt())
        }
        (Some(g), None) => g,
        (None, Some(s)) => s,
        (None, None) => return None,
    };
    let (range, range_sd) = (range * cam.scale, range_sd * cam.scale / cam.trust);
    let cue_ground = ground.map(|(g, gs)| (g * cam.scale, gs * cam.scale));
    let (ux, uy) = q.dir;
    let (len, wid, _) = p.class.size();
    let push = ux.abs() * len / 2.0 + uy.abs() * wid / 2.0;
    let d = range + push;
    let (x, y) = (m.pos.x + ux * d, m.pos.y + uy * d);
    let from_car = x.hypot(y);
    if (x.abs() < 2.8 && y.abs() < 1.2) || from_car > MAX_RANGE_M {
        return None;
    }
    let along = range_sd * range_sd + 0.25;
    let across_sd = d * 1.0f32.to_radians() + if cut { 0.5 * len } else { 0.0 } + 0.3;
    let across = across_sd * across_sd;
    let (sh, ch) = pose.heading.sin_cos();
    let (sh, ch) = (sh as f32, ch as f32);
    // Forward is (sin h, cos h) in (east, north); left is (-cos h, sin h).
    let world = |fx: f32, fy: f32| (fx * sh - fy * ch, fx * ch + fy * sh);
    let (ae, an) = world(ux, uy);
    let (ce, cn) = world(-uy, ux);
    let cov = [
        [
            f64::from(along * ae * ae + across * ce * ce),
            f64::from(along * ae * an + across * ce * cn),
        ],
        [
            f64::from(along * ae * an + across * ce * cn),
            f64::from(along * an * an + across * cn * cn),
        ],
    ];
    let (we, wn) = world(x, y);
    let (fe, fn_) = world(m.pos.x, m.pos.y);
    let placed = Meas {
        from: [pose.east + f64::from(fe), pose.north + f64::from(fn_)],
        trusted: cam.trust >= 1.0,
        height: q.span.map(|s| s * range),
        elev: q.elev,
        cue: p.class.on_ground().then_some(Cue {
            ground: cue_ground,
            span: q.span,
            wide: (!cut).then_some(q.wide),
            push,
            across,
        }),
        t: pose.t_s,
        cam: ci,
        class: p.class,
        score: p.score,
        east: pose.east + f64::from(we),
        north: pose.north + f64::from(wn),
        cov,
    };
    // On its way from beside us to ahead of us.
    Some(match is_beside {
        Some((x, w)) if w > 0.0 => {
            let mix = |a: f64, b: f64| w * a + (1.0 - w) * b;
            Meas {
                cue: None,
                east: mix(x.east, placed.east),
                north: mix(x.north, placed.north),
                cov: std::array::from_fn(|i| {
                    std::array::from_fn(|j| mix(x.cov[i][j], placed.cov[i][j]))
                }),
                ..placed
            }
        }
        _ => placed,
    })
}

/// How much of the rear (or front) of a vehicle that the front picture's
/// side cuts off is in view, 0 to 1. Beside us only a sliver of its other
/// end shows, tall and thin; from ahead the box is about as wide for its
/// height as the vehicle is, and stands on its near end's wheels.
fn rear_seen(cam: &Cam, p: &Placed) -> f32 {
    if cam.camera != Camera::Front || p.bbox[1] < EDGE_PX {
        return 0.0;
    }
    let [x0, y0, x1, y1] = p.bbox;
    let (_, wide, high) = p.class.size();
    let shape = (x1 - x0) / (y1 - y0).max(1.0) / (wide / high);
    ((shape - 0.45) / 0.5).clamp(0.0, 1.0)
}

/// How much one box's height (from its road contact) is off on its own,
/// as a share of it, and how many boxes in a row are wrong together.
const OWN_BOX_SD: f32 = 0.08;
const OWN_ALIKE: f32 = 4.0;
/// How well the range from a track's own height is known at best, as a
/// share of it: boxes are that loose around cars.
const OWN_RANGE_REL_SD: f32 = 0.05;
/// Beyond this spread of its own height a track is left as it is.
const OWN_KNOWN: f32 = 0.11;

/// Range for one track's boxes from the track's own height instead of the
/// class's typical one.
///
/// Where a box meets the road gives its range, and with it how tall the
/// object is; seen over a whole track that is known far better than from
/// any one box, and better than "cars are 1.5 m tall" (an SUV is 1.8 m, and
/// read a fifth too near). The height then gives the range in every box,
/// from every camera, at any distance.
fn own_height(cams: &[Cam], boxes: &[Meas]) -> Option<Vec<Meas>> {
    let trucks = boxes.iter().filter(|m| m.class == Class::Truck).count();
    let class = match boxes[0].class {
        Class::Car | Class::Truck if 2 * trucks > boxes.len() => Class::Truck,
        Class::Truck => Class::Car,
        c => c,
    };
    let (usual, spread) = height_of(class);
    // Weighted mean of log heights, the usual one counting as one sighting.
    let (mut w, mut sum) = (1.0 / (spread * spread), usual.ln() / (spread * spread));
    let mut heights: Vec<(f32, f32)> = boxes
        .iter()
        .filter_map(|m| {
            let cue = m.cue?;
            let ((g, sd), span) = (cue.ground?, cue.span?);
            let sd = (sd / g).hypot(OWN_BOX_SD);
            Some(((span * g).ln(), sd)).filter(|(h, _)| h.is_finite())
        })
        .collect();
    // Around the middle one, so a box on another car does not pull.
    heights.sort_by(|a, b| a.0.total_cmp(&b.0));
    let half: f32 = heights.iter().map(|h| 1.0 / (h.1 * h.1)).sum::<f32>() / 2.0;
    let mut run = 0.0;
    let middle = heights
        .iter()
        .find(|h| {
            run += 1.0 / (h.1 * h.1);
            run >= half
        })?
        .0;
    for (h, sd) in heights {
        let weight = 1.0 / (sd * sd) / OWN_ALIKE;
        w += weight;
        sum += weight * (middle + (h - middle).clamp(-sd, sd));
    }
    let (own, own_sd) = ((sum / w).exp(), w.sqrt().recip());
    if own_sd > OWN_KNOWN {
        return None;
    }
    Some(
        boxes
            .iter()
            .map(|m| {
                let Some((cue, span)) = m.cue.and_then(|c| Some((c, c.span?))) else {
                    return *m;
                };
                let cam = &cams[m.cam];
                let s = own / span * cam.scale;
                let ss = s * OWN_RANGE_REL_SD.hypot(own_sd);
                let (range, sd) = match cue.ground {
                    Some((g, gs)) => {
                        let (wg, ws) = (1.0 / (gs * gs), 1.0 / (ss * ss));
                        ((g * wg + s * ws) / (wg + ws), (1.0 / (wg + ws)).sqrt())
                    }
                    None => (s, ss),
                };
                let mut m = m.at_range(range, sd / cam.trust);
                m.height = Some(own);
                m
            })
            .collect(),
    )
}

/// Camera geometry from the first file of each camera (HW4 only so far).
fn cams_of<'a>(drive: &Drive, sight: Option<&'a dyn Sight>) -> Result<Vec<Cam<'a>>> {
    let front_size = first_file(drive, Camera::Front)
        .map(|p| probe_size(&p))
        .transpose()?
        .unwrap_or((2896.0, 1876.0));
    if front_size.0 / front_size.1 < 1.45 {
        bail!("only HW4 rigs are known so far (this front camera looks like HW3)");
    }
    let front = FrontCalib::for_aspect(front_size.0 / front_size.1);
    let mut cams = Vec::new();
    for camera in Camera::ALL {
        let Some(path) = first_file(drive, camera) else {
            continue;
        };
        let (width, height) = probe_size(&path)?;
        let mount = rig::hw4(camera, &front);
        let focal = mount.focal(width, camera, &front);
        cams.push(Cam {
            camera,
            mount,
            width,
            height,
            focal,
            scale: 1.0,
            trust: 1.0,
            tilt_sd: TILT_SD_MIN,
            sight,
        });
    }
    Ok(cams)
}

fn first_file(drive: &Drive, camera: Camera) -> Option<PathBuf> {
    drive
        .clips
        .iter()
        .flat_map(|s| &s.files)
        .find(|f| f.camera == camera && Path::new(&f.path).is_file())
        .map(|f| PathBuf::from(&f.path))
}

fn probe_size(path: &Path) -> Result<(f32, f32)> {
    let out = Command::new("ffprobe")
        .args(["-v", "error", "-select_streams", "v:0"])
        .args(["-show_entries", "stream=width,height", "-of", "csv=p=0"])
        .arg(path)
        .output()
        .context("running ffprobe")?;
    let s = String::from_utf8_lossy(&out.stdout);
    let mut it = s.trim().split(',').map(|v| v.parse::<f32>());
    match (it.next(), it.next()) {
        (Some(Ok(w)), Some(Ok(h))) => Ok((w, h)),
        _ => bail!("ffprobe gave no size for {}", path.display()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn front_cam() -> Cam<'static> {
        let front = FrontCalib::for_aspect(2896.0 / 1876.0);
        let mount = rig::hw4(Camera::Front, &front);
        let (width, height) = (2896.0, 1876.0);
        Cam {
            camera: Camera::Front,
            mount,
            width,
            height,
            focal: mount.focal(width, Camera::Front, &front),
            scale: 1.0,
            trust: 1.0,
            tilt_sd: TILT_SD_MIN,
            sight: None,
        }
    }

    /// Image row on the middle column whose ray rises to `z` at `x` ahead
    /// of the camera.
    fn row_for(cam: &Cam, x: f32, z: f32) -> f32 {
        let want = (z - cam.mount.pos.z).atan2(x);
        let (mut lo, mut hi) = (0.0, cam.height);
        for _ in 0..50 {
            let mid = (lo + hi) / 2.0;
            let r = cam
                .mount
                .ray(cam.width / 2.0, mid, cam.width, cam.height, cam.focal);
            if r.z.atan2(r.x.hypot(r.y)) > want {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        (lo + hi) / 2.0
    }

    #[test]
    fn a_tall_car_keeps_its_range_once_its_height_is_known() {
        let cam = front_cam();
        let pose = Pose::default();
        // A 1.9 m van straight ahead, followed from 10 m out to 50 m.
        let tall = 1.9;
        let boxes: Vec<Meas> = (0..40)
            .map(|k| 10.0 + k as f32 * 0.1)
            .chain([30.0, 50.0])
            .map(|x| {
                let (top, bottom) = (row_for(&cam, x, tall), row_for(&cam, x, 0.0));
                let half = 0.9 / x * cam.focal;
                let u = cam.width / 2.0;
                let p = Placed {
                    t_s: 0.0,
                    camera: Camera::Front,
                    class: Class::Car,
                    score: 0.9,
                    bbox: [u - half, top, u + half, bottom],
                    east: 0.0,
                    north: 0.0,
                    range: 0.0,
                    unplaced: false,
                };
                measure(&cam, 0, &p, &pose).unwrap()
            })
            .collect();
        // From the camera to the near face, metres.
        let range = |m: &Meas| {
            let d = (m.east - m.from[0]).hypot(m.north - m.from[1]) as f32;
            d - m.cue.unwrap().push
        };
        // With a typical car's 1.5 m the far box reads near.
        let far = range(&boxes[41]);
        assert!(far < 46.0, "typical height: {far}");
        let own = own_height(&[cam], &boxes).unwrap();
        let far = range(&own[41]);
        assert!((far - 50.0).abs() < 2.0, "own height: {far}");
        assert!((own[41].height.unwrap() - tall).abs() < 0.1);
        // No close boxes: left as it was.
        assert!(own_height(&[cam], &boxes[41..]).is_none());
    }

    #[test]
    fn traffic_light_is_placed_from_its_size_and_lifted() {
        let cam = front_cam();
        // A 1 m housing, its middle 5.5 m up, 30 m ahead of the camera.
        let (x, z) = (30.0, 5.5);
        let (top, bottom) = (row_for(&cam, x, z + 0.5), row_for(&cam, x, z - 0.5));
        let half = 0.175 / x * cam.focal;
        let u = cam.width / 2.0;
        let q = cues(
            &cam,
            0.0,
            [u - half, top, u + half, bottom],
            Class::TrafficLight,
        )
        .unwrap();
        assert!(q.ground.is_none());
        let range = q.size.unwrap();
        assert!((range - x).abs() < 1.0, "range {range}");
        let elev = q.elev.unwrap();
        assert!((elev - z).abs() < 0.3, "elev {elev}");
    }
}
