//! The `objects` stage: RF-DETR on every camera, boxes placed on the flat
//! road through the rig, merged across cameras, tracked in world space and
//! smoothed (the replay is offline, so smoothing looks both ways).

use crate::detect::Detector;
use crate::rig::{self, Mount};
use anyhow::{Context, Result, bail};
use std::fs::{self, File};
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdout, Command, Stdio};
use std::time::Instant;
use tdash_core::camera::FrontCalib;
use tdash_core::objects::{
    Class, DETECTIONS_FILE, ObjectTrack, Placed, STAGE_DIR, TRACKS_FILE, TrackPoint, Tracks,
};
use tdash_core::track::{Pose, Track};
use tdash_core::{Camera, Drive};

pub struct Options {
    pub model: PathBuf,
    pub from: f64,
    pub secs: Option<f64>,
    /// Detection steps per second, per camera.
    pub rate_hz: f32,
    pub min_score: f32,
}

/// Further than this from the car, flat-road placement is too rough.
const MAX_RANGE_M: f32 = 70.0;
/// A track ends after this long unseen.
const LOST_S: f64 = 1.2;
/// Tracks seen fewer times than this are dropped as noise.
const MIN_HITS: usize = 4;
/// Half-width of the smoothing window, seconds.
const SMOOTH_S: f64 = 0.6;
/// Join track pieces separated by at most this gap, seconds.
const STITCH_S: f64 = 2.5;
/// Below this speed a track keeps the road's heading (the ego car's).
const MOVING_MPS: f64 = 2.0;

struct Cam {
    camera: Camera,
    mount: Mount,
    width: f32,
    height: f32,
    focal: f32,
}

struct Feed {
    cam: usize,
    start: f64,
    child: Child,
    out: BufReader<ChildStdout>,
    k: usize,
}

pub fn run(drive_dir: &Path, drive: &Drive, track: &Track, opts: &Options) -> Result<usize> {
    let mut det = Detector::load(&opts.model)?;
    let side = det.side;
    let end = opts.secs.map_or(f64::INFINITY, |s| opts.from + s);

    // Camera geometry from the first file of each camera.
    let mut cams: Vec<Cam> = Vec::new();
    let front_size = first_file(drive, Camera::Front)
        .map(|p| probe_size(&p))
        .transpose()?
        .unwrap_or((2896.0, 1876.0));
    let front = FrontCalib::for_aspect(front_size.0 / front_size.1);
    if front_size.0 / front_size.1 < 1.45 {
        bail!("only HW4 rigs are known so far (this front camera looks like HW3)");
    }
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
        });
    }
    eprintln!(
        "objects: {} cameras, {} at {side} px, {} Hz",
        cams.len(),
        opts.model.display(),
        opts.rate_hz
    );

    let dir = drive_dir.join(STAGE_DIR);
    fs::create_dir_all(&dir)?;
    let mut raw = BufWriter::new(File::create(dir.join(DETECTIONS_FILE))?);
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
                .args(["-nostdin", "-v", "error", "-hwaccel", "videotoolbox", "-ss"])
                .arg(format!("{local:.3}"))
                .arg("-i")
                .arg(&path)
                .arg("-vf")
                .arg(format!(
                    "fps={},scale={side}:{side}:flags=bilinear",
                    opts.rate_hz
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
                    if let Some(p) = place(cam, d, t, &pose) {
                        serde_json::to_writer(&mut raw, &p)?;
                        raw.write_all(b"\n")?;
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
    raw.flush()?;
    eprintln!(
        "objects: {images} images in {:.0} s ({:.0} ms each), {placed_n} placed boxes",
        started.elapsed().as_secs_f64(),
        model_s * 1e3 / images.max(1) as f64
    );
    write_tracks(&dir, placed, track, opts)
}

/// Redoes merging and tracking from the saved detections, without running
/// the detector again (seconds instead of minutes).
pub fn retrack(drive_dir: &Path, track: &Track, opts: &Options) -> Result<usize> {
    let dir = drive_dir.join(STAGE_DIR);
    let text = fs::read_to_string(dir.join(DETECTIONS_FILE))
        .context("no saved detections; run `tdash objects` first")?;
    let placed: Vec<Placed> = text
        .lines()
        .filter_map(|l| serde_json::from_str(l).ok())
        .filter(|p: &Placed| p.score >= opts.min_score)
        .collect();
    write_tracks(&dir, placed, track, opts)
}

/// Groups detections into steps, tracks them and writes the tracks.
fn write_tracks(
    dir: &Path,
    mut placed: Vec<Placed>,
    track: &Track,
    opts: &Options,
) -> Result<usize> {
    let rate = f64::from(opts.rate_hz);
    placed.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
    let mut tracker = Tracker::default();
    let mut i = 0;
    while i < placed.len() {
        let k = (placed[i].t_s * rate).round();
        let mut j = i;
        while j < placed.len() && (placed[j].t_s * rate).round() == k {
            j += 1;
        }
        let step: Vec<Placed> = placed[i..j].to_vec();
        tracker.step(k / rate, merge(step), track);
        i = j;
    }
    let tracks = tracker.finish(track);
    let n = tracks.len();
    let durations: Vec<f64> = {
        let mut d: Vec<f64> = tracks
            .iter()
            .map(|t| t.points.last().map_or(0.0, |p| p.t_s) - t.points[0].t_s)
            .collect();
        d.sort_by(f64::total_cmp);
        d
    };
    let out = Tracks {
        model: opts.model.display().to_string(),
        rate_hz: opts.rate_hz,
        tracks,
    };
    fs::write(dir.join(TRACKS_FILE), serde_json::to_vec(&out)?)?;
    if !durations.is_empty() {
        eprintln!(
            "objects: {n} tracks, lasting {:.1} s median, {:.1} s at p90",
            durations[durations.len() / 2],
            durations[durations.len() * 9 / 10]
        );
    }
    Ok(n)
}

/// Puts a box on the road: the middle of its bottom edge is where the
/// object meets the ground; its centre is half its depth further along the
/// line of sight (objects assumed lined up with the ego car).
fn place(cam: &Cam, d: &crate::detect::Det, t: f64, pose: &Pose) -> Option<Placed> {
    // Boxes cut off by the image bottom have no visible ground contact.
    if d.y1 > cam.height * 0.985 {
        return None;
    }
    let u = (d.x0 + d.x1) / 2.0;
    let g = cam
        .mount
        .ground(u, d.y1, cam.width, cam.height, cam.focal)?;
    let (dx, dy) = (g.x - cam.mount.pos.x, g.y - cam.mount.pos.y);
    let n = dx.hypot(dy).max(1e-3);
    let (ux, uy) = (dx / n, dy / n);
    let (len, wid, _) = d.class.size();
    let push = ux.abs() * len / 2.0 + uy.abs() * wid / 2.0;
    let (x, y) = (g.x + ux * push, g.y + uy * push);
    let range = x.hypot(y);
    // Our own car, or too far to trust.
    if (x.abs() < 2.8 && y.abs() < 1.2) || range > MAX_RANGE_M {
        return None;
    }
    let (sh, ch) = pose.heading.sin_cos();
    let (x, y) = (f64::from(x), f64::from(y));
    Some(Placed {
        t_s: t,
        camera: cam.camera,
        class: d.class,
        score: d.score,
        bbox: [d.x0, d.y0, d.x1, d.y1],
        // Forward is (sin h, cos h) in (east, north); left is (-cos h, sin h).
        east: pose.east + x * sh - y * ch,
        north: pose.north + x * ch + y * sh,
        range,
    })
}

/// One object in one step, after merging what several cameras saw.
struct Cluster {
    class: Class,
    score: f32,
    east: f64,
    north: f64,
    range: f32,
    weight: f32,
}

/// Merges boxes of the same object seen by overlapping cameras.
fn merge(mut step: Vec<Placed>) -> Vec<Cluster> {
    step.sort_by(|a, b| b.score.total_cmp(&a.score));
    let mut out: Vec<Cluster> = Vec::new();
    for p in step {
        let gate = f64::from((0.08 * p.range).max(2.0));
        let w = p.score / (1.0 + p.range / 20.0);
        if let Some(c) = out.iter_mut().find(|c| {
            c.class.family() == p.class.family()
                && (c.east - p.east).hypot(c.north - p.north) < gate
        }) {
            let f = f64::from(w / (c.weight + w));
            c.east += (p.east - c.east) * f;
            c.north += (p.north - c.north) * f;
            c.range = c.range.min(p.range);
            c.weight += w;
            c.score = c.score.max(p.score);
        } else {
            out.push(Cluster {
                class: p.class,
                score: p.score,
                east: p.east,
                north: p.north,
                range: p.range,
                weight: w,
            });
        }
    }
    out
}

struct Open {
    id: u32,
    east: f64,
    north: f64,
    ve: f64,
    vn: f64,
    last_t: f64,
    votes: Vec<(Class, f32)>,
    score_sum: f32,
    points: Vec<(f64, f64, f64)>,
}

#[derive(Default)]
struct Tracker {
    open: Vec<Open>,
    done: Vec<Open>,
    next_id: u32,
}

impl Tracker {
    fn step(&mut self, t: f64, clusters: Vec<Cluster>, _track: &Track) {
        // Close tracks unseen for too long.
        let (keep, lost): (Vec<Open>, Vec<Open>) =
            self.open.drain(..).partition(|o| t - o.last_t <= LOST_S);
        self.open = keep;
        self.done.extend(lost);

        // Greedy association by distance to each track's prediction.
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for (ti, o) in self.open.iter().enumerate() {
            let dt = t - o.last_t;
            let (pe, pn) = (o.east + o.ve * dt, o.north + o.vn * dt);
            for (ci, c) in clusters.iter().enumerate() {
                if c.class.family() != o.votes[0].0.family() {
                    continue;
                }
                let d = (c.east - pe).hypot(c.north - pn);
                // A track seen once has no velocity yet: allow for anything
                // up to oncoming traffic.
                let speed_slack = if o.points.len() < 2 { 30.0 } else { 4.0 };
                let gate = 2.5 + 0.06 * f64::from(c.range) + speed_slack * dt;
                if d < gate {
                    pairs.push((d, ti, ci));
                }
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut used_t = vec![false; self.open.len()];
        let mut used_c = vec![false; clusters.len()];
        for (_, ti, ci) in pairs {
            if used_t[ti] || used_c[ci] {
                continue;
            }
            used_t[ti] = true;
            used_c[ci] = true;
            let (o, c) = (&mut self.open[ti], &clusters[ci]);
            let dt = (t - o.last_t).max(1e-3);
            if o.points.len() > 1 {
                let a = 0.35;
                o.ve += a * ((c.east - o.east) / dt - o.ve);
                o.vn += a * ((c.north - o.north) / dt - o.vn);
            } else {
                o.ve = (c.east - o.east) / dt;
                o.vn = (c.north - o.north) / dt;
            }
            o.east = c.east;
            o.north = c.north;
            o.last_t = t;
            o.score_sum += c.score;
            o.points.push((t, c.east, c.north));
            match o.votes.iter_mut().find(|v| v.0 == c.class) {
                Some(v) => v.1 += c.score,
                None => o.votes.push((c.class, c.score)),
            }
        }
        for (ci, c) in clusters.into_iter().enumerate() {
            if used_c[ci] {
                continue;
            }
            self.next_id += 1;
            self.open.push(Open {
                id: self.next_id,
                east: c.east,
                north: c.north,
                ve: 0.0,
                vn: 0.0,
                last_t: t,
                votes: vec![(c.class, c.score)],
                score_sum: c.score,
                points: vec![(t, c.east, c.north)],
            });
        }
    }

    /// Keeps tracks seen often enough, smoothed, with headings.
    fn finish(mut self, track: &Track) -> Vec<ObjectTrack> {
        self.done.append(&mut self.open);
        let done = stitch(std::mem::take(&mut self.done));
        self.done = done;
        let mut out = Vec::new();
        for o in self.done {
            if o.points.len() < MIN_HITS {
                continue;
            }
            let class = o
                .votes
                .iter()
                .max_by(|a, b| a.1.total_cmp(&b.1))
                .map_or(Class::Car, |v| v.0);
            let pts = &o.points;
            let smooth: Vec<(f64, f64, f64)> = pts
                .iter()
                .map(|&(t, _, _)| {
                    let (mut se, mut sn, mut sw) = (0.0, 0.0, 0.0);
                    for &(u, e, n) in pts {
                        let w = 1.0 - (u - t).abs() / SMOOTH_S;
                        if w > 0.0 {
                            se += e * w;
                            sn += n * w;
                            sw += w;
                        }
                    }
                    (t, se / sw, sn / sw)
                })
                .collect();
            let mut points = Vec::with_capacity(smooth.len());
            let mut last_heading = None;
            for (i, &(t, e, n)) in smooth.iter().enumerate() {
                // Velocity over the smoothing window.
                let a = smooth[..i]
                    .iter()
                    .rev()
                    .find(|p| t - p.0 >= SMOOTH_S)
                    .unwrap_or(&smooth[0]);
                let b = smooth[i + 1..]
                    .iter()
                    .find(|p| p.0 - t >= SMOOTH_S)
                    .unwrap_or(&smooth[smooth.len() - 1]);
                let dt = b.0 - a.0;
                let (ve, vn) = if dt > 0.1 {
                    ((b.1 - a.1) / dt, (b.2 - a.2) / dt)
                } else {
                    (0.0, 0.0)
                };
                let heading = if ve.hypot(vn) > MOVING_MPS {
                    ve.atan2(vn)
                } else {
                    last_heading.unwrap_or_else(|| track.at(t).heading)
                };
                last_heading = Some(heading);
                points.push(TrackPoint {
                    t_s: t,
                    east: e,
                    north: n,
                    heading,
                });
            }
            out.push(ObjectTrack {
                id: o.id,
                class,
                score: o.score_sum / pts.len() as f32,
                points,
            });
        }
        out.sort_by_key(|t| t.id);
        out
    }
}

/// Joins a track that ends to one that starts soon after where the first
/// was heading: the same object lost for a moment (occluded, between
/// cameras, or missed by the detector).
fn stitch(mut tracks: Vec<Open>) -> Vec<Open> {
    tracks.sort_by(|a, b| a.points[0].0.total_cmp(&b.points[0].0));
    let mut out: Vec<Open> = Vec::new();
    for b in tracks {
        let (tb, eb, nb) = b.points[0];
        let fam = b.votes[0].0.family();
        let best = out
            .iter()
            .enumerate()
            .filter(|(_, a)| a.votes[0].0.family() == fam)
            .filter_map(|(i, a)| {
                let gap = tb - a.last_t;
                if !(0.0..=STITCH_S).contains(&gap) {
                    return None;
                }
                let (pe, pn) = (a.east + a.ve * gap, a.north + a.vn * gap);
                let d = (eb - pe).hypot(nb - pn);
                (d < 3.0 + 3.0 * gap).then_some((d + 2.0 * gap, i))
            })
            .min_by(|x, y| x.0.total_cmp(&y.0));
        match best {
            Some((_, i)) => {
                let a = &mut out[i];
                a.points.extend_from_slice(&b.points);
                a.east = b.east;
                a.north = b.north;
                if b.points.len() > 1 {
                    a.ve = b.ve;
                    a.vn = b.vn;
                }
                a.last_t = b.last_t;
                a.score_sum += b.score_sum;
                for (c, w) in b.votes {
                    match a.votes.iter_mut().find(|v| v.0 == c) {
                        Some(v) => v.1 += w,
                        None => a.votes.push((c, w)),
                    }
                }
            }
            None => out.push(b),
        }
    }
    out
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
