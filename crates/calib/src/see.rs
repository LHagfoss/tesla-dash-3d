//! Reads a window of one camera and tracks points through it.

use crate::ba::{Base, Cam, K, Obs, V3, apply, ego, lens, mul, project, rot};
use crate::klt::{self, Pyr};
use anyhow::{Context, Result};
use std::collections::HashMap;
use std::io::{BufReader, Read};
use std::process::{Command, Stdio};
use tdash_core::objects::Placed;
use tdash_core::track::Track;
use tdash_core::{Camera, Drive};

/// Working image size; every camera is brought to it.
pub const W: usize = 1448;
pub const H: usize = 938;
/// The cameras' own frame rate.
pub const SRC_HZ: f64 = 36.0;
/// A point's place is kept every this many frames (12 a second), and whole
/// frames every `KEY` (4 a second) for matching between cameras.
const KEEP: usize = 3;
const KEY: usize = 9;
/// One corner per square of this many pixels.
const CELL: usize = 40;
/// Longest a point is followed, seconds.
const LONGEST_S: f64 = 2.0;
const EDGE: f32 = 14.0;

/// Where one point was seen by one camera: time and pixel.
#[derive(Clone, Debug)]
pub struct Trail {
    pub cam: usize,
    pub seen: Vec<(f64, [f64; 2])>,
}

pub struct KeyFrame {
    pub cam: usize,
    pub t: f64,
    pub grey: Vec<u8>,
}

/// Boxes of things that move, by camera and fifth of a second.
pub struct Movers(HashMap<(Camera, i64), Vec<[f32; 4]>>);

impl Movers {
    /// `width` gives each camera's source width in pixels.
    pub fn new(dets: &[Placed], width: impl Fn(Camera) -> f32) -> Movers {
        let mut m: HashMap<_, Vec<_>> = HashMap::new();
        for d in dets.iter().filter(|d| !d.class.is_prop()) {
            let k = W as f32 / width(d.camera);
            let [x0, y0, x1, y1] = d.bbox.map(|v| v * k);
            let (gx, gy) = (0.12 * (x1 - x0) + 6.0, 0.12 * (y1 - y0) + 6.0);
            let b = [x0 - gx, y0 - gy, x1 + gx, y1 + gy];
            let s = (d.t_s * 5.0).round() as i64;
            for q in [s - 1, s, s + 1] {
                m.entry((d.camera, q)).or_default().push(b);
            }
        }
        Movers(m)
    }

    pub fn hit(&self, cam: Camera, t: f64, x: f32, y: f32) -> bool {
        self.0
            .get(&(cam, (t * 5.0).round() as i64))
            .is_some_and(|v| {
                v.iter()
                    .any(|b| x > b[0] && x < b[2] && y > b[1] && y < b[3])
            })
    }
}

/// The car at `t` and how fast it moves.
pub fn base_at(track: &Track, t: f64) -> Base {
    let (a, p, b) = (track.at(t - 0.04), track.at(t), track.at(t + 0.04));
    let dt = (b.t_s - a.t_s).max(1e-3);
    let turn = tdash_core::track::angle_diff_deg(a.heading.to_degrees(), b.heading.to_degrees())
        .to_radians();
    [
        p.east,
        p.north,
        p.heading,
        (b.east - a.east) / dt,
        (b.north - a.north) / dt,
        turn / dt,
    ]
}

/// Direction in the camera's frame through a pixel.
pub fn unlens(p: &[f64; crate::ba::C], uv: [f64; 2]) -> V3 {
    let (dx, dy) = ((uv[0] - p[9]) / p[6], (uv[1] - p[10]) / p[6]);
    let r = dx.hypot(dy);
    let mut th = r;
    for _ in 0..8 {
        let t2 = th * th;
        let f = th * (1.0 + p[7] * t2 + p[8] * t2 * t2) - r;
        let g = 1.0 + 3.0 * p[7] * t2 + 5.0 * p[8] * t2 * t2;
        th -= f / g;
    }
    let k = if r > 1e-9 { th.sin() / r } else { 1.0 };
    [dx * k, dy * k, th.cos()]
}

/// The camera's place in the world and axes (right, down, forward), and so
/// where a pixel looks.
pub fn ray(cam: &Cam, base: &Base, d: &[f64; K], uv: [f64; 2]) -> (V3, V3) {
    let dt = cam.p[11] + (uv[1] / cam.h - 0.5) * cam.p[12];
    let (pos, axes) = ego(base, dt, d);
    let r = mul(&axes, &mul(&cam.base, &rot([cam.p[0], cam.p[1], cam.p[2]])));
    let o = apply(&axes, [cam.p[3], cam.p[4], cam.p[5]]);
    (
        [pos[0] + o[0], pos[1] + o[1], pos[2] + o[2]],
        apply(&r, unlens(&cam.p, uv)),
    )
}

/// Pixel of a world point.
pub fn pixel(cam: &Cam, base: &Base, d: &[f64; K], x: V3, row: f64) -> Option<[f64; 2]> {
    let r = mul(&cam.base, &rot([cam.p[0], cam.p[1], cam.p[2]]));
    let mut o = Obs {
        cam: 0,
        point: 0,
        uv: [0.0, row],
        base: *base,
        knot: 0,
        a: 0.0,
        t: 0.0,
    };
    // The row decides the moment, the moment decides the row.
    let q = project(cam, &r, d, d, &o, x)?;
    o.uv = q;
    project(cam, &r, d, d, &o, x)
}

/// Frames of one camera in [from, from + secs).
struct Reader {
    out: BufReader<std::process::ChildStdout>,
    child: std::process::Child,
    t0: f64,
    n: usize,
}

fn open(drive: &Drive, camera: Camera, from: f64, secs: f64) -> Result<Option<Reader>> {
    let Some((set, file)) = drive
        .clips
        .iter()
        .rfind(|s| s.offset_s <= from)
        .and_then(|s| Some((s, s.files.iter().find(|f| f.camera == camera)?)))
    else {
        return Ok(None);
    };
    let start = set.file_start_s(file);
    let first = ((from - start) * SRC_HZ).ceil().max(0.0);
    let mut child = Command::new("ffmpeg")
        .args([
            "-nostdin",
            "-v",
            "error",
            "-hwaccel",
            tdash_core::video::HWACCEL,
            "-ss",
        ])
        .arg(format!("{:.4}", (first - 0.5).max(0.0) / SRC_HZ))
        .arg("-i")
        .arg(&file.path)
        .arg("-vf")
        .arg(format!("scale={W}:{H}:flags=area"))
        .args([
            "-fps_mode",
            "passthrough",
            "-pix_fmt",
            "gray",
            "-f",
            "rawvideo",
            "-",
        ])
        .stdout(Stdio::piped())
        .spawn()
        .context("running ffmpeg")?;
    let out = BufReader::with_capacity(W * H * 2, child.stdout.take().expect("piped"));
    Ok(Some(Reader {
        out,
        child,
        t0: start + first / SRC_HZ,
        n: (secs * SRC_HZ) as usize,
    }))
}

struct Live {
    at: [f32; 2],
    was: Option<[f32; 2]>,
    trail: Trail,
    born: f64,
}

/// Follows points through one camera's part of a window.
#[allow(clippy::too_many_arguments)]
pub fn watch(
    drive: &Drive,
    track: &Track,
    movers: &Movers,
    camera: Camera,
    ci: usize,
    cam: &Cam,
    (from, secs): (f64, f64),
    knots: &(dyn Fn(f64) -> [f64; K] + Sync),
) -> Result<(Vec<Trail>, Vec<KeyFrame>)> {
    let Some(mut rd) = open(drive, camera, from, secs)? else {
        return Ok((Vec::new(), Vec::new()));
    };
    let mut buf = vec![0u8; W * H];
    let mut prev: Option<(Pyr, Base, [f64; K])> = None;
    let mut live: Vec<Live> = Vec::new();
    let mut done: Vec<Trail> = Vec::new();
    let mut keys = Vec::new();
    for n in 0..rd.n {
        if rd.out.read_exact(&mut buf).is_err() {
            break;
        }
        let t = rd.t0 + n as f64 / SRC_HZ;
        let base = base_at(track, t);
        let d = knots(t);
        let cur = Pyr::new(W, H, &buf);
        let moving = base[3].hypot(base[4]) > 1.5;
        let allowed = |x: f32, y: f32| {
            x > EDGE
                && y > EDGE
                && x < W as f32 - EDGE
                && y < H as f32 - EDGE
                && !movers.hit(camera, t, x, y)
        };
        if let Some((pp, pb, pd)) = &prev {
            let mut kept = Vec::with_capacity(live.len());
            for mut l in live.drain(..) {
                let guess = match l.was {
                    Some(w) => [2.0 * l.at[0] - w[0], 2.0 * l.at[1] - w[1]],
                    None => first_guess(cam, pp, &cur, (pb, pd), (&base, &d), l.at),
                };
                let next = klt::track(pp, &cur, l.at, guess)
                    .filter(|q| allowed(q[0], q[1]) && t - l.born < LONGEST_S && moving);
                match next {
                    Some(q) => {
                        l.was = Some(l.at);
                        l.at = q;
                        if n.is_multiple_of(KEEP) {
                            l.trail.seen.push((t, centre(q)));
                        }
                        kept.push(l);
                    }
                    None => done.push(l.trail),
                }
            }
            live = kept;
        }
        if n.is_multiple_of(KEEP) && moving {
            let taken: Vec<[f32; 2]> = live.iter().map(|l| l.at).collect();
            for p in klt::corners(&cur.0[0], CELL, &taken, allowed) {
                live.push(Live {
                    at: p,
                    was: None,
                    trail: Trail {
                        cam: ci,
                        seen: vec![(t, centre(p))],
                    },
                    born: t,
                });
            }
        }
        if n.is_multiple_of(KEY) {
            keys.push(KeyFrame {
                cam: ci,
                t,
                grey: buf.clone(),
            });
        }
        prev = Some((cur, base, d));
    }
    let _ = rd.child.kill();
    let _ = rd.child.wait();
    done.extend(live.into_iter().map(|l| l.trail));
    done.retain(|t| t.seen.len() >= 4);
    Ok((done, keys))
}

/// The tracker's pixel index to a place on the image (pixel 0 spans 0-1).
fn centre(q: [f32; 2]) -> [f64; 2] {
    q.map(|v| f64::from(v) + 0.5)
}

/// Where a new point probably went: tried at a few distances, best match.
fn first_guess(
    cam: &Cam,
    a: &Pyr,
    b: &Pyr,
    (ba, da): (&Base, &[f64; K]),
    (bb, db): (&Base, &[f64; K]),
    p: [f32; 2],
) -> [f32; 2] {
    let uv = centre(p);
    let (o, r) = ray(cam, ba, da, uv);
    let mut best = (-2.0, p);
    for dist in [300.0, 50.0, 25.0, 15.0, 10.0, 7.5, 5.5, 4.0] {
        let x = [0, 1, 2].map(|i| o[i] + r[i] * dist);
        let Some(q) = pixel(cam, bb, db, x, uv[1]) else {
            continue;
        };
        let q = q.map(|v| (v - 0.5) as f32);
        let s = klt::score(a, p, b, q);
        if s > best.0 {
            best = (s, q);
        }
    }
    best.1
}

/// The point nearest to all rays, if they spread at least `min_deg`.
pub fn meet(rays: &[(V3, V3)], min_deg: f64) -> Option<V3> {
    let mut widest = 1.0f64;
    let (_, d0) = rays[0];
    for (_, d) in rays {
        widest = widest.min(d0[0] * d[0] + d0[1] * d[1] + d0[2] * d[2]);
    }
    if widest > min_deg.to_radians().cos() {
        return None;
    }
    let mut m = [[0.0; 3]; 3];
    let mut b = [0.0; 3];
    for (o, d) in rays {
        for i in 0..3 {
            for j in 0..3 {
                let q = f64::from(u8::from(i == j)) - d[i] * d[j];
                m[i][j] += q;
                b[i] += q * o[j];
            }
        }
    }
    let x = apply(&crate::ba::inv3(&m), b);
    // In front of the first and last camera position.
    for (o, d) in [rays[0], rays[rays.len() - 1]] {
        let s: f64 = (0..3).map(|i| (x[i] - o[i]) * d[i]).sum();
        if !(1.0..150.0).contains(&s) {
            return None;
        }
    }
    Some(x)
}

/// Looks for a point seen by one camera in another camera's frame, around
/// where it should be. Returns the pixel and the match's score.
#[allow(clippy::too_many_arguments)]
pub fn spot(
    from: (&Cam, &Base, &[f64; K], [f64; 2], &[u8]),
    to: (&Cam, &Base, &[f64; K], &[u8]),
    x: V3,
    reach: i32,
) -> Option<([f64; 2], f32)> {
    const R: i32 = 7;
    let (ca, ba, da, uva, ga) = from;
    let (cb, bb, db, gb) = to;
    let q = pixel(cb, bb, db, x, H as f64 / 2.0)?;
    let m = f64::from(reach + 24);
    if q[0] < m || q[1] < m || q[0] > W as f64 - m || q[1] > H as f64 - m {
        return None;
    }
    // A small flat patch facing the first camera, as the second sees it.
    let (o, _) = ray(ca, ba, da, uva);
    let dist = (0..3).map(|i| (x[i] - o[i]).powi(2)).sum::<f64>().sqrt();
    let at = |du: f64, dv: f64| -> Option<[f64; 2]> {
        let (o2, d2) = ray(ca, ba, da, [uva[0] + du, uva[1] + dv]);
        let y = [0, 1, 2].map(|i| o2[i] + d2[i] * dist);
        pixel(cb, bb, db, y, q[1])
    };
    let (u, v) = (at(4.0, 0.0)?, at(0.0, 4.0)?);
    let c = at(0.0, 0.0)?;
    let a = [
        [(u[0] - c[0]) / 4.0, (v[0] - c[0]) / 4.0],
        [(u[1] - c[1]) / 4.0, (v[1] - c[1]) / 4.0],
    ];
    let det = (a[0][0] * a[1][1] - a[0][1] * a[1][0]).abs();
    if !(0.3..3.0).contains(&det) {
        return None;
    }
    let sample = |g: &[u8], x: f64, y: f64| -> f32 {
        let (x, y) = (x - 0.5, y - 0.5);
        let (x0, y0) = (x as usize, y as usize);
        let (fx, fy) = ((x - x0 as f64) as f32, (y - y0 as f64) as f32);
        let i = y0 * W + x0;
        let p = |k: usize| f32::from(g[k]);
        let top = p(i) + (p(i + 1) - p(i)) * fx;
        let bot = p(i + W) + (p(i + W + 1) - p(i + W)) * fx;
        top + (bot - top) * fy
    };
    let mut tpl = Vec::new();
    let mut off = Vec::new();
    for j in -R..=R {
        for i in -R..=R {
            let (i, j) = (f64::from(i), f64::from(j));
            let (px, py) = (uva[0] + i, uva[1] + j);
            if px < 2.0 || py < 2.0 || px > W as f64 - 3.0 || py > H as f64 - 3.0 {
                return None;
            }
            tpl.push(sample(ga, px, py));
            off.push([a[0][0] * i + a[0][1] * j, a[1][0] * i + a[1][1] * j]);
        }
    }
    let n = tpl.len() as f32;
    let mean = tpl.iter().sum::<f32>() / n;
    tpl.iter_mut().for_each(|v| *v -= mean);
    let tt = tpl.iter().map(|v| v * v).sum::<f32>();
    if tt / n < 60.0 {
        return None;
    }
    let side = (2 * reach + 1) as usize;
    let mut map = vec![-1.0f32; side * side];
    for dy in -reach..=reach {
        for dx in -reach..=reach {
            let (cx, cy) = (q[0] + f64::from(dx), q[1] + f64::from(dy));
            let (mut s, mut ss, mut st) = (0.0f32, 0.0f32, 0.0f32);
            for (t, o) in tpl.iter().zip(&off) {
                let v = sample(gb, cx + o[0], cy + o[1]);
                s += v;
                ss += v * v;
                st += v * t;
            }
            let var = ss - s * s / n;
            map[((dy + reach) as usize) * side + (dx + reach) as usize] =
                st / (tt * var.max(1.0)).sqrt();
        }
    }
    let (bi, &best) = map.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1))?;
    let (bx, by) = ((bi % side) as i32, (bi / side) as i32);
    if bx == 0 || by == 0 || bx == 2 * reach || by == 2 * reach {
        return None;
    }
    // The next best peak elsewhere must be clearly worse.
    let mut second = -1.0f32;
    for (i, &v) in map.iter().enumerate() {
        let (x, y) = ((i % side) as i32, (i / side) as i32);
        if (x - bx).abs().max((y - by).abs()) > 5 && v > second {
            second = v;
        }
    }
    if best < 0.8 || second > best - 0.12 {
        return None;
    }
    let g = |x: i32, y: i32| f64::from(map[y as usize * side + x as usize]);
    let peak = |l: f64, c: f64, r: f64| {
        let d = l - 2.0 * c + r;
        if d.abs() < 1e-9 {
            0.0
        } else {
            0.5 * (l - r) / d
        }
    };
    let sx = peak(g(bx - 1, by), g(bx, by), g(bx + 1, by));
    let sy = peak(g(bx, by - 1), g(bx, by), g(bx, by + 1));
    Some((
        [
            q[0] + f64::from(bx - reach) + sx,
            q[1] + f64::from(by - reach) + sy,
        ],
        best,
    ))
}

/// Round trip of the lens model, for tests.
pub fn relens(p: &[f64; crate::ba::C], uv: [f64; 2]) -> Option<[f64; 2]> {
    lens(p, unlens(p, uv))
}
