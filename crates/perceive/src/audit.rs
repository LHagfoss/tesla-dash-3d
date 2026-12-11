//! How the tracked cars compare with what the cameras saw: cars drawn where
//! no camera saw one (ghosts), cars seen but not drawn (misses), cars drawn
//! through us or through where the viewer looks from.

use crate::rig::{Fitted, Mount};
use std::collections::HashMap;
use tdash_core::Camera;
use tdash_core::objects::{Class, ObjectTrack, Placed, TrackPoint};
use tdash_core::track::{Pose, Track, angle_diff_deg};

/// Cars this near are judged, metres from our middle: they are the ones
/// that show in the viewer.
const NEAR_M: f64 = 45.0;
/// Nearer than this a car is cut off by the pictures and hides beside us.
const BESIDE_M: f64 = 6.0;
/// A box and a drawn car overlap this much of either, seen from the camera.
const OVERLAP: f64 = 0.3;
/// Height of a drawn car over the height of its box.
const TALL: std::ops::Range<f64> = 0.55..1.8;
/// Boxes within this of a moment are from it, seconds.
const MOMENT_S: f64 = 0.11;
/// A box scoring at least this must be drawn.
const SURE: f32 = 0.6;

/// A span of directions from one camera (left is positive) and how tall.
#[derive(Clone, Copy, Debug)]
struct Seen {
    left: f64,
    right: f64,
    tall: f64,
}

impl Seen {
    /// Share of the narrower one that both cover.
    fn overlap(&self, o: &Seen) -> f64 {
        let w = self.left.min(o.left) - self.right.max(o.right);
        w / (self.left - self.right).min(o.left - o.right).max(1e-4)
    }

    fn matches(&self, o: &Seen) -> bool {
        self.overlap(o) > OVERLAP && TALL.contains(&(self.tall / o.tall))
    }
}

struct Cam {
    camera: Camera,
    mount: Mount,
    fitted: Fitted,
}

impl Cam {
    /// Directions are measured from the camera's own.
    fn turned(&self, x: f64, y: f64) -> f64 {
        let a = y.atan2(x) - f64::from(self.mount.yaw);
        (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
    }

    fn of_box(&self, b: [f32; 4]) -> Option<Seen> {
        let f = &self.fitted;
        let ray = |u: f32, v: f32| {
            let r = self.mount.ray(u, v, f.width, f.height, f.focal);
            (f64::from(r.x), f64::from(r.y), f64::from(r.z))
        };
        let v = (b[1] + b[3]) / 2.0;
        let (l, r) = (ray(b[0], v), ray(b[2], v));
        let u = (b[0] + b[2]) / 2.0;
        let (t, d) = (ray(u, b[1]), ray(u, b[3]));
        let up = |r: (f64, f64, f64)| r.2.atan2(r.0.hypot(r.1));
        let (left, right) = (self.turned(l.0, l.1), self.turned(r.0, r.1));
        (left > right).then_some(Seen {
            left,
            right,
            tall: up(t) - up(d),
        })
    }

    /// A car `ahead` and `left` of us, turned `turn` (clockwise) from our
    /// heading.
    fn of_car(&self, ahead: f64, left: f64, turn: f64, size: (f32, f32, f32)) -> Seen {
        let (l, w, h) = (f64::from(size.0), f64::from(size.1), f64::from(size.2));
        let pos = self.mount.pos;
        let (px, py, pz) = (f64::from(pos.x), f64::from(pos.y), f64::from(pos.z));
        let (s, c) = turn.sin_cos();
        let mut seen = Seen {
            left: f64::MIN,
            right: f64::MAX,
            tall: 0.0,
        };
        for (a, b) in [(0.5, 0.5), (0.5, -0.5), (-0.5, 0.5), (-0.5, -0.5)] {
            let (f, g) = (a * l, b * w);
            let x = ahead + f * c + g * s - px;
            let y = left - f * s + g * c - py;
            let a = self.turned(x, y);
            seen.left = seen.left.max(a);
            seen.right = seen.right.min(a);
        }
        let d = ((ahead - px).hypot(left - py) - w / 2.0).max(0.5);
        seen.tall = ((h - pz) / d).atan() + (pz / d).atan();
        seen
    }

    /// Whether most of it is in the picture.
    fn sees(&self, s: &Seen) -> bool {
        let half = f64::from(self.mount.hfov) / 2.0 * 0.97;
        let mid = (s.left + s.right) / 2.0;
        mid.abs() < half
    }
}

/// Ahead and left of `me`.
fn off(me: &Pose, e: f64, n: f64) -> (f64, f64) {
    let (s, c) = me.heading.sin_cos();
    let (de, dn) = (e - me.east, n - me.north);
    (de * s + dn * c, dn * s - de * c)
}

fn at(t: &ObjectTrack, time: f64) -> Option<TrackPoint> {
    let p = &t.points;
    let i = p.partition_point(|q| q.t_s <= time);
    if i == 0 || i == p.len() {
        return p
            .get(i.min(p.len() - 1))
            .filter(|q| (q.t_s - time).abs() < 0.05)
            .copied();
    }
    let (a, b) = (p[i - 1], p[i]);
    let f = (time - a.t_s) / (b.t_s - a.t_s).max(1e-6);
    let turn = angle_diff_deg(a.heading.to_degrees(), b.heading.to_degrees());
    Some(TrackPoint {
        t_s: time,
        east: a.east + (b.east - a.east) * f,
        north: a.north + (b.north - a.north) * f,
        heading: a.heading + (turn * f).to_radians(),
    })
}

fn vehicle(c: Class) -> bool {
    c.family() == Class::Car.family()
}

/// One track's run of moments when no camera backs it up.
#[derive(Debug, Clone)]
pub struct Ghost {
    pub id: u32,
    pub from: f64,
    pub to: f64,
    /// Where it is then, ahead and left of us, metres.
    pub ahead: f64,
    pub left: f64,
}

#[derive(Debug, Default, Clone)]
pub struct Audit {
    /// Car moments judged, and those no camera backs up, at 0-15, 15-30 and
    /// 30-45 m.
    pub drawn: [usize; 3],
    pub ghost: [usize; 3],
    /// Boxes judged, and those no drawn car explains.
    pub boxes: usize,
    pub missed: usize,
    /// Tracks that run through us, and through where the viewer looks from.
    pub through_us: Vec<(u32, f64)>,
    pub through_view: Vec<(u32, f64)>,
    /// Places a car jumps or turns as none can.
    pub jumps: usize,
    pub ghosts: Vec<Ghost>,
    /// Boxes missed, by second.
    pub missed_at: HashMap<i64, usize>,
}

pub fn run(track: &Track, rig: &[Fitted], boxes: &[Placed], cars: &[ObjectTrack]) -> Audit {
    let cams: Vec<Cam> = rig
        .iter()
        .map(|r| Cam {
            camera: r.camera,
            mount: r.mount(),
            fitted: r.clone(),
        })
        .collect();
    let mut out = Audit::default();
    let cars: Vec<&ObjectTrack> = cars.iter().filter(|t| vehicle(t.class)).collect();
    let mut byt: std::collections::BTreeMap<i64, Vec<(usize, Seen, &Placed)>> = Default::default();
    for b in boxes.iter().filter(|b| vehicle(b.class)) {
        let Some(ci) = cams.iter().position(|c| c.camera == b.camera) else {
            continue;
        };
        if let Some(s) = cams[ci].of_box(b.bbox) {
            byt.entry((b.t_s * 1000.0).round() as i64)
                .or_default()
                .push((ci, s, b));
        }
    }
    let end = track.poses.last().map_or(0.0, |p| p.t_s);
    let mut open: HashMap<u32, Ghost> = HashMap::new();
    let mut done: Vec<Ghost> = Vec::new();
    for k in 0..(end * 5.0) as usize {
        let t = k as f64 / 5.0 + 0.4;
        let near: Vec<_> = byt
            .range(((t - MOMENT_S) * 1000.0) as i64..=((t + MOMENT_S) * 1000.0) as i64)
            .flat_map(|(_, v)| v)
            .collect();
        // Cameras with any frame at all then.
        let me = track.at(t);
        let mut spans: Vec<Vec<Seen>> = vec![Vec::new(); cams.len()];
        for c in &cars {
            let Some(p) = at(c, t) else { continue };
            let (ahead, left) = off(&me, p.east, p.north);
            let far = ahead.hypot(left);
            let turn = p.heading - me.heading;
            let views: Vec<Seen> = cams
                .iter()
                .map(|cam| cam.of_car(ahead, left, turn, c.size_or_default()))
                .collect();
            let mut seen = false;
            for (i, s) in views.iter().enumerate().filter(|(i, s)| cams[*i].sees(s)) {
                spans[i].push(*s);
                seen = true;
            }
            if !(BESIDE_M..NEAR_M).contains(&far) || !seen {
                continue;
            }
            let bin = (far / 15.0) as usize;
            out.drawn[bin] += 1;
            // A box cut off by its picture's edge has no height to go by,
            // and may show the lesser part of the car.
            let backed = near.iter().any(|(ci, b, p)| {
                let f = &cams[*ci].fitted;
                let cut = p.bbox[0] <= 3.0 || p.bbox[2] >= f.width - 3.0;
                let s = &views[*ci];
                cams[*ci].sees(s) && s.matches(b) || cut && s.overlap(b) > OVERLAP
            });
            if !backed {
                out.ghost[bin] += 1;
                let g = open.entry(c.id).or_insert(Ghost {
                    id: c.id,
                    from: t,
                    to: t,
                    ahead,
                    left,
                });
                if t - g.to > 0.45 {
                    done.push(g.clone());
                    *g = Ghost {
                        id: c.id,
                        from: t,
                        to: t,
                        ahead,
                        left,
                    };
                }
                g.to = t;
            }
        }
        for (ci, b, p) in near {
            // Whole, sure and near enough (a car is about 1.5 m tall).
            let f = &cams[*ci].fitted;
            let whole = p.bbox[0] > 3.0 && p.bbox[2] < f.width - 3.0 && p.bbox[3] < f.height - 8.0;
            if !whole || p.score < SURE || 1.5 / b.tall.max(1e-3) > NEAR_M {
                continue;
            }
            out.boxes += 1;
            if !spans[*ci].iter().any(|s| s.matches(b)) {
                out.missed += 1;
                *out.missed_at.entry(t as i64).or_default() += 1;
            }
        }
    }
    done.extend(open.into_values());
    done.sort_by(|a, b| (b.to - b.from).total_cmp(&(a.to - a.from)));
    out.ghosts = done;
    for c in &cars {
        let rel: Vec<(f64, f64, f64)> = c
            .points
            .iter()
            .map(|p| {
                let (a, l) = off(&track.at(p.t_s), p.east, p.north);
                (p.t_s, a, l)
            })
            .collect();
        if let Some(r) = rel.iter().find(|r| r.1.abs() < 4.2 && r.2.abs() < 1.7) {
            out.through_us.push((c.id, r.0));
        }
        if let Some(r) = rel
            .iter()
            .find(|r| (-14.0..-4.2).contains(&r.1) && r.2.abs() < 1.8)
        {
            out.through_view.push((c.id, r.0));
        }
        for w in c.points.windows(3) {
            let v = |a: &TrackPoint, b: &TrackPoint| {
                let dt = (b.t_s - a.t_s).max(1e-3);
                ((b.east - a.east) / dt, (b.north - a.north) / dt)
            };
            let (a, b) = (v(&w[0], &w[1]), v(&w[1], &w[2]));
            let dt = ((w[2].t_s - w[0].t_s) / 2.0).max(0.05);
            if (b.0 - a.0).hypot(b.1 - a.1) / dt > 12.0 {
                out.jumps += 1;
            }
        }
    }
    out
}
