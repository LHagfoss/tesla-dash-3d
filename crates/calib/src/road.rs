//! The road's height over a stretch of the solved motion.
//!
//! The scene is flat: the drawn road, the lanes and the cars on it lie at
//! height zero, and where the car is along the path is all that counts. The
//! solved motion is not: it climbs hills and leans with the road. So what is
//! measured against it (the photo road, the splats) is brought down to this
//! surface: the road under the car is zero everywhere.

use crate::{PoseWindow, Poses, ba, see};
use tdash_core::track::Track;

/// Cell of the height grid and how far past the path it goes, metres.
const CELL_M: f64 = 2.0;
const MARGIN_M: f64 = 130.0;
/// The road leans as it does under the car up to this far to the side.
const SIDE_M: f64 = 15.0;
/// Past the ends of the path it goes on climbing for this far.
const PAST_M: f64 = 45.0;
/// How far along the path (one sigma) height, lean and the grade at its
/// ends are averaged: longer than a bump of the suspension.
const UP_M: f64 = 3.0;
const LEAN_M: f64 = 6.0;
const GRADE_M: f64 = 10.0;

/// A metre of the path.
#[derive(Clone, Copy, Debug)]
struct Step {
    east: f64,
    north: f64,
    /// Forward, east and north.
    fwd: [f64; 2],
    up: f64,
    /// Rise per metre to the left.
    lean: f64,
    grade: f64,
}

impl Step {
    /// How far ahead and to the left a spot is.
    fn off(&self, e: f64, n: f64) -> (f64, f64) {
        let (de, dn) = (e - self.east, n - self.north);
        (
            de * self.fwd[0] + dn * self.fwd[1],
            dn * self.fwd[0] - de * self.fwd[1],
        )
    }

    fn height(&self, e: f64, n: f64) -> f64 {
        let (ahead, left) = self.off(e, n);
        self.up
            + self.lean * left.clamp(-SIDE_M, SIDE_M)
            + self.grade * ahead.clamp(-PAST_M, PAST_M)
    }
}

/// The road's height (metres up, in the world of the solved motion) around
/// one window's path.
pub struct Road {
    path: Vec<Step>,
    east: f64,
    north: f64,
    cols: usize,
    rows: usize,
    up: Vec<f32>,
}

impl Road {
    pub fn new(track: &Track, window: &PoseWindow) -> Road {
        let path = path(track, window);
        let span = |f: fn(&Step) -> f64| {
            let lo = path.iter().map(f).fold(f64::MAX, f64::min) - MARGIN_M;
            let hi = path.iter().map(f).fold(f64::MIN, f64::max) + MARGIN_M;
            (lo, ((hi - lo) / CELL_M).ceil() as usize + 2)
        };
        let (east, cols) = span(|s| s.east);
        let (north, rows) = span(|s| s.north);
        let mut up = vec![0.0; cols * rows];
        let threads = std::thread::available_parallelism().map_or(4, |n| n.get());
        let each = rows.div_ceil(threads).max(1);
        std::thread::scope(|sc| {
            for (k, part) in up.chunks_mut(each * cols).enumerate() {
                let path = &path;
                sc.spawn(move || {
                    for (i, u) in part.iter_mut().enumerate() {
                        let e = east + (i % cols) as f64 * CELL_M;
                        let n = north + (k * each + i / cols) as f64 * CELL_M;
                        *u = nearest(path, e, n).height(e, n) as f32;
                    }
                });
            }
        });
        Road {
            path,
            east,
            north,
            cols,
            rows,
            up,
        }
    }

    pub fn height(&self, e: f64, n: f64) -> f64 {
        let at = |v: f64, lo: f64, n: usize| {
            let x = ((v - lo) / CELL_M).clamp(0.0, n as f64 - 1.001);
            (x as usize, x.fract())
        };
        let (i, a) = at(e, self.east, self.cols);
        let (j, b) = at(n, self.north, self.rows);
        let up = |i: usize, j: usize| f64::from(self.up[j * self.cols + i]);
        let low = up(i, j) * (1.0 - a) + up(i + 1, j) * a;
        let high = up(i, j + 1) * (1.0 - a) + up(i + 1, j + 1) * a;
        low * (1.0 - b) + high * b
    }

    /// How far ahead of the nearest metre of the path and to its left a
    /// spot is.
    pub fn beside(&self, e: f64, n: f64) -> (f64, f64) {
        nearest(&self.path, e, n).off(e, n)
    }
}

fn nearest(path: &[Step], e: f64, n: f64) -> &Step {
    let far = |s: &Step| (s.east - e).powi(2) + (s.north - n).powi(2);
    path.iter()
        .min_by(|a, b| far(a).total_cmp(&far(b)))
        .expect("a path has steps")
}

/// The window's path, metre by metre.
fn path(track: &Track, w: &PoseWindow) -> Vec<Step> {
    // Where the car stands still many moments make one step.
    let mut raw: Vec<(Step, f64)> = Vec::new();
    let mut here = [f64::NAN; 2];
    let n = (w.secs / 0.05).ceil() as usize;
    for i in 0..=n {
        let t = w.from + w.step + i as f64 * 0.05;
        let (pos, ax) = ba::ego(&see::base_at(track, t), 0.0, &w.at(t));
        let flat = ax[0][0].hypot(ax[1][0]);
        let s = Step {
            east: pos[0],
            north: pos[1],
            fwd: [ax[0][0] / flat, ax[1][0] / flat],
            up: pos[2],
            lean: ax[2][1],
            grade: 0.0,
        };
        match raw.last_mut() {
            Some((l, k)) if (s.east - here[0]).hypot(s.north - here[1]) < 1.0 => {
                l.up += s.up;
                l.lean += s.lean;
                *k += 1.0;
            }
            _ => {
                here = [s.east, s.north];
                raw.push((s, 1.0));
            }
        }
    }
    let raw: Vec<Step> = raw
        .into_iter()
        .map(|(s, k)| Step {
            up: s.up / k,
            lean: s.lean / k,
            ..s
        })
        .collect();
    let mut along = vec![0.0];
    for p in raw.windows(2) {
        let d = (p[1].east - p[0].east).hypot(p[1].north - p[0].north);
        along.push(along.last().expect("one") + d);
    }
    (0..raw.len())
        .map(|i| Step {
            up: line(&along, &raw, i, UP_M, |s| s.up).0,
            lean: line(&along, &raw, i, LEAN_M, |s| s.lean).0,
            grade: line(&along, &raw, i, GRADE_M, |s| s.up).1,
            ..raw[i]
        })
        .collect()
}

/// Value and slope at step `i` of a line through the steps around it.
fn line(along: &[f64], path: &[Step], i: usize, sd: f64, of: impl Fn(&Step) -> f64) -> (f64, f64) {
    let (mut w0, mut x1, mut x2, mut y0, mut xy) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for (s, p) in along.iter().zip(path) {
        let x = s - along[i];
        if x.abs() > 3.0 * sd {
            continue;
        }
        let w = (-0.5 * (x / sd).powi(2)).exp();
        let y = of(p);
        w0 += w;
        x1 += w * x;
        x2 += w * x * x;
        y0 += w * y;
        xy += w * x * y;
    }
    let det = w0 * x2 - x1 * x1;
    if det < 1e-6 * w0 * w0 {
        return (y0 / w0, 0.0);
    }
    ((x2 * y0 - x1 * xy) / det, (w0 * xy - x1 * y0) / det)
}

/// How far the solved road points lie from a drawn road, over one window.
#[derive(Clone, Debug)]
pub struct Check {
    pub from: f64,
    /// Our own lane (3 m to either side), then 3-8 m to the left and right:
    /// points, and the median height over the flat road and over this one.
    pub bands: [(usize, f64, f64); 3],
    /// Share of the own lane's points within 15 cm of the flat road and of
    /// this one.
    pub close: [f64; 2],
}

/// Compares every window's solved points with the road: for `tdash road`.
pub fn check(track: &Track, poses: &Poses) -> Vec<Check> {
    poses
        .windows
        .iter()
        .map(|w| {
            let road = Road::new(track, w);
            let mut got: [Vec<(f64, f64)>; 3] = Default::default();
            for p in &w.points {
                let [e, n, u] = p.map(f64::from);
                let (ahead, left) = road.beside(e, n);
                let band = match left {
                    l if ahead.abs() > 2.0 || l.abs() > 8.0 => continue,
                    l if l.abs() < 3.0 => 0,
                    l if l > 0.0 => 1,
                    _ => 2,
                };
                // Over a metre and a half off both it is no road.
                let over = u - road.height(e, n);
                if u.abs().min(over.abs()) < 1.5 {
                    got[band].push((u, over));
                }
            }
            let median = |v: &mut Vec<f64>| {
                v.sort_by(f64::total_cmp);
                v.get(v.len() / 2).copied().unwrap_or(f64::NAN)
            };
            let close = |f: fn(&(f64, f64)) -> f64| {
                got[0].iter().filter(|p| f(p).abs() < 0.15).count() as f64
                    / got[0].len().max(1) as f64
            };
            Check {
                from: w.from,
                close: [close(|p| p.0), close(|p| p.1)],
                bands: got.each_ref().map(|v| {
                    (
                        v.len(),
                        median(&mut v.iter().map(|p| p.0).collect()),
                        median(&mut v.iter().map(|p| p.1).collect()),
                    )
                }),
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use tdash_core::track::Pose;

    /// North at 10 m/s over a hill, on a road that leans.
    fn drive() -> (Track, PoseWindow) {
        let track = Track {
            poses: (0..=320)
                .map(|i| Pose {
                    t_s: f64::from(i) * 0.1,
                    north: f64::from(i),
                    ..Default::default()
                })
                .collect(),
            gps: false,
        };
        let knots = (0..303)
            .map(|i| {
                let t = f64::from(i) * 0.1 - 0.1;
                let bump = 0.02 * (t * 9.0).sin();
                [0.0, 0.0, 0.1 * t + bump, 0.03, -0.01, 0.0]
            })
            .collect();
        let w = PoseWindow {
            from: -0.1,
            secs: 30.0,
            step: 0.1,
            knots,
            points: Vec::new(),
            clocks: Default::default(),
        };
        (track, w)
    }

    #[test]
    fn the_road_climbs_and_leans_with_the_car() {
        let (track, w) = drive();
        let road = Road::new(&track, &w);
        let near = |e: f64, n: f64, up: f64| {
            let h = road.height(e, n);
            assert!((h - up).abs() < 0.03, "{h} at {e}, {n}, not {up}");
        };
        near(0.0, 100.0, 1.0);
        near(0.0, 200.5, 2.005);
        // Left is west, and the left side is the high one.
        near(-10.0, 100.0, 1.3);
        near(10.0, 100.0, 0.7);
        // No further than the verge.
        near(-80.0, 100.0, 1.45);
        // The path's ends climb on.
        near(0.0, 330.0, 3.3);
        near(0.0, -20.0, -0.2);
        let (ahead, left) = road.beside(-3.0, 150.0);
        assert!(ahead.abs() < 0.6 && (left - 3.0).abs() < 0.01);
    }

    #[test]
    fn points_on_the_road_lie_on_it() {
        let (track, mut w) = drive();
        for i in 10..290 {
            let n = i as f32;
            let e = -((i % 5) as f32) * 0.5;
            w.points.push([e, n, 0.01 * n - 0.03 * e]);
        }
        let poses = Poses { windows: vec![w] };
        let c = &check(&track, &poses)[0];
        assert_eq!(c.bands[0].0, 280);
        assert!(c.bands[0].2.abs() < 0.02, "{c:?}");
        assert!(c.close[0] < 0.3 && c.close[1] > 0.99, "{c:?}");
    }
}
