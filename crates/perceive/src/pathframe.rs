//! The road frame of the ego car's own path: how far along it a point is
//! and how far to its left. Traffic drives along the road we drove, so
//! lanes are lines of constant left offset in this frame, around curves
//! too.

use tdash_core::track::Track;

/// Path points are kept at least this far apart, metres.
const STEP_M: f64 = 1.0;
/// A point is looked up on the path within this far of where the ego car
/// was at that time, metres (the path may pass the same place twice).
const WINDOW_M: f64 = 200.0;

pub struct PathFrame {
    /// Arc length, east, north.
    pts: Vec<(f64, f64, f64)>,
    /// Pose times and the arc length at each.
    times: Vec<f64>,
    s_at: Vec<f64>,
}

/// A point in the path's frame.
#[derive(Debug, Clone, Copy)]
pub struct Located {
    /// Arc length along the path, metres from its start.
    pub s: f64,
    /// Left of the path, metres.
    pub left: f64,
    /// The path's direction there, radians clockwise from north.
    pub heading: f64,
}

impl PathFrame {
    pub fn new(ego: &Track) -> PathFrame {
        let mut pts: Vec<(f64, f64, f64)> = Vec::new();
        let mut times = Vec::with_capacity(ego.poses.len());
        let mut s_at = Vec::with_capacity(ego.poses.len());
        let mut s = 0.0;
        let mut prev: Option<(f64, f64)> = None;
        for p in &ego.poses {
            if let Some((e, n)) = prev {
                s += (p.east - e).hypot(p.north - n);
            }
            prev = Some((p.east, p.north));
            times.push(p.t_s);
            s_at.push(s);
            if pts.last().is_none_or(|q| s - q.0 >= STEP_M) {
                pts.push((s, p.east, p.north));
            }
        }
        PathFrame { pts, times, s_at }
    }

    /// Where the ego car was along its path at `t`.
    fn s_of(&self, t: f64) -> f64 {
        let i = self.times.partition_point(|&x| x <= t);
        self.s_at
            .get(i.saturating_sub(1))
            .copied()
            .unwrap_or_default()
    }

    /// `(east, north)` in the path's frame, looked up near where the ego
    /// car was at `t`. None off either end of the path.
    pub fn locate(&self, t: f64, east: f64, north: f64) -> Option<Located> {
        if self.pts.len() < 2 {
            return None;
        }
        let s0 = self.s_of(t);
        let lo = self.pts.partition_point(|p| p.0 < s0 - WINDOW_M);
        let hi = self
            .pts
            .partition_point(|p| p.0 <= s0 + WINDOW_M)
            .min(self.pts.len() - 1);
        let mut best: Option<(f64, Located)> = None;
        for j in lo.min(hi.saturating_sub(1))..hi {
            let (a, b) = (self.pts[j], self.pts[j + 1]);
            let (dx, dy) = (b.1 - a.1, b.2 - a.2);
            let len = dx.hypot(dy);
            if len < 1e-6 {
                continue;
            }
            let u = ((east - a.1) * dx + (north - a.2) * dy) / (len * len);
            // Past either end of the whole path: not on it.
            if (j == 0 && u < 0.0) || (j + 2 == self.pts.len() && u > 1.0) {
                continue;
            }
            let u = u.clamp(0.0, 1.0);
            let (px, py) = (a.1 + u * dx, a.2 + u * dy);
            let d = (east - px).hypot(north - py);
            if best.is_none_or(|b| d < b.0) {
                let left = (-(east - px) * dy + (north - py) * dx) / len;
                best = Some((
                    d,
                    Located {
                        s: a.0 + u * (b.0 - a.0),
                        left,
                        heading: dx.atan2(dy),
                    },
                ));
            }
        }
        best.map(|b| b.1)
    }

    /// The world point `left` metres left of the path at arc length `s`.
    pub fn place(&self, s: f64, left: f64) -> Option<(f64, f64)> {
        let j = self.pts.partition_point(|p| p.0 <= s);
        if j == 0 || j >= self.pts.len() {
            return None;
        }
        let (a, b) = (self.pts[j - 1], self.pts[j]);
        let (dx, dy) = (b.1 - a.1, b.2 - a.2);
        let len = dx.hypot(dy).max(1e-9);
        let u = (s - a.0) / (b.0 - a.0).max(1e-9);
        let (px, py) = (a.1 + u * dx, a.2 + u * dy);
        // Left of a direction (dx, dy) is (-dy, dx).
        Some((px - left * dy / len, py + left * dx / len))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tdash_core::track::Pose;

    #[test]
    fn round_trips_on_a_bend() {
        // A quarter circle of radius 100 m, driven at 20 m/s.
        let poses: Vec<Pose> = (0..=80)
            .map(|k| {
                let a = k as f64 / 80.0 * std::f64::consts::FRAC_PI_2;
                Pose {
                    t_s: k as f64 * 0.1,
                    east: 100.0 - 100.0 * a.cos(),
                    north: 100.0 * a.sin(),
                    heading: std::f64::consts::FRAC_PI_2 - a,
                }
            })
            .collect();
        let pf = PathFrame::new(&Track { poses, gps: false });
        let (e, n) = pf.place(80.0, 3.7).unwrap();
        let l = pf.locate(4.0, e, n).unwrap();
        assert!((l.s - 80.0).abs() < 0.2, "{l:?}");
        assert!((l.left - 3.7).abs() < 0.05, "{l:?}");
        // Left of a right-hand bend is its outside: further from the
        // bend's centre (100, 0).
        assert!((e - 100.0).hypot(n) > 103.0);
    }
}
