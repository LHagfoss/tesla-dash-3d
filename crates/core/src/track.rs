//! The ego car's path on a flat local plane, built from telemetry.
//!
//! Position comes from integrating speed along the heading (smooth at the
//! frame rate). When the drive has GPS, each step is pulled a little toward
//! the GPS position, so the path does not drift over long drives while the
//! 10 Hz fixes and their jitter stay invisible.

use crate::Sample;

/// How fast GPS corrects the integrated position: the gap halves in about
/// `GPS_TAU_S * ln 2` seconds.
const GPS_TAU_S: f64 = 3.0;
/// Steps longer than this (a gap between clips) are not integrated.
const MAX_STEP_S: f64 = 1.0;
/// Rear axle to the middle of the car, metres: speed along the heading is
/// the rear axle's path, and everything else (cameras, the drawn car) is
/// measured from the middle. Half a Model Y's wheelbase (Model 3: 1.44).
const AXLE_TO_MIDDLE_M: f64 = 1.445;
/// Metres per degree of latitude (mean Earth radius).
const M_PER_DEG: f64 = 6_371_008.8 * std::f64::consts::PI / 180.0;

/// Where the car is at one moment, in metres from the drive start.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Pose {
    pub t_s: f64,
    pub east: f64,
    pub north: f64,
    /// Radians clockwise from north (or from the drive's first heading).
    pub heading: f64,
}

/// One pose per telemetry sample, in time order.
#[derive(Debug, Clone, Default)]
pub struct Track {
    pub poses: Vec<Pose>,
    /// Whether GPS anchored the path.
    pub gps: bool,
}

impl Track {
    pub fn from_samples(samples: &[Sample]) -> Track {
        let gps = GpsPath::new(samples);
        let mut poses = Vec::with_capacity(samples.len());
        let Some(first) = samples.first() else {
            return Track::default();
        };
        let (mut e, mut n) = gps
            .as_ref()
            .and_then(|g| g.at(first.t_s))
            .unwrap_or((0.0, 0.0));
        poses.push(Pose {
            t_s: first.t_s,
            east: e,
            north: n,
            heading: first.heading_deg.to_radians(),
        });
        for w in samples.windows(2) {
            let (a, b) = (&w[0], &w[1]);
            let dt = b.t_s - a.t_s;
            if dt > 0.0 && dt <= MAX_STEP_S {
                let v = 0.5 * f64::from(a.speed_mps + b.speed_mps);
                let h = (a.heading_deg + 0.5 * angle_diff_deg(a.heading_deg, b.heading_deg))
                    .to_radians();
                e += v * dt * h.sin();
                n += v * dt * h.cos();
                if let Some((ge, gn)) = gps.as_ref().and_then(|g| g.at(b.t_s)) {
                    let k = (dt / GPS_TAU_S).min(1.0);
                    e += (ge - e) * k;
                    n += (gn - n) * k;
                }
            } else if let Some((ge, gn)) = gps.as_ref().and_then(|g| g.at(b.t_s)) {
                (e, n) = (ge, gn);
            }
            poses.push(Pose {
                t_s: b.t_s,
                east: e,
                north: n,
                heading: b.heading_deg.to_radians(),
            });
        }
        // From the rear axle to the car's middle; the drive still starts
        // where it did.
        let (s0, c0) = poses[0].heading.sin_cos();
        for p in &mut poses {
            let (s, c) = p.heading.sin_cos();
            p.east += AXLE_TO_MIDDLE_M * (s - s0);
            p.north += AXLE_TO_MIDDLE_M * (c - c0);
        }
        Track {
            poses,
            gps: gps.is_some(),
        }
    }

    /// The pose at time `t_s`, interpolated and clamped to the drive.
    pub fn at(&self, t_s: f64) -> Pose {
        let p = &self.poses;
        let i = p.partition_point(|x| x.t_s <= t_s);
        match i {
            0 => p.first().copied().unwrap_or_default(),
            i if i == p.len() => p[i - 1],
            i => {
                let (a, b) = (p[i - 1], p[i]);
                let f = if b.t_s > a.t_s {
                    (t_s - a.t_s) / (b.t_s - a.t_s)
                } else {
                    0.0
                };
                let dh = angle_diff_deg(a.heading.to_degrees(), b.heading.to_degrees());
                Pose {
                    t_s,
                    east: a.east + (b.east - a.east) * f,
                    north: a.north + (b.north - a.north) * f,
                    heading: a.heading + (dh * f).to_radians(),
                }
            }
        }
    }

    /// Path length in metres.
    pub fn length_m(&self) -> f64 {
        self.poses
            .windows(2)
            .map(|w| (w[1].east - w[0].east).hypot(w[1].north - w[0].north))
            .sum()
    }
}

/// `b - a` wrapped to [-180, 180).
pub fn angle_diff_deg(a: f64, b: f64) -> f64 {
    (b - a + 180.0).rem_euclid(360.0) - 180.0
}

/// Distinct GPS fixes projected to east/north metres around the first one.
struct GpsPath {
    fixes: Vec<(f64, f64, f64)>,
}

impl GpsPath {
    fn new(samples: &[Sample]) -> Option<GpsPath> {
        let first = samples.iter().find(|s| s.has_fix())?;
        let (lat0, lon0) = (first.lat, first.lon);
        let k = M_PER_DEG;
        let cos0 = lat0.to_radians().cos();
        let mut fixes: Vec<(f64, f64, f64)> = Vec::new();
        let mut last = (f64::NAN, f64::NAN);
        for s in samples.iter().filter(|s| s.has_fix()) {
            // The car repeats a fix until the next one arrives; keep the
            // first frame of each so the fix sits at its own time.
            if (s.lat, s.lon) == last {
                continue;
            }
            last = (s.lat, s.lon);
            fixes.push((s.t_s, (s.lon - lon0) * cos0 * k, (s.lat - lat0) * k));
        }
        (fixes.len() >= 2).then_some(GpsPath { fixes })
    }

    fn at(&self, t_s: f64) -> Option<(f64, f64)> {
        let f = &self.fixes;
        let i = f.partition_point(|x| x.0 <= t_s);
        if i == 0 || i == f.len() {
            return None;
        }
        let (a, b) = (f[i - 1], f[i]);
        let u = (t_s - a.0) / (b.0 - a.0);
        Some((a.1 + (b.1 - a.1) * u, a.2 + (b.2 - a.2) * u))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(t_s: f64, speed: f32, heading_deg: f64) -> Sample {
        Sample {
            t_s,
            speed_mps: speed,
            heading_deg,
            ..Sample::default()
        }
    }

    #[test]
    fn integrates_speed_along_heading() {
        // 10 m/s due east for 10 s at 36 fps.
        let s: Vec<_> = (0..=360)
            .map(|i| sample(i as f64 / 36.0, 10.0, 90.0))
            .collect();
        let t = Track::from_samples(&s);
        let end = t.poses.last().unwrap();
        assert!((end.east - 100.0).abs() < 1e-6, "{end:?}");
        assert!(end.north.abs() < 1e-6);
        assert!(!t.gps);
        let mid = t.at(5.0 + 1.0 / 72.0);
        assert!((mid.east - 50.0 - 10.0 / 72.0).abs() < 1e-6, "{mid:?}");
    }

    #[test]
    fn heading_wraps_through_north() {
        assert_eq!(angle_diff_deg(350.0, 10.0), 20.0);
        assert_eq!(angle_diff_deg(10.0, 350.0), -20.0);
        let t = Track::from_samples(&[sample(0.0, 0.0, 350.0), sample(1.0, 0.0, 10.0)]);
        let h = t.at(0.5).heading.to_degrees().rem_euclid(360.0);
        assert!(h.abs() < 1e-9 || (h - 360.0).abs() < 1e-9, "{h}");
    }

    #[test]
    fn quarter_circle_ends_near_its_chord() {
        // Radius 50 m at 10 m/s: a quarter turn takes pi*50/2/10 s.
        let dur = std::f64::consts::PI * 50.0 / 2.0 / 10.0;
        let n = (dur * 36.0) as usize;
        let s: Vec<_> = (0..=n)
            .map(|i| {
                let t = dur * i as f64 / n as f64;
                sample(t, 10.0, 90.0 * t / dur)
            })
            .collect();
        let end = *Track::from_samples(&s).poses.last().unwrap();
        // The middle of the car swings 1.4 m further around the corner.
        assert!((end.east - 50.0 - 1.445).abs() < 0.1, "{end:?}");
        assert!((end.north - 50.0 + 1.445).abs() < 0.1, "{end:?}");
    }

    #[test]
    fn gps_corrects_drift() {
        // Speed reads 10% low; GPS says 10 m/s east at 10 Hz.
        let s: Vec<_> = (0..=36 * 30)
            .map(|i| {
                let t = i as f64 / 36.0;
                let fix_t = (t * 10.0).floor() / 10.0;
                Sample {
                    lat: 59.9,
                    lon: 10.7 + fix_t * 10.0 / (111_195.0 * 59.9f64.to_radians().cos()),
                    ..sample(t, 9.0, 90.0)
                }
            })
            .collect();
        let t = Track::from_samples(&s);
        assert!(t.gps);
        let end = t.at(29.0);
        // Pure integration would be 29 m short; the filter keeps it within
        // a few metres of the GPS path.
        assert!((end.east - 290.0).abs() < 5.0, "{end:?}");
    }
}
