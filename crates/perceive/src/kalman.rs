//! Multi-camera tracking in world coordinates: a constant-velocity Kalman
//! filter per object, fed one camera frame at a time at that frame's own
//! time, then smoothed backwards over the whole track (Rauch-Tung-Striebel),
//! since the replay is offline.
//!
//! Measurements carry their own 2x2 covariance: placement from one camera
//! is good across the line of sight and poor along it, so a car seen by a
//! side camera and then the front camera blends the best of both.

use crate::pathframe::PathFrame;
use tdash_core::objects::{Class, ObjectTrack, TrackPoint};
use tdash_core::track::{Pose, Track};

type M4 = [[f64; 4]; 4];
type M2 = [[f64; 2]; 2];

/// One placed detection, ready for the tracker.
#[derive(Debug, Clone, Copy)]
pub struct Meas {
    pub t: f64,
    /// Index of the camera that saw it.
    pub cam: usize,
    pub class: Class,
    pub score: f32,
    pub east: f64,
    pub north: f64,
    /// Position covariance, world metres squared (east, north).
    pub cov: M2,
    /// Where the camera was, world metres.
    pub from: [f64; 2],
    /// From a camera whose range is trusted.
    pub trusted: bool,
    /// Height of the object from its box and range, metres, if whole.
    pub height: Option<f32>,
    /// Height of a light's or sign's middle above the road, metres.
    pub elev: Option<f32>,
    /// What the range was worked out from, to work it out again once the
    /// track's own height is known.
    pub cue: Option<Cue>,
}

/// Height of a car nothing more is known about and its spread (a share),
/// and the two ways of telling it: from road contact, and from its shape.
const CAR_HEIGHT_M: (f32, f32) = (1.58, 0.15);
const RANGED_SD: f32 = 0.05;
const SHAPE_SD: f32 = 0.08;
/// Boxes either takes.
const HEIGHT_BOXES: usize = 8;
/// A road contact counts when the range it gives is this sure, a share.
const SURE_RANGE: f32 = 0.12;
/// Seen from behind or ahead: the sine of how far it is turned.
const FROM_BEHIND_SIN: f64 = 0.17;
/// A car's outline, mirrors and all, metres.
const CAR_LENGTH_M: f64 = 4.7;
const CAR_WIDTH_M: f64 = 1.95;

/// The range cues of one box standing on the road.
#[derive(Debug, Clone, Copy)]
pub struct Cue {
    /// Range from where the box meets the road and its uncertainty,
    /// metres from the camera, the camera's range correction applied.
    pub ground: Option<(f32, f32)>,
    /// Metres the box spans top to bottom per metre away, if its top is in
    /// view.
    pub span: Option<f32>,
    /// Angle the box spans side to side, radians, if both sides are in view.
    pub wide: Option<f32>,
    /// Half the object's depth along the line of sight, added to the
    /// range to reach its middle, metres.
    pub push: f32,
    /// Position variance across the line of sight, metres squared.
    pub across: f32,
}

impl Meas {
    /// The same box at `range` metres from the camera (to its near face),
    /// known to `range_sd`.
    pub fn at_range(&self, range: f32, range_sd: f32) -> Meas {
        let Some(cue) = self.cue else {
            return *self;
        };
        let (de, dn) = (self.east - self.from[0], self.north - self.from[1]);
        let len = de.hypot(dn);
        if len < 1e-6 {
            return *self;
        }
        let (ue, un) = (de / len, dn / len);
        let d = f64::from(range + cue.push);
        let along = f64::from(range_sd * range_sd + 0.25);
        let across = f64::from(cue.across);
        // Along (ue, un), across (-un, ue).
        let cov = [
            [
                along * ue * ue + across * un * un,
                (along - across) * ue * un,
            ],
            [
                (along - across) * ue * un,
                along * un * un + across * ue * ue,
            ],
        ];
        Meas {
            east: self.from[0] + ue * d,
            north: self.from[1] + un * d,
            cov,
            ..*self
        }
    }
}

/// Works a track's boxes out again as one object (its own size instead of
/// a typical one); None leaves the track as it is.
pub type Refine<'a> = &'a dyn Fn(&[Meas]) -> Option<Vec<Meas>>;

/// A track ends after this long unseen. Coasting longer, its gate grows
/// past the next lane and it picks up another car's box (2 s gave tracks
/// crossing the highway sideways and through our own car); pieces of one
/// car that this splits are joined again by `stitch`, which compares
/// their paths.
const LOST_S: f64 = 1.0;
/// Tracks with fewer measurements are dropped as noise.
const MIN_HITS: usize = 4;
/// Road users need more: a car that shows for under a second and a
/// half pops in and out of the scene and is mostly a misplaced box.
const MIN_HITS_MOVING: usize = 6;
const MIN_SPAN_MOVING_S: f64 = 1.5;
/// Oncoming ones at least this fast, m/s, are past in less.
const COMING_MPS: f64 = 8.0;
const MIN_SPAN_COMING_S: f64 = 0.8;
/// How fast such a car is taken to be going when first seen, and how far
/// off that may be, m/s.
const COMING_START_MPS: f64 = 22.0;
const COMING_START_SD: f64 = 8.0;
/// With that to go by, this long in view will do.
const AGAIN_SPAN_S: f64 = 0.55;
/// Squared Mahalanobis gate (2 dof, 99.97 %).
const GATE: f64 = 16.0;
/// And its range may differ from the track's by this much, metres and share
/// of the nearer one, besides twice the track's own doubt: a far box's
/// range is so loose that the gate alone would let it join a car beside us.
const RANGE_OFF_M: f64 = 3.0;
const RANGE_OFF: f64 = 0.35;
/// Starting speed uncertainty along the road, m/s: anything from parked to
/// oncoming; and across it, where little drives.
const INIT_SPEED_SD: f64 = 14.0;
const INIT_ACROSS_SD: f64 = 5.0;
/// Around our own car's middle, metres along and across: no other car's
/// middle comes into this.
const OURS: (f64, f64) = (3.8, 1.6);
/// Below this speed the heading is held, not taken from motion.
const MOVING_MPS: f64 = 3.0;
/// A "truck" lower than this is drawn as a car (pickups, vans).
const PICKUP_MAX_M: f32 = 2.3;

/// A truck is at least this tall by its road contacts, and at most that.
const LORRY_MIN_M: f32 = 2.6;
const LORRY_MAX_M: f32 = 3.6;
/// Headings within this of the road's direction (either way) follow it.
const ROAD_SNAP: f64 = 25.0 * std::f64::consts::PI / 180.0;
/// Fastest a heading may turn, radians per second.
const MAX_YAW_RATE: f64 = 1.6;
/// A track never faster than this, and drifting less than
/// `STILL_NET_MPS` overall, is parked: drawn in one place.
const STILL_MAX_MPS: f64 = 3.0;
const STILL_NET_MPS: f64 = 0.8;
/// A trusted measurement this close in time pins a track's range.
const RATIO_NEAR_S: f64 = 1.0;
/// Bearing errors beyond this are mismatches, not a turned camera.
const BEARING_MAX: f64 = 12.0 * std::f64::consts::PI / 180.0;
/// Pieces of one track may be this far apart in time and still join.
const STITCH_GAP_S: f64 = 2.5;
/// How far apart two pieces may run (median over their shared time, or
/// at the later one's start) and still be one object: along the road,
/// across it, and in speed.
const STITCH_ALONG_M: f64 = 10.0;
const STITCH_ACROSS_M: f64 = 2.2;
const STITCH_SPEED_MPS: f64 = 6.0;
/// A vehicle moving faster than this at between `SWEEP_FROM` and
/// `SWEEP_TO` to the road for most of its track is dropped.
const SWEEP_MIN_MPS: f64 = 6.0;
const SWEEP_FROM: f64 = 25.0 * std::f64::consts::PI / 180.0;
const SWEEP_TO: f64 = 65.0 * std::f64::consts::PI / 180.0;
/// Lane width vehicles are settled into, metres (US highway lanes are
/// 3.66 m; our placements put the next lanes 3.8 to 4 m out).
const LANE_M: f64 = 3.7;
/// A car on the other side of our road, this far from our path, within this
/// long of crossing it.
const CROSS_M: f64 = 4.0;
const CROSS_S: f64 = 2.5;
/// No traffic comes towards us this near our path, left of it positive.
const OUR_SIDE_M: (f64, f64) = (-8.0, 2.0);
/// Lanes to the left of ours that others may drive our way in, seen to
/// within this long.
const OUR_LANES_M: std::ops::Range<f64> = 2.0..8.5;
const OUR_LANES_S: f64 = 15.0;
const COMING_AT_MPS: f64 = 3.0;
/// Lanes either side of ours that pull.
const LANE_MAX: f64 = 3.0;
/// Only tracks heading (median) within this of our path's direction are
/// pulled.
const LANE_HEADING: f64 = 30.0 * std::f64::consts::PI / 180.0;
/// Strength of the pull, 0 to 1 (applied twice): 1 flattens the lane's
/// middle completely.
const LANE_PULL: f64 = 0.85;
/// The pull is full for tracks moving sideways slower than `LANE_SLOW_MPS`
/// (keeping a lane, or changing it at an ordinary pace) and gone by
/// `LANE_FAST_MPS`: pulled, a track crossing lanes fast would stand in
/// each lane's middle and leap to the next (3 m in a tenth of a second).
const LANE_SLOW_MPS: f64 = 1.0;
const LANE_FAST_MPS: f64 = 2.5;
/// Sideways speed for that is taken over this many output points either
/// side (about a second in all).
const LANE_SPEED_SPAN: usize = 5;
/// A settled car turns at most this far from its lane while changing
/// lanes, radians.
const LANE_YAW_MAX: f64 = 12.0 * std::f64::consts::PI / 180.0;
/// Output rate of the smoothed tracks, Hz.
const OUT_HZ: f64 = 10.0;

/// How hard an object may change speed, m/s², along the road and across
/// it. Road users drive along the road: speeding up and braking are
/// common, sideways changes (a lane change, a turn) are slow, so noisy
/// placement across the road reads as noise, not as sliding.
fn accel_sd(c: Class) -> (f64, f64) {
    match c {
        Class::Person => (1.5, 1.5),
        Class::Bicycle => (2.0, 1.0),
        c if c.is_prop() => (0.05, 0.05),
        _ => (3.0, 0.7),
    }
}

#[derive(Clone)]
struct Step {
    t: f64,
    /// Predicted (before this measurement) and filtered (after) states.
    xp: [f64; 4],
    pp: M4,
    xf: [f64; 4],
    pf: M4,
    /// The road's direction at this time (the ego car's heading).
    road: f64,
    m: Meas,
}

impl Step {
    fn z(&self) -> [f64; 2] {
        [self.m.east, self.m.north]
    }

    /// The camera frame its box is from: the camera and the milliseconds.
    fn frame(&self) -> (usize, i64) {
        (self.m.cam, (self.t * 1000.0).round() as i64)
    }
}

struct Open {
    id: u32,
    accel: (f64, f64),
    x: [f64; 4],
    p: M4,
    last_t: f64,
    /// Where we were then.
    us: Pose,
    votes: Vec<(Class, f32)>,
    score_sum: f32,
    heights: Vec<f32>,
    elevs: Vec<f32>,
    steps: Vec<Step>,
    /// Kept however briefly it showed.
    sure: bool,
}

impl Open {
    /// How long it showed, seconds.
    fn span(&self) -> f64 {
        self.steps.last().map_or(0.0, |s| s.t) - self.steps[0].t
    }

    fn family(&self) -> u8 {
        self.votes[0].0.family()
    }

    /// State and covariance predicted to `t` on a road heading `road`.
    fn predict(&self, t: f64, road: f64) -> ([f64; 4], M4) {
        predict(&self.x, &self.p, t - self.last_t, self.accel, road)
    }
}

fn predict(x: &[f64; 4], p: &M4, dt: f64, accel: (f64, f64), road: f64) -> ([f64; 4], M4) {
    let dt = dt.max(0.0);
    let f = transition(dt);
    let x = mul_v(&f, x);
    let p = add(&mul(&mul(&f, p), &transpose(&f)), &noise(dt, accel, road));
    (x, p)
}

/// How fast a thing first seen goes, and how far off that may be (a
/// covariance), east and north, on a road heading `road`.
fn start_speed(class: Class, road: f64, coming: bool) -> ([f64; 2], M2) {
    let (go, a, c) = if class.is_prop() {
        // Street furniture stands still from the first sighting.
        (0.0, 0.5, 0.5)
    } else if coming {
        (-COMING_START_MPS, COMING_START_SD, INIT_ACROSS_SD)
    } else {
        (0.0, INIT_SPEED_SD, INIT_ACROSS_SD)
    };
    let (sn, cs) = road.sin_cos();
    let (a, c) = (a * a, c * c);
    (
        [go * sn, go * cs],
        [
            [a * sn * sn + c * cs * cs, (a - c) * sn * cs],
            [(a - c) * sn * cs, a * cs * cs + c * sn * sn],
        ],
    )
}

/// Whether something that was at `a` when we were at `ua`, and is at `b`
/// with us at `ub`, came through our car on the way.
fn through(ua: &Pose, a: [f64; 2], ub: &Pose, b: [f64; 2]) -> bool {
    let rel = |u: &Pose, x: [f64; 2]| {
        let (s, c) = u.heading.sin_cos();
        let (de, dn) = (x[0] - u.east, x[1] - u.north);
        [de * s + dn * c, dn * s - de * c]
    };
    let (p, q) = (rel(ua, a), rel(ub, b));
    // Clip the line from p to q to the body.
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    for (k, half) in [(0, OURS.0), (1, OURS.1)] {
        let d = q[k] - p[k];
        if d.abs() < 1e-9 {
            if p[k].abs() > half {
                return false;
            }
            continue;
        }
        let (x, y) = ((-half - p[k]) / d, (half - p[k]) / d);
        lo = lo.max(x.min(y));
        hi = hi.min(x.max(y));
    }
    lo < hi
}

/// Whether `m` is about as far from its camera as the track is.
fn near_range(x: &[f64; 4], p: &M4, m: &Meas) -> bool {
    let range = |e: f64, n: f64| (e - m.from[0]).hypot(n - m.from[1]);
    let (a, b) = (range(x[0], x[1]), range(m.east, m.north));
    let doubt = 2.0 * (p[0][0] + p[1][1]).sqrt().min(10.0);
    (a - b).abs() < RANGE_OFF_M + RANGE_OFF * a.min(b) + doubt
}

/// Squared Mahalanobis distance of `m` from a prediction, and the
/// innovation covariance's log-determinant (to prefer tight matches).
fn distance(x: &[f64; 4], p: &M4, m: &Meas) -> (f64, f64) {
    let s = [
        [p[0][0] + m.cov[0][0], p[0][1] + m.cov[0][1]],
        [p[1][0] + m.cov[1][0], p[1][1] + m.cov[1][1]],
    ];
    let det = s[0][0] * s[1][1] - s[0][1] * s[1][0];
    if det <= 0.0 {
        return (f64::INFINITY, 0.0);
    }
    let (dx, dy) = (m.east - x[0], m.north - x[1]);
    let d2 = (dx * dx * s[1][1] - 2.0 * dx * dy * s[0][1] + dy * dy * s[0][0]) / det;
    (d2, det.ln())
}

#[derive(Default)]
pub struct Tracker {
    open: Vec<Open>,
    done: Vec<Open>,
    next_id: u32,
    /// Everything first seen is taken to be coming towards us.
    coming: bool,
}

impl Tracker {
    /// Takes the detections of one camera frame, with where we were then:
    /// the road runs our way.
    pub fn frame(&mut self, us: &Pose, meas: &[Meas]) {
        let (t, road) = (us.t_s, us.heading);
        let (keep, lost): (Vec<Open>, Vec<Open>) =
            self.open.drain(..).partition(|o| t - o.last_t <= LOST_S);
        self.open = keep;
        self.done.extend(lost);

        let preds: Vec<([f64; 4], M4)> = self.open.iter().map(|o| o.predict(t, road)).collect();
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for (ti, o) in self.open.iter().enumerate() {
            let (x, p) = &preds[ti];
            for (mi, m) in meas.iter().enumerate() {
                if m.class.family() != o.family() {
                    continue;
                }
                let (d2, logdet) = distance(x, p, m);
                let last = [o.x[0], o.x[1]];
                if d2 < GATE
                    && near_range(x, p, m)
                    && (m.class.is_prop() || !through(&o.us, last, us, [m.east, m.north]))
                {
                    pairs.push((d2 + logdet, ti, mi));
                }
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut used_t = vec![false; self.open.len()];
        let mut used_m = vec![false; meas.len()];
        for (_, ti, mi) in pairs {
            if used_t[ti] || used_m[mi] {
                continue;
            }
            used_t[ti] = true;
            used_m[mi] = true;
            let (xp, pp) = preds[ti];
            let m = &meas[mi];
            let o = &mut self.open[ti];
            let (xf, pf) = update(&xp, &pp, m);
            o.x = xf;
            o.p = pf;
            o.last_t = t;
            o.us = *us;
            o.score_sum += m.score;
            o.heights
                .extend(m.height.filter(|h| h.is_finite() && *h > 0.2));
            o.elevs.extend(m.elev.filter(|h| h.is_finite()));
            match o.votes.iter_mut().find(|v| v.0 == m.class) {
                Some(v) => v.1 += m.score,
                None => o.votes.push((m.class, m.score)),
            }
            o.steps.push(Step {
                t,
                xp,
                pp,
                xf,
                pf,
                road,
                m: *m,
            });
        }
        for (mi, m) in meas.iter().enumerate() {
            if used_m[mi] {
                continue;
            }
            self.next_id += 1;
            // Street furniture stands still from the first sighting.
            let (go, v) = start_speed(m.class, road, self.coming);
            let x = [m.east, m.north, go[0], go[1]];
            let mut p = [[0.0; 4]; 4];
            p[0][0] = m.cov[0][0];
            p[0][1] = m.cov[0][1];
            p[1][0] = m.cov[1][0];
            p[1][1] = m.cov[1][1];
            for i in 0..2 {
                for j in 0..2 {
                    p[2 + i][2 + j] = v[i][j];
                }
            }
            self.open.push(Open {
                id: self.next_id,
                sure: false,
                accel: accel_sd(m.class),
                x,
                p,
                last_t: t,
                us: *us,
                votes: vec![(m.class, m.score)],
                score_sum: m.score,
                heights: m
                    .height
                    .filter(|h| h.is_finite() && *h > 0.2)
                    .into_iter()
                    .collect(),
                elevs: m.elev.filter(|h| h.is_finite()).into_iter().collect(),
                steps: vec![Step {
                    t,
                    xp: x,
                    pp: p,
                    xf: x,
                    pf: p,
                    road,
                    m: *m,
                }],
            });
        }
    }

    /// Every measurement with the track it joined, as CSV lines
    /// (id, t, camera, east, north), for checking.
    pub fn dump(&self) -> String {
        let mut s = String::from("id,t,cam,east,north\n");
        for o in self.done.iter().chain(&self.open) {
            for st in &o.steps {
                s += &format!(
                    "{},{:.3},{},{:.2},{:.2}\n",
                    o.id, st.t, st.m.cam, st.m.east, st.m.north
                );
            }
        }
        s
    }

    /// Smooths every track kept, resamples it at a steady rate and gives it
    /// headings. Also returns, per camera, the measurements' offsets from
    /// the smoothed tracks (for checking the rig).
    pub fn finish(self, ego: &Track, cams: usize) -> (Vec<ObjectTrack>, Vec<Residuals>) {
        self.finish_with(ego, cams, None)
    }

    /// `finish`, with every joined track's boxes passed through `refine`
    /// and filtered again before smoothing.
    pub fn finish_with(
        mut self,
        ego: &Track,
        cams: usize,
        refine: Option<Refine>,
    ) -> (Vec<ObjectTrack>, Vec<Residuals>) {
        self.done.append(&mut self.open);
        let mut done = stitch(std::mem::take(&mut self.done), ego);
        let coming = again(&mut done, self.next_id, ego);
        done.extend(coming);
        if let Some(refine) = refine {
            for o in &mut done {
                let meas: Vec<Meas> = o.steps.iter().map(|s| s.m).collect();
                let Some(better) = refine(&meas) else {
                    continue;
                };
                for (s, m) in o.steps.iter_mut().zip(better) {
                    s.m = m;
                }
                o.steps = refilter(&o.steps, o.accel);
            }
        }
        let frame = PathFrame::new(ego);
        let mut res = vec![Residuals::default(); cams];
        let mut out = Vec::new();
        for o in done {
            let smooth = rts(&o.steps);
            if o.steps.len() < MIN_HITS || !o.sure && too_short(&o, &smooth) {
                continue;
            }
            // Range checks use road users only: furniture is placed from
            // its size alone, with looser priors.
            let prop = o.votes[0].0.is_prop();
            // TDASH_TRACK=50: what that track is made of, ahead and left
            // of us, metres.
            if std::env::var("TDASH_TRACK").is_ok_and(|v| v == o.id.to_string()) {
                for (s, x) in o.steps.iter().zip(&smooth) {
                    let us = ego.at(s.t);
                    let (sn, cs) = us.heading.sin_cos();
                    let rel = |x: [f64; 2]| {
                        let (de, dn) = (x[0] - us.east, x[1] - us.north);
                        (de * sn + dn * cs, dn * sn - de * cs)
                    };
                    let (z, x) = (rel(s.z()), rel([x[0], x[1]]));
                    eprintln!(
                        "{:7.2} s cam {} {:5} {:.2}: measured {:5.1} {:5.1}, smoothed {:5.1} {:5.1}",
                        s.t,
                        s.m.cam,
                        format!("{:?}", s.m.class),
                        s.m.score,
                        z.0,
                        z.1,
                        x.0,
                        x.1
                    );
                }
            }
            for (s, x) in o.steps.iter().zip(&smooth).filter(|_| !prop) {
                let (z, from) = (s.z(), s.m.from);
                res[s.m.cam].add(ego, s.t, z, x);
                // Range and bearing against the path where trusted cameras
                // pin it down.
                let near = o
                    .steps
                    .iter()
                    .any(|q| q.m.trusted && (q.t - s.t).abs() <= RATIO_NEAR_S);
                if !s.m.trusted && near {
                    let (me, mn) = (z[0] - from[0], z[1] - from[1]);
                    let (pe, pn) = (x[0] - from[0], x[1] - from[1]);
                    let r_path = pe.hypot(pn);
                    if r_path > 3.0 {
                        res[s.m.cam].ratio.push(me.hypot(mn) / r_path);
                        // Counter-clockwise (to the left) from the path's
                        // bearing to the measured one.
                        // Only clear matches: a car seen by a trusted
                        // camera a second earlier may be far from here.
                        let b = (pe * mn - pn * me).atan2(pe * me + pn * mn);
                        if b.abs() < BEARING_MAX {
                            res[s.m.cam].bearing.push(b);
                        }
                    }
                }
            }
            let mut class = o
                .votes
                .iter()
                .max_by(|a, b| a.1.total_cmp(&b.1))
                .map_or(Class::Car, |v| v.0);
            let h_med = median(&o.heights);
            // Pickups and vans come out as trucks; their height tells.
            let lorry = (class == Class::Truck)
                .then(|| lorry_height(&o.steps))
                .flatten();
            if class == Class::Truck && lorry.is_none() && h_med.is_some_and(|h| h < PICKUP_MAX_M) {
                class = Class::Car;
            }
            let mut points = resample(&o.steps, &smooth, ego);
            let size = if class.is_prop() {
                None
            } else {
                let seen = (class == Class::Car).then(|| car_height(&o.steps, &points));
                seen.flatten()
                    .or(lorry)
                    .or(h_med)
                    .map(|h| size_from_height(class, h))
            };
            if class.family() == Class::Car.family() {
                if sweeps(&points, &frame) || cuts_across(&points, &frame) {
                    continue;
                }
                settle_in_lane(&mut points, &frame);
            }
            out.push(ObjectTrack {
                id: o.id,
                class,
                score: o.score_sum / o.steps.len() as f32,
                size,
                elev: median(&o.elevs).filter(|_| !class.on_ground()),
                paint: None,
                points,
            });
        }
        wrong_way(&mut out, &frame);
        let out = dedupe(out);
        (out, res)
    }
}

/// How tall a car is, from the boxes that tell it without assuming it:
/// those whose road contact gives the range well, and those that show it
/// from behind or ahead, whose shape gives the height whatever the range
/// (an SUV is nearly as tall as wide, a saloon a quarter less). None when
/// there are too few of either.
fn car_height(steps: &[Step], points: &[TrackPoint]) -> Option<f32> {
    let (mut ground, mut shape) = (Vec::new(), Vec::new());
    for s in steps {
        let Some((cue, span)) = s.m.cue.and_then(|c| Some((c, c.span?))) else {
            continue;
        };
        if let Some((g, sd)) = cue.ground
            && sd < SURE_RANGE * g
        {
            ground.push(span * g);
        }
        let k = points.partition_point(|p| p.t_s < s.t);
        let Some((wide, p)) = cue.wide.zip(points.get(k.min(points.len() - 1))) else {
            continue;
        };
        let (de, dn) = (p.east - s.m.from[0], p.north - s.m.from[1]);
        let turned = p.heading - de.atan2(dn);
        if turned.sin().abs() < FROM_BEHIND_SIN
            && let Some((angle, near)) = outline(de.hypot(dn), turned)
        {
            shape.push(span / wide * angle * near);
        }
    }
    let (usual, spread) = CAR_HEIGHT_M;
    let (mut w, mut sum) = (1.0 / (spread * spread), usual.ln() / (spread * spread));
    let mut known = false;
    for (heights, sd) in [(ground, RANGED_SD), (shape, SHAPE_SD)] {
        // Boxes half hidden, or on another car.
        let Some(h) = median(&heights).filter(|h| (1.2..2.4).contains(h)) else {
            continue;
        };
        if heights.len() < HEIGHT_BOXES {
            continue;
        }
        known = true;
        w += 1.0 / (sd * sd);
        sum += h.ln() / (sd * sd);
    }
    known.then(|| (sum / w).exp())
}

/// How tall a truck is, from its boxes' road contacts, if nearly all of
/// them say truck and it is far taller than any pickup. Seen from afar the
/// range mostly rests on a typical height between the two.
fn lorry_height(steps: &[Step]) -> Option<f32> {
    let trucks = steps.iter().filter(|s| s.m.class == Class::Truck).count();
    let heights: Vec<f32> = steps
        .iter()
        .filter_map(|s| s.m.cue.and_then(|c| Some(c.span? * c.ground?.0)))
        .collect();
    let h = median(&heights)?;
    (heights.len() >= 3 && 4 * trucks >= 3 * steps.len() && h >= LORRY_MIN_M)
        .then(|| h.min(LORRY_MAX_M))
}

/// The angle a car `d` metres away fills side to side, turned `turned`
/// from the line of sight, and how near its nearest corner is.
fn outline(d: f64, turned: f64) -> Option<(f32, f32)> {
    let (sin, cos) = turned.sin_cos();
    let (mut least, mut most, mut near) = (f64::MAX, f64::MIN, f64::MAX);
    for l in [-CAR_LENGTH_M / 2.0, CAR_LENGTH_M / 2.0] {
        for w in [-CAR_WIDTH_M / 2.0, CAR_WIDTH_M / 2.0] {
            let (x, y) = (d + l * cos - w * sin, l * sin + w * cos);
            if x < 0.5 {
                return None;
            }
            let a = y.atan2(x);
            (least, most, near) = (least.min(a), most.max(a), near.min(x));
        }
    }
    Some(((most - least) as f32, near as f32))
}

/// Whether a track shows too briefly to be trusted.
fn too_short(o: &Open, smooth: &[[f64; 4]]) -> bool {
    let (hits, min_span) = if o.votes[0].0.is_prop() {
        (MIN_HITS, 0.5)
    } else if road_speed(&o.steps, smooth) < -COMING_MPS {
        (MIN_HITS_MOVING, MIN_SPAN_COMING_S)
    } else {
        (MIN_HITS_MOVING, MIN_SPAN_MOVING_S)
    };
    o.steps.len() < hits || o.span() < min_span
}

/// Takes the vehicles seen too briefly out of `done` and follows their
/// boxes again as cars coming towards us. A queue of those passes our side
/// cameras so fast that a car is next seen nearer to where the one behind
/// it was than to where it was itself: taken to stand, they are mixed up.
fn again(done: &mut Vec<Open>, next_id: u32, ego: &Track) -> Vec<Open> {
    let (short, kept): (Vec<Open>, Vec<Open>) = std::mem::take(done)
        .into_iter()
        .partition(|o| o.family() == Class::Car.family() && too_short(o, &rts(&o.steps)));
    *done = kept;
    let mut boxes: Vec<&Step> = short.iter().flat_map(|o| &o.steps).collect();
    boxes.sort_by(|a, b| a.t.total_cmp(&b.t).then(a.m.cam.cmp(&b.m.cam)));
    let mut tracker = Tracker {
        next_id,
        coming: true,
        ..Tracker::default()
    };
    for frame in boxes.chunk_by(|a, b| a.frame() == b.frame()) {
        let meas: Vec<Meas> = frame.iter().map(|s| s.m).collect();
        tracker.frame(&ego.at(frame[0].t), &meas);
    }
    tracker.done.append(&mut tracker.open);
    let mut found = stitch(tracker.done, ego);
    found.retain(|o| {
        let smooth = rts(&o.steps);
        o.steps.len() >= MIN_HITS
            && o.span() >= AGAIN_SPAN_S
            && road_speed(&o.steps, &smooth) < -COMING_MPS
    });
    for o in &mut found {
        o.sure = true;
    }
    found
}

/// How fast a track usually goes along the road, our way.
fn road_speed(steps: &[Step], smooth: &[[f64; 4]]) -> f64 {
    let speeds: Vec<f64> = steps
        .iter()
        .zip(smooth)
        .map(|(s, x)| x[2] * s.road.sin() + x[3] * s.road.cos())
        .collect();
    median64(&speeds).unwrap_or(0.0)
}

/// Pieces of one object's track that a camera hand-off or a missed box
/// split apart: a later piece that starts where an earlier one is (or
/// would be, coasting at its speed) joins it, and the joined measurements
/// are filtered again as one track. Two pieces holding boxes from the same
/// camera frame are two objects and never join, and neither do two whose
/// path together would cross our own car.
fn stitch(pieces: Vec<Open>, ego: &Track) -> Vec<Open> {
    struct Piece {
        t0: f64,
        t1: f64,
        family: u8,
        /// Smoothed states at the steps' times.
        times: Vec<f64>,
        xs: Vec<[f64; 4]>,
        frames: Vec<(usize, i64)>,
        road: f64,
    }
    let info: Vec<Piece> = pieces
        .iter()
        .map(|o| {
            let xs = rts(&o.steps);
            let mut frames: Vec<(usize, i64)> = o.steps.iter().map(Step::frame).collect();
            frames.sort_unstable();
            Piece {
                t0: o.steps[0].t,
                t1: o.steps[o.steps.len() - 1].t,
                family: o.family(),
                times: o.steps.iter().map(|s| s.t).collect(),
                xs,
                frames,
                road: o.steps[0].road,
            }
        })
        .collect();
    // The state of a piece at `t`: interpolated inside it, coasting
    // outside.
    let at = |p: &Piece, t: f64| -> [f64; 4] {
        let i = p.times.partition_point(|&x| x <= t);
        let x = if i == 0 { p.xs[0] } else { p.xs[i - 1] };
        let dt = t - if i == 0 { p.times[0] } else { p.times[i - 1] };
        [x[0] + x[2] * dt, x[1] + x[3] * dt, x[2], x[3]]
    };
    let mut cands: Vec<(f64, usize, usize)> = Vec::new();
    for (a, pa) in info.iter().enumerate() {
        if pa.family == Class::TrafficLight.family()
            || pa.family == Class::StopSign.family()
            || pa.family == Class::FireHydrant.family()
        {
            continue;
        }
        for (b, pb) in info.iter().enumerate() {
            if a == b || pb.family != pa.family || pb.t0 < pa.t0 || pb.t0 > pa.t1 + STITCH_GAP_S {
                continue;
            }
            // Compare where both are, over their shared time (or at the
            // later one's start), in the road's frame.
            let ts: Vec<f64> = pb
                .times
                .iter()
                .copied()
                .filter(|&t| t <= pa.t1.max(pb.t0))
                .collect();
            let (s, c) = pa.road.sin_cos();
            let mut along = Vec::new();
            let mut across = Vec::new();
            let mut dv = Vec::new();
            for &t in &ts {
                let (xa, xb) = (at(pa, t), at(pb, t));
                let (de, dn) = (xb[0] - xa[0], xb[1] - xa[1]);
                along.push((de * s + dn * c).abs());
                across.push((de * c - dn * s).abs());
                dv.push((xb[2] - xa[2]).hypot(xb[3] - xa[3]));
            }
            let (Some(al), Some(ac), Some(v)) =
                (median64(&along), median64(&across), median64(&dv))
            else {
                continue;
            };
            if al > STITCH_ALONG_M || ac > STITCH_ACROSS_M || v > STITCH_SPEED_MPS {
                continue;
            }
            cands.push((
                (al / STITCH_ALONG_M).powi(2) + (ac / STITCH_ACROSS_M).powi(2),
                a,
                b,
            ));
        }
    }
    cands.sort_by(|x, y| x.0.total_cmp(&y.0));
    // Union of pieces, refusing joins that would put two boxes of one
    // camera frame on one object.
    let mut group: Vec<usize> = (0..pieces.len()).collect();
    let mut frames: Vec<Vec<(usize, i64)>> = info.iter().map(|p| p.frames.clone()).collect();
    let mut paths: Vec<Vec<(f64, [f64; 2])>> = info
        .iter()
        .map(|p| {
            let at = p.xs.iter().map(|x| [x[0], x[1]]);
            p.times.iter().copied().zip(at).collect()
        })
        .collect();
    fn root(g: &mut [usize], mut i: usize) -> usize {
        while g[i] != i {
            g[i] = g[g[i]];
            i = g[i];
        }
        i
    }
    for (_, a, b) in cands {
        let (ra, rb) = (root(&mut group, a), root(&mut group, b));
        if ra == rb {
            continue;
        }
        let clash = {
            let (fa, fb) = (&frames[ra], &frames[rb]);
            let (mut i, mut j) = (0, 0);
            let mut hit = false;
            while i < fa.len() && j < fb.len() {
                match fa[i].cmp(&fb[j]) {
                    std::cmp::Ordering::Less => i += 1,
                    std::cmp::Ordering::Greater => j += 1,
                    std::cmp::Ordering::Equal => {
                        hit = true;
                        break;
                    }
                }
            }
            hit
        };
        if clash {
            continue;
        }
        let mut path = paths[ra].clone();
        path.extend_from_slice(&paths[rb]);
        path.sort_by(|x, y| x.0.total_cmp(&y.0));
        let hits = !ego.poses.is_empty()
            && path.windows(2).any(|w| {
                let (ua, ub) = (ego.at(w[0].0), ego.at(w[1].0));
                through(&ua, w[0].1, &ub, w[1].1)
            });
        if hits && info[ra].family == Class::Car.family() {
            continue;
        }
        paths[ra] = path;
        let mut merged = std::mem::take(&mut frames[rb]);
        merged.extend_from_slice(&frames[ra]);
        merged.sort_unstable();
        frames[ra] = merged;
        group[rb] = ra;
    }
    let mut groups: std::collections::BTreeMap<usize, Vec<Open>> = Default::default();
    for (i, o) in pieces.into_iter().enumerate() {
        let r = root(&mut group, i);
        groups.entry(r).or_default().push(o);
    }
    groups
        .into_values()
        .map(|mut g| {
            if g.len() == 1 {
                return g.pop().expect("one piece");
            }
            let mut first = g.remove(0);
            for o in g {
                first.id = first.id.min(o.id);
                first.score_sum += o.score_sum;
                first.heights.extend(o.heights);
                first.elevs.extend(o.elevs);
                for (c, w) in o.votes {
                    match first.votes.iter_mut().find(|v| v.0 == c) {
                        Some(v) => v.1 += w,
                        None => first.votes.push((c, w)),
                    }
                }
                first.steps.extend(o.steps);
            }
            first
                .steps
                .sort_by(|a, b| a.t.total_cmp(&b.t).then(a.m.cam.cmp(&b.m.cam)));
            first.steps = refilter(&first.steps, first.accel);
            first
        })
        .collect()
}

/// Filters a joined track's measurements again from the start, as one
/// object, dropping the few that do not fit.
fn refilter(steps: &[Step], accel: (f64, f64)) -> Vec<Step> {
    let m0 = &steps[0].m;
    let mut x = [m0.east, m0.north, 0.0, 0.0];
    let mut p = [[0.0; 4]; 4];
    for i in 0..2 {
        for j in 0..2 {
            p[i][j] = m0.cov[i][j];
        }
    }
    let (_, v) = start_speed(m0.class, steps[0].road, false);
    for i in 0..2 {
        for j in 0..2 {
            p[2 + i][2 + j] = v[i][j];
        }
    }
    let mut last_t = steps[0].t;
    let mut out: Vec<Step> = Vec::with_capacity(steps.len());
    for (k, s) in steps.iter().enumerate() {
        let (xp, pp) = if k == 0 {
            (x, p)
        } else {
            predict(&x, &p, s.t - last_t, accel, s.road)
        };
        if k > 0 && distance(&xp, &pp, &s.m).0 > GATE * 1.5 {
            continue;
        }
        let (xf, pf) = if k == 0 {
            (x, p)
        } else {
            update(&xp, &pp, &s.m)
        };
        x = xf;
        p = pf;
        last_t = s.t;
        out.push(Step {
            t: s.t,
            xp,
            pp,
            xf,
            pf,
            road: s.road,
            m: s.m,
        });
    }
    out
}

fn median64(v: &[f64]) -> Option<f64> {
    let mut v = v.to_vec();
    v.sort_by(f64::total_cmp);
    v.get(v.len() / 2).copied()
}

fn median(v: &[f32]) -> Option<f32> {
    let mut v = v.to_vec();
    v.sort_by(f32::total_cmp);
    v.get(v.len() / 2).copied()
}

/// Derives `(length, width, height)` in metres from a track's median measured
/// height, clamping height to a sane range per class and scaling footprint
/// gently from the class default (e.g. a 1.8 m tall car is an SUV: a bit
/// longer and wider without growing proportionally).
fn size_from_height(class: Class, raw_h: f32) -> [f32; 3] {
    let (l0, w0, h0) = class.size();
    let (h_min, h_max, l_gain, w_gain) = match class {
        Class::Car => (1.2, 2.25, 0.35, 0.25),
        Class::Truck => (2.3, 4.2, 0.7, 0.2),
        Class::Bus => (2.6, 4.0, 0.3, 0.1),
        Class::Person => (1.2, 2.0, 0.2, 0.2),
        Class::Bicycle | Class::Motorcycle => (1.1, 1.9, 0.25, 0.25),
        _ => return [l0, w0, h0],
    };
    let h = raw_h.clamp(h_min, h_max);
    let r = h / h0;
    let l = l0 * (1.0 + l_gain * (r - 1.0));
    let w = w0 * (1.0 + w_gain * (r - 1.0));
    [l, w, h]
}

/// `want`, or the road's direction (the ego car's, or its reverse) when
/// it is close: traffic mostly drives along the road, and small sideways
/// drift in the placement should not read as steering.
fn along_road(want: f64, road: f64) -> f64 {
    let pi = std::f64::consts::PI;
    let diff = |a: f64, b: f64| (a - b + pi).rem_euclid(std::f64::consts::TAU) - pi;
    if diff(want, road).abs() < ROAD_SNAP {
        road
    } else if diff(want, road + pi).abs() < ROAD_SNAP {
        road + pi
    } else {
        want
    }
}

/// Pulls a vehicle driving our way toward the middle of its lane of our
/// road: monocular placement is a metre or two off across the road, which
/// reads as cars straddling lanes and weaving. Lanes are `LANE_M` wide
/// and centred on our own path (the car keeps to the middle of its lane).
/// The pull is smooth and gives way between lanes, so a lane change still
/// shows, quicker and cleaner. Tracks that turn, drive the other way,
/// stand still or leave the path are left as measured. Headings then
/// follow the lane, turned by the sideways motion that remains.
fn settle_in_lane(points: &mut [TrackPoint], frame: &PathFrame) {
    let fastest = points
        .windows(2)
        .map(|w| {
            let dt = (w[1].t_s - w[0].t_s).max(1e-3);
            (w[1].east - w[0].east).hypot(w[1].north - w[0].north) / dt
        })
        .fold(0.0, f64::max);
    if fastest < STILL_MAX_MPS || points.len() < 2 {
        return;
    }
    let mut at = Vec::with_capacity(points.len());
    for p in points.iter() {
        let Some(l) = frame.locate(p.t_s, p.east, p.north) else {
            return;
        };
        at.push(l);
    }
    let pi = std::f64::consts::PI;
    let wrap = |a: f64| (a + pi).rem_euclid(std::f64::consts::TAU) - pi;
    let mut offs: Vec<f64> = points
        .iter()
        .zip(&at)
        .map(|(p, l)| wrap(p.heading - l.heading).abs())
        .collect();
    offs.sort_by(f64::total_cmp);
    if offs[offs.len() / 2] > LANE_HEADING {
        return;
    }
    let n = points.len();
    let lefts: Vec<f64> = (0..n)
        .map(|i| {
            let (a, b) = (
                i.saturating_sub(LANE_SPEED_SPAN),
                (i + LANE_SPEED_SPAN).min(n - 1),
            );
            let dt = (points[b].t_s - points[a].t_s).max(1e-3);
            let sideways = ((at[b].left - at[a].left) / dt).abs();
            let pull = (1.0 - (sideways - LANE_SLOW_MPS) / (LANE_FAST_MPS - LANE_SLOW_MPS))
                .clamp(0.0, 1.0);
            let x = at[i].left;
            x + pull * (lane_pull(lane_pull(x)) - x)
        })
        .collect();
    // Moved sideways by the pull alone: placing the point again from its
    // path coordinates would also shift it where the path bends (a point
    // off a corner of the path does not map back onto itself).
    for (p, (l, left)) in points.iter_mut().zip(at.iter().zip(&lefts)) {
        let (sh, ch) = l.heading.sin_cos();
        let d = left - l.left;
        p.east -= d * ch;
        p.north += d * sh;
    }
    // Along the lane, turned by the sideways motion that is left (left is
    // anticlockwise; headings run clockwise).
    for i in 0..n {
        let (a, b) = (i.saturating_sub(1), (i + 1).min(n - 1));
        let dt = (points[b].t_s - points[a].t_s).max(1e-3);
        let ds = (at[b].s - at[a].s) / dt;
        let dl = (lefts[b] - lefts[a]) / dt;
        let turn = if ds > MOVING_MPS {
            (dl / ds).atan().clamp(-LANE_YAW_MAX, LANE_YAW_MAX)
        } else {
            0.0
        };
        points[i].heading = at[i].heading - turn;
    }
}

/// Whether a vehicle track mostly moves at a slant to our road at speed.
/// Traffic drives along the road or, at junctions, straight across it; a
/// car sweeping diagonally across the scene is a distant box whose range
/// keeps changing, not a car.
fn sweeps(points: &[TrackPoint], frame: &PathFrame) -> bool {
    let (mut slant, mut moving) = (0usize, 0usize);
    for w in points.windows(2) {
        let dt = (w[1].t_s - w[0].t_s).max(1e-3);
        let (ve, vn) = ((w[1].east - w[0].east) / dt, (w[1].north - w[0].north) / dt);
        if ve.hypot(vn) < SWEEP_MIN_MPS {
            continue;
        }
        let Some(l) = frame.locate(w[0].t_s, w[0].east, w[0].north) else {
            continue;
        };
        moving += 1;
        // Angle to the road's line, 0 to 90 degrees.
        let a = (ve.atan2(vn) - l.heading).sin().abs().asin();
        if (SWEEP_FROM..=SWEEP_TO).contains(&a) {
            slant += 1;
        }
    }
    moving > 0 && slant * 2 > moving
}

/// Whether a car crosses our road from side to side where we are about to
/// drive, or have just driven, at speed. Nothing does: it is two parked or
/// passing cars, one on either side, followed as one.
fn cuts_across(points: &[TrackPoint], frame: &PathFrame) -> bool {
    let at: Vec<(f64, f64, f64)> = points
        .iter()
        .filter_map(|p| {
            let l = frame.locate(p.t_s, p.east, p.north)?;
            Some((p.t_s, l.left, l.s))
        })
        .collect();
    at.windows(2).any(|w| {
        let (a, b) = (w[0], w[1]);
        if a.1 * b.1 > 0.0 {
            return false;
        }
        // Off the road on one side within a moment, and on the other.
        let side = |sign: f64| {
            at.iter()
                .any(|q| (q.0 - a.0).abs() < CROSS_S && q.1 * sign > CROSS_M)
        };
        let ours = frame.s_of(a.0);
        let speed = (frame.s_of(a.0 + 0.5) - frame.s_of(a.0 - 0.5)).max(0.0);
        let ahead = a.2 - ours;
        speed > 5.0 && side(1.0) && side(-1.0) && (-speed..3.0 * speed).contains(&ahead)
    })
}

/// Cuts out the moments a car comes towards us in our lane, to its right,
/// or in a lane on its left that others drive our way in: traffic keeps to
/// its own side. What comes there is a box far off whose range is wrong, a
/// car seen through the gap between two others, or two cars taken for one.
fn wrong_way(tracks: &mut Vec<ObjectTrack>, frame: &PathFrame) {
    // Each point's time, distance ahead of us, left offset, speed our way.
    let seen: Vec<Vec<Option<[f64; 4]>>> = tracks
        .iter()
        .map(|t| {
            let p = &t.points;
            let car = t.class.family() == Class::Car.family();
            (0..p.len())
                .map(|i| {
                    let q = &p[i];
                    let l = frame.locate(q.t_s, q.east, q.north).filter(|_| car)?;
                    let (a, b) = (&p[i.saturating_sub(2)], &p[(i + 2).min(p.len() - 1)]);
                    let dt = (b.t_s - a.t_s).max(1e-3);
                    let (sin, cos) = l.heading.sin_cos();
                    let along = ((b.east - a.east) * sin + (b.north - a.north) * cos) / dt;
                    Some([q.t_s, l.s - frame.s_of(q.t_s), l.left, along])
                })
                .collect()
        })
        .collect();
    let mut with_us: Vec<(f64, f64)> = seen
        .iter()
        .flatten()
        .flatten()
        .filter(|q| q[3] > COMING_AT_MPS && q[1].abs() < 60.0 && OUR_LANES_M.contains(&q[2]))
        .map(|q| (q[0], q[2]))
        .collect();
    with_us.sort_by(|a, b| a.0.total_cmp(&b.0));
    let left_to = |t: f64| {
        let lo = with_us.partition_point(|q| q.0 < t - OUR_LANES_S);
        let hi = with_us.partition_point(|q| q.0 < t + OUR_LANES_S);
        let mut v: Vec<f64> = with_us[lo..hi].iter().map(|q| q.1).collect();
        v.sort_by(f64::total_cmp);
        // A second of it: not a stray point.
        let far = v.len().checked_sub(10).map_or(0.0, |i| v[i] + 1.6);
        far.max(OUR_SIDE_M.1)
    };
    for (t, at) in tracks.iter_mut().zip(&seen) {
        let mut at = at.iter();
        t.points.retain(|_| {
            at.next()
                .copied()
                .flatten()
                .is_none_or(|[time, _, left, along]| {
                    !(along < -COMING_AT_MPS && left > OUR_SIDE_M.0 && left < left_to(time))
                })
        });
    }
    tracks.retain(|t| t.points.len() >= MIN_HITS);
}

/// A smooth pull of a left offset toward the nearest lane middle within
/// `LANE_MAX` lanes of ours: x - A W/2π sin(2πx/W). It keeps order (no
/// two cars swap sides) and is the identity between lanes' edges beyond.
fn lane_pull(x: f64) -> f64 {
    let w = LANE_M;
    if x.abs() > (LANE_MAX + 0.5) * w {
        return x;
    }
    let k = std::f64::consts::TAU / w;
    x - LANE_PULL * (k * x).sin() / k
}

/// Rauch-Tung-Striebel smoothing of a filtered track.
fn rts(steps: &[Step]) -> Vec<[f64; 4]> {
    let n = steps.len();
    let mut xs = vec![[0.0; 4]; n];
    xs[n - 1] = steps[n - 1].xf;
    for k in (0..n - 1).rev() {
        let (a, b) = (&steps[k], &steps[k + 1]);
        let f = transition(b.t - a.t);
        let Some(inv) = invert(&b.pp) else {
            xs[k] = a.xf;
            continue;
        };
        let c = mul(&mul(&a.pf, &transpose(&f)), &inv);
        let d = sub_v(&xs[k + 1], &b.xp);
        xs[k] = add_v(&a.xf, &mul_v(&c, &d));
    }
    xs
}

/// Points at `OUT_HZ` from the first to the last measurement, interpolated
/// between smoothed states with their velocities (cubic Hermite), with
/// headings from motion.
fn resample(steps: &[Step], xs: &[[f64; 4]], ego: &Track) -> Vec<TrackPoint> {
    let (t0, t1) = (steps[0].t, steps[steps.len() - 1].t);
    let n = ((t1 - t0) * OUT_HZ).floor() as usize + 1;
    let mut raw: Vec<(f64, f64, f64, f64, f64)> = Vec::with_capacity(n + 1);
    let mut j = 0;
    for i in 0..=n {
        let t = (t0 + i as f64 / OUT_HZ).min(t1);
        if i == n && raw.last().is_some_and(|r| r.0 >= t1 - 1e-6) {
            break;
        }
        while j + 1 < steps.len() && steps[j + 1].t <= t {
            j += 1;
        }
        let k = (j + 1).min(steps.len() - 1);
        let (a, b) = (&xs[j], &xs[k]);
        let h = steps[k].t - steps[j].t;
        let s = if h > 1e-6 {
            ((t - steps[j].t) / h).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let (h00, h10, h01, h11) = (
            2.0 * s * s * s - 3.0 * s * s + 1.0,
            s * s * s - 2.0 * s * s + s,
            -2.0 * s * s * s + 3.0 * s * s,
            s * s * s - s * s,
        );
        let e = h00 * a[0] + h10 * h * a[2] + h01 * b[0] + h11 * h * b[2];
        let nn = h00 * a[1] + h10 * h * a[3] + h01 * b[1] + h11 * h * b[3];
        let ve = a[2] + (b[2] - a[2]) * s;
        let vn = a[3] + (b[3] - a[3]) * s;
        raw.push((t, e, nn, ve, vn));
    }
    // Parked or stopped throughout: one place, no drift.
    let fastest = raw.iter().map(|r| r.3.hypot(r.4)).fold(0.0, f64::max);
    let net = {
        let (a, b) = (raw[0], raw[raw.len() - 1]);
        (b.1 - a.1).hypot(b.2 - a.2) / (b.0 - a.0).max(0.1)
    };
    if fastest < STILL_MAX_MPS && net < STILL_NET_MPS {
        let mid = |k: usize| {
            let mut v: Vec<f64> = raw.iter().map(|r| if k == 0 { r.1 } else { r.2 }).collect();
            v.sort_by(f64::total_cmp);
            v[v.len() / 2]
        };
        let (e, n) = (mid(0), mid(1));
        let heading = ego.at(raw[raw.len() / 2].0).heading;
        return raw
            .iter()
            .map(|r| TrackPoint {
                t_s: r.0,
                east: e,
                north: n,
                heading,
            })
            .collect();
    }
    // Headings: from motion when moving; held otherwise, and before the
    // first motion, the first moving heading (or the road's). Turned no
    // faster than a car can.
    let first_moving = raw
        .iter()
        .find(|r| r.3.hypot(r.4) > MOVING_MPS)
        .map(|r| along_road(r.3.atan2(r.4), ego.at(r.0).heading));
    let mut held = first_moving.unwrap_or_else(|| ego.at(raw[0].0).heading);
    let mut last_t = raw[0].0;
    raw.iter()
        .map(|&(t, e, n, ve, vn)| {
            if ve.hypot(vn) > MOVING_MPS {
                let want = along_road(ve.atan2(vn), ego.at(t).heading);
                let turn = (want - held + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
                    - std::f64::consts::PI;
                let max = MAX_YAW_RATE * (t - last_t);
                held += turn.clamp(-max, max);
            }
            last_t = t;
            TrackPoint {
                t_s: t,
                east: e,
                north: n,
                heading: held,
            }
        })
        .collect()
}

/// Drops the shorter of two same-family tracks that follow each other
/// closely for most of their shared time (one object tracked twice).
fn dedupe(mut tracks: Vec<ObjectTrack>) -> Vec<ObjectTrack> {
    tracks.sort_by_key(|t| std::cmp::Reverse(t.points.len()));
    let mut keep: Vec<ObjectTrack> = Vec::new();
    for t in tracks {
        let dup = keep.iter().any(|k| {
            if k.class.family() != t.class.family() {
                return false;
            }
            let mut d: Vec<f64> = Vec::new();
            for p in &t.points {
                let i = k.points.partition_point(|q| q.t_s < p.t_s - 0.051);
                if let Some(q) = k.points.get(i).filter(|q| (q.t_s - p.t_s).abs() < 0.051) {
                    d.push((q.east - p.east).hypot(q.north - p.north));
                }
            }
            if d.len() * 2 < t.points.len() {
                return false;
            }
            d.sort_by(f64::total_cmp);
            d[d.len() / 2] < 2.5
        });
        if !dup {
            keep.push(t);
        }
    }
    keep.sort_by_key(|t| t.id);
    keep
}

/// How one camera's measurements sit against the smoothed tracks, in the
/// ego frame: along the car (forward) and across it (left).
#[derive(Debug, Clone, Default)]
pub struct Residuals {
    pub n: usize,
    pub fwd: Vec<f64>,
    pub left: Vec<f64>,
    /// Measured range over the smoothed path's range, from the camera.
    pub ratio: Vec<f64>,
    /// Measured bearing minus the smoothed path's, radians, positive to
    /// the left (counter-clockwise seen from above).
    pub bearing: Vec<f64>,
}

impl Residuals {
    fn add(&mut self, ego: &Track, t: f64, z: [f64; 2], x: &[f64; 4]) {
        let pose = ego.at(t);
        let (sh, ch) = pose.heading.sin_cos();
        let (de, dn) = (z[0] - x[0], z[1] - x[1]);
        self.n += 1;
        self.fwd.push(de * sh + dn * ch);
        self.left.push(-de * ch + dn * sh);
    }

    /// Median range ratio and how many boxes it is from.
    pub fn range_ratio(&self) -> (f64, usize) {
        let mut r = self.ratio.clone();
        if r.is_empty() {
            return (1.0, 0);
        }
        r.sort_by(f64::total_cmp);
        (r[r.len() / 2], r.len())
    }

    /// Median bearing error (radians, positive left) and how many boxes it
    /// is from.
    pub fn bearing_error(&self) -> (f64, usize) {
        let mut b = self.bearing.clone();
        if b.is_empty() {
            return (0.0, 0);
        }
        b.sort_by(f64::total_cmp);
        (b[b.len() / 2], b.len())
    }

    /// Median and 90th percentile of the distance, metres.
    pub fn spread(&self) -> (f64, f64) {
        let mut d: Vec<f64> = self
            .fwd
            .iter()
            .zip(&self.left)
            .map(|(a, b)| a.hypot(*b))
            .collect();
        if d.is_empty() {
            return (0.0, 0.0);
        }
        d.sort_by(f64::total_cmp);
        (d[d.len() / 2], d[d.len() * 9 / 10])
    }
}

fn update(xp: &[f64; 4], pp: &M4, m: &Meas) -> ([f64; 4], M4) {
    // S = H P H' + R, K = P H' S^-1, with H picking the position.
    let s = [
        [pp[0][0] + m.cov[0][0], pp[0][1] + m.cov[0][1]],
        [pp[1][0] + m.cov[1][0], pp[1][1] + m.cov[1][1]],
    ];
    let det = s[0][0] * s[1][1] - s[0][1] * s[1][0];
    if det.abs() < 1e-12 {
        return (*xp, *pp);
    }
    let si = [
        [s[1][1] / det, -s[0][1] / det],
        [-s[1][0] / det, s[0][0] / det],
    ];
    let mut k = [[0.0; 2]; 4];
    for (i, row) in k.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = pp[i][0] * si[0][j] + pp[i][1] * si[1][j];
        }
    }
    let y = [m.east - xp[0], m.north - xp[1]];
    let mut x = *xp;
    for i in 0..4 {
        x[i] += k[i][0] * y[0] + k[i][1] * y[1];
    }
    // P = (I - K H) P
    let mut p = *pp;
    for i in 0..4 {
        for j in 0..4 {
            p[i][j] -= k[i][0] * pp[0][j] + k[i][1] * pp[1][j];
        }
    }
    // Keep it symmetric.
    for i in 0..4 {
        for j in 0..i {
            let a = 0.5 * (p[i][j] + p[j][i]);
            p[i][j] = a;
            p[j][i] = a;
        }
    }
    (x, p)
}

fn transition(dt: f64) -> M4 {
    [
        [1.0, 0.0, dt, 0.0],
        [0.0, 1.0, 0.0, dt],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// White-acceleration process noise over `dt`, `accel` (along, across)
/// the road heading `road` (radians clockwise from north).
fn noise(dt: f64, accel: (f64, f64), road: f64) -> M4 {
    // Acceleration covariance in (east, north): along is (sin, cos),
    // across is (cos, -sin).
    let (s, c) = road.sin_cos();
    let (qa, qc) = (accel.0 * accel.0, accel.1 * accel.1);
    let q = [
        [qa * s * s + qc * c * c, (qa - qc) * s * c],
        [(qa - qc) * s * c, qa * c * c + qc * s * s],
    ];
    let (a, b, d) = (dt.powi(4) / 4.0, dt.powi(3) / 2.0, dt * dt);
    let mut o = [[0.0; 4]; 4];
    for i in 0..2 {
        for j in 0..2 {
            o[i][j] = a * q[i][j];
            o[i][j + 2] = b * q[i][j];
            o[i + 2][j] = b * q[i][j];
            o[i + 2][j + 2] = d * q[i][j];
        }
    }
    o
}

fn mul(a: &M4, b: &M4) -> M4 {
    let mut o = [[0.0; 4]; 4];
    for (i, row) in o.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = (0..4).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    o
}

fn add(a: &M4, b: &M4) -> M4 {
    let mut o = *a;
    for i in 0..4 {
        for j in 0..4 {
            o[i][j] += b[i][j];
        }
    }
    o
}

fn transpose(a: &M4) -> M4 {
    let mut o = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            o[i][j] = a[j][i];
        }
    }
    o
}

fn mul_v(a: &M4, v: &[f64; 4]) -> [f64; 4] {
    let mut o = [0.0; 4];
    for (i, x) in o.iter_mut().enumerate() {
        *x = (0..4).map(|k| a[i][k] * v[k]).sum();
    }
    o
}

fn add_v(a: &[f64; 4], b: &[f64; 4]) -> [f64; 4] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2], a[3] + b[3]]
}

fn sub_v(a: &[f64; 4], b: &[f64; 4]) -> [f64; 4] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2], a[3] - b[3]]
}

/// Gauss-Jordan inverse with partial pivoting.
fn invert(a: &M4) -> Option<M4> {
    let mut m = *a;
    let mut inv = [[0.0; 4]; 4];
    for (i, row) in inv.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for c in 0..4 {
        let piv = (c..4).max_by(|&x, &y| m[x][c].abs().total_cmp(&m[y][c].abs()))?;
        if m[piv][c].abs() < 1e-12 {
            return None;
        }
        m.swap(c, piv);
        inv.swap(c, piv);
        let d = m[c][c];
        for j in 0..4 {
            m[c][j] /= d;
            inv[c][j] /= d;
        }
        for r in 0..4 {
            if r != c {
                let f = m[r][c];
                for j in 0..4 {
                    m[r][j] -= f * m[c][j];
                    inv[r][j] -= f * inv[c][j];
                }
            }
        }
    }
    Some(inv)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn meas(t: f64, e: f64, n: f64) -> Meas {
        Meas {
            t,
            cam: 0,
            class: Class::Car,
            score: 0.9,
            east: e,
            north: n,
            cov: [[0.25, 0.0], [0.0, 4.0]],
            from: [0.0, 0.0],
            trusted: true,
            height: None,
            elev: None,
            cue: None,
        }
    }

    /// Us, far from everything, heading north.
    fn away(t: f64) -> Pose {
        Pose {
            t_s: t,
            east: 500.0,
            north: 0.0,
            heading: 0.0,
        }
    }

    #[test]
    fn inverse_round_trips() {
        let a = add(&noise(0.3, (3.0, 0.7), 0.4), &transition(0.3));
        let i = invert(&a).unwrap();
        let p = mul(&a, &i);
        for (r, row) in p.iter().enumerate() {
            for (c, v) in row.iter().enumerate() {
                let want = if r == c { 1.0 } else { 0.0 };
                assert!((v - want).abs() < 1e-9, "{p:?}");
            }
        }
    }

    #[test]
    fn follows_an_oncoming_car_through_noise() {
        // A car driving south at 15 m/s, noisy along north by about 2 m.
        let mut tr = Tracker::default();
        let wobble = [1.5, -2.0, 0.5, 2.2, -1.0, -1.8, 2.0, 0.0];
        for k in 0..40 {
            let t = k as f64 * 0.2;
            let n = 100.0 - 15.0 * t + wobble[k % wobble.len()];
            tr.frame(&away(t), &[meas(t, 3.0, n)]);
        }
        let ego = Track::default();
        let (tracks, _) = tr.finish(&ego, 1);
        assert_eq!(tracks.len(), 1);
        let p = &tracks[0].points;
        // Smoothed: close to the true line, heading south.
        let mid = &p[p.len() / 2];
        assert!(
            (mid.north - (100.0 - 15.0 * mid.t_s)).abs() < 1.0,
            "{mid:?}"
        );
        assert!((mid.heading.abs() - std::f64::consts::PI).abs() < 0.2);
    }

    #[test]
    fn an_oncoming_car_needs_less_time() {
        let seen = |speed: f64| {
            let mut tr = Tracker::default();
            for k in 0..7 {
                let t = k as f64 * 0.16;
                tr.frame(&away(t), &[meas(t, 3.0, 100.0 + speed * t)]);
            }
            tr.finish(&Track::default(), 1).0.len()
        };
        assert_eq!(seen(-20.0), 1);
        assert_eq!(seen(0.0), 0);
    }

    #[test]
    fn a_fast_queue_coming_by_is_not_mixed_up() {
        // Two lanes of it, seen only while they pass our side.
        let mut tr = Tracker::default();
        let poses: Vec<Pose> = (0..60)
            .map(|k| Pose {
                t_s: f64::from(k) * 0.2,
                ..Pose::default()
            })
            .collect();
        for pose in &poses {
            let cars: Vec<Meas> = (0..20)
                .map(|i| {
                    let i = f64::from(i);
                    let n = 40.0 + 9.0 * i - 25.0 * pose.t_s;
                    meas(pose.t_s, -20.0 - 3.0 * (i % 2.0), n)
                })
                .filter(|m| m.north.abs() < 11.0)
                .collect();
            tr.frame(pose, &cars);
        }
        let (tracks, _) = tr.finish(
            &Track {
                poses,
                ..Track::default()
            },
            1,
        );
        let fits = tracks.iter().filter(|t| {
            let (a, b) = (t.points[0], t.points[t.points.len() - 1]);
            let speed = (b.north - a.north) / (b.t_s - a.t_s);
            (-27.0..-23.0).contains(&speed)
        });
        assert!(fits.count() >= 18, "{tracks:?}");
    }

    #[test]
    fn a_car_seen_from_behind_shows_its_height() {
        // 1.75 m tall, 20 to 39 m ahead, driving away from us.
        let (mut steps, mut points) = (Vec::new(), Vec::new());
        let mut tr = Tracker::default();
        for k in 0..20 {
            let (t, d) = (f64::from(k) * 0.2, 20.0 + f64::from(k));
            let (wide, near) = outline(d, 0.0).unwrap();
            let mut m = meas(t, 0.0, d);
            m.cue = Some(Cue {
                ground: None,
                span: Some(1.75 / near),
                wide: Some(wide),
                push: 2.3,
                across: 1.0,
            });
            tr.frame(&away(t), &[m]);
            points.push(TrackPoint {
                t_s: t,
                east: 0.0,
                north: d,
                heading: 0.0,
            });
        }
        for o in tr.done.into_iter().chain(tr.open) {
            steps.extend(o.steps);
        }
        let h = car_height(&steps, &points).unwrap();
        assert!((1.68..1.78).contains(&h), "{h}");
        assert!(car_height(&steps[..HEIGHT_BOXES - 1], &points).is_none());
    }

    #[test]
    fn size_from_height_clamps_and_scales_sensibly() {
        let [l, w, h] = size_from_height(Class::Car, 1.8);
        assert!((h - 1.8).abs() < 1e-5);
        assert!(l > 4.9 && l < 5.3, "SUV length {l}");
        assert!(w > 1.9 && w < 2.05, "SUV width {w}");

        // Extreme heights clamp to sane class bounds.
        assert!((size_from_height(Class::Car, 0.5)[2] - 1.2).abs() < 1e-5);
        assert!((size_from_height(Class::Car, 5.0)[2] - 2.25).abs() < 1e-5);
        assert!((size_from_height(Class::Truck, 9.0)[2] - 4.2).abs() < 1e-5);
    }

    #[test]
    fn track_populates_size_from_median_height() {
        let mut tr = Tracker::default();
        for (k, h) in [1.75, 1.82, 1.79, 2.4, 1.80, 1.81, 1.78, 1.80]
            .into_iter()
            .enumerate()
        {
            let t = k as f64 * 0.25;
            let mut m = meas(t, 3.0, 20.0);
            m.height = Some(h);
            tr.frame(&away(t), &[m]);
        }
        let ego = Track::default();
        let (tracks, _) = tr.finish(&ego, 1);
        assert_eq!(tracks.len(), 1);
        let [l, w, h] = tracks[0].size.expect("size should be populated");
        assert!((h - 1.80).abs() < 1e-5, "median height {h}");
        assert!(l > 5.0 && w > 1.9);
    }

    #[test]
    fn hand_off_between_cameras_is_one_track() {
        // A car driving north at 20 m/s, seen by camera 0, then by camera
        // 1, which places it 3 m further along (its range is off): the
        // gate splits it, stitching joins it again.
        let mut tr = Tracker::default();
        for k in 0..30 {
            let t = k as f64 * 0.2;
            let (cam, bias) = if k < 15 { (0, 0.0) } else { (1, 3.0) };
            let mut m = meas(t, 3.0, 20.0 * t + bias);
            m.cam = cam;
            m.cov = [[0.04, 0.0], [0.0, 0.04]];
            tr.frame(&away(t), &[m]);
        }
        let (tracks, _) = tr.finish(&Track::default(), 2);
        assert_eq!(
            tracks.len(),
            1,
            "{:?}",
            tracks.iter().map(|t| t.id).collect::<Vec<_>>()
        );
    }

    #[test]
    fn two_cars_seen_at_once_stay_two() {
        // Two cars 5 m apart in one lane, both in every frame of one camera.
        let mut tr = Tracker::default();
        for k in 0..30 {
            let t = k as f64 * 0.2;
            let a = meas(t, 3.0, 20.0 * t);
            let b = meas(t, 3.0, 20.0 * t + 5.0);
            tr.frame(&away(t), &[a, b]);
        }
        let (tracks, _) = tr.finish(&Track::default(), 1);
        assert_eq!(tracks.len(), 2);
    }

    #[test]
    fn lane_pull_keeps_order_and_centres() {
        let mut prev = f64::NEG_INFINITY;
        for i in -200..=200 {
            let x = i as f64 * 0.1;
            let y = lane_pull(x);
            assert!(y >= prev, "not monotone at {x}");
            prev = y;
        }
        // Middles stay, a metre off pulls in, the edge between stays.
        assert!((lane_pull(LANE_M) - LANE_M).abs() < 1e-9);
        assert!(lane_pull(lane_pull(1.0)).abs() < 0.3);
        assert!((lane_pull(LANE_M / 2.0) - LANE_M / 2.0).abs() < 1e-9);
        // Far beyond the lanes pulled: untouched.
        assert_eq!(lane_pull(20.0), 20.0);
    }

    /// A straight path due north at 20 m/s, and a track along it for 4 s
    /// whose left offset at time `t` is `left(t)`.
    fn settled(left: impl Fn(f64) -> f64) -> Vec<TrackPoint> {
        use tdash_core::track::Pose;
        let poses: Vec<Pose> = (0..=100)
            .map(|k| Pose {
                t_s: k as f64 * 0.1,
                east: 0.0,
                north: k as f64 * 2.0,
                heading: 0.0,
            })
            .collect();
        let frame = PathFrame::new(&Track { poses, gps: false });
        let mut points: Vec<TrackPoint> = (0..=40)
            .map(|k| {
                let t = k as f64 * 0.1;
                TrackPoint {
                    t_s: t,
                    east: -left(t),
                    north: 30.0 + 20.0 * t,
                    heading: 0.0,
                }
            })
            .collect();
        settle_in_lane(&mut points, &frame);
        points
    }

    #[test]
    fn lane_pull_centres_a_car_keeping_its_lane() {
        // 0.8 m off the middle of the next lane to the left.
        let p = settled(|_| LANE_M + 0.8);
        for q in &p {
            assert!((-q.east - LANE_M).abs() < 0.2, "{q:?}");
        }
    }

    #[test]
    fn lane_pull_lets_a_fast_crossing_track_through() {
        // Crossing three lanes at 6 m/s: pulled in full it stood in each
        // lane's middle and leapt 3 m to the next between two points.
        let p = settled(|t| -8.0 + 6.0 * t);
        for w in p.windows(2) {
            let step = (w[1].east - w[0].east).abs();
            assert!((step - 0.6).abs() < 0.05, "sideways step {step}");
        }
    }

    #[test]
    fn old_track_json_loads_without_size() {
        let json = r#"{"id":1,"class":"car","score":0.8,"points":[]}"#;
        let tr: ObjectTrack = serde_json::from_str(json).unwrap();
        assert_eq!(tr.size, None);
        assert_eq!(tr.size_or_default(), Class::Car.size());
    }
}
