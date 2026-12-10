//! The walls along the road, as upright pictures.
//!
//! A barrier laid flat on the ground ([`crate::ground`]) is a dark streak,
//! and at speed the splats do not catch it. But it is a simple thing: a
//! line along our path, about as high all the way. So wherever
//! [`crate::relief`] found something low standing beside the road for a
//! long way, its line is followed and the cameras' frames are laid on it as
//! they are on the road.

use crate::ground::{Cam, bilinear};
use crate::relief::Heights;
use crate::write_png;
use anyhow::Result;
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::Path;
use tdash_calib::{Poses, ba, road::Road, see};
use tdash_core::track::Track;

pub const DIR: &str = "walls";

/// Steps along our path, and to its side: from, step, how many.
const ALONG_M: f64 = 1.0;
const SIDE_M: f64 = 2.5;
const STEP_M: f64 = 0.25;
const SIDES: usize = 44;
/// Walls are at least this high and at most that, metres: above it is a
/// hedge or a house.
const LOW_M: f64 = 0.45;
const HIGH_M: f64 = 1.75;
/// What following the line costs: a step with no wall there, a step along
/// without one at all, beginning or ending, and moving aside.
const MISS: f32 = 1.2;
const BARE: f32 = 2.0;
const NONE: f32 = 0.7;
const TURN: f32 = 8.0;
const ASIDE: f32 = 0.35;
/// A wall is at least this long, with a clean face along this share of it
/// (bushes: two thirds), and no higher than this for the most of it.
const LONG_M: usize = 24;
const SEEN: f64 = 0.78;
const WALL_M: f64 = 1.2;
/// Its line and height are evened out over this far to either side, metres.
const EVEN: usize = 6;

/// A picture's size: columns along the wall (10 cm each), rows up it. Saved
/// with every row several times over, to be square.
const COL_M: f64 = 0.1;
pub const COLS: usize = 256;
const ROWS: usize = 64;
/// Columns between two posts of the line.
const POST: usize = 16;
/// Laid on from this near to this far, metres.
const NEAR_M: f64 = 1.5;
const FAR_M: f64 = 28.0;
/// A wall's top is where its brightness changes by this much, 0-255.
const EDGE: f32 = 6.0;
/// Pixels per metre for full weight.
const SHARP_PPM: f64 = 50.0;

/// A stretch of wall, as long as one picture.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Wall {
    /// Where it stands, [`POST`] columns apart: east, north, how high.
    pub posts: Vec<[f32; 3]>,
    /// Whether it stands to the left of our path.
    pub left: bool,
}

/// One being painted.
pub(crate) struct Canvas {
    pub(crate) wall: Wall,
    acc: Vec<[f32; 4]>,
}

/// A metre of our path.
struct Metre {
    east: f64,
    north: f64,
    fwd: [f64; 2],
}

/// Finds the walls along the path.
pub fn find(heights: &Heights, track: &Track, poses: &Poses, from: f64, end: f64) -> Vec<Wall> {
    let mut runs: Vec<Vec<Metre>> = vec![Vec::new()];
    let last = track.poses.last().map_or(0.0, |p| p.t_s).min(end);
    let mut t = from;
    while t < last {
        let Some(w) = poses.window(t) else {
            runs.push(Vec::new());
            t += 0.5;
            continue;
        };
        let (pos, ax) = ba::ego(&see::base_at(track, t), 0.0, &w.at(t));
        t += 0.02;
        let run = runs.last_mut().expect("one");
        if run
            .last()
            .is_some_and(|m| (m.east - pos[0]).hypot(m.north - pos[1]) < ALONG_M)
        {
            continue;
        }
        let flat = ax[0][0].hypot(ax[1][0]);
        run.push(Metre {
            east: pos[0],
            north: pos[1],
            fwd: [ax[0][0] / flat, ax[1][0] / flat],
        });
    }
    let mut out = Vec::new();
    for run in &runs {
        for left in [true, false] {
            follow(heights, run, left, &mut out);
        }
    }
    out
}

/// A spot beside the path.
fn beside(m: &Metre, d: f64, left: bool) -> (f64, f64) {
    let d = if left { d } else { -d };
    (m.east - m.fwd[1] * d, m.north + m.fwd[0] * d)
}

fn side(k: usize) -> f64 {
    SIDE_M + k as f64 * STEP_M
}

fn follow(heights: &Heights, run: &[Metre], left: bool, out: &mut Vec<Wall>) {
    if run.len() < LONG_M {
        return;
    }
    // Per metre and step aside: how high, if it is a wall's face.
    let up = |m: &Metre, d: f64| {
        let (e, n) = beside(m, d, left);
        heights.seen(e, n)
    };
    let stands = |h: Option<f64>| h.is_some_and(|h| (LOW_M..=HIGH_M).contains(&h));
    let cost: Vec<[f32; SIDES]> = run
        .iter()
        .map(|m| {
            std::array::from_fn(|k| {
                let d = side(k);
                let here = up(m, d);
                if stands(here) {
                    // Its face: what is in front of it does not stand.
                    let before = up(m, d - 0.75);
                    if before.is_none_or(|h| h < LOW_M) {
                        0.0
                    } else {
                        0.6
                    }
                } else if here.is_some_and(|h| h < LOW_M) && !stands(up(m, d + STEP_M)) {
                    BARE
                } else {
                    MISS
                }
            })
        })
        .collect();

    // The cheapest way along: at one of the steps aside, or (the last
    // state) at none.
    const N: usize = SIDES + 1;
    let mut best = [0.0f32; N];
    let mut came: Vec<[usize; N]> = Vec::with_capacity(run.len());
    for c in &cost {
        let mut next = [f32::MAX; N];
        let mut by = [0usize; N];
        for (k, (to, by)) in next.iter_mut().zip(&mut by).enumerate() {
            let mut try_from = |j: usize, price: f32| {
                if best[j] + price < *to {
                    *to = best[j] + price;
                    *by = j;
                }
            };
            if k == SIDES {
                try_from(SIDES, NONE);
                (0..SIDES).for_each(|j| try_from(j, NONE + TURN));
            } else {
                for j in k.saturating_sub(2)..=(k + 2).min(SIDES - 1) {
                    try_from(j, c[k] + ASIDE * (j.abs_diff(k) as f32).powi(2));
                }
                try_from(SIDES, c[k] + TURN);
            }
        }
        best = next;
        came.push(by);
    }
    let mut k = (0..N)
        .min_by(|&a, &b| best[a].total_cmp(&best[b]))
        .unwrap_or(SIDES);
    let mut line = vec![None; run.len()];
    for (s, by) in came.iter().enumerate().rev() {
        line[s] = (k < SIDES).then_some(k);
        k = by[k];
    }

    let mut s = 0;
    while s < run.len() {
        let len = line[s..]
            .iter()
            .position(Option::is_none)
            .unwrap_or(run.len() - s);
        if len == 0 {
            s += 1;
            continue;
        }
        let part: Vec<usize> = line[s..s + len].iter().flatten().copied().collect();
        let here = &run[s..s + len];
        let faces = part
            .iter()
            .zip(&cost[s..s + len])
            .filter(|(k, c)| c[**k] == 0.0)
            .count();
        if len >= LONG_M && faces as f64 >= SEEN * len as f64 {
            let tall: Vec<f64> = here
                .iter()
                .zip(&part)
                .map(|(m, &k)| {
                    [0.0, STEP_M, 2.0 * STEP_M]
                        .iter()
                        .filter_map(|a| up(m, side(k) + a))
                        .filter(|h| (LOW_M..=HIGH_M).contains(h))
                        .fold(f64::NAN, f64::max)
                })
                .collect();
            let mut all: Vec<f64> = tall.iter().copied().filter(|h| h.is_finite()).collect();
            all.sort_by(f64::total_cmp);
            if all.get(all.len() / 2).is_none_or(|&h| h > WALL_M) {
                s += len;
                continue;
            }
            let spots: Vec<[f64; 3]> = (0..len)
                .map(|i| {
                    let near = i.saturating_sub(EVEN)..(i + EVEN + 1).min(len);
                    let d = near.clone().map(|j| side(part[j])).sum::<f64>() / near.len() as f64;
                    let wide = i.saturating_sub(2 * EVEN)..(i + 2 * EVEN + 1).min(len);
                    let mut hs: Vec<f64> = tall[wide]
                        .iter()
                        .copied()
                        .filter(|h| h.is_finite())
                        .collect();
                    hs.sort_by(f64::total_cmp);
                    let h = hs.get(hs.len() / 2).copied().unwrap_or(LOW_M);
                    let (e, n) = beside(&here[i], d, left);
                    [e, n, h]
                })
                .collect();
            cut(&spots, left, out);
        }
        s += len;
    }
}

/// Cuts a line into pictures' lengths.
fn cut(spots: &[[f64; 3]], left: bool, out: &mut Vec<Wall>) {
    let gap = POST as f64 * COL_M;
    let mut posts: Vec<[f32; 3]> = Vec::new();
    let mut to = 0.0;
    let mut gone = 0.0;
    for w in spots.windows(2) {
        let len = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        while to <= gone + len {
            let a = if len > 0.0 { (to - gone) / len } else { 0.0 };
            posts.push(std::array::from_fn(|i| {
                (w[0][i] + (w[1][i] - w[0][i]) * a) as f32
            }));
            to += gap;
        }
        gone += len;
    }
    let each = COLS / POST;
    let mut i = 0;
    while i + 1 < posts.len() {
        let end = (i + each).min(posts.len() - 1);
        out.push(Wall {
            posts: posts[i..=end].to_vec(),
            left,
        });
        i = end;
    }
}

impl Wall {
    /// Where column `c` stands, how high it is there, and which way it runs.
    fn at(&self, c: f64) -> ([f64; 3], [f64; 2]) {
        let x = (c / POST as f64).clamp(0.0, self.posts.len() as f64 - 1.001);
        let (i, a) = (x as usize, x.fract());
        let (p, q) = (
            self.posts[i].map(f64::from),
            self.posts[i + 1].map(f64::from),
        );
        let len = (q[0] - p[0]).hypot(q[1] - p[1]).max(1e-6);
        (
            std::array::from_fn(|k| p[k] + (q[k] - p[k]) * a),
            [(q[0] - p[0]) / len, (q[1] - p[1]) / len],
        )
    }

    /// Columns it really has.
    fn cols(&self) -> usize {
        ((self.posts.len() - 1) * POST).min(COLS)
    }

    /// Every so often along it, this far behind it (before it, if less than
    /// zero): where, and how high it is.
    pub(crate) fn spots(&self, back: f64) -> impl Iterator<Item = [f64; 3]> + '_ {
        let back = if self.left { back } else { -back };
        (0..self.cols()).step_by(2).map(move |c| {
            let (p, run) = self.at(c as f64);
            [p[0] - run[1] * back, p[1] + run[0] * back, p[2]]
        })
    }
}

impl Canvas {
    pub(crate) fn new(wall: Wall) -> Canvas {
        Canvas {
            acc: vec![[0.0; 4]; COLS * ROWS],
            wall,
        }
    }

    /// Lays a frame on it.
    pub(crate) fn lay(&mut self, cam: &Cam, rgb: &[u8], mask: &[bool], road: Option<&Road>) {
        let (Some((eye, _)), Some(road)) = (&cam.view, road) else {
            return;
        };
        let mid = self.wall.posts[self.wall.posts.len() / 2].map(f64::from);
        if (mid[0] - eye[0]).hypot(mid[1] - eye[1]) > FAR_M + COLS as f64 * COL_M {
            return;
        }
        let (w, h) = (cam.w as usize, cam.h as usize);
        for c in 0..self.wall.cols() {
            let (p, run) = self.wall.at(c as f64 + 0.5);
            let (de, dn) = (p[0] - eye[0], p[1] - eye[1]);
            let dist = de.hypot(dn);
            if !(NEAR_M..FAR_M).contains(&dist) {
                continue;
            }
            // Square on it counts most: how far it is off to the side.
            let off = (de * run[1] - dn * run[0]).abs() / dist;
            let ppm = cam.focal / dist * off.max(0.02);
            let base = road.height(p[0], p[1]);
            for r in 0..ROWS {
                let up = p[2] * (1.0 - (r as f64 + 0.5) / ROWS as f64);
                let Some((u, v)) = cam.seen(p[0], p[1], base + up) else {
                    continue;
                };
                let (ui, vi) = (u as usize, v as usize);
                if mask[vi * w + ui] || mask[(vi + 1).min(h - 1) * w + ui] {
                    continue;
                }
                let weight =
                    (ppm.min(SHARP_PPM) / SHARP_PPM).powi(2) as f32 * cam.border(u, v) * cam.trust;
                if weight < 1e-6 {
                    continue;
                }
                let c3 = bilinear(rgb, w, u, v);
                let cell = &mut self.acc[r * COLS + c];
                for k in 0..3 {
                    cell[k] += (c3[k] * cam.gain[k]).min(255.0) * weight;
                }
                cell[3] += weight;
            }
        }
    }

    /// Which share of its height, from the top, shows what is behind it:
    /// above the sharpest edge all along the wall.
    fn over(&self) -> Option<f64> {
        let cols = self.wall.cols();
        let row = |r: usize, c: usize| {
            let cell = self.acc[r * COLS + c];
            (cell[3] > 0.0).then(|| (cell[0] + cell[1] + cell[2]) / (3.0 * cell[3]))
        };
        let step = |r: usize| {
            let (mut sum, mut n) = (0.0f32, 0);
            for c in 0..cols {
                if let (Some(a), Some(b)) = (row(r - 2, c), row(r + 1, c)) {
                    sum += a - b;
                    n += 1;
                }
            }
            if n * 2 > cols {
                (sum / n as f32).abs()
            } else {
                0.0
            }
        };
        (2..ROWS * 9 / 20)
            .map(|r| (r, step(r)))
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .filter(|s| s.1 > EDGE)
            .map(|(r, _)| (r as f64 + 1.0) / ROWS as f64)
    }

    /// Its picture without those shares of its height at either end, if it
    /// was seen at all.
    fn picture(&self, over: [f64; 2]) -> Option<Vec<u8>> {
        let cols = self.wall.cols();
        // The nearest column seen stands in for one that was not.
        let seen: Vec<usize> = (0..cols)
            .filter(|c| {
                (0..ROWS)
                    .filter(|r| self.acc[r * COLS + c][3] > 0.0)
                    .count()
                    > ROWS / 2
            })
            .collect();
        if seen.len() * 4 < cols {
            return None;
        }
        let mut out = vec![255u8; COLS * COLS * 4];
        for c in 0..COLS {
            let from = *seen.iter().min_by_key(|s| s.abs_diff(c))?;
            let column: Vec<[f32; 4]> = (0..ROWS).map(|r| self.acc[r * COLS + from]).collect();
            let a = (c as f64 / cols as f64).min(1.0);
            let top = over[0] + (over[1] - over[0]) * a;
            for y in 0..COLS {
                let r = (top + (1.0 - top) * y as f64 / COLS as f64) * ROWS as f64;
                let cell = (0..ROWS)
                    .filter(|&q| column[q][3] > 0.0)
                    .min_by_key(|q| q.abs_diff(r as usize))
                    .map(|q| column[q])?;
                for k in 0..3 {
                    out[(y * COLS + c) * 4 + k] = (cell[k] / cell[3]).round() as u8;
                }
            }
        }
        Some(out)
    }
}

/// Writes the pictures, `<n>.png`, and returns the walls they are of.
pub(crate) fn write(all: &[Canvas], dir: &Path) -> Result<Vec<Wall>> {
    fs::create_dir_all(dir)?;
    // How much of each to cut off the top: what most of those around it
    // say.
    let next_to = |i: usize, j: usize| {
        let (a, b) = (i.min(j), i.max(j));
        (a..b).all(|k| all[k].wall.posts.last() == all[k + 1].wall.posts.first())
    };
    let edges: Vec<Option<f64>> = all.iter().map(Canvas::over).collect();
    let over: Vec<f64> = (0..all.len())
        .map(|i| {
            let mut near: Vec<f64> = (i.saturating_sub(4)..(i + 5).min(all.len()))
                .filter(|&j| next_to(i, j))
                .filter_map(|j| edges[j])
                .collect();
            near.sort_by(f64::total_cmp);
            near.get(near.len() / 2).copied().unwrap_or(0.0)
        })
        .collect();
    let mut out = Vec::new();
    for (i, c) in all.iter().enumerate() {
        let end = |j: Option<usize>| match j.filter(|&j| j < all.len() && next_to(i, j)) {
            Some(j) => (over[i] + over[j]) / 2.0,
            None => over[i],
        };
        let ends = [end(i.checked_sub(1)), end(Some(i + 1))];
        let Some(rgba) = c.picture(ends) else {
            continue;
        };
        let side = COLS as u32;
        let path = dir.join(format!("{}.png", out.len()));
        write_png(&path, side, side, png::ColorType::Rgba, &rgba)?;
        let mut wall = c.wall.clone();
        let last = wall.posts.len() as f64 - 1.0;
        for (k, p) in wall.posts.iter_mut().enumerate() {
            let top = ends[0] + (ends[1] - ends[0]) * k as f64 / last;
            p[2] *= (1.0 - top) as f32;
        }
        out.push(wall);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::relief::Relief;
    use tdash_calib::PoseWindow;
    use tdash_core::track::Pose;

    #[test]
    fn a_barrier_is_followed() {
        // We drive 60 m north; a barrier 0.9 m high stands 6 m to the right
        // between 10 and 50 m, with a hole, and a lone post to the left.
        let track = Track {
            poses: (0..=620)
                .map(|i| Pose {
                    t_s: f64::from(i) * 0.01,
                    east: 0.0,
                    north: f64::from(i) * 0.1,
                    heading: 0.0,
                })
                .collect(),
            gps: false,
        };
        let poses = Poses {
            windows: vec![PoseWindow {
                from: 0.0,
                secs: 6.0,
                step: 0.1,
                knots: vec![[0.0; 6]; 70],
                points: Vec::new(),
                clocks: Default::default(),
            }],
        };
        let mut cells = Vec::new();
        for j in 0..130 {
            for i in -20..20 {
                let wall = i == 12 && (20..100).contains(&j) && !(50..54).contains(&j);
                let post = i == -10 && (60..62).contains(&j);
                cells.push([i, j, if wall || post { 9 } else { 0 }]);
            }
        }
        // A wall is two cells deep to be no lone one.
        for j in (20..100).filter(|j| !(50..54).contains(j)) {
            cells.retain(|c| c[..2] != [13, j]);
            cells.push([13, j, 9]);
        }
        let relief = Relief { cell_m: 0.5, cells };
        let heights = Heights::new(&relief, &track);
        let walls = find(&heights, &track, &poses, 0.0, 10.0);
        assert!(!walls.is_empty());
        let posts: Vec<[f32; 3]> = walls.iter().flat_map(|w| w.posts.clone()).collect();
        assert!(walls.iter().all(|w| !w.left));
        for p in &posts {
            assert!((5.9..6.6).contains(&p[0]), "{p:?}");
            assert!((p[2] - 0.9).abs() < 1e-3, "{p:?}");
        }
        let far = posts.iter().map(|p| p[1]).fold(0.0, f32::max);
        let near = posts.iter().map(|p| p[1]).fold(99.0, f32::min);
        assert!((8.0..13.0).contains(&near) && (46.0..52.0).contains(&far));
    }
}
