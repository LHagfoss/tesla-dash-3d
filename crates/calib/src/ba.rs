//! Bundle adjustment: cameras on the car, the car's motion and the points
//! seen are moved together until every tracked point lands where it was
//! seen. Levenberg-Marquardt with the points eliminated (Schur).
//!
//! The car's motion is the telemetry path plus a correction interpolated
//! between knots, so every image row gets the pose of its own moment
//! (rolling shutter) and cameras may run a few milliseconds apart.

/// Camera parameters: turn of the camera (3), place on the car (3), focal
/// length, two distortion terms, image centre (2), clock offset, readout.
pub const C: usize = 13;
/// Knot: shift east, north, up, and roll, pitch, yaw.
pub const K: usize = 6;

pub type V3 = [f64; 3];
pub type M3 = [[f64; 3]; 3];

pub fn mul(a: &M3, b: &M3) -> M3 {
    let mut o = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            o[i][j] = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    o
}

pub fn apply(m: &M3, v: V3) -> V3 {
    [0, 1, 2].map(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
}

/// The transpose times `v`.
pub fn apply_t(m: &M3, v: V3) -> V3 {
    [0, 1, 2].map(|i| m[0][i] * v[0] + m[1][i] * v[1] + m[2][i] * v[2])
}

/// Rotation by a vector (axis times angle).
pub fn rot(w: V3) -> M3 {
    let t = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
    let (a, b) = if t < 1e-8 {
        (1.0, 0.5)
    } else {
        (t.sin() / t, (1.0 - t.cos()) / (t * t))
    };
    let [x, y, z] = w;
    let s = [[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]];
    let s2 = mul(&s, &s);
    let mut o = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            o[i][j] = f64::from(u8::from(i == j)) + a * s[i][j] + b * s2[i][j];
        }
    }
    o
}

/// One camera: `p` as [`C`] says (the turn is on top of `base`, the
/// camera's right, down and forward axes in the car frame, by column).
#[derive(Clone, Debug)]
pub struct Cam {
    pub base: M3,
    pub p: [f64; C],
    pub h: f64,
}

/// Telemetry pose at the moment a frame was taken: east, north, heading,
/// and how fast each changes.
pub type Base = [f64; 6];

#[derive(Clone, Copy, Debug)]
pub struct Obs {
    pub cam: usize,
    pub point: usize,
    pub uv: [f64; 2],
    pub base: Base,
    /// Knot before this moment and how far to the next (0-1).
    pub knot: usize,
    pub a: f64,
    pub t: f64,
}

/// The car's place and axes (forward, left, up by column) at a moment.
pub fn ego(base: &Base, dt: f64, d: &[f64; K]) -> (V3, M3) {
    let (s, c) = (base[2] + base[5] * dt).sin_cos();
    let axes = [[s, -c, 0.0], [c, s, 0.0], [0.0, 0.0, 1.0]];
    (
        [
            base[0] + base[3] * dt + d[0],
            base[1] + base[4] * dt + d[1],
            d[2],
        ],
        mul(&axes, &rot([d[3], d[4], d[5]])),
    )
}

/// Pixel of a direction in the camera's frame.
pub fn lens(p: &[f64; C], x: V3) -> Option<[f64; 2]> {
    let rho = x[0].hypot(x[1]);
    let th = rho.atan2(x[2]);
    if th > 1.6 {
        return None;
    }
    let t2 = th * th;
    let r = p[6] * th * (1.0 + p[7] * t2 + p[8] * t2 * t2);
    let k = if rho > 1e-9 { r / rho } else { 0.0 };
    Some([p[9] + k * x[0], p[10] + k * x[1]])
}

pub fn project(
    cam: &Cam,
    r: &M3,
    k0: &[f64; K],
    k1: &[f64; K],
    o: &Obs,
    x: V3,
) -> Option<[f64; 2]> {
    let p = &cam.p;
    let dt = p[11] + (o.uv[1] / cam.h - 0.5) * p[12];
    let mut d = [0.0; K];
    for i in 0..K {
        d[i] = k0[i] + (k1[i] - k0[i]) * o.a;
    }
    let (pos, axes) = ego(&o.base, dt, &d);
    let e = apply_t(&axes, [x[0] - pos[0], x[1] - pos[1], x[2] - pos[2]]);
    let c = apply_t(r, [e[0] - p[3], e[1] - p[4], e[2] - p[5]]);
    lens(p, c)
}

pub struct Problem {
    pub cams: Vec<Cam>,
    pub cam0: Vec<[f64; C]>,
    /// How far each camera parameter may stray (one sigma); 0 = fixed.
    pub cam_sd: [f64; C],
    pub knots: Vec<[f64; K]>,
    /// True where a knot starts a new window (no tie to the one before).
    pub starts: Vec<bool>,
    pub points: Vec<V3>,
    /// Sorted by point.
    pub obs: Vec<Obs>,
}

/// How much the correction may change between knots (0.1 s), and stray
/// altogether: metres and radians.
const STEP_SD: [f64; K] = [0.01, 0.01, 0.01, 0.003, 0.003, 0.001];
const FREE_SD: [f64; K] = [2.0, 2.0, 0.5, 0.02, 0.02, 0.03];
const START_SD: [f64; K] = [0.001, 0.001, 0.05, 0.01, 0.01, 0.002];
/// Residuals past this many pixels count less and less.
const SOFT_PX: f64 = 2.0;

impl Problem {
    fn size(&self) -> usize {
        C * self.cams.len() + K * self.knots.len()
    }

    fn rots(cams: &[Cam]) -> Vec<M3> {
        cams.iter()
            .map(|c| mul(&c.base, &rot([c.p[0], c.p[1], c.p[2]])))
            .collect()
    }

    /// Distance in pixels between where each point was seen and where it
    /// should be.
    pub fn errors(&self) -> Vec<f64> {
        let rots = Self::rots(&self.cams);
        self.obs
            .iter()
            .map(|o| {
                project(
                    &self.cams[o.cam],
                    &rots[o.cam],
                    &self.knots[o.knot],
                    &self.knots[o.knot + 1],
                    o,
                    self.points[o.point],
                )
                .map_or(1e3, |q| (q[0] - o.uv[0]).hypot(q[1] - o.uv[1]))
            })
            .collect()
    }

    /// Priors as (index into the parameters, residual / sigma, 1 / sigma).
    fn priors(&self, mut each: impl FnMut(&[(usize, f64)], f64)) {
        for (c, cam) in self.cams.iter().enumerate() {
            for i in 0..C {
                let sd = self.cam_sd[i];
                if sd > 0.0 {
                    each(&[(C * c + i, 1.0 / sd)], (cam.p[i] - self.cam0[c][i]) / sd);
                }
            }
        }
        let at = C * self.cams.len();
        for (k, kn) in self.knots.iter().enumerate() {
            for i in 0..K {
                let sd = if self.starts[k] {
                    START_SD[i]
                } else {
                    FREE_SD[i]
                };
                each(&[(at + K * k + i, 1.0 / sd)], kn[i] / sd);
                if !self.starts[k] {
                    let s = 1.0 / STEP_SD[i];
                    each(
                        &[(at + K * k + i, s), (at + K * (k - 1) + i, -s)],
                        (kn[i] - self.knots[k - 1][i]) * s,
                    );
                }
            }
        }
    }

    fn cost(&self) -> f64 {
        let s2 = SOFT_PX * SOFT_PX;
        let mut c: f64 = self
            .errors()
            .iter()
            .map(|e| s2 * (1.0 + e * e / s2).ln())
            .sum();
        self.priors(|_, r| c += r * r);
        c
    }

    /// Runs up to `iters` steps and returns the median error, pixels.
    pub fn solve(&mut self, iters: usize, log: bool) -> f64 {
        let mut lambda = 1e-4;
        let mut cost = self.cost();
        for it in 0..iters {
            let (s, b, back) = self.normal(lambda);
            let n = self.size();
            let mut moved = false;
            if let Some(dx) = chol_solve(s, b, n) {
                let keep = (self.cams.clone(), self.knots.clone(), self.points.clone());
                self.step(&dx, &back);
                let c = self.cost();
                if c < cost {
                    let gain = (cost - c) / cost;
                    cost = c;
                    lambda = (lambda * 0.3f64).max(1e-9);
                    moved = true;
                    if log {
                        eprintln!("calib:   step {it}: cost {c:.0}");
                    }
                    if gain < 1e-4 {
                        break;
                    }
                } else {
                    (self.cams, self.knots, self.points) = keep;
                }
            }
            if !moved {
                lambda *= 10.0;
                if lambda > 1e6 {
                    break;
                }
            }
        }
        let mut e = self.errors();
        e.sort_by(f64::total_cmp);
        e.get(e.len() / 2).copied().unwrap_or(0.0)
    }

    fn step(&mut self, dx: &[f64], back: &[Back]) {
        let nc = self.cams.len();
        for (c, cam) in self.cams.iter_mut().enumerate() {
            for i in 0..C {
                cam.p[i] += dx[C * c + i];
            }
        }
        for (k, kn) in self.knots.iter_mut().enumerate() {
            for i in 0..K {
                kn[i] += dx[C * nc + K * k + i];
            }
        }
        for b in back {
            let mut r = b.g;
            for (j, &ix) in b.ix.iter().enumerate() {
                for i in 0..3 {
                    r[i] -= b.w[j][i] * dx[ix];
                }
            }
            let d = apply(&b.vinv, r);
            for i in 0..3 {
                self.points[b.point][i] += d[i];
            }
        }
    }

    /// Normal equations with the points taken out: matrix, right side and
    /// what is needed to get the points back.
    fn normal(&self, lambda: f64) -> (Vec<f64>, Vec<f64>, Vec<Back>) {
        let n = self.size();
        let nc = self.cams.len();
        let rots = Self::rots(&self.cams);
        // Split the observations into one run per point, then per thread.
        let mut runs: Vec<(usize, usize)> = Vec::new();
        let mut i = 0;
        while i < self.obs.len() {
            let mut j = i;
            while j < self.obs.len() && self.obs[j].point == self.obs[i].point {
                j += 1;
            }
            runs.push((i, j));
            i = j;
        }
        let threads = 6;
        let part = runs.len().div_ceil(threads).max(1);
        let parts: Vec<(Vec<f64>, Vec<f64>, Vec<Back>)> = std::thread::scope(|sc| {
            let hs: Vec<_> = runs
                .chunks(part)
                .map(|rs| sc.spawn(|| self.part(rs, &rots, lambda, n, nc)))
                .collect();
            hs.into_iter().map(|h| h.join().expect("solver")).collect()
        });
        let mut s = vec![0.0; n * n];
        let mut b = vec![0.0; n];
        let mut back = Vec::new();
        for (ps, pb, pk) in parts {
            s.iter_mut().zip(&ps).for_each(|(a, v)| *a += v);
            b.iter_mut().zip(&pb).for_each(|(a, v)| *a += v);
            back.extend(pk);
        }
        self.priors(|js, r| {
            for &(i, a) in js {
                b[i] -= a * r;
                for &(j, c) in js {
                    if j <= i {
                        s[i * n + j] += a * c;
                    }
                }
            }
        });
        for c in 0..nc {
            for i in 0..C {
                if self.cam_sd[i] <= 0.0 {
                    let k = C * c + i;
                    s[k * n + k] += 1e14;
                }
            }
        }
        for k in 0..n {
            s[k * n + k] *= 1.0 + lambda;
            s[k * n + k] += 1e-9;
        }
        (s, b, back)
    }

    fn part(
        &self,
        runs: &[(usize, usize)],
        rots: &[M3],
        lambda: f64,
        n: usize,
        nc: usize,
    ) -> (Vec<f64>, Vec<f64>, Vec<Back>) {
        let mut s = vec![0.0; n * n];
        let mut b = vec![0.0; n];
        let mut back = Vec::with_capacity(runs.len());
        let mut slot = vec![usize::MAX; n];
        for &(i0, i1) in runs {
            let obs = &self.obs[i0..i1];
            let mut ix: Vec<usize> = Vec::new();
            for o in obs {
                let kb = C * nc + K * o.knot;
                for q in (C * o.cam..C * o.cam + C).chain(kb..kb + 2 * K) {
                    if slot[q] == usize::MAX {
                        slot[q] = ix.len();
                        ix.push(q);
                    }
                }
            }
            let m = ix.len();
            let mut a = vec![0.0; m * m];
            let mut g = vec![0.0; m];
            let mut w = vec![[0.0; 3]; m];
            let mut v = [[0.0; 3]; 3];
            let mut gp = [0.0; 3];
            for o in obs {
                let Some((r, jc, jp)) = self.jac(o, rots) else {
                    continue;
                };
                let e2 = r[0] * r[0] + r[1] * r[1];
                let wt = 1.0 / (1.0 + e2 / (SOFT_PX * SOFT_PX));
                let kb = C * nc + K * o.knot;
                let loc = |k: usize| slot[if k < C { C * o.cam + k } else { kb + k - C }];
                for x in 0..C + 2 * K {
                    let lx = loc(x);
                    g[lx] -= wt * (jc[0][x] * r[0] + jc[1][x] * r[1]);
                    for y in 0..C + 2 * K {
                        a[lx * m + loc(y)] += wt * (jc[0][x] * jc[0][y] + jc[1][x] * jc[1][y]);
                    }
                    for z in 0..3 {
                        w[lx][z] += wt * (jc[0][x] * jp[0][z] + jc[1][x] * jp[1][z]);
                    }
                }
                for y in 0..3 {
                    gp[y] -= wt * (jp[0][y] * r[0] + jp[1][y] * r[1]);
                    for z in 0..3 {
                        v[y][z] += wt * (jp[0][y] * jp[0][z] + jp[1][y] * jp[1][z]);
                    }
                }
            }
            for (y, row) in v.iter_mut().enumerate() {
                row[y] = row[y] * (1.0 + lambda) + 1e-6;
            }
            let vinv = inv3(&v);
            let wv: Vec<V3> = w.iter().map(|q| apply(&vinv, *q)).collect();
            for x in 0..m {
                let gx = ix[x];
                b[gx] += g[x] - (0..3).map(|z| wv[x][z] * gp[z]).sum::<f64>();
                for y in 0..m {
                    if ix[y] <= gx {
                        s[gx * n + ix[y]] +=
                            a[x * m + y] - (0..3).map(|z| wv[x][z] * w[y][z]).sum::<f64>();
                    }
                }
            }
            for &q in &ix {
                slot[q] = usize::MAX;
            }
            back.push(Back {
                point: obs[0].point,
                vinv,
                g: gp,
                ix,
                w,
            });
        }
        (s, b, back)
    }

    /// Residual and its slopes: camera and two knots, then the point.
    #[allow(clippy::type_complexity)]
    fn jac(
        &self,
        o: &Obs,
        rots: &[M3],
    ) -> Option<([f64; 2], [[f64; C + 2 * K]; 2], [[f64; 3]; 2])> {
        const H: [f64; C] = [
            1e-6, 1e-6, 1e-6, 1e-5, 1e-5, 1e-5, 1e-3, 1e-6, 1e-6, 1e-3, 1e-3, 1e-6, 1e-6,
        ];
        const HK: [f64; K] = [1e-5, 1e-5, 1e-5, 1e-6, 1e-6, 1e-6];
        let cam = &self.cams[o.cam];
        let r = &rots[o.cam];
        let (k0, k1) = (&self.knots[o.knot], &self.knots[o.knot + 1]);
        let x = self.points[o.point];
        let q = project(cam, r, k0, k1, o, x)?;
        let res = [q[0] - o.uv[0], q[1] - o.uv[1]];
        let mut jc = [[0.0; C + 2 * K]; 2];
        let mut jp = [[0.0; 3]; 2];
        let mut put = |i: usize, d: [f64; 2], h: f64| {
            jc[0][i] = (d[0] - q[0]) / h;
            jc[1][i] = (d[1] - q[1]) / h;
        };
        for i in 0..C {
            if self.cam_sd[i] <= 0.0 {
                continue;
            }
            let mut c2 = cam.clone();
            c2.p[i] += H[i];
            let d = if i < 3 {
                let r2 = mul(&c2.base, &rot([c2.p[0], c2.p[1], c2.p[2]]));
                project(&c2, &r2, k0, k1, o, x)?
            } else {
                project(&c2, r, k0, k1, o, x)?
            };
            put(i, d, H[i]);
        }
        for i in 0..K {
            let mut a = *k0;
            a[i] += HK[i];
            put(C + i, project(cam, r, &a, k1, o, x)?, HK[i]);
            let mut b = *k1;
            b[i] += HK[i];
            put(C + K + i, project(cam, r, k0, &b, o, x)?, HK[i]);
        }
        for i in 0..3 {
            let mut y = x;
            y[i] += 1e-5;
            let d = project(cam, r, k0, k1, o, y)?;
            jp[0][i] = (d[0] - q[0]) / 1e-5;
            jp[1][i] = (d[1] - q[1]) / 1e-5;
        }
        Some((res, jc, jp))
    }
}

struct Back {
    point: usize,
    vinv: M3,
    g: V3,
    ix: Vec<usize>,
    w: Vec<V3>,
}

pub fn inv3(m: &M3) -> M3 {
    let c = |i: usize, j: usize| {
        let (a, b) = ((i + 1) % 3, (i + 2) % 3);
        let (d, e) = ((j + 1) % 3, (j + 2) % 3);
        m[a][d] * m[b][e] - m[a][e] * m[b][d]
    };
    let det = m[0][0] * c(0, 0) + m[0][1] * c(0, 1) + m[0][2] * c(0, 2);
    let mut o = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            o[j][i] = c(i, j) / det;
        }
    }
    o
}

/// Solves the symmetric system whose lower half is in `s`.
fn chol_solve(mut s: Vec<f64>, mut b: Vec<f64>, n: usize) -> Option<Vec<f64>> {
    for i in 0..n {
        for j in 0..=i {
            let (head, tail) = s.split_at_mut(i * n);
            let ri = &tail[..n];
            let sum: f64 = if j < i {
                dot(&ri[..j], &head[j * n..j * n + j])
            } else {
                dot(&ri[..j], &ri[..j])
            };
            if i == j {
                let d = tail[i] - sum;
                if d <= 0.0 {
                    return None;
                }
                tail[i] = d.sqrt();
            } else {
                tail[j] = (tail[j] - sum) / head[j * n + j];
            }
        }
    }
    for i in 0..n {
        let sum = dot(&s[i * n..i * n + i], &b[..i]);
        b[i] = (b[i] - sum) / s[i * n + i];
    }
    for i in (0..n).rev() {
        b[i] /= s[i * n + i];
        let bi = b[i];
        for j in 0..i {
            b[j] -= s[i * n + j] * bi;
        }
    }
    Some(b)
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    let mut acc = [0.0; 8];
    let (ca, cb) = (a.chunks_exact(8), b.chunks_exact(8));
    let tail: f64 = ca
        .remainder()
        .iter()
        .zip(cb.remainder())
        .map(|(x, y)| x * y)
        .sum();
    for (x, y) in ca.zip(cb) {
        for k in 0..8 {
            acc[k] += x[k] * y[k];
        }
    }
    acc.iter().sum::<f64>() + tail
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A car drives past a made-up street with a camera turned a little
    /// wrong; the solver must find the turn.
    #[test]
    fn finds_a_camera_turn() {
        // Looking left: right = forward axis... columns right, down, fwd.
        let base = [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]];
        let p = [
            0.0, 0.0, 0.0, 0.0, 0.5, 1.3, 1000.0, 0.0, 0.0, 724.0, 469.0, 0.0, 0.0,
        ];
        let cam = Cam { base, p, h: 938.0 };
        let mut truth = cam.clone();
        truth.p[0] = 0.02;
        truth.p[1] = -0.015;
        truth.p[2] = 0.01;
        let knots = vec![[0.0; K]; 31];
        let mut points = Vec::new();
        let mut obs = Vec::new();
        for i in 0..200 {
            let f = i as f64;
            // Car heads north from the origin; left is west.
            let x = [
                -6.0 - (f * 0.37).fract() * 20.0,
                (f * 0.61).fract() * 40.0 - 5.0,
                (f * 0.83).fract() * 5.0,
            ];
            let mut here = Vec::new();
            for k in 0..30 {
                let base = [0.0, k as f64, 0.0, 0.0, 10.0, 0.0];
                let mut o = Obs {
                    cam: 0,
                    point: points.len(),
                    uv: [0.0, 469.0],
                    base,
                    knot: k,
                    a: 0.0,
                    t: 0.0,
                };
                let r = Problem::rots(std::slice::from_ref(&truth));
                let Some(q) = project(&truth, &r[0], &knots[k], &knots[k + 1], &o, x) else {
                    continue;
                };
                if q[0] > 0.0 && q[0] < 1448.0 && q[1] > 0.0 && q[1] < 938.0 {
                    o.uv = q;
                    here.push(o);
                }
            }
            if here.len() > 3 {
                points.push([x[0] + 0.3, x[1] - 0.2, x[2] + 0.1]);
                obs.extend(here);
            }
        }
        let mut starts = vec![false; 31];
        starts[0] = true;
        let mut sd = [0.0; C];
        sd[..3].fill(0.1);
        let mut pb = Problem {
            cam0: vec![cam.p],
            cams: vec![cam],
            cam_sd: sd,
            knots,
            starts,
            points,
            obs,
        };
        let e = pb.solve(40, false);
        assert!(e < 0.05, "{e} px, {:?}", pb.cams[0].p);
        // Not the first: driving straight, a turn about the direction of
        // travel looks the same as the whole street leaning.
        for i in 1..3 {
            assert!(
                (pb.cams[0].p[i] - truth.p[i]).abs() < 2e-3,
                "{:?}",
                pb.cams[0].p
            );
        }
    }
}
