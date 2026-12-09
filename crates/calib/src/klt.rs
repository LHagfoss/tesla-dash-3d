//! Corner detection and pyramidal Lucas-Kanade tracking on grey images.

const LEVELS: usize = 3;
/// Half the tracking window, pixels.
const HALF: i32 = 7;
const N: usize = ((2 * HALF + 1) * (2 * HALF + 1)) as usize;

pub struct Img {
    pub w: usize,
    pub h: usize,
    pub d: Vec<f32>,
}

impl Img {
    fn at(&self, x: f32, y: f32) -> f32 {
        let (x0, y0) = (x as usize, y as usize);
        let (fx, fy) = (x - x0 as f32, y - y0 as f32);
        let i = y0 * self.w + x0;
        let (a, b) = (self.d[i], self.d[i + 1]);
        let (c, d) = (self.d[i + self.w], self.d[i + self.w + 1]);
        a + (b - a) * fx + (c - a + (a - b - c + d) * fx) * fy
    }

    /// Whether a window around (x, y), with `pad` more pixels, is inside.
    fn holds(&self, x: f32, y: f32, pad: f32) -> bool {
        let m = HALF as f32 + pad;
        x >= m && y >= m && x < self.w as f32 - m - 1.0 && y < self.h as f32 - m - 1.0
    }

    fn half(&self) -> Img {
        let (w, h) = (self.w / 2, self.h / 2);
        let mut d = Vec::with_capacity(w * h);
        for y in 0..h {
            for x in 0..w {
                let i = 2 * y * self.w + 2 * x;
                d.push(
                    0.25 * (self.d[i]
                        + self.d[i + 1]
                        + self.d[i + self.w]
                        + self.d[i + self.w + 1]),
                );
            }
        }
        Img { w, h, d }
    }

    /// The window around (x, y) with its mean taken out.
    fn patch(&self, x: f32, y: f32) -> [f32; N] {
        let mut p = [0.0; N];
        let mut k = 0;
        for j in -HALF..=HALF {
            for i in -HALF..=HALF {
                p[k] = self.at(x + i as f32, y + j as f32);
                k += 1;
            }
        }
        let m = p.iter().sum::<f32>() / N as f32;
        p.iter_mut().for_each(|v| *v -= m);
        p
    }
}

/// An image and its smaller copies.
pub struct Pyr(pub Vec<Img>);

impl Pyr {
    pub fn new(w: usize, h: usize, grey: &[u8]) -> Pyr {
        let mut v = vec![Img {
            w,
            h,
            d: grey.iter().map(|&b| f32::from(b)).collect(),
        }];
        for _ in 1..LEVELS {
            let n = v[v.len() - 1].half();
            v.push(n);
        }
        Pyr(v)
    }
}

/// Correlation of two mean-free windows.
fn ncc(a: &[f32; N], b: &[f32; N]) -> f32 {
    let (mut ab, mut aa, mut bb) = (0.0, 1e-3, 1e-3);
    for (x, y) in a.iter().zip(b) {
        ab += x * y;
        aa += x * x;
        bb += y * y;
    }
    ab / (aa * bb).sqrt()
}

/// Correlation of the windows around `p` in `a` and `q` in `b`, one level
/// down the pyramid (forgiving of a few pixels).
pub fn score(a: &Pyr, p: [f32; 2], b: &Pyr, q: [f32; 2]) -> f32 {
    let (ia, ib) = (&a.0[1], &b.0[1]);
    let (p, q) = (p.map(|v| v / 2.0), q.map(|v| v / 2.0));
    if !ia.holds(p[0], p[1], 1.0) || !ib.holds(q[0], q[1], 1.0) {
        return -1.0;
    }
    ncc(&ia.patch(p[0], p[1]), &ib.patch(q[0], q[1]))
}

/// Finds where `p` in `a` went in `b`, starting from `guess`.
fn follow(a: &Pyr, b: &Pyr, p: [f32; 2], guess: [f32; 2]) -> Option<[f32; 2]> {
    let mut q = guess;
    for l in (0..LEVELS).rev() {
        let s = (1 << l) as f32;
        let (ia, ib) = (&a.0[l], &b.0[l]);
        let (px, py) = (p[0] / s, p[1] / s);
        if !ia.holds(px, py, 2.0) {
            if l > 0 {
                continue;
            }
            return None;
        }
        let tpl = ia.patch(px, py);
        let mut gx = [0.0f32; N];
        let mut gy = [0.0f32; N];
        let (mut a11, mut a12, mut a22) = (0.0, 0.0, 0.0);
        let mut k = 0;
        for j in -HALF..=HALF {
            for i in -HALF..=HALF {
                let (x, y) = (px + i as f32, py + j as f32);
                let dx = 0.5 * (ia.at(x + 1.0, y) - ia.at(x - 1.0, y));
                let dy = 0.5 * (ia.at(x, y + 1.0) - ia.at(x, y - 1.0));
                gx[k] = dx;
                gy[k] = dy;
                a11 += dx * dx;
                a12 += dx * dy;
                a22 += dy * dy;
                k += 1;
            }
        }
        let det = a11 * a22 - a12 * a12;
        if det < 1e-3 {
            return None;
        }
        let (mut qx, mut qy) = (q[0] / s, q[1] / s);
        for _ in 0..12 {
            if !ib.holds(qx, qy, 1.0) {
                return None;
            }
            let cur = ib.patch(qx, qy);
            let (mut b1, mut b2) = (0.0, 0.0);
            for k in 0..N {
                let e = tpl[k] - cur[k];
                b1 += e * gx[k];
                b2 += e * gy[k];
            }
            let dx = (a22 * b1 - a12 * b2) / det;
            let dy = (a11 * b2 - a12 * b1) / det;
            qx += dx;
            qy += dy;
            if dx * dx + dy * dy < 4e-4 {
                break;
            }
        }
        q = [qx * s, qy * s];
    }
    Some(q)
}

/// Tracks `p` from `a` to `b`, checked by tracking it back.
pub fn track(a: &Pyr, b: &Pyr, p: [f32; 2], guess: [f32; 2]) -> Option<[f32; 2]> {
    let q = follow(a, b, p, guess)?;
    if !b.0[0].holds(q[0], q[1], 3.0) {
        return None;
    }
    let back = follow(b, a, q, p)?;
    if (back[0] - p[0]).hypot(back[1] - p[1]) > 0.5 {
        return None;
    }
    let same = ncc(&a.0[0].patch(p[0], p[1]), &b.0[0].patch(q[0], q[1]));
    (same > 0.85).then_some(q)
}

/// The strongest corner of every `cell`-pixel square that holds none of
/// `taken` and is allowed by `ok`.
pub fn corners(
    im: &Img,
    cell: usize,
    taken: &[[f32; 2]],
    ok: impl Fn(f32, f32) -> bool,
) -> Vec<[f32; 2]> {
    let (cw, ch) = (im.w / cell, im.h / cell);
    let mut used = vec![false; cw * ch];
    for p in taken {
        let (x, y) = (p[0] as usize / cell, p[1] as usize / cell);
        if x < cw && y < ch {
            used[y * cw + x] = true;
        }
    }
    let mut out = Vec::new();
    for cy in 0..ch {
        for cx in 0..cw {
            if used[cy * cw + cx] {
                continue;
            }
            let mut best = (60.0f32, None);
            for y in (cy * cell..(cy + 1) * cell).step_by(3) {
                for x in (cx * cell..(cx + 1) * cell).step_by(3) {
                    let (xf, yf) = (x as f32, y as f32);
                    if !im.holds(xf, yf, 6.0) {
                        continue;
                    }
                    let (mut a, mut b, mut c) = (0.0f32, 0.0f32, 0.0f32);
                    for j in (y - 4..=y + 4).step_by(2) {
                        for i in (x - 4..=x + 4).step_by(2) {
                            let k = j * im.w + i;
                            let dx = 0.5 * (im.d[k + 1] - im.d[k - 1]);
                            let dy = 0.5 * (im.d[k + im.w] - im.d[k - im.w]);
                            a += dx * dx;
                            b += dx * dy;
                            c += dy * dy;
                        }
                    }
                    // The smaller eigenvalue: strong in both directions.
                    let e = 0.5 * (a + c - ((a - c).powi(2) + 4.0 * b * b).sqrt());
                    let e = e / 25.0 * 16.0;
                    if e > best.0 && ok(xf, yf) {
                        best = (e, Some([xf, yf]));
                    }
                }
            }
            out.extend(best.1);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn follows_a_shifted_texture() {
        let (w, h) = (160usize, 120usize);
        let tex = |x: f32, y: f32| {
            128.0
                + 50.0 * (x * 0.31 + (y * 0.17).sin() * 2.0).sin()
                + 50.0 * (y * 0.27 + (x * 0.13).sin() * 2.0).sin()
        };
        let make = |dx: f32, dy: f32| {
            let g: Vec<u8> = (0..w * h)
                .map(|i| tex((i % w) as f32 - dx, (i / w) as f32 - dy) as u8)
                .collect();
            Pyr::new(w, h, &g)
        };
        let (a, b) = (make(0.0, 0.0), make(3.4, -2.2));
        let q = track(&a, &b, [80.0, 60.0], [80.0, 60.0]).expect("tracked");
        assert!(
            (q[0] - 83.4).abs() < 0.15 && (q[1] - 57.8).abs() < 0.15,
            "{q:?}"
        );
    }
}
