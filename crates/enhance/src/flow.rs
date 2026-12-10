//! Where each pixel of a frame was in the frame before: dense optical flow
//! (Lucas-Kanade over a pyramid). The frames are renders of one scene, so
//! what is there in both matches well; what does not match is left alone
//! by whoever uses it.

use crate::image::Rgb;

const LEVELS: usize = 6;
const ITERS: usize = 4;
/// Half the matching window, pixels.
const REACH: usize = 6;
/// Largest step of one iteration, pixels.
const STEP: f32 = 2.0;
/// Keeps flat areas still: added to the window's mean squared gradient.
const STILL: f32 = 2.0;

struct Grey {
    w: usize,
    h: usize,
    v: Vec<f32>,
}

impl Grey {
    fn of(img: &Rgb) -> Grey {
        Grey {
            w: img.width as usize,
            h: img.height as usize,
            v: img
                .data
                .chunks_exact(3)
                .map(|p| {
                    0.299 * f32::from(p[0]) + 0.587 * f32::from(p[1]) + 0.114 * f32::from(p[2])
                })
                .collect(),
        }
    }

    fn half(&self) -> Grey {
        let (w, h) = (self.w / 2, self.h / 2);
        let mut v = Vec::with_capacity(w * h);
        for y in 0..h {
            for x in 0..w {
                let i = 2 * y * self.w + 2 * x;
                v.push(
                    (self.v[i] + self.v[i + 1] + self.v[i + self.w] + self.v[i + self.w + 1]) / 4.0,
                );
            }
        }
        Grey { w, h, v }
    }

    fn at(&self, x: f32, y: f32) -> f32 {
        let x = x.clamp(0.0, (self.w - 1) as f32);
        let y = y.clamp(0.0, (self.h - 1) as f32);
        let (x0, y0) = (x as usize, y as usize);
        let (x1, y1) = ((x0 + 1).min(self.w - 1), (y0 + 1).min(self.h - 1));
        let (a, b) = (x - x0 as f32, y - y0 as f32);
        let p = |x: usize, y: usize| self.v[y * self.w + x];
        (p(x0, y0) * (1.0 - a) + p(x1, y0) * a) * (1.0 - b)
            + (p(x0, y1) * (1.0 - a) + p(x1, y1) * a) * b
    }
}

/// Mean over a square window around every pixel.
fn mean(v: &[f32], w: usize, h: usize) -> Vec<f32> {
    let mut sum = vec![0.0f64; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut row = 0.0;
        for x in 0..w {
            row += f64::from(v[y * w + x]);
            sum[(y + 1) * (w + 1) + x + 1] = sum[y * (w + 1) + x + 1] + row;
        }
    }
    let mut out = Vec::with_capacity(w * h);
    for y in 0..h {
        let (y0, y1) = (y.saturating_sub(REACH), (y + REACH + 1).min(h));
        for x in 0..w {
            let (x0, x1) = (x.saturating_sub(REACH), (x + REACH + 1).min(w));
            let s = sum[y1 * (w + 1) + x1] - sum[y0 * (w + 1) + x1] - sum[y1 * (w + 1) + x0]
                + sum[y0 * (w + 1) + x0];
            out.push((s / ((y1 - y0) * (x1 - x0)) as f64) as f32);
        }
    }
    out
}

/// For every pixel of `now`, how far off it was in `before`.
pub fn flow(before: &Rgb, now: &Rgb) -> Vec<[f32; 2]> {
    let mut a = vec![Grey::of(before)];
    let mut b = vec![Grey::of(now)];
    while a.len() < LEVELS && a[a.len() - 1].w.min(a[a.len() - 1].h) > 32 {
        a.push(a[a.len() - 1].half());
        b.push(b[b.len() - 1].half());
    }
    let mut f: Vec<[f32; 2]> = Vec::new();
    for (a, b) in a.iter().zip(&b).rev() {
        let (w, h) = (b.w, b.h);
        f = if f.is_empty() {
            vec![[0.0; 2]; w * h]
        } else {
            // Up from the level below, at twice the size.
            let (cw, ch) = (w / 2, h / 2);
            (0..w * h)
                .map(|i| {
                    let (x, y) = ((i % w / 2).min(cw - 1), (i / w / 2).min(ch - 1));
                    f[y * cw + x].map(|v| v * 2.0)
                })
                .collect()
        };
        for _ in 0..ITERS {
            let moved: Vec<f32> = (0..w * h)
                .map(|i| a.at((i % w) as f32 + f[i][0], (i / w) as f32 + f[i][1]))
                .collect();
            let px = |x: usize, y: usize| moved[y * w + x];
            let mut g = [const { Vec::new() }; 5];
            for y in 0..h {
                for x in 0..w {
                    let gx = (px((x + 1).min(w - 1), y) - px(x.saturating_sub(1), y)) / 2.0;
                    let gy = (px(x, (y + 1).min(h - 1)) - px(x, y.saturating_sub(1))) / 2.0;
                    let d = b.v[y * w + x] - px(x, y);
                    for (k, v) in [gx * gx, gx * gy, gy * gy, gx * d, gy * d]
                        .into_iter()
                        .enumerate()
                    {
                        g[k].push(v);
                    }
                }
            }
            let g = g.map(|v| mean(&v, w, h));
            let step: Vec<[f32; 2]> = (0..w * h)
                .map(|i| {
                    let (xx, xy, yy) = (g[0][i] + STILL, g[1][i], g[2][i] + STILL);
                    let det = xx * yy - xy * xy;
                    [
                        ((yy * g[3][i] - xy * g[4][i]) / det).clamp(-STEP, STEP),
                        ((xx * g[4][i] - xy * g[3][i]) / det).clamp(-STEP, STEP),
                    ]
                })
                .collect();
            for (f, s) in f.iter_mut().zip(step) {
                f[0] += s[0];
                f[1] += s[1];
            }
        }
        // Neighbours move alike.
        for k in 0..2 {
            let v: Vec<f32> = f.iter().map(|f| f[k]).collect();
            for (f, m) in f.iter_mut().zip(mean(&v, w, h)) {
                f[k] = m;
            }
        }
    }
    f
}

/// `img` (a picture of the frame before) as it would look now.
pub fn carry(img: &Rgb, flow: &[[f32; 2]]) -> Rgb {
    let (w, h) = (img.width as usize, img.height as usize);
    let mut data = Vec::with_capacity(img.data.len());
    for (i, f) in flow.iter().enumerate() {
        let x = ((i % w) as f32 + f[0]).clamp(0.0, (w - 1) as f32);
        let y = ((i / w) as f32 + f[1]).clamp(0.0, (h - 1) as f32);
        let (x0, y0) = (x as usize, y as usize);
        let (x1, y1) = ((x0 + 1).min(w - 1), (y0 + 1).min(h - 1));
        let (a, b) = (x - x0 as f32, y - y0 as f32);
        for c in 0..3 {
            let p = |x: usize, y: usize| f32::from(img.data[(y * w + x) * 3 + c]);
            let v = (p(x0, y0) * (1.0 - a) + p(x1, y0) * a) * (1.0 - b)
                + (p(x0, y1) * (1.0 - a) + p(x1, y1) * a) * b;
            data.push(v.round() as u8);
        }
    }
    Rgb {
        width: img.width,
        height: img.height,
        data,
    }
}

/// How far to trust the frame before at each pixel, 0 to 1: fully where
/// it matches `now` once carried over, not at all `tau` off (of 255).
pub fn trust(carried: &Rgb, now: &Rgb, tau: f32) -> Vec<f32> {
    let (w, h) = (now.width as usize, now.height as usize);
    let d: Vec<f32> = now
        .data
        .chunks_exact(3)
        .zip(carried.data.chunks_exact(3))
        .map(|(a, b)| (0..3).map(|k| f32::from(a[k].abs_diff(b[k]))).sum::<f32>() / 3.0)
        .collect();
    let mut out = Vec::with_capacity(d.len());
    for y in 0..h {
        for x in 0..w {
            let (mut sum, mut n) = (0.0, 0.0);
            for yy in y.saturating_sub(2)..(y + 3).min(h) {
                for xx in x.saturating_sub(2)..(x + 3).min(w) {
                    sum += d[yy * w + xx];
                    n += 1.0;
                }
            }
            out.push((1.0 - sum / n / tau).max(0.0));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pattern(shift: f32) -> Rgb {
        let (w, h) = (160, 96);
        let mut data = Vec::new();
        for y in 0..h {
            for x in 0..w {
                let (x, y) = (x as f32 + shift, y as f32);
                let v = 128.0 + 50.0 * (x / 7.0).sin() + 50.0 * (y / 9.0 + x / 23.0).cos();
                data.extend([v as u8; 3]);
            }
        }
        Rgb {
            width: w as u32,
            height: h as u32,
            data,
        }
    }

    #[test]
    fn finds_a_shift_and_carries_it() {
        // What is at x now was at x + 3 before.
        let (before, now) = (pattern(0.0), pattern(3.0));
        let f = flow(&before, &now);
        let mid = f[48 * 160 + 80];
        assert!((mid[0] - 3.0).abs() < 0.3 && mid[1].abs() < 0.3, "{mid:?}");
        let moved = carry(&before, &f);
        let t = trust(&moved, &now, 12.0);
        assert!(t[48 * 160 + 80] > 0.8, "{}", t[48 * 160 + 80]);
    }
}
