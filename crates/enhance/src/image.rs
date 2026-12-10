//! PNG in and out, and fitting a frame to the model's size.

use anyhow::{Context, Result, bail};
use candle_core::{Device, Tensor};
use std::path::Path;

/// An 8-bit RGB image.
pub struct Rgb {
    pub width: u32,
    pub height: u32,
    pub data: Vec<u8>,
}

impl Rgb {
    pub fn copy(&self) -> Rgb {
        Rgb {
            width: self.width,
            height: self.height,
            data: self.data.clone(),
        }
    }
}

/// `a` with a share of `b`, 0 to 1, by the pixel's place and colour in `a`.
pub fn mix(a: &Rgb, b: &Rgb, share: impl Fn(usize, &[u8]) -> f32) -> Rgb {
    let mut out = a.copy();
    for (i, (p, q)) in out
        .data
        .chunks_exact_mut(3)
        .zip(b.data.chunks_exact(3))
        .enumerate()
    {
        let s = share(i, p);
        for k in 0..3 {
            let v = f32::from(p[k]);
            p[k] = (v + s * (f32::from(q[k]) - v)).round() as u8;
        }
    }
    out
}

pub fn read_png(path: &Path) -> Result<Rgb> {
    let file = std::fs::File::open(path).with_context(|| format!("{}", path.display()))?;
    let mut dec = png::Decoder::new(std::io::BufReader::new(file));
    dec.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut reader = dec.read_info()?;
    let mut buf = vec![0; reader.output_buffer_size().context("png size")?];
    let info = reader.next_frame(&mut buf)?;
    let n = match info.color_type {
        png::ColorType::Rgb => 3,
        png::ColorType::Rgba => 4,
        png::ColorType::Grayscale => 1,
        png::ColorType::GrayscaleAlpha => 2,
        other => bail!("{}: unexpected colour type {other:?}", path.display()),
    };
    let data = buf[..info.buffer_size()]
        .chunks_exact(n)
        .flat_map(|p| {
            if n >= 3 {
                [p[0], p[1], p[2]]
            } else {
                [p[0]; 3]
            }
        })
        .collect();
    Ok(Rgb {
        width: info.width,
        height: info.height,
        data,
    })
}

pub fn write_png(path: &Path, img: &Rgb) -> Result<()> {
    let file = std::fs::File::create(path).with_context(|| format!("{}", path.display()))?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(file), img.width, img.height);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header()?.write_image_data(&img.data)?;
    Ok(())
}

/// Crops the centre to the aspect of `w` x `h` and resizes to it
/// (bilinear, area-averaged first when shrinking a lot).
pub fn fit(img: &Rgb, w: u32, h: u32) -> Rgb {
    let (sw, sh) = (img.width as f64, img.height as f64);
    let aspect = w as f64 / h as f64;
    let (cw, ch) = if sw / sh > aspect {
        (sh * aspect, sh)
    } else {
        (sw, sw / aspect)
    };
    let (x0, y0) = ((sw - cw) / 2.0, (sh - ch) / 2.0);
    let scale = cw / w as f64;
    // Sample a small grid per output pixel when shrinking, so thin lines
    // do not alias.
    let taps = scale.ceil().clamp(1.0, 4.0) as usize;
    let mut data = Vec::with_capacity((w * h * 3) as usize);
    for y in 0..h {
        for x in 0..w {
            let mut acc = [0.0f64; 3];
            for ty in 0..taps {
                for tx in 0..taps {
                    let fx = x0 + (x as f64 + (tx as f64 + 0.5) / taps as f64) * scale - 0.5;
                    let fy = y0 + (y as f64 + (ty as f64 + 0.5) / taps as f64) * scale - 0.5;
                    let p = bilinear(img, fx, fy);
                    for c in 0..3 {
                        acc[c] += p[c];
                    }
                }
            }
            let n = (taps * taps) as f64;
            data.extend(acc.map(|v| (v / n).round().clamp(0.0, 255.0) as u8));
        }
    }
    Rgb {
        width: w,
        height: h,
        data,
    }
}

fn bilinear(img: &Rgb, x: f64, y: f64) -> [f64; 3] {
    let (w, h) = (img.width as i64, img.height as i64);
    let x = x.clamp(0.0, (w - 1) as f64);
    let y = y.clamp(0.0, (h - 1) as f64);
    let (xi, yi) = (x.floor() as i64, y.floor() as i64);
    let (fx, fy) = (x - xi as f64, y - yi as f64);
    let at = |xx: i64, yy: i64, c: usize| {
        let (xx, yy) = (xx.min(w - 1), yy.min(h - 1));
        f64::from(img.data[((yy * w + xx) * 3) as usize + c])
    };
    std::array::from_fn(|c| {
        let top = at(xi, yi, c) * (1.0 - fx) + at(xi + 1, yi, c) * fx;
        let bot = at(xi, yi + 1, c) * (1.0 - fx) + at(xi + 1, yi + 1, c) * fx;
        top * (1.0 - fy) + bot * fy
    })
}

/// `[1, 3, h, w]` in -1..1.
pub fn to_tensor(img: &Rgb, device: &Device) -> Result<Tensor> {
    let (w, h) = (img.width as usize, img.height as usize);
    let t = Tensor::from_vec(img.data.clone(), (h, w, 3), device)?
        .permute((2, 0, 1))?
        .to_dtype(candle_core::DType::F32)?;
    Ok(((t / 127.5)? - 1.0)?.unsqueeze(0)?)
}

pub fn from_tensor(t: &Tensor) -> Result<Rgb> {
    let (_, _, h, w) = t.dims4()?;
    let data = ((t.squeeze(0)?.permute((1, 2, 0))? + 1.0)? * 127.5)?
        .clamp(0f32, 255f32)?
        .round()?
        .to_dtype(candle_core::DType::U8)?
        .to_device(&Device::Cpu)?
        .flatten_all()?
        .to_vec1::<u8>()?;
    Ok(Rgb {
        width: w as u32,
        height: h as u32,
        data,
    })
}

/// Mean absolute difference (0 to 255) over the pixels with a weight.
pub fn mean_diff_where(a: &Rgb, b: &Rgb, weight: &[f32]) -> f64 {
    let (mut sum, mut n) = (0.0, 1e-9);
    for ((a, b), w) in a
        .data
        .chunks_exact(3)
        .zip(b.data.chunks_exact(3))
        .zip(weight)
    {
        let d: f64 = (0..3).map(|k| f64::from(a[k].abs_diff(b[k]))).sum();
        sum += d / 3.0 * f64::from(*w);
        n += f64::from(*w);
    }
    sum / n
}

/// Mean absolute difference per channel value, 0-255.
pub fn mean_abs_diff(a: &Rgb, b: &Rgb) -> f64 {
    let n = a.data.len().min(b.data.len()).max(1);
    a.data
        .iter()
        .zip(&b.data)
        .map(|(x, y)| (i32::from(*x) - i32::from(*y)).unsigned_abs() as f64)
        .sum::<f64>()
        / n as f64
}

/// Temporal smoothing of a polished frame: where the input barely moved
/// since the last frame, keep more of the last output, so the model's
/// frame-to-frame jitter on still content (road, sky, the car) goes; where
/// it moved, take the new output. Per pixel, with `d` the mean input change
/// over a 3x3 box (0-255): `w = strength * max(0, 1 - d / tau)`, out =
/// fix + w (prev_out - fix).
pub fn smooth(prev_in: &Rgb, prev_out: &Rgb, src: &Rgb, fix: &Rgb, strength: f32, tau: f32) -> Rgb {
    let (w, h) = (src.width as i64, src.height as i64);
    let same = [prev_in, prev_out, fix]
        .iter()
        .all(|i| i.width == src.width && i.height == src.height);
    if !same || strength <= 0.0 {
        return Rgb {
            width: fix.width,
            height: fix.height,
            data: fix.data.clone(),
        };
    }
    // Per-pixel input change, then a 3x3 mean so single noisy pixels do
    // not decide.
    let change: Vec<f32> = src
        .data
        .chunks_exact(3)
        .zip(prev_in.data.chunks_exact(3))
        .map(|(a, b)| {
            (0..3)
                .map(|c| (f32::from(a[c]) - f32::from(b[c])).abs())
                .sum::<f32>()
                / 3.0
        })
        .collect();
    let mut data = Vec::with_capacity(fix.data.len());
    for y in 0..h {
        for x in 0..w {
            let (mut sum, mut n) = (0.0, 0.0);
            for yy in (y - 1).max(0)..=(y + 1).min(h - 1) {
                for xx in (x - 1).max(0)..=(x + 1).min(w - 1) {
                    sum += change[(yy * w + xx) as usize];
                    n += 1.0;
                }
            }
            let weight = strength * (1.0 - sum / n / tau).max(0.0);
            let i = ((y * w + x) * 3) as usize;
            for c in 0..3 {
                let (f, p) = (f32::from(fix.data[i + c]), f32::from(prev_out.data[i + c]));
                data.push((f + weight * (p - f)).round().clamp(0.0, 255.0) as u8);
            }
        }
    }
    Rgb {
        width: fix.width,
        height: fix.height,
        data,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(v: u8) -> Rgb {
        Rgb {
            width: 4,
            height: 4,
            data: vec![v; 48],
        }
    }

    #[test]
    fn still_input_keeps_the_last_output() {
        let out = smooth(&flat(100), &flat(50), &flat(100), &flat(60), 0.8, 10.0);
        assert!(out.data.iter().all(|&v| v == 52), "{:?}", &out.data[..3]);
    }

    #[test]
    fn moving_input_takes_the_new_output() {
        let out = smooth(&flat(0), &flat(50), &flat(200), &flat(60), 0.8, 10.0);
        assert!(out.data.iter().all(|&v| v == 60));
    }

    #[test]
    fn fit_crops_to_the_centre() {
        // 4x2 image, left half black, right half white; fit to 1x1 takes the
        // middle square, half and half.
        let mut data = Vec::new();
        for _ in 0..2 {
            for x in 0..4 {
                data.extend([if x < 2 { 0 } else { 255 }; 3]);
            }
        }
        let img = Rgb {
            width: 4,
            height: 2,
            data,
        };
        let out = fit(&img, 1, 1);
        assert!((i32::from(out.data[0]) - 128).abs() <= 1, "{:?}", out.data);
    }

    #[test]
    fn tensor_round_trip() -> Result<()> {
        let img = Rgb {
            width: 2,
            height: 1,
            data: vec![0, 128, 255, 10, 20, 30],
        };
        let back = from_tensor(&to_tensor(&img, &Device::Cpu)?)?;
        assert_eq!(back.data, img.data);
        Ok(())
    }
}
