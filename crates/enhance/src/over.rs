//! The cars over the polished street: see `apps/viewer/src/layers.rs` for
//! the three renders this takes apart.

use crate::image::{self, Rgb};
use anyhow::{Result, bail};
use std::path::Path;

/// Where the cars' render differs from the street's by this much (of 255)
/// the cars begin to show, and by this much they cover it.
const FROM: f32 = 6.0;
const FULL: f32 = 30.0;

/// Lays the cars of every frame in `all` over the one of the same name in
/// `polished`, into `out`; returns how many.
pub fn run(all: &Path, street: &Path, cars: &Path, polished: &Path, out: &Path) -> Result<usize> {
    std::fs::create_dir_all(out)?;
    let mut names: Vec<_> = std::fs::read_dir(all)?
        .flatten()
        .map(|f| f.file_name())
        .filter(|n| polished.join(n).is_file())
        .collect();
    names.sort();
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get());
    let each = names.len().div_ceil(threads).max(1);
    std::thread::scope(|s| -> Result<()> {
        let jobs: Vec<_> = names
            .chunks(each)
            .map(|part| {
                s.spawn(move || -> Result<()> {
                    for n in part {
                        let all = image::read_png(&all.join(n))?;
                        let street = image::read_png(&street.join(n))?;
                        let cars = image::read_png(&cars.join(n))?;
                        let low = image::read_png(&polished.join(n))?;
                        image::write_png(&out.join(n), &lay(&all, &street, &cars, &low)?)?;
                    }
                    Ok(())
                })
            })
            .collect();
        for j in jobs {
            j.join().expect("a thread laying frames")?;
        }
        Ok(())
    })?;
    Ok(names.len())
}

fn lay(all: &Rgb, street: &Rgb, cars: &Rgb, polished: &Rgb) -> Result<Rgb> {
    if all.data.len() != street.data.len() || all.data.len() != cars.data.len() {
        bail!("the renders differ in size");
    }
    let (w, h) = (all.width as usize, all.height as usize);
    let under = image::fit(polished, all.width, all.height);
    let hard: Vec<f32> = street
        .data
        .chunks_exact(3)
        .zip(cars.data.chunks_exact(3))
        .map(|(a, b)| {
            let d = (0..3).map(|k| a[k].abs_diff(b[k])).max().unwrap_or(0);
            ((f32::from(d) - FROM) / (FULL - FROM)).clamp(0.0, 1.0)
        })
        .collect();
    let mut data = Vec::with_capacity(all.data.len());
    for y in 0..h {
        for x in 0..w {
            // A little soft at the edge.
            let (mut sum, mut n) = (0.0, 0.0);
            for yy in y.saturating_sub(1)..(y + 2).min(h) {
                for xx in x.saturating_sub(1)..(x + 2).min(w) {
                    sum += hard[yy * w + xx];
                    n += 1.0;
                }
            }
            let a = sum / n;
            let i = (y * w + x) * 3;
            for k in 0..3 {
                let v = f32::from(all.data[i + k]) * a + f32::from(under.data[i + k]) * (1.0 - a);
                data.push(v.round() as u8);
            }
        }
    }
    Ok(Rgb {
        width: all.width,
        height: all.height,
        data,
    })
}
