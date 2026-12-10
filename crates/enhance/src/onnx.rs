//! Difix on ONNX Runtime, for NVIDIA GPUs: four times as fast there as on
//! candle. The file comes from `scripts/colab/export-difix.py`.

use crate::image::Rgb;
use anyhow::{Context, Result, ensure};
use ort::session::Session;
use ort::value::TensorRef;
use std::path::Path;

pub const FILE: &str = "difix.onnx";

pub struct Onnx {
    session: Session,
    two: bool,
}

impl Onnx {
    pub fn load(file: &Path, two: bool) -> Result<Onnx> {
        let env = ort::init()
            .with_name("tdash")
            .build()
            .context("starting ONNX Runtime")?;
        let session = Session::builder(&env)?
            .with_execution_providers([ort::ep::CUDA::default()
                .with_arena_extend_strategy(ort::ep::ArenaExtendStrategy::SameAsRequested)
                .build()
                // Never quietly on the CPU.
                .error_on_failure()])
            .map_err(|e| anyhow::anyhow!("{e}"))?
            .commit_from_file(file)
            .with_context(|| format!("loading {}", file.display()))?;
        Ok(Onnx { session, two })
    }

    /// Polishes one picture, by `photo` if the model takes one.
    pub fn run(&mut self, image: &Rgb, photo: Option<&Rgb>) -> Result<Rgb> {
        let (w, h) = (image.width as usize, image.height as usize);
        let x = planes(image);
        let shape = [1, 3, h, w];
        let outputs = if self.two {
            let photo = photo.unwrap_or(image);
            ensure!(photo.data.len() == image.data.len(), "the photo's size");
            let y = planes(photo);
            self.session.run(ort::inputs![
                "image" => TensorRef::from_array_view((shape, &x[..]))?,
                "photo" => TensorRef::from_array_view((shape, &y[..]))?,
            ])?
        } else {
            self.session.run(ort::inputs![
                "image" => TensorRef::from_array_view((shape, &x[..]))?,
            ])?
        };
        let out = outputs["out"].try_extract_tensor::<f32>()?.1;
        let n = w * h;
        ensure!(out.len() == 3 * n, "the model's output size");
        let data = (0..n)
            .flat_map(|i| [out[i], out[n + i], out[2 * n + i]])
            .map(|v| ((v + 1.0) * 127.5).round().clamp(0.0, 255.0) as u8)
            .collect();
        Ok(Rgb {
            width: image.width,
            height: image.height,
            data,
        })
    }
}

/// Planes of red, green and blue, -1 to 1.
fn planes(img: &Rgb) -> Vec<f32> {
    (0..3)
        .flat_map(|c| img.data.iter().skip(c).step_by(3))
        .map(|v| f32::from(*v) / 127.5 - 1.0)
        .collect()
}
