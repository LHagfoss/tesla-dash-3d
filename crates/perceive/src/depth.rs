//! How far off each pixel is, from one picture: Depth Anything V2 Small
//! (Apache-2.0, ONNX). Its answer is relative: larger is nearer, on a scale
//! that differs per picture.

use anyhow::{Context, Result};
use ort::session::Session;
use ort::value::TensorRef;
use std::path::Path;

/// Model input: the image scaled to this, both multiples of 14.
pub const IN_W: usize = 518;
pub const IN_H: usize = 336;
const MEAN: [f32; 3] = [0.485, 0.456, 0.406];
const STD: [f32; 3] = [0.229, 0.224, 0.225];

pub struct Depth {
    session: Session,
    input: Vec<f32>,
}

impl Depth {
    pub fn load(path: &Path) -> Result<Depth> {
        let env = ort::init()
            .with_name("tdash")
            .build()
            .context("starting ONNX Runtime")?;
        #[cfg_attr(not(target_os = "macos"), allow(unused_mut))]
        let mut builder = Session::builder(&env)?
            .with_intra_threads(6)
            .map_err(|e| anyhow::anyhow!("{e}"))?;
        #[cfg(target_os = "macos")]
        if std::env::var_os("TDASH_COREML").is_some() {
            // GPU and Neural Engine through CoreML, compiled model cached
            // next to the weights (see REPORT.md for the timing).
            let cache = path.with_extension("coreml-cache");
            builder = builder
                .with_execution_providers([ort::ep::CoreML::default()
                    .with_model_format(ort::ep::coreml::ModelFormat::MLProgram)
                    .with_compute_units(ort::ep::coreml::ComputeUnits::All)
                    .with_static_input_shapes(true)
                    .with_model_cache_dir(cache.display())
                    .build()])
                .map_err(|e| anyhow::anyhow!("{e}"))?;
        }
        let session = builder
            .commit_from_file(path)
            .with_context(|| format!("loading {}", path.display()))?;
        Ok(Depth {
            session,
            input: vec![0.0; 3 * IN_W * IN_H],
        })
    }

    /// The model's answer for an `IN_W` x `IN_H` picture: its values row by
    /// row, and how many columns and rows there are.
    pub fn run(&mut self, rgb: &[u8]) -> Result<(Vec<f32>, usize, usize)> {
        for (i, px) in rgb.as_chunks::<3>().0.iter().enumerate() {
            for c in 0..3 {
                self.input[c * IN_W * IN_H + i] = (f32::from(px[c]) / 255.0 - MEAN[c]) / STD[c];
            }
        }
        let outputs = self.session.run(ort::inputs![
            "pixel_values" => TensorRef::from_array_view(([1usize, 3, IN_H, IN_W], &self.input[..]))?,
        ])?;
        let (shape, depth) = outputs[0].try_extract_tensor::<f32>()?;
        let n = shape.len();
        Ok((depth.to_vec(), shape[n - 1] as usize, shape[n - 2] as usize))
    }
}
