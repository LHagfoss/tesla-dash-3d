//! The quick picture model (docs/decisions/0006), made to keep up with the
//! viewer: one drawn frame in, the same frame as a photograph out.

use anyhow::{Context, Result, ensure};
use ort::session::Session;
use ort::value::TensorRef;
use std::path::Path;

/// The model's picture.
pub const WIDTH: usize = 1024;
pub const HEIGHT: usize = 576;

/// Where Core ML keeps what it made of this model. It goes by the file's
/// name, so a newer model under the same name gets a place of its own, or
/// the old one runs on.
#[cfg(target_os = "macos")]
fn cache_for(file: &Path) -> Result<std::path::PathBuf> {
    use std::hash::{Hash, Hasher};
    let mut hash = std::hash::DefaultHasher::new();
    std::fs::read(file)
        .with_context(|| format!("reading {}", file.display()))?
        .hash(&mut hash);
    let all = file.with_extension("coreml-cache");
    let this = all.join(format!("{:016x}", hash.finish()));
    if !this.is_dir() && all.is_dir() {
        std::fs::remove_dir_all(&all)?;
    }
    std::fs::create_dir_all(&this)?;
    Ok(this)
}

pub struct Quick {
    session: Session,
    input: Vec<f32>,
}

impl Quick {
    pub fn load(file: &Path) -> Result<Quick> {
        let env = ort::init()
            .with_name("tdash")
            .build()
            .context("starting ONNX Runtime")?;
        let builder = Session::builder(&env)?;
        #[cfg(target_os = "macos")]
        let builder = {
            use ort::ep::coreml::{ComputeUnits, ModelFormat};
            // The GPU: the Neural Engine takes 70 ms where that takes 19.
            let units = match std::env::var("TDASH_UNITS").as_deref() {
                Ok("all") => ComputeUnits::All,
                Ok("ane") => ComputeUnits::CPUAndNeuralEngine,
                _ => ComputeUnits::CPUAndGPU,
            };
            builder.with_execution_providers([ort::ep::CoreML::default()
                .with_model_format(ModelFormat::MLProgram)
                .with_compute_units(units)
                .with_static_input_shapes(true)
                .with_model_cache_dir(cache_for(file)?.display())
                .build()
                .error_on_failure()])
        };
        #[cfg(not(target_os = "macos"))]
        let builder = builder.with_execution_providers([ort::ep::CUDA::default().build()]);
        let session = builder
            .map_err(|e| anyhow::anyhow!("{e}"))?
            .commit_from_file(file)
            .with_context(|| format!("loading {}", file.display()))?;
        Ok(Quick {
            session,
            input: vec![0.0; 3 * WIDTH * HEIGHT],
        })
    }

    /// Turns a `WIDTH` x `HEIGHT` picture, four bytes a pixel, into a
    /// photograph in place.
    pub fn run(&mut self, rgba: &mut [u8]) -> Result<()> {
        const N: usize = WIDTH * HEIGHT;
        ensure!(rgba.len() == 4 * N, "the picture's size");
        let (r, rest) = self.input.split_at_mut(N);
        let (g, b) = rest.split_at_mut(N);
        for (i, px) in rgba.as_chunks::<4>().0.iter().enumerate() {
            r[i] = f32::from(px[0]) / 127.5 - 1.0;
            g[i] = f32::from(px[1]) / 127.5 - 1.0;
            b[i] = f32::from(px[2]) / 127.5 - 1.0;
        }
        let outputs = self.session.run(ort::inputs![
            "image" => TensorRef::from_array_view(([1usize, 3, HEIGHT, WIDTH], &self.input[..]))?,
        ])?;
        let out = outputs["out"].try_extract_tensor::<f32>()?.1;
        ensure!(out.len() == 3 * N, "the model's output size");
        for (i, px) in rgba.as_chunks_mut::<4>().0.iter_mut().enumerate() {
            for c in 0..3 {
                px[c] = ((out[c * N + i] + 1.0) * 127.5 + 0.5) as u8;
            }
        }
        Ok(())
    }
}
