//! RF-DETR (Apache-2.0, COCO classes) through ONNX Runtime: boxes for road
//! users in one camera image.
//!
//! The export is `onnx-community/rfdetr_medium-ONNX`: input `pixel_values`
//! [n, 3, side, side] RGB in 0..1 (the image stretched to the square, as its
//! `RTDetrImageProcessor` config does, ImageNet normalisation applied as its
//! config says), outputs `pred_boxes` [n, 300, 4] (centre x, centre y,
//! width, height, 0..1) and `logits` [n, 300, 91] (sigmoid, COCO ids).

use anyhow::{Context, Result, ensure};
use ort::session::Session;
use ort::value::TensorRef;
use serde::{Deserialize, Serialize};
use std::path::Path;
pub use tdash_core::objects::Class;

/// Input side of an RF-DETR export, from its file name (nano 384, small
/// 512, medium 576), pixels.
pub fn side_of(path: &Path) -> usize {
    let name = path.file_name().map(|n| n.to_string_lossy().to_lowercase());
    match name.as_deref() {
        Some(n) if n.contains("nano") => 384,
        Some(n) if n.contains("small") => 512,
        _ => 576,
    }
}
const MEAN: [f32; 3] = [0.485, 0.456, 0.406];
const STD: [f32; 3] = [0.229, 0.224, 0.225];

/// COCO category id to the road users and street furniture we keep.
fn class_of(id: usize) -> Option<Class> {
    Some(match id {
        1 => Class::Person,
        2 => Class::Bicycle,
        3 => Class::Car,
        4 => Class::Motorcycle,
        6 => Class::Bus,
        8 => Class::Truck,
        10 => Class::TrafficLight,
        11 => Class::FireHydrant,
        13 => Class::StopSign,
        _ => return None,
    })
}

/// One box, in source image pixels.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Det {
    pub class: Class,
    pub score: f32,
    pub x0: f32,
    pub y0: f32,
    pub x1: f32,
    pub y1: f32,
}

pub struct Detector {
    session: Session,
    input: Vec<f32>,
    pub normalize: bool,
    /// Input side, pixels; images passed in must be this square.
    pub side: usize,
}

impl Detector {
    pub fn load(path: &Path) -> Result<Detector> {
        let env = ort::init()
            .with_name("tdash")
            .build()
            .context("starting ONNX Runtime")?;
        let mut builder = Session::builder(&env)?
            .with_intra_threads(6)
            .map_err(|e| anyhow::anyhow!("{e}"))?;
        #[cfg(target_os = "macos")]
        if std::env::var_os("TDASH_COREML").is_some() {
            // GPU and Neural Engine through CoreML; compiled models are
            // cached next to the weights. Slower than the CPU for RF-DETR
            // on the M5 Pro (nano 143 vs 92 ms), so opt-in only.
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
        #[cfg(not(target_os = "macos"))]
        {
            builder = builder
                .with_execution_providers([ort::ep::CUDA::default().build()])
                .map_err(|e| anyhow::anyhow!("{e}"))?;
        }
        let session = builder
            .commit_from_file(path)
            .with_context(|| format!("loading {}", path.display()))?;
        Ok(Detector {
            session,
            input: Vec::new(),
            normalize: true,
            side: side_of(path),
        })
    }

    /// Detects in a batch of `SIDE`x`SIDE` RGB images, each from a source
    /// image `size[i]` pixels big. Keeps road users above `min_score`.
    pub fn detect(
        &mut self,
        images: &[&[u8]],
        sizes: &[(f32, f32)],
        min_score: f32,
    ) -> Result<Vec<Vec<Det>>> {
        let n = images.len();
        let side = self.side;
        let plane = side * side;
        self.input.clear();
        self.input.resize(n * 3 * plane, 0.0);
        for (b, img) in images.iter().enumerate() {
            ensure!(img.len() == plane * 3, "image is not {side}x{side} RGB");
            let base = b * 3 * plane;
            for (i, px) in img.as_chunks::<3>().0.iter().enumerate() {
                for c in 0..3 {
                    let v = f32::from(px[c]) / 255.0;
                    self.input[base + c * plane + i] = if self.normalize {
                        (v - MEAN[c]) / STD[c]
                    } else {
                        v
                    };
                }
            }
        }
        let outputs = self.session.run(ort::inputs![
            "pixel_values" => TensorRef::from_array_view(([n, 3, side, side], &self.input[..]))?,
        ])?;
        let boxes = outputs["pred_boxes"].try_extract_tensor::<f32>()?.1;
        let (shape, logits) = outputs["logits"].try_extract_tensor::<f32>()?;
        let classes = shape[2] as usize;
        let queries = shape[1] as usize;
        let mut all = Vec::with_capacity(n);
        for (b, &(w, h)) in sizes.iter().enumerate().take(n) {
            let mut dets = Vec::new();
            for q in 0..queries {
                let row = &logits[(b * queries + q) * classes..][..classes];
                let (id, &best) = row
                    .iter()
                    .enumerate()
                    .max_by(|a, b| a.1.total_cmp(b.1))
                    .expect("classes");
                let score = 1.0 / (1.0 + (-best).exp());
                if score < min_score {
                    continue;
                }
                let Some(class) = class_of(id) else {
                    continue;
                };
                let bx = &boxes[(b * queries + q) * 4..][..4];
                let (cx, cy, bw, bh) = (bx[0] * w, bx[1] * h, bx[2] * w, bx[3] * h);
                dets.push(Det {
                    class,
                    score,
                    x0: cx - bw / 2.0,
                    y0: cy - bh / 2.0,
                    x1: cx + bw / 2.0,
                    y1: cy + bh / 2.0,
                });
            }
            all.push(dets);
        }
        Ok(all)
    }
}
