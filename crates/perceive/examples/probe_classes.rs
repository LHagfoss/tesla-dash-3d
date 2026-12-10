//! Which COCO classes RF-DETR sees in a drive's camera, sampled every few
//! seconds: a quick check before a full detection run.
//!
//! `cargo run --release -p tdash-perceive --example probe_classes -- <model.onnx> <camera.mp4>... [--every 3]`

use anyhow::{Context, Result};
use ort::session::Session;
use ort::value::TensorRef;
use std::collections::BTreeMap;
use std::process::Command;

const MEAN: [f32; 3] = [0.485, 0.456, 0.406];
const STD: [f32; 3] = [0.229, 0.224, 0.225];

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let every: f64 = args
        .iter()
        .position(|a| a == "--every")
        .and_then(|i| args.get(i + 1))
        .and_then(|v| v.parse().ok())
        .unwrap_or(3.0);
    let files: Vec<&String> = args
        .iter()
        .skip(1)
        .filter(|a| a.ends_with(".mp4"))
        .collect();
    let model = std::path::Path::new(&args[0]);
    let side = tdash_perceive::detect::side_of(model);
    let env = ort::init().with_name("probe").build()?;
    let mut session = Session::builder(&env)?
        .with_intra_threads(6)
        .map_err(|e| anyhow::anyhow!("{e}"))?
        .commit_from_file(model)?;
    let mut hist: BTreeMap<usize, (usize, f32)> = BTreeMap::new();
    let mut input = vec![0f32; 3 * side * side];
    for file in files {
        let mut t = 0.0;
        loop {
            let out = Command::new("ffmpeg")
                .args(["-v", "error", "-ss", &format!("{t}"), "-i", file])
                .args(["-frames:v", "1", "-vf", &format!("scale={side}:{side}")])
                .args(["-f", "rawvideo", "-pix_fmt", "rgb24", "-"])
                .output()
                .context("ffmpeg")?;
            if out.stdout.len() != 3 * side * side {
                break;
            }
            let plane = side * side;
            for (i, px) in out.stdout.as_chunks::<3>().0.iter().enumerate() {
                for c in 0..3 {
                    input[c * plane + i] = (f32::from(px[c]) / 255.0 - MEAN[c]) / STD[c];
                }
            }
            let outputs = session.run(ort::inputs![
                "pixel_values" => TensorRef::from_array_view(([1, 3, side, side], &input[..]))?,
            ])?;
            let boxes = outputs["pred_boxes"].try_extract_tensor::<f32>()?.1;
            let (shape, logits) = outputs["logits"].try_extract_tensor::<f32>()?;
            let (queries, classes) = (shape[1] as usize, shape[2] as usize);
            for q in 0..queries {
                let row = &logits[q * classes..][..classes];
                let (id, &best) = row
                    .iter()
                    .enumerate()
                    .max_by(|a, b| a.1.total_cmp(b.1))
                    .expect("classes");
                let score = 1.0 / (1.0 + (-best).exp());
                if score < 0.4 {
                    continue;
                }
                let e = hist.entry(id).or_default();
                e.0 += 1;
                e.1 = e.1.max(score);
                if matches!(id, 10 | 11 | 13 | 14) {
                    let b = &boxes[q * 4..][..4];
                    println!(
                        "{file} t={t:.0} id={id} score={score:.2} box h={:.3} cy={:.3}",
                        b[3], b[1]
                    );
                }
            }
            t += every;
        }
    }
    println!("coco id: count (best score)");
    for (id, (n, s)) in hist {
        println!("{id:3}: {n:5} ({s:.2})");
    }
    Ok(())
}
