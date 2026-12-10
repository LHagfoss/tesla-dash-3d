//! One-step diffusion polish of rendered frames with NVIDIA's Difix
//! (`nvidia/difix`: an SD-Turbo UNet and a VAE whose decoder also reads the
//! encoder's activations through four 1x1 "skip" convolutions, tuned with
//! LoRA). Inference only, on candle with Metal.
//!
//! One frame: VAE encode (mean) keeping the input of each encoder down
//! block, UNet once at t = 199 with the prompt "remove degradation", the
//! DDPM step to x0 (which at that single step is the closed form below),
//! then the decoder with the reversed skips added before each up block.
//! The structure follows Difix3D's `autoencoder_kl.py` and `model.py`
//! (Apache-2.0); the weights are under NVIDIA's licence (see
//! `THIRD_PARTY.md`).

use anyhow::{Context, Result, bail};
use candle_core::{DType, Device, Module, Tensor};
use candle_transformers::models::stable_diffusion as sd;
use std::path::Path;

pub mod flow;
pub mod image;
#[cfg(feature = "cuda")]
mod onnx;
pub mod over;
mod tokenizer;
mod two_view;
mod vae;

/// The timestep Difix was trained at.
const TIMESTEP: usize = 199;
const PROMPT: &str = "remove degradation";
const SCALING: f64 = 0.18215;

pub struct Difix {
    device: Device,
    vae: vae::Vae,
    unet: Unet,
    unet_dtype: DType,
    prompt: Tensor,
}

/// The model for a frame alone, or for a frame and a photograph.
enum Unet {
    One(sd::unet_2d::UNet2DConditionModel),
    Two(two_view::unet_2d::UNet2DConditionModel),
}

/// The Stable Diffusion 2.1 UNet.
fn two_view_config() -> two_view::unet_2d::UNet2DConditionModelConfig {
    let block = |out_channels, use_cross_attn, attention_head_dim| two_view::unet_2d::BlockConfig {
        out_channels,
        use_cross_attn,
        attention_head_dim,
    };
    two_view::unet_2d::UNet2DConditionModelConfig {
        blocks: vec![
            block(320, Some(1), 5),
            block(640, Some(1), 10),
            block(1280, Some(1), 20),
            block(1280, None, 20),
        ],
        center_input_sample: false,
        cross_attention_dim: 1024,
        downsample_padding: 1,
        flip_sin_to_cos: true,
        freq_shift: 0.,
        layers_per_block: 2,
        mid_block_scale_factor: 1.,
        norm_eps: 1e-5,
        norm_num_groups: 32,
        sliced_attention_size: None,
        use_linear_projection: true,
    }
}

/// Seconds spent in each stage of the last [`Difix::run`].
#[derive(Clone, Copy, Debug, Default)]
pub struct Timing {
    pub encode: f64,
    pub unet: f64,
    pub decode: f64,
}

impl Difix {
    /// Loads the model from a diffusers folder (`unet/`, `vae/`,
    /// `text_encoder/`, `tokenizer/`) onto the GPU. `half` runs the UNet in
    /// f16 and the VAE too (its config asks for f32: check for banding).
    /// `two` is for the model that also takes a photograph.
    pub fn load(dir: &Path, half: bool, two: bool) -> Result<Difix> {
        let device = if cfg!(feature = "cuda") {
            Device::new_cuda(0)?
        } else {
            Device::new_metal(0).unwrap_or(Device::Cpu)
        };
        let ids = tokenizer::encode(&dir.join("tokenizer"), PROMPT, 77)?;
        let clip_cfg = sd::clip::Config::v2_1();
        let clip = sd::build_clip_transformer(
            &clip_cfg,
            dir.join("text_encoder/model.safetensors"),
            &device,
            DType::F32,
        )
        .context("loading the text encoder")?;
        let ids = Tensor::new(ids.as_slice(), &device)?.unsqueeze(0)?;
        let unet_dtype = if half { DType::F16 } else { DType::F32 };
        let prompt = clip.forward(&ids)?.to_dtype(unet_dtype)?;
        drop(clip);

        let vae = vae::Vae::load(
            &dir.join("vae/diffusion_pytorch_model.safetensors"),
            &device,
            unet_dtype,
        )
        .context("loading the VAE")?;
        // Only the UNet part of the SD 2.1 config is used; its sizes are
        // filled in per call from the input.
        let file = dir.join("unet/diffusion_pytorch_model.safetensors");
        let unet = if two {
            let vs = unsafe {
                candle_nn::VarBuilder::from_mmaped_safetensors(&[file], unet_dtype, &device)?
            };
            two_view::unet_2d::UNet2DConditionModel::new(vs, 4, 4, false, two_view_config())
                .map(Unet::Two)
        } else {
            sd::StableDiffusionConfig::v2_1(None, None, None)
                .build_unet(file, &device, 4, false, unet_dtype)
                .map(Unet::One)
        }
        .context("loading the UNet")?;
        let prompt = if two {
            Tensor::cat(&[&prompt, &prompt], 0)?
        } else {
            prompt
        };
        Ok(Difix {
            device,
            vae,
            unet,
            unet_dtype,
            prompt,
        })
    }

    pub fn device(&self) -> &Device {
        &self.device
    }

    /// Polishes one image, `[1, 3, h, w]` in -1..1 (h and w multiples of
    /// 64), returning the same shape.
    /// With the two-picture model, `photo` is the second one (the image
    /// itself if there is none).
    pub fn run(&self, image: &Tensor, photo: Option<&Tensor>) -> Result<(Tensor, Timing)> {
        let (_, c, h, w) = image.dims4()?;
        if c != 3 || h % 64 != 0 || w % 64 != 0 {
            bail!("difix wants [1, 3, h, w] with h and w multiples of 64, got {c}x{h}x{w}");
        }
        let mut timing = Timing::default();
        let t0 = std::time::Instant::now();
        let x = image.to_device(&self.device)?.to_dtype(self.unet_dtype)?;
        let (z, skips) = self.vae.encode(&x)?;
        let z = match &self.unet {
            Unet::One(_) => z,
            Unet::Two(_) => {
                let y = match photo {
                    Some(p) => {
                        let p = p.to_device(&self.device)?.to_dtype(self.unet_dtype)?;
                        self.vae.encode(&p)?.0
                    }
                    None => z.clone(),
                };
                Tensor::cat(&[&z, &y], 0)?
            }
        };
        let z = (z.to_dtype(DType::F32)? * SCALING)?;
        sync(&self.device)?;
        timing.encode = t0.elapsed().as_secs_f64();

        let t1 = std::time::Instant::now();
        let (zz, t) = (z.to_dtype(self.unet_dtype)?, TIMESTEP as f64);
        let eps = match &self.unet {
            Unet::One(u) => u.forward(&zz, t, &self.prompt)?,
            Unet::Two(u) => u.forward(&zz, t, &self.prompt)?,
        }
        .to_dtype(DType::F32)?;
        let (z, eps) = (z.narrow(0, 0, 1)?, eps.narrow(0, 0, 1)?);
        let a = alpha_bar(TIMESTEP);
        let x0 = ((z - (eps * (1.0 - a).sqrt())?)? / a.sqrt())?;
        sync(&self.device)?;
        timing.unet = t1.elapsed().as_secs_f64();

        let t2 = std::time::Instant::now();
        let out = self
            .vae
            .decode(&(x0 / SCALING)?.to_dtype(self.unet_dtype)?, &skips)?
            .to_dtype(DType::F32)?
            .clamp(-1f32, 1f32)?;
        sync(&self.device)?;
        timing.decode = t2.elapsed().as_secs_f64();
        Ok((out, timing))
    }
}

/// What runs the model.
enum Engine {
    Candle(Box<Difix>),
    /// The whole model in one go: its time counts as the UNet's.
    #[cfg(feature = "cuda")]
    Onnx(onnx::Onnx),
}

impl Engine {
    fn polish(
        &mut self,
        img: &image::Rgb,
        photo: Option<&image::Rgb>,
    ) -> Result<(image::Rgb, Timing)> {
        match self {
            Engine::Candle(d) => {
                let photo = photo.map(|p| image::to_tensor(p, d.device())).transpose()?;
                let (out, timing) = d.run(&image::to_tensor(img, d.device())?, photo.as_ref())?;
                Ok((image::from_tensor(&out)?, timing))
            }
            #[cfg(feature = "cuda")]
            Engine::Onnx(o) => {
                let t = std::time::Instant::now();
                let out = o.run(img, photo)?;
                let timing = Timing {
                    unet: t.elapsed().as_secs_f64(),
                    ..Timing::default()
                };
                Ok((out, timing))
            }
        }
    }
}

fn sync(device: &Device) -> Result<()> {
    device.synchronize()?;
    Ok(())
}

/// Cumulative alpha of the scaled-linear schedule (betas 0.00085 to 0.012
/// over 1000 steps, linear in their square roots) at step `t`.
fn alpha_bar(t: usize) -> f64 {
    let (lo, hi) = (0.00085f64.sqrt(), 0.012f64.sqrt());
    (0..=t)
        .map(|i| {
            let b = lo + (hi - lo) * i as f64 / 999.0;
            1.0 - b * b
        })
        .product()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn alpha_bar_matches_the_scaled_linear_schedule() {
        // diffusers DDPMScheduler(beta_schedule="scaled_linear").alphas_cumprod
        assert!((alpha_bar(0) - 0.99915).abs() < 1e-6);
        assert!(
            (alpha_bar(199) - 0.755_238).abs() < 1e-5,
            "{}",
            alpha_bar(199)
        );
    }
}

/// Options for [`polish_files`].
pub struct Options {
    pub model: std::path::PathBuf,
    pub out: std::path::PathBuf,
    pub width: u32,
    pub height: u32,
    pub half: bool,
    /// How much of the last polished frame, moved along with the scene, goes
    /// into the model and into what comes out: 0 (none) to 1.
    pub carry: f32,
    /// Photographs to polish by, named like the frames that bring in a new
    /// one; they go with the two-picture model.
    pub refs: Option<std::path::PathBuf>,
    /// Temporal smoothing strength, 0 (off) to 1; see [`image::smooth`].
    pub smooth: f32,
    /// Take the model's outputs from this folder (`<name>-difix.png`, or
    /// `<name>.png`) instead of running it, to tune smoothing without the
    /// GPU.
    pub fixed: Option<std::path::PathBuf>,
}

/// The last frame counts for less the worse it matches, down to nothing
/// this far off (of 255).
const CARRY_TAU: f32 = 14.0;
/// The share of the last frame kept in the sky, where nothing moves.
const CARRY_SKY: f32 = 0.7;

/// The painted sky of the renders.
fn like_sky(p: &[u8]) -> bool {
    [166u8, 171, 174]
        .iter()
        .zip(p)
        .all(|(a, b)| a.abs_diff(*b) < 14)
}

/// A polished frame moved to where the scene is in the next one, and how
/// far to trust it at each pixel, by the renders before and now.
fn followed(
    before: &image::Rgb,
    polished: &image::Rgb,
    now: &image::Rgb,
) -> (image::Rgb, Vec<f32>) {
    let f = flow::flow(before, now);
    let t = flow::trust(&flow::carry(before, &f), now, CARRY_TAU);
    (flow::carry(polished, &f), t)
}

/// Input change (mean absolute, 0-255) at which smoothing stops.
const SMOOTH_TAU: f32 = 12.0;

/// Polishes PNG frames (sorted by name) into `opts.out`: `<name>.png` the
/// result and `<name>-pair.png` input above output. Prints the time per
/// stage and how much each frame changes from the one before, in and out
/// (more change out than in is flicker the model added).
pub fn polish_files(inputs: &[std::path::PathBuf], opts: &Options) -> Result<()> {
    if opts.width % 64 != 0 || opts.height % 64 != 0 {
        bail!("width and height must be multiples of 64");
    }
    std::fs::create_dir_all(&opts.out)?;
    let mut difix = match &opts.fixed {
        Some(_) => None,
        #[cfg(feature = "cuda")]
        None if opts.model.join(onnx::FILE).is_file() => Some(Engine::Onnx(onnx::Onnx::load(
            &opts.model.join(onnx::FILE),
            opts.refs.is_some(),
        )?)),
        None => {
            let t = std::time::Instant::now();
            let difix = Difix::load(&opts.model, opts.half, opts.refs.is_some())?;
            println!(
                "enhance: model loaded in {:.1} s on {:?}",
                t.elapsed().as_secs_f64(),
                difix.device()
            );
            Some(Engine::Candle(Box::new(difix)))
        }
    };
    let mut files = inputs.to_vec();
    files.sort();
    let mut prev: Option<(image::Rgb, image::Rgb)> = None;
    let mut photo: Option<image::Rgb> = None;
    let (mut sum_in, mut sum_out, mut pairs) = (0.0, 0.0, 0);
    let mut flicker = (0.0, 0.0);
    let mut total = Timing::default();
    for (i, path) in files.iter().enumerate() {
        let src = image::fit(&image::read_png(path)?, opts.width, opts.height);
        let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("frame");
        let (fix, timing) =
            match (&mut difix, &opts.fixed) {
                (Some(difix), _) => {
                    // The last frame where this one can be matched to it.
                    let last = match &prev {
                        Some((ps, po)) if opts.carry > 0.0 => Some(followed(ps, po, &src)),
                        _ => None,
                    };
                    let start =
                        match &last {
                            // Not the sky: fed back, it grows blobs.
                            Some((po, t)) => image::mix(&src, po, |i, p| {
                                if like_sky(p) { 0.0 } else { opts.carry * t[i] }
                            }),
                            None => src.copy(),
                        };
                    if let Some(file) = opts.refs.as_ref().map(|d| d.join(format!("{stem}.png")))
                        && file.is_file()
                    {
                        photo = Some(image::fit(
                            &image::read_png(&file)?,
                            opts.width,
                            opts.height,
                        ));
                    }
                    let (out, timing) = difix.polish(&start, photo.as_ref())?;
                    let out = match &last {
                        Some((po, t)) => {
                            let share: Vec<f32> = src
                                .data
                                .chunks_exact(3)
                                .zip(t)
                                .map(|(p, t)| t * if like_sky(p) { CARRY_SKY } else { opts.carry })
                                .collect();
                            image::mix(&out, po, |i, _| share[i])
                        }
                        None => out,
                    };
                    (out, timing)
                }
                (None, Some(dir)) => {
                    let raw = dir.join(format!("{stem}-difix.png"));
                    let file = if raw.is_file() {
                        raw
                    } else {
                        dir.join(format!("{stem}.png"))
                    };
                    let img = image::read_png(&file)?;
                    (image::fit(&img, opts.width, opts.height), Timing::default())
                }
                (None, None) => unreachable!("the model is loaded unless --fixed is given"),
            };
        let out = match (&prev, opts.smooth > 0.0) {
            (Some((ps, po)), true) => {
                image::write_png(&opts.out.join(format!("{stem}-difix.png")), &fix)?;
                image::smooth(ps, po, &src, &fix, opts.smooth, SMOOTH_TAU)
            }
            (None, true) => {
                image::write_png(&opts.out.join(format!("{stem}-difix.png")), &fix)?;
                fix
            }
            _ => fix,
        };
        image::write_png(&opts.out.join(format!("{stem}.png")), &out)?;
        let changed = image::mean_abs_diff(&src, &out);
        let mut line = format!(
            "enhance: {stem}: encode {:.0} ms, unet {:.0} ms, decode {:.0} ms, changed {changed:.1}",
            timing.encode * 1e3,
            timing.unet * 1e3,
            timing.decode * 1e3,
        );
        if let Some((ps, po)) = &prev {
            let (di, dout) = (
                image::mean_abs_diff(ps, &src),
                image::mean_abs_diff(po, &out),
            );
            line += &format!(", step in {di:.1} out {dout:.1}");
            sum_in += di;
            sum_out += dout;
            pairs += 1;
            let (moved, t) = followed(ps, po, &src);
            let (was, _) = followed(ps, ps, &src);
            flicker.0 += image::mean_diff_where(&was, &src, &t);
            flicker.1 += image::mean_diff_where(&moved, &out, &t);
        }
        println!("{line}");
        // The first frame pays for shader compilation; leave it out.
        if i > 0 || files.len() == 1 {
            total.encode += timing.encode;
            total.unet += timing.unet;
            total.decode += timing.decode;
        }
        prev = Some((src, out));
    }
    let n = (files.len().max(2) - 1) as f64;
    println!(
        "enhance: {} frames, mean encode {:.0} ms, unet {:.0} ms, decode {:.0} ms",
        files.len(),
        total.encode / n * 1e3,
        total.unet / n * 1e3,
        total.decode / n * 1e3
    );
    if pairs > 0 {
        println!(
            "enhance: frame-to-frame change in {:.2}, out {:.2} (ratio {:.2})",
            sum_in / pairs as f64,
            sum_out / pairs as f64,
            sum_out / sum_in.max(1e-9)
        );
        println!(
            "enhance: flicker (change besides movement) in {:.2}, out {:.2}",
            flicker.0 / pairs as f64,
            flicker.1 / pairs as f64
        );
    }
    Ok(())
}
