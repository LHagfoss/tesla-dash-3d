//! The Difix VAE: diffusers' `AutoencoderKL` with skip convs from the
//! encoder into the decoder and LoRA merged into the decoder's weights.
//!
//! The blocks that work at full and half resolution are written out here
//! rather than taken from candle, because candle's Metal conv2d unfolds its
//! whole input first (im2col): a 3x3 conv over 256 channels at 576x1024
//! needs a 5.4 GB buffer and the VAE peaked at 18.5 GB. [`Conv`] runs in
//! row strips so the unfolded buffer stays near [`STRIP_BYTES`]. On NVIDIA
//! cuDNN unfolds nothing, so convs run whole. The middle blocks (1/8 size)
//! are candle's.

use anyhow::{Context, Result};
use candle_core::{DType, Device, Tensor};
use candle_nn as nn;
use candle_transformers::models::stable_diffusion::unet_2d_blocks::{
    UNetMidBlock2D, UNetMidBlock2DConfig,
};
use std::collections::HashMap;
use std::path::Path;

const CHANNELS: [usize; 4] = [128, 256, 512, 512];
/// Skip activations are scaled by this before the skip convs (config `gamma`).
const GAMMA: f64 = 1.0;
/// peft's default `lora_alpha` (8) over the rank (4).
const LORA_SCALE: f64 = 8.0 / 4.0;
/// Target size of one strip's unfolded input.
const STRIP_BYTES: usize = 256 << 20;
const EPS: f64 = 1e-6;

/// A conv2d with explicit zero padding (top, bottom, left, right), run in
/// strips of output rows.
struct Conv {
    weight: Tensor,
    bias: Option<Tensor>,
    stride: usize,
    pad: [usize; 4],
}

impl Conv {
    fn load(vs: &nn::VarBuilder, cin: usize, cout: usize, k: usize, bias: bool) -> Result<Conv> {
        let weight = vs.get((cout, cin, k, k), "weight")?;
        let bias = if bias {
            Some(vs.get(cout, "bias")?.reshape((1, cout, 1, 1))?)
        } else {
            None
        };
        let p = k / 2;
        Ok(Conv {
            weight,
            bias,
            stride: 1,
            pad: [p; 4],
        })
    }

    fn forward(&self, x: &Tensor) -> Result<Tensor> {
        if x.device().is_cuda() {
            return self.forward_whole(x);
        }
        let budget = std::env::var("TDASH_STRIP_MB")
            .ok()
            .and_then(|v| v.parse::<usize>().ok())
            .map_or(STRIP_BYTES, |mb| mb << 20);
        self.forward_in_strips(x, budget)
    }

    fn forward_whole(&self, x: &Tensor) -> Result<Tensor> {
        let [t, b, l, r] = self.pad;
        let y = if [b, l, r] == [t; 3] {
            x.conv2d(&self.weight, t, self.stride, 1, 1)?
        } else {
            x.pad_with_zeros(2, t, b)?.pad_with_zeros(3, l, r)?.conv2d(
                &self.weight,
                0,
                self.stride,
                1,
                1,
            )?
        };
        Ok(match &self.bias {
            Some(b) => y.broadcast_add(b)?,
            None => y,
        })
    }

    /// `forward` with strips whose unfolded input stays near `budget`
    /// bytes. Each strip is padded on its own: padding the whole input
    /// first copied it twice for every conv.
    fn forward_in_strips(&self, x: &Tensor, budget: usize) -> Result<Tensor> {
        let [t, b, l, r] = self.pad;
        let (_, cin, in_h, in_w) = x.dims4()?;
        let (h, w) = (in_h + t + b, in_w + l + r);
        let (_, _, k, _) = self.weight.dims4()?;
        let s = self.stride;
        let out_h = (h - k) / s + 1;
        let out_w = (w - k) / s + 1;
        let row_bytes = out_w * cin * k * k * x.dtype().size_in_bytes();
        let rows = (budget / row_bytes.max(1)).clamp(1, out_h);
        let mut parts = Vec::with_capacity(out_h.div_ceil(rows));
        let mut r0 = 0;
        while r0 < out_h {
            let r1 = (r0 + rows).min(out_h);
            // Rows [i0, i1) of the padded input: those inside the image,
            // and zero rows above or below it.
            let (i0, i1) = (r0 * s, (r1 - 1) * s + k);
            let (a0, a1) = (i0.max(t) - t, (i1.min(t + in_h)).max(t) - t);
            let strip = x
                .narrow(2, a0, a1 - a0)?
                .pad_with_zeros(2, t.saturating_sub(i0), i1.saturating_sub(t + in_h))?
                .pad_with_zeros(3, l, r)?;
            parts.push(strip.conv2d(&self.weight, 0, s, 1, 1)?);
            r0 = r1;
        }
        let y = if parts.len() == 1 {
            parts.pop().context("one strip")?
        } else {
            Tensor::cat(&parts, 2)?
        };
        Ok(match &self.bias {
            Some(b) => y.broadcast_add(b)?,
            None => y,
        })
    }
}

/// A nearest x2 upsample followed by a 3x3 conv (padding 1), as four 2x2
/// convs on the small image, one per output pixel parity.
///
/// After the upsample, the conv's three taps along an axis read only two
/// different source pixels: for an even output row 2i they are rows i-1,
/// i, i; for an odd row 2i+1 they are i, i, i+1. Adding the weights of
/// taps that read the same pixel gives the same sums with 4 products per
/// output value instead of 9 (and an unfolded buffer 4/9 the size); the
/// result differs from the plain way only by float rounding. These convs
/// are 28 % of the decoder's arithmetic.
struct Upsample {
    /// `phases[a][b]` gives output rows of parity `a`, columns of parity `b`.
    phases: [[Conv; 2]; 2],
    /// The 3x3 conv itself, for NVIDIA.
    conv: Conv,
}

impl Upsample {
    fn new(conv: Conv) -> Result<Upsample> {
        let (_, _, k, _) = conv.weight.dims4()?;
        anyhow::ensure!(
            k == 3 && conv.stride == 1 && conv.pad == [1; 4],
            "an upsample conv is 3x3, stride 1, padding 1"
        );
        // The two taps along `dim` for output parity `a`.
        let fold = |w: &Tensor, dim: usize, a: usize| -> Result<Tensor> {
            let tap = |i: usize| w.narrow(dim, i, 1);
            let pair = if a == 0 {
                [tap(0)?, (tap(1)? + tap(2)?)?]
            } else {
                [(tap(0)? + tap(1)?)?, tap(2)?]
            };
            Ok(Tensor::cat(&pair, dim)?)
        };
        let phase = |a: usize, b: usize| -> Result<Conv> {
            Ok(Conv {
                weight: fold(&fold(&conv.weight, 2, a)?, 3, b)?.contiguous()?,
                bias: None,
                stride: 1,
                // Parity 0 reads the pixel before and the pixel itself;
                // parity 1 the pixel itself and the one after.
                pad: [1 - a, a, 1 - b, b],
            })
        };
        Ok(Upsample {
            phases: [[phase(0, 0)?, phase(0, 1)?], [phase(1, 0)?, phase(1, 1)?]],
            conv,
        })
    }

    fn forward(&self, x: &Tensor) -> Result<Tensor> {
        let (n, _, h, w) = x.dims4()?;
        if x.device().is_cuda() {
            return self.conv.forward(&x.upsample_nearest2d(2 * h, 2 * w)?);
        }
        let mut rows = Vec::with_capacity(2);
        for pair in &self.phases {
            let (even, odd) = (pair[0].forward(x)?, pair[1].forward(x)?);
            let c = even.dim(1)?;
            // Columns interleaved: (n, c, h, w, 2) read as (n, c, h, 2w).
            rows.push(Tensor::stack(&[even, odd], 4)?.reshape((n, c, h, 2 * w))?);
        }
        let c = rows[0].dim(1)?;
        // Rows interleaved: (n, c, h, 2, 2w) read as (n, c, 2h, 2w).
        let y = Tensor::stack(&rows, 3)?.reshape((n, c, 2 * h, 2 * w))?;
        Ok(match &self.conv.bias {
            Some(b) => y.broadcast_add(b)?,
            None => y,
        })
    }
}

/// diffusers `ResnetBlock2D` without a time embedding.
struct Resnet {
    norm1: nn::GroupNorm,
    conv1: Conv,
    norm2: nn::GroupNorm,
    conv2: Conv,
    shortcut: Option<Conv>,
}

impl Resnet {
    fn load(vs: &nn::VarBuilder, cin: usize, cout: usize) -> Result<Resnet> {
        Ok(Resnet {
            norm1: nn::group_norm(32, cin, EPS, vs.pp("norm1"))?,
            conv1: Conv::load(&vs.pp("conv1"), cin, cout, 3, true)?,
            norm2: nn::group_norm(32, cout, EPS, vs.pp("norm2"))?,
            conv2: Conv::load(&vs.pp("conv2"), cout, cout, 3, true)?,
            shortcut: if cin != cout {
                Some(Conv::load(&vs.pp("conv_shortcut"), cin, cout, 1, true)?)
            } else {
                None
            },
        })
    }

    fn forward(&self, x: &Tensor) -> Result<Tensor> {
        let h = self
            .conv1
            .forward(&nn::ops::silu(&x.apply(&self.norm1)?)?)?;
        let h = self
            .conv2
            .forward(&nn::ops::silu(&h.apply(&self.norm2)?)?)?;
        let skip = match &self.shortcut {
            Some(c) => c.forward(x)?,
            None => x.clone(),
        };
        Ok((skip + h)?)
    }
}

/// `DownEncoderBlock2D` / `UpDecoderBlock2D`: resnets, then a stride-2
/// conv (padded right and bottom, as diffusers does with padding 0) or a
/// nearest x2 upsample and conv.
struct Block {
    resnets: Vec<Resnet>,
    down: Option<Conv>,
    up: Option<Upsample>,
}

impl Block {
    fn down(vs: &nn::VarBuilder, cin: usize, cout: usize, sample: bool) -> Result<Block> {
        let resnets = (0..2)
            .map(|i| {
                Resnet::load(
                    &vs.pp("resnets").pp(i.to_string()),
                    if i == 0 { cin } else { cout },
                    cout,
                )
            })
            .collect::<Result<_>>()?;
        let down = if sample {
            let mut c = Conv::load(&vs.pp("downsamplers.0.conv"), cout, cout, 3, true)?;
            c.stride = 2;
            c.pad = [0, 1, 0, 1];
            Some(c)
        } else {
            None
        };
        Ok(Block {
            resnets,
            down,
            up: None,
        })
    }

    fn up(vs: &nn::VarBuilder, cin: usize, cout: usize, sample: bool) -> Result<Block> {
        let resnets = (0..3)
            .map(|i| {
                Resnet::load(
                    &vs.pp("resnets").pp(i.to_string()),
                    if i == 0 { cin } else { cout },
                    cout,
                )
            })
            .collect::<Result<_>>()?;
        let up = if sample {
            Some(Upsample::new(Conv::load(
                &vs.pp("upsamplers.0.conv"),
                cout,
                cout,
                3,
                true,
            )?)?)
        } else {
            None
        };
        Ok(Block {
            resnets,
            down: None,
            up,
        })
    }

    fn forward(&self, x: &Tensor) -> Result<Tensor> {
        let mut x = x.clone();
        for r in &self.resnets {
            x = r.forward(&x)?;
        }
        if let Some(c) = &self.down {
            x = c.forward(&x)?;
        }
        if let Some(up) = &self.up {
            x = up.forward(&x)?;
        }
        Ok(x)
    }
}

pub struct Vae {
    conv_in: Conv,
    down: Vec<Block>,
    mid: UNetMidBlock2D,
    norm_out: nn::GroupNorm,
    conv_out: Conv,
    quant: Conv,
    post_quant: Conv,
    dec_in: Conv,
    dec_mid: UNetMidBlock2D,
    up: Vec<Block>,
    skips: Vec<Conv>,
    dec_norm_out: nn::GroupNorm,
    dec_out: Conv,
}

impl Vae {
    pub fn load(path: &Path, device: &Device, dtype: DType) -> Result<Vae> {
        let raw = candle_core::safetensors::load(path, &Device::Cpu)?;
        let vs = nn::VarBuilder::from_tensors(merge_lora(raw)?, dtype, device);
        let mid_cfg = || UNetMidBlock2DConfig {
            resnet_eps: EPS,
            output_scale_factor: 1.,
            attn_num_head_channels: None,
            resnet_groups: Some(32),
            ..Default::default()
        };
        let last = CHANNELS[3];

        let e = vs.pp("encoder");
        let conv_in = Conv::load(&e.pp("conv_in"), 3, CHANNELS[0], 3, true)?;
        let down = (0..4)
            .map(|i| {
                Block::down(
                    &e.pp("down_blocks").pp(i.to_string()),
                    CHANNELS[i.max(1) - 1],
                    CHANNELS[i],
                    i < 3,
                )
            })
            .collect::<Result<_>>()?;
        let mid = UNetMidBlock2D::new(e.pp("mid_block"), last, None, mid_cfg())?;
        let norm_out = nn::group_norm(32, last, EPS, e.pp("conv_norm_out"))?;
        let conv_out = Conv::load(&e.pp("conv_out"), last, 8, 3, true)?;
        let quant = Conv::load(&vs.pp("quant_conv"), 8, 8, 1, true)?;
        let post_quant = Conv::load(&vs.pp("post_quant_conv"), 4, 4, 1, true)?;

        let d = vs.pp("decoder");
        let dec_in = Conv::load(&d.pp("conv_in"), 4, last, 3, true)?;
        let dec_mid = UNetMidBlock2D::new(d.pp("mid_block"), last, None, mid_cfg())?;
        let rev: Vec<usize> = CHANNELS.iter().rev().copied().collect();
        let up = (0..4)
            .map(|i| {
                Block::up(
                    &d.pp("up_blocks").pp(i.to_string()),
                    rev[i.max(1) - 1],
                    rev[i],
                    i < 3,
                )
            })
            .collect::<Result<_>>()?;
        // skip_conv_k maps the k-th reversed encoder activation onto the
        // channels entering up block k-1.
        let skip_io = [(512, 512), (256, 512), (128, 512), (128, 256)];
        let skips = skip_io
            .into_iter()
            .enumerate()
            .map(|(k, (cin, cout))| {
                Conv::load(&d.pp(format!("skip_conv_{}", k + 1)), cin, cout, 1, false)
            })
            .collect::<Result<_>>()?;
        let dec_norm_out = nn::group_norm(32, CHANNELS[0], EPS, d.pp("conv_norm_out"))?;
        let dec_out = Conv::load(&d.pp("conv_out"), CHANNELS[0], 3, 3, true)?;
        Ok(Vae {
            conv_in,
            down,
            mid,
            norm_out,
            conv_out,
            quant,
            post_quant,
            dec_in,
            dec_mid,
            up,
            skips,
            dec_norm_out,
            dec_out,
        })
    }

    /// The latent mean and the input of each down block.
    pub fn encode(&self, x: &Tensor) -> Result<(Tensor, Vec<Tensor>)> {
        let mut x = self.conv_in.forward(x)?;
        let mut skips = Vec::with_capacity(4);
        for block in &self.down {
            skips.push(x.clone());
            x = block.forward(&x)?;
        }
        let x = self.mid.forward(&x, None)?.apply(&self.norm_out)?;
        let moments = self
            .quant
            .forward(&self.conv_out.forward(&nn::ops::silu(&x)?)?)?;
        Ok((moments.narrow(1, 0, 4)?, skips))
    }

    pub fn decode(&self, z: &Tensor, skips: &[Tensor]) -> Result<Tensor> {
        let z = self.dec_in.forward(&self.post_quant.forward(z)?)?;
        let mut x = self.dec_mid.forward(&z, None)?;
        for (i, block) in self.up.iter().enumerate() {
            let skip = &skips[skips.len() - 1 - i];
            x = (x + self.skips[i].forward(&(skip * GAMMA)?)?)?;
            x = block.forward(&x)?;
        }
        let x = nn::ops::silu(&x.apply(&self.dec_norm_out)?)?;
        self.dec_out.forward(&x)
    }
}

/// Folds peft LoRA pairs (`<m>.lora_A.vae_skip.weight`,
/// `<m>.lora_B.vae_skip.weight`) into `<m>.base_layer.weight` as
/// W + scale * B A, and renames `<m>.base_layer.*` to `<m>.*`.
fn merge_lora(mut raw: HashMap<String, Tensor>) -> Result<HashMap<String, Tensor>> {
    const A: &str = ".lora_A.vae_skip.weight";
    const B: &str = ".lora_B.vae_skip.weight";
    let modules: Vec<String> = raw
        .keys()
        .filter_map(|k| k.strip_suffix(A).map(str::to_string))
        .collect();
    for m in &modules {
        let a = raw.remove(&format!("{m}{A}")).context("lora A")?;
        let b = raw
            .remove(&format!("{m}{B}"))
            .with_context(|| format!("{m}: lora B"))?;
        let key = format!("{m}.base_layer.weight");
        let w = raw
            .remove(&key)
            .with_context(|| format!("{m}: base weight"))?;
        let rank = a.dim(0)?;
        let delta = b
            .reshape((b.dim(0)?, rank))?
            .matmul(&a.reshape((rank, ()))?)?
            .reshape(w.shape())?;
        raw.insert(key, (w + (delta * LORA_SCALE)?)?);
    }
    Ok(raw
        .into_iter()
        .map(|(k, v)| (k.replace(".base_layer.", "."), v))
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lora_folds_into_the_base_weight() -> Result<()> {
        let d = Device::Cpu;
        let mut raw = HashMap::new();
        raw.insert(
            "m.base_layer.weight".to_string(),
            Tensor::zeros((2, 3, 1, 1), DType::F32, &d)?,
        );
        raw.insert(
            "m.base_layer.bias".to_string(),
            Tensor::ones(2, DType::F32, &d)?,
        );
        raw.insert(
            "m.lora_A.vae_skip.weight".to_string(),
            Tensor::new(&[[1f32, 2., 3.]], &d)?.reshape((1, 3, 1, 1))?,
        );
        raw.insert(
            "m.lora_B.vae_skip.weight".to_string(),
            Tensor::new(&[[1f32], [10.]], &d)?.reshape((2, 1, 1, 1))?,
        );
        let out = merge_lora(raw)?;
        let w = out["m.weight"].flatten_all()?.to_vec1::<f32>()?;
        assert_eq!(w, vec![2., 4., 6., 20., 40., 60.]);
        assert!(out.contains_key("m.bias"));
        assert_eq!(out.len(), 2);
        Ok(())
    }

    fn max_diff(a: &Tensor, b: &Tensor) -> Result<f32> {
        assert_eq!(a.dims(), b.dims());
        Ok((a - b)?.abs()?.max_all()?.to_scalar::<f32>()?)
    }

    /// Strips give the same answer as one conv over the padded input, for
    /// plain, stride-2 padded and 1x1 convs, whatever the strip height.
    #[test]
    fn strips_match_a_single_conv() -> Result<()> {
        let d = Device::Cpu;
        let x = Tensor::randn(0f32, 1., (1, 3, 11, 7), &d)?;
        for (k, stride, pad) in [(3, 1, [1; 4]), (3, 2, [0, 1, 0, 1]), (1, 1, [0; 4])] {
            let weight = Tensor::randn(0f32, 1., (2, 3, k, k), &d)?;
            let conv = Conv {
                weight: weight.clone(),
                bias: None,
                stride,
                pad,
            };
            let [t, b, l, r] = pad;
            let want = x
                .pad_with_zeros(2, t, b)?
                .pad_with_zeros(3, l, r)?
                .conv2d(&weight, 0, stride, 1, 1)?;
            // One output row needs 7 * 3 * 9 * 4 bytes of unfolded input
            // at most: budgets for strips of one row, a few rows, and all.
            for budget in [1, 2000, 1 << 20] {
                let diff = max_diff(&conv.forward_in_strips(&x, budget)?, &want)?;
                assert!(diff < 1e-5, "k {k} stride {stride} budget {budget}: {diff}");
            }
        }
        Ok(())
    }

    /// The four 2x2 convs on the small image give what the 3x3 conv gives
    /// on the upsampled one, borders included.
    fn upsample_matches(d: &Device, tol: f32) -> Result<()> {
        let x = Tensor::randn(0f32, 1., (1, 5, 6, 9), d)?;
        let weight = Tensor::randn(0f32, 1., (4, 5, 3, 3), d)?;
        let bias = Tensor::randn(0f32, 1., (1, 4, 1, 1), d)?;
        let want = x
            .upsample_nearest2d(12, 18)?
            .conv2d(&weight, 1, 1, 1, 1)?
            .broadcast_add(&bias)?;
        let up = Upsample::new(Conv {
            weight,
            bias: Some(bias),
            stride: 1,
            pad: [1; 4],
        })?;
        let diff = max_diff(&up.forward(&x)?, &want)?;
        assert!(diff < tol, "{diff}");
        Ok(())
    }

    #[test]
    fn folded_upsample_matches_upsample_then_conv() -> Result<()> {
        upsample_matches(&Device::Cpu, 1e-4)
    }

    /// The same on the GPU (a few kilobytes): `cargo test -p tdash-enhance
    /// -- --ignored`.
    #[test]
    #[ignore = "needs Metal"]
    fn folded_upsample_matches_on_metal() -> Result<()> {
        upsample_matches(&Device::new_metal(0)?, 1e-4)
    }
}
