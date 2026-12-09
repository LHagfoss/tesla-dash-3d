# Enhance: one-step Difix polish

`tdash enhance <frames.png...> --out <dir> [--half]` runs NVIDIA's Difix
(`nvidia/difix`, single view; weights in `data/models/difix/`, NVIDIA
licence, research and evaluation only, see `THIRD_PARTY.md`) on rendered
frames with candle 0.11.1 on Metal. Viewer frames without the overlay:
`tdash-viewer <drive> --start <s> --shot out.png --shot-clean --shots 8
--shot-step 0.1`.

## Port

- Prompt "remove degradation" through the SD 2.1 CLIP text encoder
  (candle's `v2_1` config, 23 layers, padded with `!`), tokenised by a
  small BPE over the model's `vocab.json` and `merges.txt`.
- VAE (`src/vae.rs`): encoder keeps the input of each down block; the
  latent is the mean (no sampling, so the same frame gives the same
  output). Decoder adds `skip_conv_1..4` of the reversed activations
  (gamma 1) before each up block. peft LoRA (rank 4, alpha 8) is folded
  into the decoder weights at load: W + 2 B A.
- UNet (candle's SD 2.1 UNet) once at t = 199, then x0 = (z - sqrt(1 - a)
  eps) / sqrt(a) with a = 0.7552 (scaled-linear betas). That is what the
  DDPM step does at a single trailing step (variance 0).
- Input is centre-cropped and resized to 1024x576, in -1..1.

## Numbers (M5 Pro, 24 GB)

| Run | Encode | UNet | Decode | Peak memory |
|---|---|---|---|---|
| f32, candle's VAE blocks | out of memory (18.5 GB peak, then a Metal OOM) | | | |
| f32, strip convs | 3.8 s | 1.1 s | 6.0 s | 16.7 GB |

Candle's Metal conv2d always unfolds its whole input (im2col): a 3x3 conv
over 256 channels at 1024x576 needs 5.4 GB. The VAE's full- and
half-size blocks are written out here and run their convs in row strips
of about 256 MB.

First frame (`atlas-296`, chase view on the photo road): the smeared verge
becomes clean grass and pavement and the lane markings sharpen; text in
the overlay is garbled, so frames go in without it (`--shot-clean`).
