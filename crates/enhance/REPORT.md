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
| f32, 8 clean frames, mean | 3.3 s | 1.3 s | 7.8 s | 17.5 GB |
| f16 UNet and VAE (`--half`) | 3.5 s | 1.3 s | 7.8 s | 17.5 GB |
| f16, 1 GB strips (`TDASH_STRIP_MB=1024`) | 3.7 s | 1.3 s | 8.0 s | 16.8 GB |

Half precision and bigger strips do not help: the time is not in the conv
maths but around it (padding and strip copies of whole activations, group
norm at full size). Next: profile the decoder, pad once per strip instead
of the whole tensor.

Flicker, 8 frames 0.1 s apart at 165 s: consecutive inputs differ by 7.35
(mean absolute, 0-255), outputs by 10.78, ratio 1.47. Every frame changes
by about 10.5 from its input. Difix adds flicker of its own; it will need
temporal smoothing (or the reference-view model) for video.

Candle's Metal conv2d always unfolds its whole input (im2col): a 3x3 conv
over 256 channels at 1024x576 needs 5.4 GB. The VAE's full- and
half-size blocks are written out here and run their convs in row strips
of about 256 MB.

First frame (`atlas-296`, chase view on the photo road): the smeared verge
becomes clean grass and pavement and the lane markings sharpen; text in
the overlay is garbled, so frames go in without it (`--shot-clean`).
