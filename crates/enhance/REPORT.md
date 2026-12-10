# Enhance: one-step Difix polish

`tdash enhance <frames.png...> --out <dir> [--half]` runs NVIDIA's Difix
(`nvidia/difix`, single view; weights in `data/models/difix/`, NVIDIA
licence, research and evaluation only, see `THIRD_PARTY.md`) on rendered
frames with candle 0.11.1 on Metal. Viewer frames without the overlay:
`tdash-viewer <drive> --start <s> --shot out.png --shot-clean --shots 8
--shot-step 0.1` (captures wait until the splats are loaded and settled).
A whole clip, rendered, polished and encoded side by side:
`scripts/polish-clip.sh <drive> <start> [secs] [fps] [smooth]`.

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

### Temporal smoothing (`--smooth`)

Where the input barely moved since the last frame (3x3 mean change under
12 of 255), keep more of the last output: out = fix + w (prev_out - fix),
w = smooth (1 - change / 12). CPU only, after the model; `--fixed <dir>`
reruns it on saved outputs without the GPU. 19 frames 0.1 s apart from
160.5 s (splat window w150-30, chase view):

| `--smooth` | Step in | Step out | Ratio | Look |
|---|---|---|---|---|
| 0 | 9.54 | 12.67 | 1.33 | trees shimmer |
| 0.5 | 9.54 | 11.02 | 1.16 | faint double outline on tree tops against the sky |
| 0.7 | 9.54 | 10.36 | 1.09 | visible ghost trees |
| 0.85 | 9.54 | 9.94 | 1.04 | ghosting |

0.5 is the clip default (`scripts/polish-clip.sh`). Moving content (the
verges at speed) gets no smoothing this way; that needs motion
compensation (flow, or the splat render's own depth and pose).

That run took 22 s a frame (encode 7.1, UNet 2.1, decode 12.5 s), twice
the earlier 11 s, on an idle machine; not yet explained.

Candle's Metal conv2d always unfolds its whole input (im2col): a 3x3 conv
over 256 channels at 1024x576 needs 5.4 GB. The VAE's full- and
half-size blocks are written out here and run their convs in row strips
of about 256 MB.

First frame (`atlas-296`, chase view on the photo road): the smeared verge
becomes clean grass and pavement and the lane markings sharpen; text in
the overlay is garbled, so frames go in without it (`--shot-clean`).

## On the calibrated street (2026-12-10)

The same model on renders of whole-street splats and the new road atlas
(11 s, chase view): shop fronts, parked cars, kerbs and the crossing come out
as a photograph with the layout unchanged (mean change 8.1 of 255, against
10.5 before). What it gets to start from matters more than the model did.
