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

### First smoothing (`--smooth`, removed)

Keeping more of the last output where the input barely moved got the ratio
from 1.33 to 1.16 at 0.5; more than that left ghost trees, and the verges
at speed got none. Replaced by `--carry`, below.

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

## On a rented L4, and steady (2026-12-10)

Candle on CUDA: 1.85 s a frame. The same weights exported to ONNX by PyTorch
(`scripts/colab/export-difix.py`, half precision, 1024x576) on ONNX Runtime:
**0.56 s**, same picture; used whenever `difix.onnx` is in the model folder
(build with `--features cuda`). PyTorch itself takes 0.43 s.

Flicker is now measured as what changes besides movement: the mean change
left after the last frame is moved along the flow. The 8 s clip from 75 s
(the renders themselves: 0.42):

| | Flicker | Look |
|---|---|---|
| plain Difix | 2.95 | best single frames; shimmers |
| last output blended in, `--carry 0.6` | 1.15 | as sharp |
| `--carry 0.8` | 0.67 | a little softer |

`--carry 0.7` is the default, between the two.

Tried and dropped, both worse the longer they run:

- The last polished frame fed back into the model's input: steady (1.0), but
  it invents paving tiles and raised kerbs and the colours drift.
- A real photograph from nearby as the model's second picture
  (`difix_ref`, `--refs`): worse still.

So the blend touches only what comes out of the model.

## Cars over the street

Difix repaints cars badly, so a clip is three renders (`--layer street`,
`cars`, `all`) and only the empty street is polished; `tdash over` lays cars,
lights, shadows and path over it: `all + (1 - mask) x (polished - street)`.
`scripts/polish-clip.sh` does all of it. 10 s of drive at 24 fps on the L4:
rendering 2.3 min, polishing 2.5 min (6.4 with training beside it), the rest
0.5 min.

## The whole drive (2026-12-10)

`scripts/polish-drive.sh` on the L4, 5 min at 24 fps in ten pieces of 30 s,
the next piece rendered while one is polished: about 11 min a piece (0.9 s a
frame with the render beside it, 0.56 s alone), 5 credits for the drive.

The street is all that is polished, so cars, lights and path can change
without it: with the frames kept (`KEEP=1`), delete a piece's `all` (and
`cars`, if shapes moved) and run `polish-clip.sh` again, 2 to 4 min a piece.
The polished street of the whole test drive is kept as video in
`clips/street/`: unpack a piece (`ffmpeg -i clips/street/0-30.mp4
-start_number 0 clips/0-30/polished/f-%03d.png`) to do the same for it.

Again on 2026-12-11, after the far land, the road across the median and the
cars: this time the Mac rendered (107 min, `QUIET_DUTY=55`) and the L4 only
polished (`scripts/colab/polish.sh`). 91 min of L4, **3.9 credits** (it waited
for the Mac's frames at times); laying the cars over on the Mac 3 min a piece.
Flicker of the first piece 1.36, as before.

## Our own model, live (2026-12-11)

Decision 0006. Pairs: 2,678 of what we draw and what a camera really took
from there; and 1,570 chase views, which have no photograph. `scripts/colab/`:

- `train.py` teaches Difix (LoRA, 291 places) with the pairs, and on chase
  views with judges that know what a photograph looks like. Off from the
  photograph on the 30 s held back (LPIPS): the drawing 0.421, plain Difix
  0.513, **ours 0.383**.
- `student.py` teaches `Quick`, 9.8 million numbers, to do the same to chase
  views, steadily: 4,300 steps in 15 min on an A100.

On the M5 Pro's GPU **19 ms a picture** (1024x576; the Neural Engine takes
70): 35 to 40 a second in the viewer (P, or `--photo`). Change from frame to
frame 1.26 times the drawing's own (Difix alone 1.47). 13.9 credits in all,
failures included.

What went wrong on the way:

- Judges alone: photographic, but lane dashes faded and the road went green.
- Held hard to the drawing: copied it, blur and all. Held to what plain Difix
  makes of the chase view, it came right.
- The teacher tints bands of road teal and pink; the student is shown its
  pictures with the drawing's broad colours put back.
- Core ML's cache goes by the model file's name: the untaught model kept
  running under the taught one's name. `crates/live` keys it by content now.

Not better yet: cars still look like models, trees our splats smear stay
smeared, and a wet-looking ground can appear where the splats are dark.
`cargo run --release -p tdash-live --example film` puts a film through it.
