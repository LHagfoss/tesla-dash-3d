# Running on a rented Colab GPU

The Colab command-line tool lives on another machine; `rx` sends a shell
script through it (`rx <<< 'nvidia-smi'`), `watch` follows `/content/run.log`.

1. `colab new -s tdash --gpu G4` (else A100, else L4). One GPU at a time.
2. `colab upload` of `src.tgz` (`git ls-files`, no docs), `meta.tgz` (the
   drive's `drive.json` with its paths under `/content/tdash/`,
   `telemetry.jsonl`, `stages/calib`, `stages/objects/rig.json`), in parts
   under about 5 MB, and `brush.patch`; then `setup.sh`. The videos come
   straight from the public dataset.
3. `run.sh 60 120 ...`: boxes, colours, the windows starting at those
   seconds, the road. Results in `/content/out`, fetched with
   `colab download`.
4. `colab stop -s tdash`. It costs credits until then.

Only the polish: render the frames on the Mac (`STEP=render
scripts/polish-clip.sh`, 11 min a piece of 30 s, quiet), send each `street`
as a near-lossless 1024x576 video and run `polish.sh <piece> ...`. It builds
only `tdash` (6 min) and takes 8 min a piece. Fetched as video, unpack it
into the piece's `polished/` and run `polish-clip.sh` again.

Found out the hard way:

- SSH is refused (403) on this machine type; `colab exec` works.
- Vulkan (Brush) needs an ICD file naming `libEGL_nvidia.so.0`; the GLX
  library has no Vulkan entry points without a screen.
- Two sessions at once: `TooManyAssignmentsError`. H100 is not in the plan.
