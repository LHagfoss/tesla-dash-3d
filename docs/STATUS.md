# Status

Read this first. Update it at the end of every session: keep it under a page,
replace what is stale instead of appending a log.

Updated: 2026-12-10

## Where we are

Goal agreed with the user: offline processing plus the viewer as close to the
in-car "generative" view as we can get; live input later. Everything is on
`feat/splat-calibration` (the whole stack; nothing is merged to `main`).

The day drive (`data/drives/cfahlgren1`, public, CC BY 4.0, Model Y HW4, six
cameras, 5 min) now shows the real street from the chase camera where it has
whole-street splats, polished by diffusion, with
3D cars, lights and the path laid over it (shown to the user, who likes it).
The pipeline, in order:

| Stage | Command | Report |
|---|---|---|
| Ingest | `tdash ingest <folder>` | `docs/PLAN.md` |
| Lanes | `tdash lanes <drive>` | `crates/perceive/REPORT.md` |
| Cars, lights | `tdash objects <drive> --model data/models/rfdetr/rfdetr_medium.onnx` (`--retrack`: a second) | same |
| Cameras, motion | `tdash calibrate <drive> --windows ...`, then `--poses-only` | `crates/calib/REPORT.md` |
| Car colours | `tdash paint <drive>` (again after every `objects`) | |
| Photo road | `tdash ground <drive>` (1-4 min; uses the poses) | `crates/splat/REPORT.md` |
| Street splats | `scripts/splat-drive.sh <drive>` (about 40 min a 30 s window, quiet) | same |
| Viewer | `cargo run -p tdash-viewer -- <drive> --start <s>` | `apps/viewer/REPORT.md` |
| Traffic lights | `tdash lights <drive>` (again after every `objects`) | |
| Diffusion clip | `scripts/polish-clip.sh <drive> <start> <secs>`: polished street, sharp cars over it | `crates/enhance/REPORT.md` |

Run heavy jobs through `scripts/quiet.sh` (slow cores; `QUIET_DUTY=55` for
GPU jobs), one at a time: the user's fans must stay quiet at night.

## Found (2026-12-10)

- The grey fog in splats came from our own guessed starting points above the
  horizon; the blurred road from telemetry poses. Both fixed.
- Difix on ONNX Runtime: 0.56 s a frame on an L4 (12 to 22 s on the Mac).
  Only its output may be steadied (`--carry`); feeding frames or real photos
  back in makes it invent things. `crates/enhance/REPORT.md`.
- Cars half out of a camera's picture were placed up to 10 m off and between
  lanes; now in the next lane by the end that shows (0810941).

## Running / next step

A Colab GPU (L4, session `tdash`, 2.73 credits an hour; the user allows 40
in all, from 189, so stop at 149) trains the ten 30 s windows in the order
60 90 120 150 30 0 180 210 240 270, then rebuilds the road. How:
`scripts/colab/README.md`. `saver` on the VPS fetches what is finished.

1. When all are trained: render the whole drive with `polish-clip.sh` in
   30 s pieces (`GAP=0.1`, about 2.5 h), join, show the user.
2. Copy splats, ground, `calib/poses.json` and objects to the drive here.
3. **Stop the session** (`colab stop -s tdash`) and the saver.
4. Merge the stack to `main` when the user agrees.

## Known issues

- The far carriageway (over 14 m from our path) is noisy splats on grey.
- Flat grey-green patches left of the road, where no camera looked.
- Tall trees smear from above, where no camera looked from.
- The overcast sky is assumed wherever there are whole-street splats.
- The night drive (`2025-12-21_20-59-54`, HW3, four cameras) has no rig yet.

## Open questions

- The user's car: HW3 (four cameras) or HW4 (six)? `tdash info` tells.
- Does a dashcam.tesla.com download keep the SEI telemetry? `tdash probe`
  answers it on one decrypted clip.
