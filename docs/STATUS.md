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
whole-street splats. The pipeline, in order:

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
| Diffusion polish | `scripts/polish-clip.sh <drive> <start> <secs> <fps>` | `crates/enhance/REPORT.md` |

Run heavy jobs through `scripts/quiet.sh` (slow cores; `QUIET_DUTY=55` for
GPU jobs), one at a time: the user's fans must stay quiet at night.

## Found this session (2026-12-10)

- The grey fog in every splat came from **our own guessed starting points**
  above the horizon. With only followed points, buildings, signs and parked
  cars come out readable.
- Brush mixed its background colour into masked pixels (white frames round
  cars): one-line fix on branch `local/mask-background` in `~/code/brush`.
- The road atlas used telemetry poses and tinted frames; with the calibrated
  ones the lane paint, kerbs and crossings are sharp and line up.
- Guessed plants, terrain, lights, signs and drawn lanes are hidden where a
  window has `.whole` (`apps/viewer/src/real.rs`).

## Running / next step

Four bugs found by looking at all ten trained windows, fixed (04565e3 on):
boxes of cars right beside us were thrown away (so those cars were trained
into the street, laid on the road and missing from the view); `calibrate`
found no motion in windows starting at a clip's end (60, 120, 180, 240 s);
specks 0.3-0.4 m over our path; repeated frames from red lights.

1. Frozen on 2026-12-10 at 07:56, `tdash objects` at 20 of 300 s. Go on
   with `sh data/jobs/freeze.sh CONT` (and `caffeinate -is` beside it), or
   after a restart `sh data/jobs/post2.sh > /tmp/post2.log` and then
   `sh data/jobs/blast.sh > /tmp/blast.log`: boxes (35 min), poses, road,
   then all ten windows again, worst first (about 20 min each, full speed).
2. Compare the new tracks in `data/drives/.dev-obj` with the drive's, then
   install them.
3. Copy `.dev-calib`'s `stages/ground` and `stages/calib/poses.json` to the
   drive; `blast.sh` copies only the splats.
4. Car models (glTF), so other cars stop being one saloon; the user's friend
   may model the ego car.
5. Faster polish: 20 s a frame now. Motion-compensated smoothing.
6. Merge the stack to `main` when the user agrees.

## Known issues

- The far carriageway (over 14 m from our path) is noisy splats on grey.
- Tall trees smear from above, where no camera looked from.
- The overcast sky is assumed wherever there are whole-street splats.
- The night drive (`2025-12-21_20-59-54`, HW3, four cameras) has no rig yet.

## Open questions

- The user's car: HW3 (four cameras) or HW4 (six)? `tdash info` tells.
- Does a dashcam.tesla.com download keep the SEI telemetry? `tdash probe`
  answers it on one decrypted clip.
