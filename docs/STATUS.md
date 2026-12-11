# Status

Read this first. Update it at the end of every session: keep it under a page,
replace what is stale instead of appending a log.

Updated: 2026-12-11. Everything up to pull request 13 is on `main`; after it
come 14, `fix/perceive-ghost-cars` and `feat/enhance-own-model`, in a stack.

## Where we are

Goal agreed with the user: offline processing plus the viewer as close to the
in-car "generative" view as we can get; live input later.

The day drive (`data/drives/cfahlgren1`, public, CC BY 4.0, Model Y HW4, six
cameras, 5 min) is done from end to end: the real street from the chase
camera, polished by diffusion, with 3D cars, traffic lights and the path laid
over it. The whole drive as one video is `clips/whole.mp4` in that folder
(not in git, made anew on 2026-12-11); `clips/street/` beside it is the
polished street without cars, `whole-1210.mp4` the one before.
**The same look live**: our own picture model, 19 ms a picture on the Mac
(`tdash-viewer <drive> --photo`, or P; `<drive>/quick.onnx`, taught by
`scripts/colab/`, see `crates/enhance/REPORT.md`).
`tdash check` finds nothing wrong with the drive. The pipeline,
in order (`tdash make <drive>` runs whatever is out of date):

| Stage | Command | Report |
|---|---|---|
| Ingest | `tdash ingest <folder>` | `docs/PLAN.md` |
| Lanes | `tdash lanes <drive>` | `crates/perceive/REPORT.md` |
| Cars, lights | `tdash objects <drive> --model data/models/rfdetr/rfdetr_medium.onnx` (`--retrack`: a second) | same |
| Cameras, motion | `tdash calibrate <drive> --windows ...`, then `--poses-only` | `crates/calib/REPORT.md` |
| Car colours, traffic lights | `tdash paint <drive>`, `tdash lights <drive>` (again after every `objects`) | |
| What stands beside the road | `tdash relief <drive>` (40 min; `--again`: seconds) | `crates/splat/REPORT.md` |
| Photo road, walls | `tdash ground <drive>` (8 min; uses the poses and the relief) | `crates/splat/REPORT.md` |
| Road across the median | `tdash across <drive>` (seconds; uses the cars and the ground) | same |
| Trees and clouds far off | `tdash horizon <drive>` (8 min) | same |
| Street splats | `scripts/splat-drive.sh <drive>` (about 40 min a 30 s window, quiet) | same |
| Check | `tdash check <drive>` | |
| Viewer | `cargo run -p tdash-viewer -- <drive> --start <s>` | `apps/viewer/REPORT.md` |
| Polished video | `scripts/polish-clip.sh <drive> <start> <secs>`, all of it: `scripts/polish-drive.sh <drive>` | `crates/enhance/REPORT.md` |

Splats and polish want a rented GPU (`scripts/colab/README.md`). On the Mac,
run heavy jobs through `scripts/quiet.sh` (slow cores; `QUIET_DUTY=55` for
GPU jobs), one at a time: the fans must stay quiet.

Judge every change by `scripts/test-shots.sh <drive> <out> [before]` (the
same 20 stills every time) and `tdash road <drive>`.

## Next

1. **HW3**: the user's car has four cameras; the pipeline only knows HW4
   (`rig.rs` refuses others). Start on the night sample below.
2. **More like a photograph**: cars in the photo view still look like models
   and smeared trees stay smeared; better splats beside the road help most.
3. **Cars**: 5.6 % of the sure boxes have no car (`tdash cars`), and a few
   bushes and rails are taken for vehicles; see `crates/perceive/REPORT.md`.
4. A drive of the user's own; they know how to record it (2026-12-11).

## Known issues

- Bright green specks: splats of signs or lights seen from too few places.
- Tall trees smear from above, where no camera looked from.
- The overcast sky is assumed wherever there are whole-street splats.
- The night drive (`2025-12-21_20-59-54`, HW3, four cameras) has no rig yet.

## Open questions

- The user's car is a Model 3 Performance with a turn signal stalk, so HW3
  (four cameras: front, back, both repeaters); `tdash info` on their first
  clip confirms it.
- Does a dashcam.tesla.com download keep the SEI telemetry? `tdash probe`
  answers it on one decrypted clip.
