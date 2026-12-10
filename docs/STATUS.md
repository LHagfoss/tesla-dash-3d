# Status

Read this first. Update it at the end of every session: keep it under a page,
replace what is stale instead of appending a log.

Updated: 2026-12-10 (checkpoint: all work is on `main`, nothing running)

## Where we are

Goal agreed with the user: offline processing plus the viewer as close to the
in-car "generative" view as we can get; live input later.

The day drive (`data/drives/cfahlgren1`, public, CC BY 4.0, Model Y HW4, six
cameras, 5 min) is done from end to end: the real street from the chase
camera, polished by diffusion, with 3D cars, traffic lights and the path laid
over it. The whole drive as one video is `clips/whole.mp4` in that folder
(not in git); `clips/street/` beside it is the polished street without cars.
`tdash check` finds nothing wrong with the drive. The pipeline,
in order:

| Stage | Command | Report |
|---|---|---|
| Ingest | `tdash ingest <folder>` | `docs/PLAN.md` |
| Lanes | `tdash lanes <drive>` | `crates/perceive/REPORT.md` |
| Cars, lights | `tdash objects <drive> --model data/models/rfdetr/rfdetr_medium.onnx` (`--retrack`: a second) | same |
| Cameras, motion | `tdash calibrate <drive> --windows ...`, then `--poses-only` | `crates/calib/REPORT.md` |
| Car colours, traffic lights | `tdash paint <drive>`, `tdash lights <drive>` (again after every `objects`) | |
| Photo road | `tdash ground <drive>` (1-4 min; uses the poses) | `crates/splat/REPORT.md` |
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

1. **Cars**: some drive through us or the camera though the video shows
   nothing; the ones beside us stand turned; oncoming ones stand on the grass.
2. **Empty places.** The bridge (190 to 235 s): its barriers lie flat and
   weedy ground stands where there is water. The far carriageway (over 14 m
   from our path) is noisy splats on grey.
3. **Reprocess less.** Each stage records what it was made from, so a change
   redoes only what depends on it, and `tdash` runs the stages itself.
4. A drive of the user's own (needs their OK and the open questions below).

## Known issues

- Bright green specks: splats of signs or lights seen from too few places.
- Tall trees smear from above, where no camera looked from.
- The overcast sky is assumed wherever there are whole-street splats.
- The night drive (`2025-12-21_20-59-54`, HW3, four cameras) has no rig yet.

## Open questions

- The user's car: HW3 (four cameras) or HW4 (six)? `tdash info` tells.
- Does a dashcam.tesla.com download keep the SEI telemetry? `tdash probe`
  answers it on one decrypted clip.
