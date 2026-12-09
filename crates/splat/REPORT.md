# Splats of the surroundings (M5)

Gaussian splats of a short window of the drive, trained with Brush and
drawn in the viewer, so the roadside (trees, fences, buildings, signs,
poles) shows as it really looked instead of bare ground.

## How

1. `tdash objects` (any model) fits each camera's tilt and roll to the
   drive and writes `stages/objects/rig.json`.
2. `tdash splat-prep <drive> --from 150 --secs 30` writes a nerfstudio
   training set into `stages/splat/w150-30/`:
   - every camera at 3 frames a second, 960 px wide (PNG);
   - camera-to-world poses from the ego path (flat road, no pitch or roll
     of the car) and the fitted rig, in the viewer's axes (x east, y up,
     z south) relative to the window's first pose (`origin.json`);
   - each camera as an equidistant fisheye (`OPENCV_FISHEYE`, k = 0),
     the model the rig was fitted with;
   - masks: road users from the detection boxes (grown 12 %; lights,
     signs and hydrants kept, they stand still), the lens border and our
     own bumper (dark pixels that barely change), the flank strip at the
     repeaters' inner edge (6 %), and the sky (above the horizon, brighter
     than 95 and nearly grey), so the viewer's own sky shows instead;
   - starting points (`points.ply`): road points where pixel rays meet
     the ground within 40 m, coloured from the image, and points 15 m out
     along rays just above the horizon (up to about 10°).
3. Brush (`~/code/brush`, Apache-2.0, built with
   `cargo build --release -p brush-cli`) trains it:
   `brush-cli <window> --total-train-iters 15000 --max-splats 1500000
   --export-path "./{dataset}/"`.
4. `tdash splat-clean <drive> <window> <export.ply>` writes
   `<window>/splat.ply` without faint (opacity under 0.08) or huge (over
   3 m) splats, streaks (longest axis over 8x the middle one, from motion
   blur), the ground (below 0.5 m: the camera road texture shows it
   better), floaters over our own road (within 6 m of the path) and
   anything over 60 m from the path. The viewer loads
   every window that has one (`apps/viewer/src/splats.rs`,
   `bevy_gaussian_splatting` 9.0.1) and `S` toggles them.

Temporal anti-aliasing turns the whole view black once splats are drawn
(they have no motion vectors); the viewer drops it from the main camera
when a splat is loaded and keeps SSAO and bloom.

A first attempt masked "pixels that barely change" as our own car; plain
asphalt and grass barely change too, so 24-42 % of the side and rear
images were masked, road included. Masking only dark static pixels plus a
fixed flank strip fixed it (back 22 %, the rest 1-8 %).

## Results (2026-12-09, M5 Pro, day drive `cfahlgren1`, 150-180 s)

| Check | Result |
|---|---|
| Training set | 540 frames (6 cameras x 90), 140 610 starting points, 273 MB |
| Masked share (with sky) | front 30 %, back 36 %, pillars 22-23 %, repeaters 37 % |
| Brush build | 3.5 min, release |
| Smoke run, 300 steps | 20 s including loading |
| Run 1 (no sky mask), 5k steps | 2 min, 1.19 M splats (267 MB); viewer 48 fps, dev build |
| Run 1, 10k steps | 8 min, 2.69 M splats (606 MB); cleaning keeps 60 % |
| Run 2 (sky masked, capped at 1.5 M), 15k steps | 10.5 min, 1.5 M splats (354 MB); cleaning keeps 395 k (26 %, 93 MB) |
| Run 2 look | treelines and bushes along both verges with no sky fog; road, verges and the far carriageway from the procedural road and camera texture; trees still soft and smeared up close |
| Run 1 look | treelines with trunks on both sides, grass verges, the road corridor clear after cleaning; grey "smoke" above the trees (the sky trained as splats) and blotchy ground close to the car |

## Limits and next

- Poses assume a flat road and a car that does not pitch or roll; rolling
  shutter and the small time offsets between cameras are ignored.
- The lens model is the rig's equidistant fisheye with no distortion
  terms.
- One window at a time; the viewer shows each where it was trained.
- The cameras only ever look from car height, so seen from the chase
  camera above, the ground near the car is blotchy.
- `tdash-viewer --shot <png> [--shot-view n]` saves one frame and quits,
  for checks when the screen is locked.
