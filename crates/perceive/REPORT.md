# perceive: lanes (M3a) and objects (M3b)

`tdash lanes data/drives/<id> [--from s] [--secs n]` runs openpilot's driving
model (`driving_supercombo.onnx`, MIT, 70 MB) over the front camera at 20 Hz
and writes `stages/lanes/lanes.jsonl` (one record per step: four lane lines,
two road edges with their uncertainty, the lead car, the predicted path) plus
`stage.json` (model hash, camera model). The viewer draws it (`L` toggles).

## How

- Model file: `data/models/openpilot/driving_supercombo.onnx`, from
  `commaai/openpilot` master, `openpilot/selfdrive/modeld/models/`, git LFS,
  SHA-256 `962396e7…cb3548`. Inputs and output slices read from the file
  itself (`examples/inspect.rs`); constants from `modeld/constants.py`,
  parsing from `parse_model_outputs.py`, warp and YUV packing from tinygrad's
  `examples/openpilot/compile_warp.py`.
- Inputs: `new_img` [2,6,128,256] u8 (narrow view f = 910 px and wide view
  f = 455 px, each YUV 4:2:0 packed as four Y phases + U + V), recurrent
  state (`state_img_q`, `state_desire_q`, `state_feat_q`) fed back from the
  `next_state_*` outputs, `desire` zeros, `traffic_convention` [1, 0],
  `action_t` [0.3, 0.3].
- Warp: per-pixel lookup tables, nearest neighbour and clamped like
  openpilot's. Model pixel → ray in a road-level frame → our camera through
  the shared `FrontCalib` (HW4: equidistant fisheye, f = 3638.7 px at
  2896 px, pitch -0.3°; HW3: pinhole, assumed 50°). ffmpeg decodes the front
  camera at 724 px wide so its focal length is about 910 px.
- Both views come from the one front camera (comma's wide view normally
  comes from a second, wide camera); edges of the wide view repeat border
  pixels.
- ONNX Runtime 1.31 through `ort` 2.0.0-rc.15, CPU, 4 threads.

## Results (2026-12-09, M5 Pro, debug build with deps at opt-level 2)

| Check | Result |
|---|---|
| Speed | 10.5 ms per model step; 5 min drive (5976 steps) in 64 s, decode included |
| Ego lane lines seen (prob > 0.5 for both) | day HW4 `cfahlgren1`: 84 % of steps; night HW3 TayZak: 92 % |
| Lane width at 6.75 m ahead (both lines seen) | day: median 3.12 m (p10 2.81, p90 3.24); night: median 3.13 m (p10 3.02, p90 3.24). US lanes are 3.0 to 3.7 m |
| Lane centre offset, 40-70 s | median -0.08 m (car centred in its lane) |
| Lead car, 40-70 s | found in 588 of 592 steps; 6.4 m ahead at 0 m/s while telemetry shows the car stopped from 47 s, queued at a light |
| Overlay on the camera ground (viewer) | model lines land on the painted lines, edges on the kerb and the centre line; the lead stand-in sits where the real car meets the road |

## Limits and next

- Camera height and pitch differ from comma's (about 1.22 m); lane widths
  still come out plausible, so no scale correction is applied. Check on the
  user's own HW4 footage.
- Lines are drawn flat on the ground; the model's heights (z) are not kept.
- Only one lead car (now); leads 2 and 4 s ahead and cars in other lanes
  need RF-DETR (M3b).
- CoreML was not tried; the CPU is already about 5x faster than real time.

# Objects stage (M3b)

`tdash objects data/drives/<id> [--model …] [--rate 5] [--from s --secs n]`
runs RF-DETR (Apache-2.0, COCO) on all six cameras, places each box on the
road, merges what overlapping cameras saw, tracks in world coordinates and
writes `stages/objects/{detections.jsonl,tracks.json}`. `--retrack` redoes
only merging and tracking from the saved detections (seconds). The viewer
draws the tracks as stand-ins (`O` toggles).

## How

- Model: `onnx-community/rfdetr_{nano,small,medium}-ONNX`, inputs stretched
  to the model's square (384, 512, 576 px) by ffmpeg, ImageNet
  normalisation, sigmoid scores, kept classes person, bicycle, car,
  motorcycle, bus, truck, score at least 0.45.
- Placement (`rig.rs`): HW4 mounts and fields of view from dashsplat's
  fitted rig, equidistant fisheye, front camera from our `FrontCalib`, all
  cameras lifted with it. The middle of a box's bottom edge meets the flat
  road; the object's centre is half its depth further along the line of
  sight (assumed lined up with the ego car). Boxes cut by the image bottom,
  on our own footprint, or beyond 70 m are dropped.
- Merge: same class family within max(2 m, 8 % of range), score and
  nearness weighted. Tracking: greedy nearest to each track's prediction,
  gate 2.5 m + 6 % of range + speed slack (30 m/s for new tracks, 4 m/s
  after); lost after 1.2 s; pieces joined across gaps up to 2.5 s; tracks
  with fewer than 4 hits dropped; positions smoothed over ±0.6 s; heading
  from motion above 2 m/s, else the road's (ego) heading.

## Results (2026-12-09, M5 Pro, CPU, day drive `cfahlgren1`)

| Check | Result |
|---|---|
| Speed per 384 px image, CPU (steady) | nano 92 ms, small about 200 ms, medium 230 ms; medium int8 slower (300 ms) |
| CoreML (MLProgram, all units) | slower than CPU: nano 143 ms, medium 334 ms; batching 6 images slower still. Opt-in with `TDASH_COREML=1` |
| Whole drive, nano, 5 Hz, 6 cameras | 8965 images in 17 min (113 ms each incl. decode), 13 733 placed boxes |
| Detections by range | 0-10 m 1214, 10-30 m 6078, 30-50 m 3952, 50-70 m 2491 |
| Tracks | 737; median life 2.0 s, p90 7.0 s (was 936 / 1.6 s before stitching and the new-track gate) |
| Stability, car ahead while stopped (50-65 s) | the same box every step, placed 9.9 m from our centre (openpilot: 6.4 m bumper to camera, so about 1 m apart) |
| Viewer check | queue at the light: lead, SUV in the next lane and the truck and pickup behind all where the cameras show them; at speed, the box truck ahead in the left lane and traffic across the median |

## Limits and next

- Tracks are still short at range and for oncoming traffic: nano at
  384 px misses distant cars in some frames. Medium finds about a third
  more boxes at 2.5x the time.
- Flat road and objects lined up with us: turning cars and crossing
  traffic get the wrong heading until they move.
- Mounts come from another car (Model 3 HW4). Checking on the user's car
  needs their footage.
- HW3 rigs are not covered (the stage refuses them).
- Next: fade stand-ins in and out, M4 proper (Kalman filter, per-track
  size from box width), and masks to keep cars out of the road texture.
