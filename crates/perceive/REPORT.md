# perceive: lanes stage (M3a)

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
