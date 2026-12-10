# Plan

## Goal

Replay a drive from a Tesla's own dashcam footage as a 3D view: the car seen
from behind and above, with its real path, lanes, other road users as clean
models, the surroundings, and a final pass that polishes the rendered frames.
Offline first (footage comes off the USB drive after the drive, see
`research/01-footage-access.md`); live is a later input source, not a rewrite.

## Architecture

One Cargo workspace, one on-disk format, two programs.

```
crates/
  core/      types and the drive folder format: Drive, Clip, Camera, Frame,
             Telemetry, Track, Scene. Everything else depends on this.
  ingest/    scan a TeslaCam folder, group clips by timestamp, parse the SEI
             telemetry from the H.264 stream, decode frames (ffmpeg subprocess)
  perceive/  (M3) detection, lanes, depth through ONNX Runtime (`ort`)
  scene/     (M3-M4) ego trajectory, object tracks, road and lanes in world space
  splat/     (M5) Gaussian splats trained with Brush (Rust, wgpu)
  enhance/   (M6) one-step image-to-image polish of rendered frames
apps/
  tdash/     the CLI: ingest, process, info, render
  viewer/    (M2) Bevy app that replays a drive folder
```

Every processing stage reads a drive folder and writes its own output into
it, so stages can be rerun, skipped or resumed, and the viewer shows whatever
layers exist:

```
data/drives/<id>/          git-ignored
  drive.json               manifest: clips, cameras, firmware, stages run
  telemetry.jsonl          per-frame speed, heading, GPS, steering, AP state
  stages/<name>/           one folder per stage, with its own small manifest
```

Choices and why (details in `decisions/`):

- All Rust, so the CLI and the viewer share `core` and there is one build.
- Bevy for the viewer: native, renders through wgpu/Metal, shares types with
  the pipeline, has a splat renderer (`bevy_gaussian_splatting`). Pin the
  version; Bevy breaks its API every few months.
- Telemetry comes from Tesla's own format: `teslamotors/dashcam` publishes
  `dashcam.proto` and `sei_extractor.py`. Port it with `prost`.
- Decode by calling `ffmpeg` first; link FFmpeg or VideoToolbox only if speed
  demands it.

## The layers, cheapest first

The viewer composes layers; each milestone adds one.

1. Ego car on its real path with telemetry (M1-M2).
2. Detected cars and lanes as clean stand-in models, the Tesla-screen look
   (M3-M4).
3. Surroundings: road texture or splats (M5).
4. Enhancement: a fast pretrained one-step diffusion model, run frame in,
   frame out on the rendered view to lift overall quality (M6). No training.

## Enhancement pass (M6)

- Inference only, a pretrained model: SD-Turbo-class img2img in one step
  (candle supports SD-Turbo on Metal), or a dedicated fix-up model such as
  Difix (non-commercial licence).
- Input: the rendered frame, optionally the nearest real camera frame as a
  reference. Output: the same frame, polished. Lane paint and object
  positions must not move; low strength, and paste back what was observed.
- Flicker is the main risk with per-frame models: fixed seed, low strength,
  reference frame, and blend with the previous output. Measure it.
- Runs as `tdash render` to a video file first. Not expected to be real time
  on a 24 GB M5 Pro; measure seconds per frame before promising more.

## Milestones

- [ ] **M0 Footage**: check HW3 or HW4 and firmware (SEI needs 2025.44.25+),
      turn off dashcam encryption, copy 5-10 minutes of `RecentClips` into
      `data/`.
- [~] **M1 Ingest** (code done, untested on real footage): `tdash ingest <folder>` groups clips into a drive,
      parses SEI telemetry, writes `drive.json`; `tdash info` prints
      duration, cameras, distance and the GPS track.
- [x] **M2 Replay**: Bevy viewer moves an ego car model along the real path
      on a flat ground, with synced camera views and a speed and steering
      overlay.
- [~] **M3 Perceive**: cars and lanes detected per camera (ONNX), placed in
      3D on a ground-plane assumption with approximate calibration. M3a done:
      lanes, edges and lead car from openpilot (`tdash lanes`). M3b done:
      RF-DETR on six cameras, placed and tracked (`tdash objects`).
- [ ] **M4 Track**: stable object tracks and smooth stand-in models.
- [ ] **M5 World**: road texture and/or Brush splats of the surroundings.
- [ ] **M6 Enhance**: one-step diffusion polish of rendered frames.
- [ ] Later: near-live input (teslausb Pi upload or our own cameras).
