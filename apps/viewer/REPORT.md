# Viewer (M2): first run

Measured 2026-12-08 on the two public sample drives (see
`docs/research/01-footage-access.md`).

## What it does

`cargo run -p tdash-viewer -- data/drives/<id> [--start <s>]` opens a window:

- The ego car (primitives: body, cabin, wheels; front wheels follow the
  steering wheel at a 15:1 ratio; brake lights and blinkers from telemetry)
  moving along its path on flat ground, with the driven lane as a ribbon,
  dashed lane edges near the car, and the path ahead drawn blue while the
  car steers itself, grey when manual.
- Path: speed integrated along heading at the frame rate, pulled toward GPS
  with a 3 s time constant when the drive has fixes
  (`crates/core/src/track.rs`). Drives without GPS (the dataset drive) get a
  relative path; the steering sign check below shows its heading turns the
  same way as Tesla's compass heading.
- Overlay: speed, gear, assist state, steering, accelerator, brake,
  blinkers, clock, speed factor, view; a timeline to click or drag.
- Video panel: one camera at a time (C cycles), decoded by `ffmpeg` on a
  worker thread at 960 px wide, timed from each file's MP4 sample table plus
  its start on the drive clock, restarted on seek or when it lags over 1 s.
- Keys: Space play/pause, Left/Right 5 s (Shift 30 s), Up/Down speed
  (1/8x to 16x), C camera, V view (chase, orbit, top); drag to orbit, scroll
  to zoom.

## Results

| Check | Result |
|---|---|
| Day HW4 drive (`cfahlgren1`, 5 min, no GPS) | renders; front video in sync at 1:41 (turn lane ahead in video, path curves left ahead in 3D) |
| Night HW3 drive (TayZak, 30 s, GPS) | renders; front and back camera in sync; path turns blue when Autosteer engages at 0:17 |
| Steering sign vs heading rate | positive steering = heading increasing (right turn) on both drives: 22/23 and 19/19 windows |
| Path length, dataset drive | 5.75 km (pyarrow sum of speed: 5.72 km) |
| ffmpeg decode to 960 px, VideoToolbox | HW4 front 2896x1876: 20 s in 3.1 s (6.4x real time); HW3 front 1280x960: 20 s in 1.2 s (17x) |
| First build (Bevy, deps at opt-level 2) | 7.5 min; incremental rebuild of the viewer about 5 s |
| Tests | 16 pass (6 core incl. track, 10 ingest incl. dataset), clippy clean |

Not measured yet: frame rate of the 3D view (felt smooth; add Bevy's frame
time diagnostics when it matters).

## Notes and limits

- Above about 4x playback the front HW4 video cannot keep up; it restarts
  every second and looks jumpy. 3D and overlay are unaffected.
- The default font lacks arrows, middots and the degree sign; the overlay
  uses plain ASCII.
- Without a `lanes` stage, lanes are drawn at a fixed 3.7 m around the path.
  With one (`tdash lanes`), the model's lane lines, road edges and the car
  ahead are drawn instead (`L` toggles; `crates/perceive/REPORT.md`).
- With an `objects` stage, tracked cars, trucks, buses and people are drawn
  as dark stand-ins from fixed pools (48 saloons, 12 blocks, 16 capsules;
  `O` toggles); the openpilot lead stand-in then hides.
- Road surface (`apps/viewer/src/road.rs`): built once at startup instead of
  the fixed 11.1 m ribbon. Our carriageway follows the smoothed openpilot road
  edges (falling back to the default three-lane width where the model is
  missing or uncertain), and the opposite carriageway (7.4 m wide, with a
  darker median strip between carriageways) is estimated from oncoming vehicle
  tracks (heading within 25 deg of reversed, speed > 3 m/s, per-stretch median
  smoothed along the path, leaving gaps > 250 m empty). On `cfahlgren1`:
  median road width 10.08 m (94% of the path backed by confident model edges),
  far carriageway present on 91% of the drive at a 15.3 m median lateral
  offset, with a 6.8 m median strip between carriageways.
- Front-camera detection boxes (`stages/objects/detections.jsonl`, score >=
  0.4) mask cars, trucks, buses, people and bikes out of the projected road
  (`groundcam.rs`): boxes are corner-interpolated between adjacent 5 Hz frames
  (or taken from the nearest frame within 0.25 s) and padded (8 % plus a
  downward wheel/shadow margin). Memory tiles skip masked texels so vehicles
  are not baked into the road, and the live layer feathers alpha to zero inside
  each box and above its bottom so the underlying asphalt or clean tile shows
  through. On the day drive (`cfahlgren1`), 3,858 front boxes load across
  1,491 frames; memory tiles skip 57.1 % of texels in close traffic (`--start
  55`, 2.65 M / 4.64 M over 10 s) and ~0.0 % on open highway (`--start 150`,
  88 / 4.74 M, where cars stay beyond the 16 m memory patch and are masked in
  the live layer). Dev-build frame time stays at 16.7 ms (60 fps cap) at
  `--start 55` and 17.2 ms (59 fps) at `--start 150`.
- Only cameras on disk play; for the dataset drive only `front` is
  downloaded (`videos/clip_NN/front.mp4`), other cameras say "video not on
  disk".
- Screenshots were taken locally and are not kept in the repo.

## Jumping back and forth (2026-12-10)

A jump (arrow keys, the timeline) used to move everything at once, then wait
for ffmpeg to open the video again at the new place. Now the clock glides
there in about 0.3 s, and the camera card shows small pictures made ahead of
time, in step with the glide, until the sharp video is back.

- `src/preview.rs` makes one strip per front video file the first time a drive
  is opened (12 pictures a second, 960 px wide, about 115 MB for five minutes;
  niced, in the background) in `stages/preview/`.
- Arrow keys held for over 0.35 s wind at 12 s a second; the timeline is
  followed as it is dragged. Jumps over 12 s are cut to just short of the goal.
- Splat windows stay in memory once read and are read ahead, with our own PLY
  reader (the plugin's looks every property up by name). Colour keeps degree 1
  only, which also takes the confetti out of the bushes.

| Check (day drive, M5 Pro) | Before | After |
|---|---|---|
| Camera card after a jump | old picture about 0.8 s | in step throughout |
| Splat windows ready, all ten | 62 s | 8 s |
| Frame rate with splats | 35 | 60 (the cap) |
