# Status

Read this first. Update it at the end of every session: keep it under a page,
replace what is stale instead of appending a log.

Updated: 2026-12-09

## Where we are

- M1 (ingest) and M2 (replay viewer) work on two public drives. Branch
  `feat/viewer-replay` (on top of `feat/ingest-sei-telemetry`; neither merged
  to `main` yet).
- `tdash ingest <folder>` reads either TeslaCam clips (SEI telemetry from the
  MP4s) or a dataset folder (`videos/metadata.jsonl` +
  `data/telemetry.parquet`, auto-detected) and writes
  `data/drives/<id>/{drive.json,telemetry.jsonl}`. Also `tdash info`,
  `tdash probe`.
- `crates/core/src/track.rs`: ego path from speed and heading, pulled toward
  GPS when present.
- `cargo run -p tdash-viewer -- data/drives/<id> [--start s]`: Bevy 0.20.1
  window with the car on its path, lane ribbon, chase/orbit/top views, an
  overlay, a timeline and a synced camera panel (ffmpeg). Keys and numbers in
  `apps/viewer/REPORT.md`.
- Drives on disk (git-ignored):
  - `data/samples/public/cfahlgren1/` (Hugging Face
    `cfahlgren1/tesla-fsd-drive-5min`, CC BY 4.0): day, HW4, 6 cameras,
    5 min, FSD, no GPS. Telemetry and all six cameras downloaded (1.7 GB).
  - `data/samples/public/tayzak/` (`TayZak/TeslaClip`, no licence, local
    only): night, HW3, 4 cameras, 30 s, SEI + GPS.
  - Ingested: `data/drives/cfahlgren1`, `data/drives/2025-12-21_20-59-54`.
- First Bevy build takes about 7.5 min (deps at opt-level 2), then seconds.

## M3a lanes and M3b objects (branch `feat/perceive-openpilot-lanes`, on `feat/viewer-look`)

- `tdash lanes data/drives/<id>`: openpilot's driving model (MIT) on the
  front camera, 20 Hz, 10.5 ms a step, 5 min drive in 64 s, into
  `stages/lanes/`. Lanes 3.1 m wide (median) on both public drives.
- `tdash objects data/drives/<id>`: RF-DETR (Apache-2.0; nano by default,
  medium on the day drive: 38 min, a third more cars) on all six
  cameras at 5 Hz (CPU; CoreML was slower),
  boxes placed on the road with the HW4 rig from dashsplat's report, into
  `stages/objects/`. v2 (after "cars jump and spawn behind me"): range
  from road contact and car height, tilt/roll/range self-calibrated per
  camera per drive (left repeater was 3.7° off on this car), Kalman
  tracking across cameras with backward smoothing. Cars born within 15 m
  of us 190 to 22, jitter 6.5 to 0.6 m/s², heading jumps 273 to 0.
  `--retrack` redoes calibration and tracking in about a second.
- Viewer: lane lines and road edges (`L`), per-track sized stand-ins for
  cars, trucks and people (`O`) that ease in/out over 0.4 s, and road
  surface built from the model's edges plus the opposite carriageway from
  oncoming tracks (`apps/viewer/src/road.rs`). Numbers:
  `crates/perceive/REPORT.md`, `apps/viewer/REPORT.md`; models:
  `THIRD_PARTY.md`.
- Only the day drive has objects; the night drive is HW3 (no rig yet).

## M5 start: street furniture and splats (branch `feat/scene-props-splats`, on the above)

- Traffic lights, stop signs and hydrants are kept, placed from their size
  and height (lights at a median 5.0 m), drawn as lights on poles or mast
  arms, signs and hydrants. 79 light, 25 sign, 15 hydrant tracks.
- `tdash splat-prep <drive> --from 150 --secs 30` writes a Brush training
  set (`crates/splat`, numbers in its `REPORT.md`); Brush is built in
  `~/code/brush`; the viewer draws trained windows (`S`).

## Look pass (branch `feat/viewer-look`, 2026-12-09)

- Look pass and camera on the road work:
  - Procedural saloon (`apps/viewer/src/car.rs`).
  - Daytime sky, sun shadows, bloom, ambient occlusion and anti-aliasing;
    a night look picked from the clip time (checked on the night drive).
  - Inter overlay on borderless grey frosted glass (`glass.rs`: a 1/16-size
    backdrop camera, a 3.5-texel blur, fully desaturated, 60 % dark tint in
    `glass.wgsl`), cards with a 10 px radius. The title bar is see-through (macOS; it still drags
    the window), so the top cards sit 40 px down. The player is a compact
    600 px card at the bottom right: play glyph, times, a 10 px rounded
    timeline (16 px only while dragging, with a time tip) with assisted
    stretches in blue, and icon buttons for speed (gauge, the speed shown
    beside it when not 1x) and view (car, orbit or top icon), each with a
    hover tip. A keys box sits bottom left; hidden, it is a keyboard-icon
    "Keys H" pill. Clicking the video opens a gapless 3x2 grid of all
    cameras playing live (six 384 px ffmpeg feeds, stopped when the grid
    closes), laid out as they sit on the car; it fades and scales in, each
    tile fades in on its first frame, and the rear camera is zoomed 1.35x
    (grid and video card); clicks in the first 0.5 s
    after opening are ignored so a double click does not pick. Scrubbing
    holds playback; `VideoFeed::seek` keeps only the latest seek while
    ffmpeg is still starting (up to 400 ms). The video card resizes from
    its bottom-left corner; its width and the key help toggle persist in
    `~/.config/tdash/viewer.conf` (`prefs.rs`).
  - Front video projected onto the road, plus a world-tile road texture
    (`groundcam.rs`).
  - Camera (`camera.rs`): smoothed orbit; pan grabs the ground under the
    cursor (right drag, or trackpad two-finger scroll) and is kept in world
    space; zoom with pinch, a mouse wheel or Cmd/Ctrl + scroll. Chase eases back behind the car 4 s after input ends; R
    resets. Drags that start on the overlay are ignored; a drag ends if the
    window loses focus.
  - Frame time: 16.7 ms (60 fps, the vsync cap) on the day drive, dev
    build, with the glass backdrop on.
  - The ego car is still the procedural one; a glTF car waits on the
    user's choice of model.
- Known issues:
  - Verges still smear into the road texture (vehicles, cyclists and people
    ahead are now masked out of the live road and memory tiles using the
    front detection boxes).
  - The camera's pitch and height on HW4 are tuned by eye (-0.3 deg,
    1.42 m).
  - Grid tiles take 1 to 3 s to show their first frame (six decoders
    start at once).
  - Once, a fresh viewer window stayed blank (logging 60 fps) until
    restarted; not reproduced since.
  - The orbit-at-start bug was most likely a missed mouse release; it
    has not shown up again since the guard went in.

## Tracking v3 (branch `fix/perceive-tracking-v3`, on `feat/scene-props-splats`)

- Per-camera yaw fit, road-aligned motion model, stitching of split
  tracks, diagonal sweepers dropped, cars pulled into 3.7 m lanes.
  Sideways speed p90 6.0 to 2.4 m/s, tracks 630 to 489
  (`crates/perceive/REPORT.md`; `tdash objects <drive> --retrack`).

## Graphics pass (2026-12-09), stacked on tracking v3

Agreed with the user: make the offline processing plus the viewer look as
close to the in-car "generative" view as we can (a photoreal street seen
from a virtual camera above the car, planned path on top); live input is
later. Heavy jobs wait for the user's go and run at night:
`scripts/night.sh data/drives/<id>` (objects, ground, plants/terrain,
splats; resumable, log in `<drive>/night.log`). First full night run
started 2026-12-09 17:53 on `cfahlgren1` (plants, then 9 splat windows,
about 4-4.5 h), detached with nohup; a 20 s polished clip from 150 s
(`scripts/polish-clip.sh`) is queued to start when it ends (output in
`<drive>/clips/150-20/`, log `clip.out`). The clip's render step needs
the screen awake and unlocked.

Branch stack (all pushed, none merged): `feat/ground-atlas` ->
`feat/splat-whole-drive` -> `feat/perceive-plants` -> `feat/enhance-difix`
-> `feat/scene-surroundings` -> `feat/enhance-clip` (current: capture
waits for splats, `--smooth`, clip script).

- Road atlas (`tdash ground`, `atlas.rs`, `G`): whole drive done (58 s).
- Splats: 150-180 s retrained at 1448 px (better than 960 px; 20k = 30k
  steps). Prep now masks the road corridor (80 % of trained splats were
  ground) and reads across clip boundaries (it gave 2 frames a camera at
  180 s); script caps 1.5 M splats, 20k steps. Speed of the new settings
  not measured yet (old: 26 min a window).
- Plants and terrain (`tdash plants`, all six cameras): trees (`T`) and a
  coloured height surface (`Y`); 20 s test only. Reads as clay.
- Difix (`tdash enhance`): works, 12-22 s a frame (VAE most of it), adds
  flicker (ratio 1.33-1.47); `--smooth 0.5` brings it to 1.16 with a faint
  ghost on tree tops. Viewer `--shot-clean --shots N --shot-step s`.

## Review (branch `feat/review-tdash-pipeline-fixes`, on `feat/enhance-clip`, 2026-12-09)

Findings, numbers and the commands to run later:
`docs/research/03-review-2026-12.md`. Fixed there (pushed, not merged):

- Tracks: cars beyond the path's end no longer fold back, the lane pull no
  longer steps tracks between lanes (jumps 415 to 5), tracks end after 1 s
  unseen (none through our own car any more), and a car followed closely
  is ranged from its own height (lead car within 0.4-1.4 m of openpilot's
  at 20-45 m, was 2.1-3.2 m). Apply with
  `tdash objects <drive> --retrack --model <medium>` (seconds).
- Frame timing: every stage's frames were 0.01 to 0.47 s later than their
  timestamp (up to 13 m at speed, per layer). Fixed in code
  (`core::video::fps_filter`); stage outputs on disk keep the old offsets
  until run again, objects first.
- Difix VAE: 15.6 % less decoder arithmetic, not timed yet.

Open, biggest first: own height for cars never seen within 15 m (per-car
range bias of 10-20 %); camera calibration and per-frame pitch for the splats
(poses are tens of pixels off); TeslaCam ingest clocks (clip offsets from
file names, cameras assumed to start together).

## Next step (look plan, in order)

1. Morning after 2026-12-09: check `night.log` (time per splat window,
   any failures), `clip.out` and `clips/150-20/side-by-side.mp4`.
2. Splats that hold up from above: Difix3D+-style update. Render chase and
   orbit views of each trained window, fix them with Difix, add them as
   extra training views, train a few thousand more steps. This is what
   makes the street look right from the virtual camera.
3. Terrain gets photo texture from the cameras (project frames onto the
   depth surface like the atlas) where there is no splat.
4. Objects: a proper car model (glTF) for ours and the others, lights and
   signs already there; matching materials.
5. Export: done as `scripts/polish-clip.sh`; next is motion-compensated
   smoothing (the verges get none now) and a faster VAE for longer clips.
6. Difix VAE: time the folded upsample convs; the rest of the time is
   candle's conv arithmetic (a native convolution is the next step).
7. Merge the stack to `main` when the user agrees.

## Blockers

- None for M3 on the dataset drive. Own footage still needed to test SEI on
  HW4 and multi-clip TeslaCam drives.

## Open questions

- The user's car: HW3 (four cameras) or HW4 (six)? `tdash info` tells.
- Does a dashcam.tesla.com download keep the SEI telemetry? `tdash probe`
  answers it on one decrypted clip.
- Ego car model: the user's friend may model it (glTF, low poly, the
  user's own car); until then the procedural saloon.
