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

User asked for: all cameras on the road, better splats, trees and bushes
as objects, and a diffusion polish (GO given for all, Difix download
included).

- `feat/ground-atlas` (108fa22, pushed): `tdash ground <drive>` lays all
  six cameras onto a 5 cm photo atlas (whole drive 58 s, 580 tiles,
  111 MB, `stages/ground/`); viewer streams it (`atlas.rs`), `G` cycles
  atlas / live front video / painted road. Numbers in
  `crates/splat/REPORT.md`.
- `feat/splat-whole-drive` (on the atlas branch, pushed): viewer loads
  splat windows within 150 m of the car on a worker thread and drops them
  past 230 m (`splats.rs`); `scripts/splat-drive.sh <drive>` trains every
  30 s window (prep 5 fps 1448 px, Brush 20k steps mip, clean, delete
  frames). Experiment running: `w150-30` at 1448 px, 5 fps, 30k steps
  (10k took 9 min); the old 960 px splat is kept in
  `stages/splat-old/w150-30-v1` for comparison. Next: clean
  `export_30000.ply` (`tdash splat-clean`), compare shots, then start
  `scripts/splat-drive.sh` for the whole drive (about 10 windows, hours;
  announce it).
- `feat/perceive-plants` (on the splat branch): `tdash plants <drive>`:
  Depth Anything V2 Small (Apache-2.0, `data/models/depth/`) on front and
  pillar cameras at 1 Hz, depth scaled by the flat road, green pixels
  standing over 0.6 m vote into a 1 m grid, tallest cells become trees
  (over 3 m) or bushes. 20 s test: 197 trees, 64 bushes, placed on the
  tree lines 10-25 m out, heights 4-14 m. Viewer draws a trunk and crown
  or a mound per plant (`plants.rs`), `T` toggles. 1.3 s a frame on the
  CPU (while Brush trained): try CoreML, then run the whole drive.
- Diffusion (M6), not started in code: Difix (`nvidia/difix`, SD-Turbo
  UNet + VAE with skip convs and LoRA; NVIDIA licence, research and
  evaluation only) downloading to `data/models/difix/` (5.2 GB). Plan: new
  crate `crates/enhance` (scaffolded, untracked, workspace member added
  locally) on candle 0.11.1 with Metal: CLIP v2_1 text for the prompt
  "remove degradation", VAE encode (mean) keeping the four down-block
  inputs, UNet at t = 199, x0 = (z - sqrt(1 - a) e) / sqrt(a) (scaled
  linear betas 0.00085-0.012), VAE decode adding skip_conv_1..4 of the
  reversed skips, LoRA merged as W + B A * (8 / 4). Input 576x1024 in
  [-1, 1]. Then `tdash enhance` on viewer frames, side by side, timing
  and flicker measured. Its own branch `feat/enhance-difix`.

## Next step

1. Agent: finish the three items above in order (splat compare and
   whole-drive run, plants whole drive and commit numbers, Difix port).
2. Agent: add Depth Anything V2 Small and Difix to `THIRD_PARTY.md`.
3. Agent: merge the stack to `main` when the user agrees:
   `feat/ingest-sei-telemetry`, `feat/viewer-replay`, `feat/viewer-look`,
   `feat/perceive-openpilot-lanes`, `feat/scene-props-splats`,
   `fix/perceive-tracking-v3`, `feat/ground-atlas`,
   `feat/splat-whole-drive`, `feat/perceive-plants`.
4. User, when convenient: a few minutes of `TeslaCam/RecentClips` straight
   off the USB drive into `data/raw/`, to confirm SEI and the lanes on your
   own car.

## Blockers

- None for M3 on the dataset drive. Own footage still needed to test SEI on
  HW4 and multi-clip TeslaCam drives.

## Open questions

- The user's car: HW3 (four cameras) or HW4 (six)? `tdash info` tells.
- Does a dashcam.tesla.com download keep the SEI telemetry? `tdash probe`
  answers it on one decrypted clip.
- Ego car model: the user's friend may model it (glTF, low poly, the
  user's own car); until then the procedural saloon.
