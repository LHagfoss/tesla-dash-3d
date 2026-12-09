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
    5 min, FSD, no GPS. Telemetry + all five `front.mp4` downloaded (660 MB);
    the other five cameras (about 1.2 GB) not yet.
  - `data/samples/public/tayzak/` (`TayZak/TeslaClip`, no licence, local
    only): night, HW3, 4 cameras, 30 s, SEI + GPS.
  - Ingested: `data/drives/cfahlgren1`, `data/drives/2025-12-21_20-59-54`.
- First Bevy build takes about 7.5 min (deps at opt-level 2), then seconds.

## M3a lanes (branch `feat/perceive-openpilot-lanes`, on `feat/viewer-look`)

- `tdash lanes data/drives/<id>`: openpilot's driving model (MIT, 70 MB,
  `data/models/openpilot/`, see `THIRD_PARTY.md`) on the front camera at
  20 Hz through `ort` (CPU, 10.5 ms a step; 5 min drive in 64 s) into
  `stages/lanes/lanes.jsonl`. Code in `crates/perceive`, record types in
  `crates/core/src/lanes.rs`, front calibration shared in
  `crates/core/src/camera.rs`. Numbers in `crates/perceive/REPORT.md`.
- Both public drives processed: lanes 3.1 m wide (median), ego lines found
  84 % (day) and 92 % (night) of steps; the lead car matches a queue at a
  light.
- Viewer (`apps/viewer/src/lanes.rs`): model lane lines (white), road edges
  (red), and a dark stand-in car for the lead, averaged over ±0.15 s; the
  fixed paint hides when they are on. `L` toggles.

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
  - Verges and cars ahead smear into the road texture (needs M3b masks).
  - The fake asphalt (three lanes around the path) does not follow the
    model's road edges yet.
  - The camera's pitch and height on HW4 are tuned by eye (-0.3 deg,
    1.42 m).
  - Grid tiles take 1 to 3 s to show their first frame (six decoders
    start at once).
  - Once, a fresh viewer window stayed blank (logging 60 fps) until
    restarted; not reproduced since.
  - The orbit-at-start bug was most likely a missed mouse release; it
    has not shown up again since the guard went in.
- The dataset drive's other five cameras are downloaded (1.7 GB total).

## Next step

1. User: try `L` in the viewer (lanes come with the drive folders), say
   what to change.
2. Agent, next: M3b, RF-DETR (Apache-2.0) on all six cameras for every car
   around, placed on the ground plane, then tracked (M4). Needs the user's
   OK for the RF-DETR weights download. Also: asphalt between the model's
   road edges.
3. Agent: merge `feat/ingest-sei-telemetry`, `feat/viewer-replay`,
   `feat/viewer-look` and this branch to `main` when the user agrees.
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
- Fetch the dataset's other cameras (1.2 GB) now, or when M3/M4 needs them?
- Ego car model: CC0 generic saloon, or a CC BY Model 3 with credit?
