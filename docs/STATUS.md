# Status

Read this first. Update it at the end of every session: keep it under a page,
replace what is stale instead of appending a log.

Updated: 2026-12-08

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

## In progress (branch `feat/viewer-look`, 2026-12-09)

- Look pass and camera on the road work:
  - Procedural saloon (`apps/viewer/src/car.rs`).
  - Daytime sky, sun shadows, bloom, ambient occlusion and anti-aliasing;
    a night look picked from the clip time (checked on the night drive).
  - Inter overlay on grey frosted glass (`glass.rs`: a 1/16-size backdrop
    camera, blurred, mostly desaturated and tinted a mid-dark grey in `glass.wgsl`). The
    window's title bar is see-through (macOS; it still drags the window),
    so the top cards sit 40 px down. The player is a compact 600 px pill at
    the bottom right; a keys box (keycaps and what they do) sits bottom
    left, a small "H Keys" pill when hidden. Clicking the video opens a
    camera picker laid out as the cameras sit on the car. The player has
    a borderless play/pause glyph, times in tabular figures,
    a thick knobless timeline (8 px, 14 px on hover) with assisted stretches
    in blue and a hover time tip, and borderless speed and view buttons.
    Scrubbing holds playback; `VideoFeed::seek` keeps only the latest seek
    while ffmpeg is still starting (up to 400 ms), so dragging shows frames
    instead of restarting decoders faster than they can deliver. The video
    card resizes from its bottom-left corner; its width and the key help
    toggle persist in `~/.config/tdash/viewer.conf` (`prefs.rs`).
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
  - Verges and cars ahead smear into the road texture (needs M3 masks).
  - The camera's pitch and height on HW4 are tuned by eye (-0.3 deg,
    1.42 m).
  - The orbit-at-start bug was most likely a missed mouse release; it
    has not shown up again since the guard went in.
- The dataset drive's other five cameras are downloaded (1.7 GB total).

## Next step

1. User: try the viewer, say what to change in look or controls.
2. Agent: merge both branches to `main` when the user agrees.
3. Agent: make the scene look real, in the order set out in
   `docs/research/02-scene-layers.md`. First the look pass (renderer, glTF
   car, paint, overlay), then the front camera projected onto the road, then
   the openpilot model for lanes and lead cars (M3a), then RF-DETR for all
   cars (M3b). The user picks the car model and approves model downloads.
4. User, when convenient: a few minutes of `TeslaCam/RecentClips` straight
   off the USB drive into `data/raw/`, to confirm SEI on your own car.

## Blockers

- None for M3 on the dataset drive. Own footage still needed to test SEI on
  HW4 and multi-clip TeslaCam drives.

## Open questions

- The user's car: HW3 (four cameras) or HW4 (six)? `tdash info` tells.
- Does a dashcam.tesla.com download keep the SEI telemetry? `tdash probe`
  answers it on one decrypted clip.
- Fetch the dataset's other cameras (1.2 GB) now, or when M3/M4 needs them?
- Ego car model: CC0 generic saloon, or a CC BY Model 3 with credit?
