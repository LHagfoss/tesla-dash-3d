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
