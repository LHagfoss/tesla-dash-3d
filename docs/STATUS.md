# Status

Read this first. Update it at the end of every session: keep it under a page,
replace what is stale instead of appending a log.

Updated: 2026-12-08

## Where we are

- Milestone: M1 (ingest) works on real footage; M2 (Bevy replay) next.
  Branch `feat/ingest-sei-telemetry`.
- `crates/ingest` reads MP4 boxes, finds frames through the sample table
  (`stsz`/`stsc`/`stco`; linear `mdat` walk as fallback), decodes Tesla's SEI
  protobuf (`dashcam.proto`), groups clips into drives (gap over 90 s
  splits) and writes `data/drives/<id>/{drive.json,telemetry.jsonl}`.
- CLI: `tdash ingest <folder> [--out data/drives]`, `tdash info <drive>
  [--track]`, `tdash probe <clip.mp4>`.
- Real test drive: `TayZak/TeslaClip` (public demo clips of tesclip.com, no
  licence, local only) in `data/samples/public/tayzak/`: one 30 s HW3 drive,
  four cameras, SEI on every frame, speed and GPS distance agree within
  1.5%. Numbers in `crates/ingest/REPORT.md`. Re-fetch with
  `curl -L -o <name> https://raw.githubusercontent.com/TayZak/TeslaClip/main/2025-12-21_20-59-54-<camera>.mp4`.
- Decoded-only telemetry (no clip, no GPS): `eried/teslavisionfake`
  `docs/minute/telemetry.json` (MIT).
- Day + HW4 drive: `cfahlgren1/tesla-fsd-drive-5min` (Hugging Face, CC BY
  4.0): 5 min, six cameras, daylight, FSD. Re-encoded, so no SEI; telemetry
  is a separate parquet without GPS (heading relative to start). Only
  `metadata.jsonl` and `telemetry.parquet` are in
  `data/samples/public/cfahlgren1/`; videos (1.8 GB) not fetched yet, needs
  the user's OK. Using it needs a second ingest path (parquet + MP4s).
  Details in `docs/research/01-footage-access.md`.

## Next step

1. Agent: M2, a Bevy viewer that replays `data/drives/2025-12-21_20-59-54`:
   car moving along the GPS path (interpolate the 10 Hz fixes), front
   camera video in sync, speed/steering/Autopilot overlay.
2. User: when convenient, copy a few minutes of `TeslaCam/RecentClips` off
   the USB drive into `data/raw/` (encryption off on 2026.20+) to test a
   longer, multi-clip drive and your own car (HW3 or HW4).

## Blockers

- None for M2. Own footage still needed to test SEI on HW4 and long drives.
- User to decide: download the cfahlgren1 videos (on Wi-Fi), and whether
  `tdash` should ingest that parquet layout.

## Open questions

- The user's car: HW3 (four cameras) or HW4 (six)? `tdash info` tells.
- Does a dashcam.tesla.com download keep the SEI telemetry? `tdash probe`
  answers it on one decrypted clip.
