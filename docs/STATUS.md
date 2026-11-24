# Status

Read this first. Update it at the end of every session: keep it under a page,
replace what is stale instead of appending a log.

Updated: 2026-11-24

## Where we are

- Milestone: M1 (ingest) code written, not yet run on real footage. M0
  (footage) still open.
- Branch `feat/ingest-sei-telemetry`: `crates/ingest` reads MP4 boxes, walks
  the H.264 NALs, decodes Tesla's SEI protobuf (`prost`, fields from
  `teslamotors/dashcam`'s `dashcam.proto`), groups clips into drives (gap over
  90 s splits) and writes `data/drives/<id>/{drive.json,telemetry.jsonl}`.
- CLI: `tdash ingest <folder> [--out data/drives]`, `tdash info <drive>
  [--track]`, `tdash probe <clip.mp4>`.
- Tests: synthetic clips built in memory (`crates/ingest/src/tests.rs`);
  `real_footage_has_sei` runs on `data/raw/` when present. An ffmpeg-made clip
  probes as 108 frames, 0 SEI (x264's own SEI correctly ignored).

## Next step

1. User: copy 5-10 minutes of `TeslaCam/RecentClips` into `data/raw/`
   straight off the USB drive. On firmware 2026.20+ either turn off
   Controls > Safety > Encrypt Dashcam Recordings before driving, or decrypt
   at dashcam.tesla.com. There is no cloud copy.
2. Agent: `tdash probe` one front clip, then `tdash ingest data/raw` and
   `tdash info`; check speed, distance and the track against the real drive;
   write `crates/ingest/REPORT.md` with the numbers. Then M2 (Bevy replay).

## Blockers

- No footage yet (M0).

## Open questions

- HW3 (four cameras) or HW4 (six)? `tdash info` will tell from the files.
- Does a dashcam.tesla.com download keep the SEI telemetry? `tdash probe`
  answers it on one decrypted clip.
- Tesla clips are assumed to carry one slice NAL per frame (as Tesla's own
  parser assumes); verify frame counts match ffprobe on real footage.
