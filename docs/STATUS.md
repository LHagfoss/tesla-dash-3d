# Status

Read this first. Update it at the end of every session: keep it under a page,
replace what is stale instead of appending a log.

Updated: 2026-11-24

## Where we are

- Milestone: M0 (footage), M1 (ingest) next. See `PLAN.md`.
- Repo: Cargo workspace skeleton with `crates/core`, `crates/ingest` and
  `apps/tdash`. Nothing processes footage yet.

## Next step

1. User: copy 5-10 minutes of `TeslaCam/RecentClips` into `data/raw/`, with
   dashcam encryption off; report HW3 or HW4 and the firmware version.
2. Agent: M1. Port `dashcam.proto` from `teslamotors/dashcam` with `prost`,
   extract SEI from the front clip's H.264 stream, write `drive.json` and the
   telemetry, and print a summary with `tdash info`.

## Blockers

- No footage yet (M0).

## Open questions

- HW3 (four cameras) or HW4 (six)?
- Does a dashcam.tesla.com download keep the SEI telemetry?
