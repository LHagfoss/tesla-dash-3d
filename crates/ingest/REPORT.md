# Ingest: first run on real footage

Measured 2026-12-08 on a public sample drive (no footage of our own yet).

## Footage

`TayZak/TeslaClip` on GitHub (the demo clips behind tesclip.com, fetched via
`https://raw.githubusercontent.com/TayZak/TeslaClip/main/<name>`). One drive,
`2025-12-21_20-59-54`, four cameras (`front`, `back`, `left_repeater`,
`right_repeater`), so HW3. 1280x960 H.264, about 20 MB and 30 s each. The repo
has no licence: use it locally for testing only, never commit or redistribute
it. Kept in `data/samples/public/tayzak/` (git-ignored).

## Results

| Check | Result |
|---|---|
| Frames with SEI | 1088/1088 front, 1090/1090 back, 1088/1088 left, 1087/1087 right |
| Frame count vs `ffprobe -count_packets` | equal on all four |
| `tdash ingest` wall time | 15 ms (debug build, 80 MB) |
| Duration | 30.2 s |
| Frame rate | 35.96 fps; frame spacing 19.3 to 41.9 ms (not constant) |
| Speed | 57 to 102 km/h; Autopilot state set on 26% of samples |
| Distance, integrated speed | 686.5 m |
| Distance, GPS path | 696.9 m (+1.5%) |
| Distinct GPS fixes | 303 in 30 s (about 10 Hz; repeated between fixes) |
| Heading | 323° turning to 8°, matches the GPS track direction |

## Notes

- Use the MP4 `stts` times, not a fixed frame rate: frame spacing varies.
- GPS updates at about 10 Hz while SEI is per frame; interpolate positions
  between fixes (or integrate speed and heading) for smooth motion in M2.
- The back camera holds 2 more frames than the front for the same minute;
  align cameras by time (or `frame_seq_no`), not by frame index.
- Also found: `eried/teslavisionfake` (MIT) ships decoded telemetry
  (`docs/minute/telemetry.json`: 44 s at 12 Hz, speed, pedal, steering,
  heading, no GPS) but no source clips.
