# dashsplat and its forks

Checked 2026-11-24. Local clone: `~/code/dashsplat` (outside this repo), with
the forks below added as git remotes.

## Upstream: R44VC0RP/dashsplat

Published 2026-11-22, 231 stars, 40 forks, Apache-2.0 code. Built in about a
day by AI agents directed by Ryan Vogel from one 6-minute drive of his Model 3
(HW4), on a Mac Studio M5 Ultra with 96 GB.

Pipeline: ingest (decode six cameras and the SEI telemetry, dead-reckon a
track) → calibration from the footage itself → 6-DoF poses → road attitude
and mosaic → depth and masks → 1 cm ground atlas → Gaussian-splat scenery →
tracked vehicles as rigid models → chase view redrawn by NVIDIA Difix-ref →
three.js/Spark web viewer (60 fps on an M5 Max).

What matters for us:

- Not real time: preview tier about 14 min per minute of driving on an M5
  Ultra, full tier about 52, generated chase view 86-102.
- No calibrated rig or sample scene is included; nothing runs out of the box.
- Several default models are non-commercial.
- Most reusable pieces: the SEI parser (`pipeline/ingest/ingest.py`), the
  camera research (`research/01-*.md`), the data contract (`PLAN.md`) and the
  viewer's streaming/playback (`viewer/`).
- `docs/how-it-was-run.md` is their old AGENTS.md: rules for keeping the
  working Mac free and sending heavy jobs elsewhere.

## Forks with changes (of 40; the rest are untouched copies)

| Remote / branch | What it adds |
|---|---|
| `JeffFromTheIRS/main` | HW3 support: accepts four cameras, `pipeline/common/hardware.py`, ingest and calibration fixes found on real HW3 footage. Read this if the user's car is HW3. |
| `gunt3001/develop` | Per-car calibration settings in `calib/car.json`, helper tools in `tools/calib/`, a step-by-step `docs/calibrating-your-car.md`, and a CLAUDE.md comparing Mac vs CUDA (RTX 4080). |
| `msfbeast/mac-bootstrap` | One-command Mac setup: `pipeline/run/setup-mac.sh` and a `Brewfile`. |
| `AlexSmiley/feat/browser-standalone-demo` | Viewer runs standalone in the browser with a bundled demo scene and Vercel config. |

Names like `MuhammadBinary/dashsplat-TeslaFSD-V15` and
`amirabbbbas/dashsplat-tesla-selfdriving-3d-world` are renamed copies with no
new commits.

Look at a fork's changes with
`git -C ~/code/dashsplat log --stat origin/main..<remote>/<branch>`.
