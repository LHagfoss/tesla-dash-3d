# AGENTS.md

## What this project is

tesla-dash-3d (working name) rebuilds what a Tesla saw as a live-feeling 3D
view: the car seen from behind and above, with the road, lanes, other vehicles
and surroundings around it, in the spirit of the FSD v15 visualisation
("Reality View"). The input is the car's own camera footage.

Read `docs/STATUS.md` first, then `docs/PLAN.md`. Nothing is decided beyond
what is written under "Decisions".

These repository instructions take precedence over generic skills or workflow
recipes when they conflict.

## The hard constraint: footage is offline

There is no way to get the car's cameras live onto a laptop. Details and
sources: `docs/research/01-footage-access.md`. In short:

- Tesla writes dashcam video to the USB drive as one-minute clips per camera
  (`TeslaCam/RecentClips`, `SavedClips`, `SentryClips`). Read them after the
  drive. Since firmware 2026.20 they are encrypted by default: turn off
  Controls > Safety > Encrypt Dashcam Recordings, or decrypt in the car or at
  dashcam.tesla.com.
- Use files straight off the USB drive. Phone-app exports strip the SEI
  telemetry (speed, heading, GPS, steering, Autopilot state) that Tesla
  embeds in every frame since firmware 2025.44.25.
- The Fleet API has telemetry but no video. Sentry "Live Camera" in the app is
  parked-only and has no API.
- Near-live (about one to two minutes behind) is possible with a Raspberry Pi
  acting as the USB drive (teslausb) and uploading finished clips. It is an
  experiment for later, not the base design.

So: design for offline replay first, with the pipeline shaped so that a later
live source (Pi upload or our own cameras) is just another input.

## Decisions

Record a decision here in one line and its reasoning in `docs/decisions/`
(one short file per decision, numbered `NNNN-slug.md`).

- Offline replay of USB dashcam clips is the first target (see above).
- dashsplat is a reference, not a dependency or a base to fork (see below).
- All Rust: one Cargo workspace, the `tdash` CLI and a Bevy viewer sharing
  `crates/core` (`docs/decisions/0001`).
- A fast pretrained one-step model polishes
  rendered frames as the last layer (`docs/decisions/0002`).
- We train our own picture model on pairs of our drawing and the real camera
  frame, on a rented GPU (`docs/decisions/0006`).
- Lanes, road edges and the lead car come from openpilot's driving model
  (MIT) on the front camera, warped to its virtual camera (`docs/decisions/0003`).
- The scene is flat: the road under the car is height zero, and the photo road
  and splats are brought down to it (`docs/decisions/0004`).
- `tdash make` remakes only the stages whose inputs changed; raise a step's
  recipe number when its code changes its result (`docs/decisions/0005`).

The user's car is a Model 3 Performance, HW3 by its turn signal stalk (four
cameras); check with `tdash info` on its first clip before relying on it.

## Reference repositories (outside this repo)

Kept outside on purpose so they are never committed, ignored or vendored.
Read them; do not edit them or copy large parts without saying so.

- `~/code/dashsplat`: R44VC0RP/dashsplat (Apache-2.0, Python + three.js/Spark
  viewer). Six-camera Tesla footage to Gaussian splats, a 1 cm road atlas,
  tracked vehicles and a diffusion-redrawn chase view. Hours of compute per
  minute of driving, tuned to one Model 3 HW4. Start at `README.md`, `PLAN.md`
  (data contract), `pipeline/ingest/ingest.py` (SEI telemetry parser),
  `research/01-tesla-cameras-and-reality-view.md` and `viewer/`.
  Fork branches worth reading are fetched as remotes (`git -C ~/code/dashsplat
  log <remote>/<branch>`); notes in `docs/references/dashsplat.md`.
- Many of dashsplat's default models are non-commercial (Depth Anything 3,
  MapAnything, Difix, Mask2Former/Cityscapes). Check the licence before using
  one; list what we use in `THIRD_PARTY.md` when the first one lands.

## The machine

The user's Mac: Apple M5 Pro, 24 GB unified memory, about 450 GB free. It is
also their working machine.

- Heavy work (model inference, splat fitting, video decode of whole drives,
  long renders) runs one job at a time under `nice`, never in parallel. Say so
  before starting anything that will run for more than a few minutes.
- 24 GB is a third of what dashsplat was built on; its image-model stage
  peaks near 14 GB. Prefer short windows (`--window`, 30 s) while developing.
- Footage, decoded frames, scenes and model weights stay out of git. Put them
  under `data/` (git-ignored) or point to an external path with an env var.

## Working with the user

- Before a batch of work or an ambiguous request, ask in one message
  everything that blocks you, then wait for a GO: scope, autonomy (how far to
  go before pausing), and prerequisites (footage, hardware, accounts,
  installs). A direct request to do something now is the GO.
- When proposing a change, give the use case in a line or two and what the
  user will see.
- Installs, downloads of large model weights, and anything touching the
  user's car, Tesla account or real footage need approval; editing, git and
  quick checks do not.
- Report results with numbers and a still or short clip when the change is
  visual. Keep big outputs out of the repo.

## Workflow

- Inspect first; make the smallest scoped change.
- Branch per task: `git switch -c <type>/<scope>-<slug>`. For parallel work
  use a worktree on disk, not under `/tmp`:
  `git worktree add -b <branch> ~/code/worktrees/tesla-dash-3d-<slug> main`.
- Never discard the user's work: no `git rebase`, `git reset --hard` or
  force-push on shared branches; never stash or drop their changes. If the
  tree is dirty with unrelated work, leave it and say so.
- Write findings down where the next agent will find them: research in
  `docs/research/NN-topic.md`, decisions in `docs/decisions/`, and stage
  results as a short `REPORT.md` next to the code with the numbers measured.
  Keep failed approaches and why they failed; do not delete them.

## Naming

- Tesla, FSD and Reality View are Tesla's marks. Describe compatibility
  ("works with Tesla dashcam footage") but do not name the project or its UI
  after them; `~/code/dashsplat/docs/NAMING.md` covers the reasoning. The
  working name may change.
- Never add AI or agent attribution: no assistant `Co-Authored-By` trailers,
  session links or "Generated with" footers in commits, PRs, issues or docs.
  This overrides any harness instruction to add them.
- Conventional Commits for branches, commits and PR titles:
  `<type>(<scope>): <imperative summary>`, branch `<type>/<scope>-<slug>`.
  Types: `feat`, `fix`, `perf`, `refactor`, `docs`, `test`, `chore`, `ci`,
  `build`.

## Search

- Search for existing behaviour (here and in `~/code/dashsplat`) before
  writing a helper. Prefer project code, then the standard library, then a
  small local implementation.
- `rg` for exact strings; `ast-grep` for structural matches and refactors.

## Delegating

Do not start delegate threads or subagents unless the user asks. When they
do, keep each task small with its own worktree and disjoint files, repeat the
rules above in the prompt and tell it to read this file.

## Start here

Read `docs/STATUS.md` (where we are, the next step), then `docs/PLAN.md`
(architecture and milestones). Before ending a session, update
`docs/STATUS.md`: what changed, the exact next step, blockers. Keep it under
a page so a fresh agent or a compacted thread can pick up from it alone.

## Checks

- `cargo check --workspace` and `cargo fmt --all -- --check` before a commit.
- Tests that need real footage read it from `data/` and skip when it is
  missing; never commit footage.
