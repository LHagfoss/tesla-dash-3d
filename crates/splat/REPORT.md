# Splats of the surroundings (M5)

## Far off: trees and clouds (`tdash horizon`, 2026-12-11)

Past the splats there was flat grey. Now every 60 m of the drive has a
picture of what lies all round (2880x208, -4 to +22 degrees), hung behind
everything by the viewer (`apps/viewer/src/horizon.rs`), one fading into the
next. Each is made of the frames within 100 m either way, all six cameras,
aimed at points 500 m off: what is close slides past and drops out.

| Check (day drive) | Result |
|---|---|
| Whole drive | 97 pictures, about 8 min on the slow cores, 54 MB |

What it took:

- Cameras do not agree on the sky: each is brought to the viewer's sky per
  channel, after undoing its lens's own shading (found from the sky itself).
  Without that the front camera stood out as a rectangle.
- The middle third by brightness per camera, then the cameras blended by how
  far from its edge each saw the spot. The middle value of everything at once
  jumped from camera to camera.
- On the banked bridge the horizon came out tilted by 2 degrees. `tilt`
  levels it, but only where at least half the horizon lies on one line and
  the answer is within reach: at 35 % it took a row of trees for the horizon
  (184 s) and lifted them into the sky.
- The viewer's fog takes the colour of the land under the horizon; in the
  sky's grey it left a pale strip across the trees.

- The ground far from the road takes its colour from the same pictures
  (`apps/viewer/src/horizon.rs`): the land's blurred colour near by, the
  picture itself from 150 m on, so the plain runs into the trees without a
  line. The picture laid on near ground broke into shards.
- Past the bridge's side walls the cameras see the river far below, over the
  wall: painted at road height it was dirty streaks, and the splats there
  were rubble. `ground` now leaves the picture out there (`Past`), keeps the
  coarse ground only where the other carriageway lies (to the left), and
  `splat-clean` drops what is lower than 2.5 m. The window at 210 s
  loses 57 % of its splats.

Limits: overcast drives only; trees close by at a standstill smear; nearby
woods are seen twice, sharp as splats and soft behind them.

## The road across the median (`tdash across`, 2026-12-11)

Between 105 and 122 s the oncoming cars drove on grass, and beside the
bridge (205-235 s) on a flat grey patch or nothing: our cameras see the far
carriageway only at a glance, along the top of the grass, or not at all past
the bridge's wall. Elsewhere the photo road shows it.

But the cars over there were followed, and where they drive there is a road:
a strip as wide as they spread (7.4-10 m), every 2 m of our path, in our own
road's colour with the wear of two lanes. On this drive one strip, 4990 m
long, of which 1530 m are drawn: where the ground already shows grey it
stays. Where the strip is drawn, past a wall the ground leaves the place
open, and `splat-clean` drops splats lower than 2 m on it.

A stretch without oncoming cars is bridged up to 120 m, and up to 450 m
where our own road runs straight: no car came by for 400 m at the bridge.

Limits: the edges are a guess from where the cars drove, without shoulders
or lane lines; a gap longer than that stays open; traffic on the right only.

## Empty places (2026-12-11)

Beside the road the photo road showed three wrong things: barriers lay flat
as dark streaks, what they hide was painted with their smear, and past the
verge everything was dead grey.

**`tdash relief`** finds what stands beside the road. Every fourth frame of
the front and side cameras goes through Depth Anything V2 small (Apache-2.0)
in straightened pictures; the road surface and the calibration's points give
each picture its scale; every pixel votes for a height in its 0.5 m cell.
Whole drive: 1644 of 2246 pictures fitted (median miss under 8 %), 1.22 M
cells, 0.40 M with something standing, 43 min quietly. The votes are kept:
`--again` counts them anew in seconds.

**Walls** (`crates/splat/src/walls.rs`): the cheapest line along our path
through low standing cells (0.45-1.75 m) on either side. The share of the
line with a clean face (nothing standing before it) tells walls from bushes
without doubt: the bridge's barriers 0.87 (832 m) and 0.89 (957 m), bushes
0.62-0.72. The cameras' frames are laid on it upright, the top edge is found
in the picture, and the viewer draws face, top and back.

**The road photo** takes those walls as they stand, so ground behind one is
left to the next frame that sees over it. Behind anything else that may
stand, a look counts for a fiftieth, and on the coarse ground next to nothing
unless it is as bright as a road: bushes' smears are dark, a carriageway seen
under the trees is not.
Dark grass keeps its green (colour is judged against brightness), and the
coarse ground fills what nobody saw from the greenery near by rather than
from the road. 470 s quietly for the drive, of which most is the walls' and
the shadows' share.

Tried and dropped:

- A cell counts from three frames on: at 24 m/s the bridge's barriers are in
  one or two and came out as dashes. One frame is enough for a line.
- Leaving *all* ground behind standing cells unpainted: half a median went
  (trees' crowns stand too, and nothing hides below them), lawns got holes.
- Taking broad low "standing" areas for rising ground before the walls were
  found: it ate the bridge (119 pictures of wall became 16).

Still empty: the guard rail before the bridge (185-192 s), too thin and see-through for the depth model.

## The recipe now: the whole street (2026-12-10)

`scripts/splat-drive.sh <drive>` after `tdash calibrate`. What changed from
the older recipe below, and why:

- **Measured cameras** (`crates/calib/REPORT.md`): side lenses, clocks,
  rolling shutter and the car's real motion. The old poses were 4-7 px off,
  which is what blurred the trees.
- **Mask only what moves** (`--whole`). The old masks hid about 75 % of
  every image (road, verge, sky), so most pictures held little to train on:
  better cameras alone gave only 18.7 to 19.0 dB.
- **The sky is painted one flat grey** (166, 171, 174) and Brush gets that
  colour as its background without noise. Masking it let Brush put anything
  there; training it left fog above the trees.
- **Side cameras in two strips** (`--strips 2`), each posed at its own rows'
  time, as rolling shutter at 28 m/s moves the car 0.4 m down a frame.
- **Starting points from the calibration only** (and the road within 20 m).
  Guesses 15-20 m out along rays above the horizon, kept at first, were the
  fog in every splat so far: each picture was fitted with its own veil. The
  score hid it (20.0 dB with, 19.3 without, 4k steps), as Brush's eval
  renders leave the sky black and every soft edge against it counts; the
  pictures do not (crossing, signal arms and shops readable only without).
- **Brush's mask fix**: with masks and a background colour it trains masked
  pixels as `pixel + background`, which SSIM smears into white frames round
  cars. In `brush-train/src/train.rs` the mix now also needs
  `!masked_alpha` (local branch `local/mask-background`).
- **Parked cars** off our path stay in the pictures, and the viewer drops
  their stand-ins.
- 5 frames a second at 960 px, 15 000 steps, 2.5 M splats: 37 min a 30 s
  window at 55 % GPU time; cleaning keeps 24 %.
- **Hills are taken out** (`docs/decisions/0004`): `splat-clean` lowers every
  splat by the road's height, and the starting points lie on the real road.
  Those two windows (180, 210 s) had been cleaned wrongly first, so they
  were trained again: the fog at 190 s went and trees came back. The raw
  export is now kept (`raw.ply`); for the other eight that is the first
  cleaning, hills still in.
- `splat-clean` keeps the verge (it drops ground only within 9 m of the
  path) and drops sky-coloured fringes.

`tdash splat-score <window> <eval dir>` compares Brush's held-out renders
with the real pictures, without the masked parts. 5-15 s, 4k steps:
old cameras 19.0 dB, measured cameras 22.1 dB.

Everything below is the older recipe and how it got there.

Gaussian splats of a short window of the drive, trained with Brush and
drawn in the viewer, so the roadside (trees, fences, buildings, signs,
poles) shows as it really looked instead of bare ground.

## How

1. `tdash objects` (any model) fits each camera's tilt and roll to the
   drive and writes `stages/objects/rig.json`.
2. `tdash splat-prep <drive> --from 150 --secs 30` writes a nerfstudio
   training set into `stages/splat/w150-30/`:
   - every camera at 3 frames a second, 960 px wide (PNG);
   - camera-to-world poses from the ego path (flat road, no pitch or roll
     of the car) and the fitted rig, in the viewer's axes (x east, y up,
     z south) relative to the window's first pose (`origin.json`);
   - each camera as an equidistant fisheye (`OPENCV_FISHEYE`, k = 0),
     the model the rig was fitted with;
   - masks: road users from the detection boxes (grown 12 %; lights,
     signs and hydrants kept, they stand still), the lens border and our
     own bumper (dark pixels that barely change), the flank strip at the
     repeaters' inner edge (6 %), and the sky (above the horizon, brighter
     than 95 and nearly grey), so the viewer's own sky shows instead;
   - starting points (`points.ply`): road points where pixel rays meet
     the ground within 40 m, coloured from the image, and points 15 m out
     along rays just above the horizon (up to about 10°).
3. Brush (`~/code/brush`, Apache-2.0, built with
   `cargo build --release -p brush-cli`) trains it:
   `brush-cli <window> --total-train-iters 15000 --max-splats 1500000
   --export-path "./{dataset}/"`.
4. `tdash splat-clean <drive> <window> <export.ply>` writes
   `<window>/splat.ply` without faint (opacity under 0.08) or huge (over
   3 m) splats, streaks (longest axis over 8x the middle one, from motion
   blur), the ground (below 0.5 m: the camera road texture shows it
   better), floaters over our own road (within 6 m of the path) and
   anything over 60 m from the path. The viewer loads
   every window that has one (`apps/viewer/src/splats.rs`,
   `bevy_gaussian_splatting` 9.0.1) and `S` toggles them.

Temporal anti-aliasing turns the whole view black once splats are drawn
(they have no motion vectors); the viewer drops it from the main camera
when a splat is loaded and keeps SSAO and bloom.

A first attempt masked "pixels that barely change" as our own car; plain
asphalt and grass barely change too, so 24-42 % of the side and rear
images were masked, road included. Masking only dark static pixels plus a
fixed flank strip fixed it (back 22 %, the rest 1-8 %).

## Results (2026-12-09, M5 Pro, day drive `cfahlgren1`, 150-180 s)

| Check | Result |
|---|---|
| Training set | 540 frames (6 cameras x 90), 140 610 starting points, 273 MB |
| Masked share (with sky) | front 30 %, back 36 %, pillars 22-23 %, repeaters 37 % |
| Brush build | 3.5 min, release |
| Smoke run, 300 steps | 20 s including loading |
| Run 1 (no sky mask), 5k steps | 2 min, 1.19 M splats (267 MB); viewer 48 fps, dev build |
| Run 1, 10k steps | 8 min, 2.69 M splats (606 MB); cleaning keeps 60 % |
| Run 2 (sky masked, capped at 1.5 M), 15k steps | 10.5 min, 1.5 M splats (354 MB); cleaning keeps 395 k (26 %, 93 MB) |
| Run 2 look | treelines and bushes along both verges with no sky fog; road, verges and the far carriageway from the procedural road and camera texture; trees still soft and smeared up close |
| Run 1 look | treelines with trunks on both sides, grass verges, the road corridor clear after cleaning; grey "smoke" above the trees (the sky trained as splats) and blotchy ground close to the car |

## Limits and next

- Poses assume a flat road and a car that does not pitch or roll; rolling
  shutter and the small time offsets between cameras are ignored.
- The lens model is the rig's equidistant fisheye with no distortion
  terms.
- One window at a time; the viewer shows each where it was trained.
- The cameras only ever look from car height, so seen from the chase
  camera above, the ground near the car is blotchy.
- `tdash-viewer --shot <png> [--shot-view n]` saves one frame and quits,
  for checks when the screen is locked.

# Road atlas from all six cameras

Since 2026-12-10 it takes each frame's camera position from `tdash calibrate`
(poses and lenses), takes out each camera's tint by the grey sky, and greys
weak colour (under 18 of 255 between channels: lens tint on asphalt). Before,
lane paint doubled and the road was teal.

`tdash ground <drive>` lays every camera's view of the road onto one
photographic atlas: 5 cm cells in 25.6 m tiles (`stages/ground/tiles/`,
RGBA PNG, alpha is how well a cell was seen) and `ground.json`. The viewer
streams the tiles within 220 m of the car (`apps/viewer/src/atlas.rs`),
with alpha-weighted mipmaps and 16x anisotropic filtering, unlit (the
photograph already holds the light). `G` cycles the atlas, the live front
camera and the plain painted road.

## How

- Frames at 5 Hz, the detection rate, so every frame has its own boxes:
  road users are masked (boxes grown 12 %, 2 % more downward); our own car
  by its footprint, dark pixels that never change over the drive's key
  frames (back 22 %, repeaters 6 % with the flank strip), and the front
  image below 91 % of its height (the bonnet).
- Each cell gets a weighted mean of every view: (pixels per metre / 20,
  capped at 1) cubed, times a fade at the image border, a fade over the last
  5 m of each camera's reach (front 3-32 m ahead, 18 m to each side; the
  others 16 m around the lens), and a trust per camera (front 1, sides
  0.25, back 0.15).
- The front image's lowest rows above the bonnet fade in over 12 % of the
  height: they catch the dashboard's reflection, which tinted every fifth
  metre cyan.
- Other cameras are matched to the front per channel by a gain from the
  cells both saw (smoothed per frame, 0.3 a step): x0.84-0.97 red,
  x0.96-1.15 green, about x1.0-1.1 blue.

## Results (2026-12-09, day drive `cfahlgren1`, 5 min, 5.7 km)

| Check | Result |
|---|---|
| Whole drive | 8965 frames, 675 M cell samples, 58 s (2.6 cores, dev build), 580 tiles, 111 MB |
| 30 s window | 900 frames in 6-7 s |
| Viewer | tiles stream in within a second of the start; arrows, the turn lane, the median and the far carriageway show at 4:50 |

Tried and dropped:

- Weight by pixels per metre to the fourth with no cap, no trust per
  camera: bands every 5.6 m (one front frame at 28 m/s) where the front's
  near rows (cyan, dashboard reflection) met the next frame's far rows,
  and the side cameras' view of our own shadow right beside the car won.
- Gain and offset per channel by least squares: the slope shrank to the
  clamp (0.56) with the offset at its limit, as both sides are noisy.
  Matching means and spreads instead swung from x0.67 to x1.5 frame to
  frame: the overlaps mix grass and road a little out of register.

Since 2026-12-10 it also follows the road's height (`crates/calib/REPORT.md`).
The viewer must draw it before the splats (`FIRST` in
`apps/viewer/src/atlas.rs`): they leave no depth, and for half a day the
coarse ground painted over every bush. That order comes from Bevy's depth
bias, which must not reach the drawing (`InOrder`): on an NVIDIA card, unlike
the Mac, a tile touching the camera sank under the painted road with it.

Limits: beside the road (kerbs, verges and anything standing smear outward);
the ground beside a car driving alongside us is never seen; poses come from
speed and heading only on this drive (no GPS).

## Sharper retrain of 150-180 s (2026-12-09)

1448 px, 5 frames a second, `--render-mode mip`, up to 3M splats.

| Steps | Wall time (cumulative) | Splats trained | Kept by `splat-clean` |
|---|---|---|---|
| 10k | 7 min | 1.83 M | 313 k (17 %) |
| 20k | 26 min | 2.34 M | 434 k (19 %) |
| 30k | 46 min | 2.36 M | 479 k (20 %) |

Against the old 960 px, 3 fps splat the tree lines hold together as rows of
trees instead of large floating blobs, and the far carriageway shows. 20k
and 30k look the same from the chase view, so the drive script stops at
20k. Steps slow down as the splat grows (7 min for the first 10k, about
20 min for each further 10k), and about 80 % of what is trained is ground
that `splat-clean` drops (the photo atlas draws it). So the prep now masks
the road corridor (7 m either side, 30 m out, from each camera's mount) and
skips seeds there, and the script caps splats at 1.5 M. Trees still smear
from above, where no camera looked from.
