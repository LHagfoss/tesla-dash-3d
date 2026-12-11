# perceive: lanes (M3a) and objects (M3b)

`tdash lanes data/drives/<id> [--from s] [--secs n]` runs openpilot's driving
model (`driving_supercombo.onnx`, MIT, 70 MB) over the front camera at 20 Hz
and writes `stages/lanes/lanes.jsonl` (one record per step: four lane lines,
two road edges with their uncertainty, the lead car, the predicted path) plus
`stage.json` (model hash, camera model). The viewer draws it (`L` toggles).

## How

- Model file: `data/models/openpilot/driving_supercombo.onnx`, from
  `commaai/openpilot` master, `openpilot/selfdrive/modeld/models/`, git LFS,
  SHA-256 `962396e7…cb3548`. Inputs and output slices read from the file
  itself (`examples/inspect.rs`); constants from `modeld/constants.py`,
  parsing from `parse_model_outputs.py`, warp and YUV packing from tinygrad's
  `examples/openpilot/compile_warp.py`.
- Inputs: `new_img` [2,6,128,256] u8 (narrow view f = 910 px and wide view
  f = 455 px, each YUV 4:2:0 packed as four Y phases + U + V), recurrent
  state (`state_img_q`, `state_desire_q`, `state_feat_q`) fed back from the
  `next_state_*` outputs, `desire` zeros, `traffic_convention` [1, 0],
  `action_t` [0.3, 0.3].
- Warp: per-pixel lookup tables, nearest neighbour and clamped like
  openpilot's. Model pixel → ray in a road-level frame → our camera through
  the shared `FrontCalib` (HW4: equidistant fisheye, f = 3638.7 px at
  2896 px, pitch -0.3°; HW3: pinhole, assumed 50°). ffmpeg decodes the front
  camera at 724 px wide so its focal length is about 910 px.
- Both views come from the one front camera (comma's wide view normally
  comes from a second, wide camera); edges of the wide view repeat border
  pixels.
- ONNX Runtime 1.31 through `ort` 2.0.0-rc.15, CPU, 4 threads.

## Results (2026-12-09, M5 Pro, debug build with deps at opt-level 2)

| Check | Result |
|---|---|
| Speed | 10.5 ms per model step; 5 min drive (5976 steps) in 64 s, decode included |
| Ego lane lines seen (prob > 0.5 for both) | day HW4 `cfahlgren1`: 84 % of steps; night HW3 TayZak: 92 % |
| Lane width at 6.75 m ahead (both lines seen) | day: median 3.12 m (p10 2.81, p90 3.24); night: median 3.13 m (p10 3.02, p90 3.24). US lanes are 3.0 to 3.7 m |
| Lane centre offset, 40-70 s | median -0.08 m (car centred in its lane) |
| Lead car, 40-70 s | found in 588 of 592 steps; 6.4 m ahead at 0 m/s while telemetry shows the car stopped from 47 s, queued at a light |
| Overlay on the camera ground (viewer) | model lines land on the painted lines, edges on the kerb and the centre line; the lead stand-in sits where the real car meets the road |

Street furniture and the medium model (2026-12-09): COCO's traffic light,
stop sign and fire hydrant are kept too. Lights and signs stand on poles, so
their box bottom is not on the road: they are placed from their size alone
(the longer box side as 1.0 m for a light housing, 0.8 m for a stop sign,
which also covers lights hung sideways) and get their height from the ray
through the box middle. They are tracked as still objects (tiny process
noise) and left out of the range checks. A probe on 120 sampled frames
(`examples/probe_classes.rs`) found 146 lights with medium against 120 with
nano, and 530 cars against 416, so the day drive now uses medium:

| Check | Result |
|---|---|
| Whole drive, medium 576 px, 5 Hz, 6 cameras | 8965 images in 38 min (252 ms each), 25 354 placed boxes (nano: 13 733) |
| Boxes by class | car 15 961, truck 4788, traffic light 3704, hydrant 509, stop sign 255, person 128, bus 9, motorcycle 4 |
| Tracks | 752 (626 cars, 79 traffic lights, 25 stop signs, 15 hydrants, 4 trucks, 3 people); median life 3.4 s |
| Height of the middle above the road | lights median 5.0 m (3.2 to 9.1), stop signs 2.3 m |
| Refitted with medium | left repeater tilt +4.0°, roll -3.25°; right pillar -2.2°, +1.25°; range scales 0.78 (back) to 0.96 |
| Viewer check, waiting at the light (66 s) | mast arms with signal heads over the road where the front camera shows them, a hydrant on the verge, cross traffic in the junction |

`stages/objects/rig.json` keeps the fitted cameras for later stages (splats).

Tracking v3 (2026-12-09, after "cars fly through the screen, spawn and
vanish, drive weird"). Measured first in our path's frame (along the
path we drove, and left of it), on the day drive with medium:

- Yaw per camera, fitted like the range scale: the median bearing error
  of each camera's boxes against trusted cameras' tracks (errors over 12°
  are mismatches and left out). Left pillar -1.0°, right pillar +0.9°,
  back -0.6°, repeaters ±0.2°.
- Process noise along and across the road (ego heading): 3 m/s² along,
  0.7 across, so sideways placement noise is smoothed instead of read as
  sliding.
- Stitching: pieces of one car split by a camera hand-off or a miss join
  when they run within 10 m along, 2.2 m across and 6 m/s for their shared
  time (or coasting across a gap up to 2.5 s); two pieces with boxes from
  the same camera frame never join (two cars queued in one lane stay
  two). Joined pieces are filtered again as one.
- Road users need 6 boxes over 1.5 s (was 4 over 0.5 s).
- Vehicles moving faster than 6 m/s at 25 to 65° to the road for most of
  their track are dropped: on these roads traffic drives along the road
  or straight across it; diagonal sweeps were distant boxes whose range
  kept changing (checked against the front camera at 158 s: a divided
  highway with no cross traffic).
- Vehicles driving our way are pulled toward the middle of the nearest
  lane (3.7 m lanes centred on our path, three either side) by a smooth,
  order-keeping pull that gives way at lane edges, so lane changes still
  show; their heading follows the lane plus the sideways motion left.
  `src/pathframe.rs` maps to and from the path's frame.
- Viewer: stand-ins drive in and out at their end speed for 0.5 s while
  they ease in or out (they used to stand still for 0.25 s).

| Check (vehicles, whole drive) | v2 | v3 |
|---|---|---|
| Tracks | 630 | 489 (79 diagonal sweepers dropped) |
| Median life | 3.4 s | 3.8 s |
| Sideways speed against our path, median / p90 | 0.61 / 5.98 m/s | 0.26 / 2.36 m/s |
| Same direction, highway part, p90 | | 2.6 m/s |
| Born 0-30 m ahead in our three lanes / right beside us | 7 / 6 | 4 / 3 |
| Top-down trails, 150-160 s and 285-295 s | diagonal sweeps and loops across lanes | straight lines along the lanes; one loop left 50 m ahead at 285 s |

openpilot's lanes are 3.1 m wide here (its camera height differs from
ours), our placements put the next lanes 3.8 to 4 m out; US lanes are
3.66 m. The lane pull uses 3.7 m and does not know how many lanes the
road has: a car placed 6 m to our right on a two-lane road is pulled to
a third lane that is not there (150 s; openpilot's road edges are too
loose to bound it).

## Limits and next

- Camera height and pitch differ from comma's (about 1.22 m); lane widths
  still come out plausible, so no scale correction is applied. Check on the
  user's own HW4 footage.
- Lines are drawn flat on the ground; the model's heights (z) are not kept.
- Only one lead car (now); leads 2 and 4 s ahead and cars in other lanes
  need RF-DETR (M3b).
- CoreML was not tried; the CPU is already about 5x faster than real time.

# Objects stage (M3b)

`tdash objects data/drives/<id> [--model …] [--rate 5] [--from s --secs n]`
runs RF-DETR (Apache-2.0, COCO) on all six cameras, places each box on the
road, merges what overlapping cameras saw, tracks in world coordinates and
writes `stages/objects/{detections.jsonl,tracks.json}`. `--retrack` redoes
only merging and tracking from the saved detections (seconds). The viewer
draws the tracks as stand-ins (`O` toggles).

## How

- Model: `onnx-community/rfdetr_{nano,small,medium}-ONNX`, inputs stretched
  to the model's square (384, 512, 576 px) by ffmpeg, ImageNet
  normalisation, sigmoid scores, kept classes person, bicycle, car,
  motorcycle, bus, truck, score at least 0.45.
- Placement (`rig.rs`, `objects.rs`): HW4 mounts and fields of view from
  dashsplat's fitted rig, equidistant fisheye, front camera from our
  `FrontCalib`, all cameras lifted with it. Range blends two cues by
  their uncertainty: where the box bottom meets the flat road (sharp
  close by, poor far away) and the object's typical height (car 1.5 m,
  about as good at any range). The centre is then half the object's
  depth along the line of sight. Each box gets a covariance that is long
  along the line of sight and narrow across it. Boxes cut by the image
  bottom, on our own footprint, beyond 115 m, or more than 30° off the
  rear camera's axis (its fisheye corners are poor) are dropped.
- Self-calibration per drive, from the saved boxes (the rig is another
  car's; v1 placed the left repeater's cars about 3x too close):
  1. tilt and roll per camera, grid-fitted so the road-contact range
     agrees with the range from car height (median |log ratio|);
  2. how far to trust each camera's road-contact cue (tilt spread at
     which its disagreements look like chance);
  3. a range scale per camera from cars it shares with trusted cameras:
     front first (checked against lane widths), then the pillars, then
     repeaters and rear.
- Tracking (`kalman.rs`): constant-velocity Kalman filter per object in
  world metres, fed one camera frame at a time at its own time;
  association by Mahalanobis distance (gate 16) plus log-determinant;
  lost after 2 s; then Rauch-Tung-Striebel smoothing over the whole track
  and resampling at 10 Hz (cubic Hermite). At least 4 hits over 0.5 s.
  Tracks that never exceed 3 m/s and drift under 0.8 m/s are pinned in
  one place. Heading from smoothed motion above 3 m/s, snapped to the
  road (ours or reversed) within 25°, turning at most 1.6 rad/s. Tracks
  following another for most of their life are dropped as duplicates.
  "Trucks" under 2.3 m tall (pickups, vans) are drawn as cars.
- `tdash objects --retrack` redoes calibration, placement and tracking
  from `detections.jsonl` in about a second. `TDASH_DUMP_TRACKING=<csv>`
  writes every box with the track it joined.

## Results (2026-12-09, M5 Pro, CPU, day drive `cfahlgren1`)

| Check | Result |
|---|---|
| Speed per 384 px image, CPU (steady) | nano 92 ms, small about 200 ms, medium 230 ms; medium int8 slower (300 ms) |
| CoreML (MLProgram, all units) | slower than CPU: nano 143 ms, medium 334 ms; batching 6 images slower still. Opt-in with `TDASH_COREML=1` |
| Whole drive, nano, 5 Hz, 6 cameras | 8965 images in 17 min (113 ms each incl. decode), 13 733 placed boxes |
| Detections by range | 0-10 m 1214, 10-30 m 6078, 30-50 m 3952, 50-70 m 2491 |
| Tracks, v1 (greedy, flat rig) | 737; median life 2.0 s, p90 7.0 s |
| Fitted per camera | front tilt 0.0°, roll -1.0°; back -0.5°, -1.5°; left pillar -0.5°, +0.25°; right pillar -1.5°, 0°; left repeater +3.7°, -2.75°; right repeater -0.2°, -0.5°. Range scales 0.86 (left pillar, left repeater) to 1.07 |
| v1 to v2 (vehicles, `examples/` dumps + scripts) | tracks 735 to 453; median life 2.0 to 2.8 s; born within 15 m of us 190 to 22; ending within 15 m 59 to 9; apparent acceleration median 6.5 to 0.6 m/s² (p90 25 to 3.0); heading jumps over 20° between 10 Hz points 273 to 0 |
| Hand-off, oncoming car across the median (153-156 s) | one track from front through left pillar and left repeater, 14-16 m to our left in every camera (v1: front 17 m, repeater 11 m, new track at each camera) |
| Stability, car ahead while stopped (50-65 s) | the same box every step, placed 9.9 m from our centre (openpilot: 6.4 m bumper to camera, so about 1 m apart) |
| Viewer check | queue at the light: lead, SUV in the next lane and the truck and pickup behind all where the cameras show them; at speed, the box truck ahead in the left lane and traffic across the median |

Per-track sizes (`--retrack` on `cfahlgren1`): all 456 of 456 tracks received a
per-track `(length, width, height)` from the median of their whole-box measured
heights (clamped per class, with footprint scaled gently from the class
default): 440 cars (median height 1.36 m, p10 1.25 m, p90 1.58 m, range
1.20–2.20 m; median footprint 4.60 × 1.82 m), 13 trucks (median height 2.44 m,
p10 2.31 m, p90 3.16 m, max 3.29 m; median footprint 6.09 × 2.31 m), and
3 people (median height 1.20 m, range 1.20–1.56 m). In the viewer, stand-ins
scale to their track size and ease in/out over 0.4 s at track ends and across
gaps.

Street furniture and the medium model (2026-12-09): COCO's traffic light,
stop sign and fire hydrant are kept too. Lights and signs stand on poles, so
their box bottom is not on the road: they are placed from their size alone
(the longer box side as 1.0 m for a light housing, 0.8 m for a stop sign,
which also covers lights hung sideways) and get their height from the ray
through the box middle. They are tracked as still objects (tiny process
noise) and left out of the range checks. A probe on 120 sampled frames
(`examples/probe_classes.rs`) found 146 lights with medium against 120 with
nano, and 530 cars against 416, so the day drive now uses medium:

| Check | Result |
|---|---|
| Whole drive, medium 576 px, 5 Hz, 6 cameras | 8965 images in 38 min (252 ms each), 25 354 placed boxes (nano: 13 733) |
| Boxes by class | car 15 961, truck 4788, traffic light 3704, hydrant 509, stop sign 255, person 128, bus 9, motorcycle 4 |
| Tracks | 752 (626 cars, 79 traffic lights, 25 stop signs, 15 hydrants, 4 trucks, 3 people); median life 3.4 s |
| Height of the middle above the road | lights median 5.0 m (3.2 to 9.1), stop signs 2.3 m |
| Refitted with medium | left repeater tilt +4.0°, roll -3.25°; right pillar -2.2°, +1.25°; range scales 0.78 (back) to 0.96 |
| Viewer check, waiting at the light (66 s) | mast arms with signal heads over the road where the front camera shows them, a hydrant on the verge, cross traffic in the junction |

`stages/objects/rig.json` keeps the fitted cameras for later stages (splats).

Review fixes (2026-12-09, `docs/research/03-review-2026-12.md`), all
measured with `--retrack` on the day drive, vehicles only:

| Change | Before | After |
|---|---|---|
| Path frame runs straight on past the drive's ends (`pathframe.rs`) | 3 tracks drove backwards at our speed in the last 4 s | none |
| Lane pull fades out from 1 to 2.5 m/s of sideways speed and moves a point by the pull alone | 415 steps over 15 m/s² between 10 Hz points (38 tracks), p99 acceleration 20.8 m/s² | 5 steps, 6.5 m/s² |
| Track ends after 1 s unseen (was 2 s) | 3 tracks through our own car, 5 over 45 m/s, 124 spanning over two lanes; 489 tracks, 3590 track-seconds | 0, 0, 103; 511 tracks, 3360 track-seconds |
| A track with 4+ boxes within about 15 m is ranged from its own height (`own_height()`), 42 tracks | lead car against openpilot's, median difference 2.1 / 3.2 / 6.2 m at 20-30 / 30-45 / 45-70 m | 0.4 / 1.4 / 4.0 m |

Frames are now sampled at the times they are labelled with
(`core::video::fps_filter`): they were 0.08 s late at 5 Hz, so boxes saved
before that fix are 2.3 m behind at 28 m/s; run the detector again to get
them right.

## Limits and next

- Range from height assumes typical sizes: a tall SUV reads a little
  near, a low sports car a little far.
- Lens model is equidistant with the other car's fields of view; roll and
  tilt are fitted, focal length only indirectly (range scale).
- Flat road: slopes and the far carriageway being higher or lower show
  up as range error.
- Nano at 384 px still misses distant cars in some frames; medium (now
  used on the day drive) finds about a third more boxes at 2.2x the time.
- Lights are placed from a typical housing size: a light with a backplate
  reads a little near. Several heads at one junction are separate tracks.
  Their colour (red, amber, green) is not read yet.
- HW3 rigs are not covered (the stage refuses them).

# Plants and surroundings (`tdash plants`)

Depth Anything V2 Small (Apache-2.0, ONNX, CPU) on every camera once a
second. Each frame's relative depth is put in metres with a line fitted to
road pixels 3-20 m away (model output against 1 / true distance). Pixels
below 15 % of the road's mean output (sky, far distance) and sky-coloured
pixels are dropped.

- Plants: green pixels standing over 0.6 m, 3-40 m out, vote into a 1 m
  grid; the tallest well-seen cells become trees (over 3 m) or bushes.
- Surroundings: every remaining pixel 3-50 m out votes into a second 1 m
  grid (height = median of the four tallest, mean colour); cells with 3
  votes are kept. The viewer draws them as a coloured height surface
  (`apps/viewer/src/surround.rs`, `Y`), 3x3 median on heights, holes up
  to 2 cells filled.

| Run (150-170 s) | Cameras | Frames | Time | Trees | Bushes | Surround cells |
|---|---|---|---|---|---|---|
| First test | front, pillars | 60 | 1.3 s/frame (Brush training) | 197 | 64 | - |
| With surroundings | all six | 120 | 93 s | 108 | 104 | 25,183 |

Surround heights: median 0.3 m, p75 2.9 m, p90 7.5 m, p99 13.1 m. The
second run drops far trees (the 15 % depth floor), hence fewer trees.

## Cars driving through us (2026-12-10)

`tdash cars <drive>` compares the drawn cars with the camera boxes: ghosts
(drawn, no box), misses (a sure box, no car), cars through us or through the
chase camera, and jumps. Day drive, before and after:

| | Before | After |
|---|---|---|
| Tracks through our own car | 3 | 0 |
| Ghosts at 6-15 / 15-30 / 30-45 m | 23.2 / 5.1 / 4.3 % | 20.2 / 3.0 / 3.5 % |
| Sure boxes with no car | 7.1 % of 11 030 | 6.4 % |
| Front boxes off the smoothed path, median / p90 | 0.7 / 6.6 m | 0.5 / 4.5 m |
| Tracks ranged from their own height | 17 | 122 |

(The near ghosts left are mostly the audit's: a car in the next lane that is
half out of the front picture. The footage shows them where they are drawn.)

What it took:

- Cars "through us" were two cars joined as one, on either side of us. Now a
  track may not step through our car (`through`), nor a join make it, and a
  box must be about as far off as the track (`near_range`): a box 60 m away
  has a range so loose that the Mahalanobis gate let it onto a car beside us.
- Ranges come from the measured camera pose of the moment and the road's
  real height (`tdash_calib::sight`), not a level car on a plane. Front-camera
  road range over size range went from 1.11-1.22 to 0.98-1.02.
- Beside our road the ground's height is a guess, so the road cue counts for
  less there. Oncoming cars behind a grass crest are placed by size.
- A car's height is learnt from all its boxes, not only very close ones.
- A new track may be fast along the road but not across it.

`TDASH_TRACK=<id> tdash objects ... --retrack` prints what a track is made
of; `TDASH_CUES=1` how the two range cues agree.

Viewer: the clear coat laid pale grey over every car under the overcast
light (a black car came out (170, 170, 170)); without it the measured colours
show.

## Cars against the video (2026-12-11)

A still every ten seconds of the day drive beside the same moment of the
front camera:

- Colours: what tints a camera is taken from real sky only, not from leaves
  with light behind them, and once a picture shows enough of it, it stays.
  The pillar cameras had turned cars blue and violet. A faint tint on light
  paint is dropped the more the lighter it is, so white cars are white, while
  a pink van stays pink (`crates/splat/src/paint.rs`).
- The silver pickup that leads us from 136 s on was a box van or a pickup by
  the parity of its number. A truck under 2.2 m is a pickup now
  (`apps/viewer/src/objects.rs`).
- A vehicle drawing ahead of us left our side too late: it stayed glued to
  where the side cameras last had it.

- Oncoming cars on the far carriageway are past within a second; those tracks
  were dropped as noise (under 1.5 s). At 0.8 s, 21 more cars show and the
  sure boxes with no car fall from 6.7 to 5.8 %, with no more ghosts. Tried
  and dropped: starting them at an oncoming speed (6.6 %, more ghosts), 0.6 s
  (one car through us), and 1.0 s for everyone (5.4 %, ghosts up).
- Two in three cars came out exactly 1.5 m tall, the height assumed to range
  them, and so were drawn as saloons, where the footage has more SUVs and
  pickups. From behind or ahead, the shape of the box gives the height
  whatever the range: 1.35-1.45 m for the saloons, 1.7-1.8 m for SUVs, 1.8 m
  and up for pickups (`car_height` in `src/kalman.rs`). The boxes that say
  "truck" and stand over 2.6 m by their road contact (tankers, a food
  trailer, a bucket truck: 20 of them) are lorries now, not pickups. Seen
  only from the side, a car's shape tells nothing (the length is not known):
  those stay a mix.

- Doubled cars (a police car at 184 s): the detector reports a vehicle it
  cannot make up its mind about twice, as a car and as a truck, in the very
  same box (about 220 times in the drive). The second box started a second
  track, and the two then took other cars' boxes. Only the surer box is kept
  now (`one_each` in `crates/core/src/objects.rs`): missed 5.9 to 5.6 %,
  jumps 7 to 5, ghosts at 30-45 m 3.8 to 3.4 %, 620 tracks to 608. Tried and
  dropped: cutting tracks where two stand in one place; most of those are
  real cars in a queue, a little off (missed up to 6.5 %).

- The oncoming queue at 108-120 s came by faster than the first pass dared to
  believe (22 m/s and more, a car every half second), so it passed the boxes
  of one car on to the next and dropped the bits as too short. A second pass
  takes only those bits again and starts them at an oncoming speed
  (`again` in `src/kalman.rs`): missed 5.6 to 5.0 %, 608 tracks to 662, no
  more ghosts. Starting every track so was what failed before.
- `tdash cars` called a car beside us a ghost when the picture's edge cut it:
  it is judged now by the part that shows, from any camera. Ghosts at 6-15 m
  were 19 %, and are 1.5 %.

Left: a few bushes and rails taken for vehicles.

## Only what the cameras show (2026-12-11)

The user still saw cars in our lane driving at us with nothing on the
cameras, though `tdash cars` found few ghosts: it took any box of about the
right direction for any car. Now each box stands for one car at most
(`backing` in `src/audit.rs`, `TDASH_BACKING=<csv> tdash cars` writes it out),
and what no box backs up is cut from the tracks (`prune`):

| | Before | After |
|---|---|---|
| Car time within 45 m that no camera backs up | 54.5 s | 32 s |
| Unbacked at 0-10 / 10-20 / 20-30 / 30-40 m | 0.2 / 1.9 / 1.8 / 2.8 % | 0 / 0.8 / 1.1 / 1.7 % |
| Sure boxes with no car | 5.0 % | 5.5 % |
| Tracks | 662 | 636 |

- Cars towards us in our lane, right of it, or in a lane others drive our
  way in are cut (`wrong_way`): at the light (49-65 s) oncoming cars seen
  only through the gap between two waiting cars came down that gap at us.
- Cars that cross our road just ahead of us at speed are two cars, one on
  either side (`cuts_across`): 515, at 87 s.
- The viewer drew a car 0.5 s past where it was last seen, 13 m for an
  oncoming one; 0.2 s now. Zoomed in, the view no longer goes through one.

Checked against all six cameras, not only the front one: the dark SUV beside
us at 48-90 s and the white pickup behind us are real.

## Further out (2026-12-11)

Vehicles are kept out to 115 m instead of 80: 12.9 in the world at once
instead of 10.7. Ghosts stay as they were (0.7, 2.2 and 3.6 % at 6-15, 15-30
and 30-45 m), jumps 4 to 5. At 130 m it is 13.5, but 12 jumps.
