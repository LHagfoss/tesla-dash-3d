# Calibrate: cameras and the car's motion, from the footage

`tdash calibrate <drive> --windows 5-13,30-38,82-90,108-116,141-148,284-291`
finds each camera's turn, lens, clock and rolling shutter and writes
`stages/calib/cams.json` (for splats) and `stages/calib/rig.json` (read by
`tdash objects`, and through it by the road and plants). Then
`--windows 4-19 --poses-only` refines the car's motion over a stretch
(`poses.json`), with the cameras as found.

## How

1. Corners are followed through each stretch at 36 fps (`klt.rs`: pyramidal
   Lucas-Kanade, checked backwards), outside the detector's boxes.
2. Points seen from at least 2 degrees apart are placed and everything is
   moved together until each lands where it was seen (`ba.rs`: Levenberg-
   Marquardt, points eliminated). The car's motion is the telemetry path
   plus a 6-DoF correction every 0.1 s; every image row has the pose of its
   own moment.
3. Points of one camera are looked for in the others' frames within 8 s
   (`see.rs` `spot()`: a patch warped to the other view), which ties the
   cameras together. 4 900 points on six stretches.

Choices that mattered:

- Mounts are held to within 5 mm of dashsplat's measured rig. Letting them
  move by 10 cm or more bought under 0.02 px and sent the back camera 1.5 m
  forward.
- Straight driving alone does not fix focal length or tilt (a single 8 s
  straight stretch put the focal length 10 to 20 % off): use turns.
- Driving straight, a leaning street and cameras all turned the same way
  look alike. Levelling by the road beside the car (0.5 deg) made car boxes
  agree less in range, so it is only printed. Cameras could all be half a
  degree off about the car's long axis.

## Results (2026-12-09, day drive `cfahlgren1`)

| Camera | Miss before | After, median / p90 px |
|---|---|---|
| Front | 7.0 | 0.47 / 1.3 |
| Back | 3.9 | 0.58 / 1.5 |
| Left pillar, right pillar | 4.1, 4.7 | 0.49 / 1.3 |
| Left repeater, right repeater | 5.9, 3.9 | about 0.55 / 1.5 |

("Before" is one 8 s stretch with the rig used so far.) On stretches not
used for the cameras, 0.51 to 0.66 px once the motion is refined.

- **The rear camera is labelled 19 frames late** (0.53 s; 15 m at 28 m/s).
  With its labels: 1.09 px and 13 600 sightings kept. 15 frames earlier:
  1.03; 17: 0.79; 19: 0.72 and 24 300 kept. Every clip also ends at the
  same moment for all cameras, and the rear one's last frame is numbered 17
  later. `docs/research/03` had ruled this out from one standstill; that
  was wrong. Ingest now starts it with the front camera.
- The side lenses share k1 = -0.07, k2 = -0.02: up to 11 px against the
  ideal fisheye used before.
- The car is a Model Y; the mounts were a Model 3's. The road comes out
  where the cameras sit about 7 cm higher (front 1.49 m).
- `Track` is now the car's middle, not its rear axle (1.4 m; showed in
  turns).

What it does further down:

| | Before | After |
|---|---|---|
| Splat, 5-15 s, 4k steps, held-out views (`tdash splat-score`) | 19.0 dB | 22.1 dB |
| Cars first seen within 15 m of us / behind us | 18 / 7 | 6 / 3 |
| Cars lost within 15 m | 14 | 5 |
| Cars driven through us | 3 | 0 |
| Cars' acceleration, p99 | 13.8 m/s² | 4.9 m/s² |

(Cars: the review's tracking fixes count in "after"; same boxes, rear ones
relabelled. They alone gave 18 / 8, 14, 0 and 5.0.)

## The road's height (2026-12-10)

The solved motion climbs hills and leans with the road, while the viewer
draws everything at height zero. Projecting the photo road onto zero put it
0.45 m off at 180 s and 0.69 m at 210 s (the hill): zebra stripes for lanes.
`road.rs` makes a road surface per window from the car's height, lean and
grade; the photo road and the splats are brought down to it
(`docs/decisions/0004`).

`tdash road <drive>` measures it: how far the solved road points lie from
the drawn road. Points in our own lane within 15 cm:

| Window from | Flat | Now | | Window from | Flat | Now |
|---|---|---|---|---|---|---|
| 0 s | 60 % | 97 % | | 150 s | 90 % | 96 % |
| 30 s | 91 % | 97 % | | 180 s | 6 % | 96 % |
| 60 s | 95 % | 97 % | | 210 s | 6 % | 94 % |
| 90 s | 29 % | 98 % | | 240 s | 18 % | 97 % |
| 120 s | 50 % | 97 % | | 270 s | 89 % | 88 % |

The middle miss is 1 cm. Beside it (3 to 8 m) at most 16 cm, at 210 s left.
Past 15 m to the side the lean stops; the land there has a height of its own,
and a ditch still lies under the flat ground.

## Speed

Six 8 s stretches: 2 to 3 min on all cores, about 9 min on the slow ones
(`scripts/quiet.sh`). Motion only, 10 s: under a minute.
