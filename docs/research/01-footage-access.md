# 01: Getting footage from the car to the Mac

Researched 2026-11-24. Question: can we get the cameras live (USB, Wi-Fi,
API) onto a MacBook, or only after the drive?

## Answer

Only after the drive. No supported or known route streams the driving
cameras to a computer. The best near-live option is about one to two minutes
behind, through a Raspberry Pi pretending to be the USB drive.

| Route | Live? | Notes |
|---|---|---|
| USB drive (`TeslaCam/`) read after the drive | No | The base route. One-minute H.264 clips per camera; front 2896x1876, others 1448x938 on HW4. Carries SEI telemetry since firmware 2025.44.25. |
| dashcam.tesla.com / in-car Dashcam app | No | Not a cloud copy: you drag files from the USB drive into the page, it fetches your account's keys and decrypts in the browser; nothing is uploaded. Needed to decrypt clips when encryption is on. Check that its downloads keep the SEI telemetry (`tdash probe`). |
| Tesla phone app export | No | Strips the SEI telemetry on iOS and Android (teslamotors/dashcam issues #10, #12). Do not use. |
| Tesla app Sentry "Live Camera" | Parked only | Phone app only, no API. |
| Fleet API / Fleet Telemetry | Data only | Speed, location, state; no video. Could feed a live HUD, not the 3D scene. |
| Raspberry Pi as USB gadget (teslausb) | About 1-2 min | The car writes to the Pi's emulated drive; the Pi uploads finished clips over Wi-Fi or a phone hotspot. By default it archives only Saved/Sentry clips and syncs at home; RecentClips needs configuring. Clips land only once their minute closes. |
| Our own cameras on the car | Yes | The only truly live route: phone or action cameras streaming to the Mac. Different lenses and no Tesla telemetry, so calibration starts over. |

## Encryption (firmware 2026.20 and later)

- There is no cloud copy of dashcam footage to download. Tesla does not
  upload clips; the USB drive is the only source. Encryption only matters on
  2026.20+; on older firmware the clips are plain MP4.
- Dashcam clips are encrypted by default and tied to the Tesla account; a USB
  drive read on a computer shows unplayable files.
- Turn it off in Controls > Safety > Encrypt Dashcam Recordings, or decrypt
  in the car (padlock in the Dashcam app) or at dashcam.tesla.com.
- Sources disagree on whether it arrived in 2026.20 or 2026.20.6, and on
  which infotainment computers get it.

## What this means for the project

- Build for offline replay first. Treat the input as "a folder of clips plus
  per-frame telemetry", so a Pi upload or our own cameras can plug in later.
- A replay that plays back at real speed will still feel live; most of the
  FSD look (lanes, cars as clean models, path) can be drawn from detections
  rather than a full reconstruction, which is what makes near-real-time
  plausible.

## To check with the user's car

- HW3 (four cameras) or HW4 (six)? Firmware version (SEI needs 2025.44.25+)?
- Is dashcam encryption on? Does a dashcam.tesla.com download keep the SEI?

## Sources

- [Tesla Oracle: decrypting clips with dashcam.tesla.com](https://www.teslaoracle.com/2026/06/06/heres-how-to-use-teslas-online-tool-to-unlock-encrypted-dashcam-video-clips-update-2026-20-or-later/)
- [teslamotors/dashcam](https://github.com/teslamotors/dashcam) (`dashcam.proto`, SEI layout; no licence file, so we reimplement from the format rather than copy code)
- [Not a Tesla App: dashcam encryption in 2026.20](https://www.notateslaapp.com/news/4225/tesla-enables-dashcam-clip-encryption-in-update-202620)
- [Not a Tesla App: web dashcam viewer](https://www.notateslaapp.com/news/4236/tesla-launches-new-web-based-dashcam-viewer)
- [Tesla Oracle: 2026.20 release notes](https://www.teslaoracle.com/2026/06/02/tesla-update-2026-20-improves-parental-controls-and-encrypts-dashcam-footage-release-notes-rollout-status/)
- [Tesery: dashcam.tesla.com and account-tied encryption](https://www.tesery.com/blogs/news/tesla-revolutionizes-dashcam-experience-with-new-secure-web-based-viewer)
- [marcone/teslausb](https://github.com/marcone/teslausb) and its [FAQ](https://github.com/marcone/teslausb/wiki/FAQ)
- [Tesla Fleet Telemetry docs](https://developer.tesla.com/docs/fleet-api/fleet-telemetry)
- [Tesla manual: USB drive requirements](https://www.tesla.com/ownersmanual/model3/en_sg/GUID-F311BBCA-2532-4D04-B88C-DBA784ADEE21.html)
- `~/code/dashsplat/research/01-tesla-cameras-and-reality-view.md` (camera
  sizes, SEI fields, app exports stripping SEI)

## Public sample clips (checked 2026-12-08)

Almost nothing public carries SEI: shared videos are re-encoded. The one
real set found is `TayZak/TeslaClip` on GitHub (the demo behind tesclip.com):
one 30 s HW3 drive from 2025-12-21, four cameras, SEI on every frame. No
licence, so local testing only. Checked without success: dashsplat and
forks, `teslamotors/dashcam`, about 120 repos using `dashcam.proto`
(trees and releases), Hugging Face, Kaggle, Roboflow, archive.org, and the
viewer sites (tslacam, exportdash, cardboardbrick, tesla-atlas, decoder
sites). `Guyungy/Tesla-cam` and `joekiller/VideoSpeedTracker` ship
stand-in clips without SEI.

Day and HW4: `cfahlgren1/tesla-fsd-drive-5min` on Hugging Face (CC BY 4.0,
credit the author). Model Y HW4, five continuous minutes, all six cameras
(front 2896x1876, others 1448x938, 36 fps), overcast daylight, suburban
roads and a divided highway, FSD on 100% of frames, 0 to 63 mph, about
5.7 km. The MP4s are re-encoded (x264 crf 20 with B-frames, plates and
faces blurred), so they carry no Tesla SEI: telemetry ships separately in
`data/telemetry.parquet` (one row per front frame, joined on
`frame_seq_no`), with GPS and absolute heading removed (`heading_change_deg`
relative to the start, so the path comes from integrating speed and heading).
`data/camera_frames.parquet` maps every frame of every camera to
`frame_seq_no`. Videos total about 1.8 GB; one minute of all six is about
360 MB, the front camera alone about 125 MB. The same author's
`tesla-fsd-street-splat` is a Gaussian splat of one intersection from this
drive (a useful reference for what M3/M4 can look like).

Also scanned (2026-12-08), about 230 dashcam repos for clips named with
2025/2026 timestamps: only stub fixtures of 2 to 4 KB
(`aditano/tesla-dashcam-splat-mac`, `kandotrun/teslacam-viewer`).

## Better footage? (searched 2026-12-09)

No second public Tesla drive with six cameras and telemetry turned up
(Hugging Face, web, `open-tesla-reality-view`, `teslavisionfake`,
`Cammetry`). Any Tesla drive lacks camera calibration, so ours has to be
solved from the images whichever one we use.

- `cfahlgren1/tesla-fsd-street-splat` (CC BY 4.0): the author's Brush splat
  of seconds 1-15 of the drive we already use. Cameras calibrated from
  static image features plus telemetry, 385 views from five cameras,
  2.67 M splats. Sharp from the windshield; from above, doubled paint and
  soft foliage (their own words). So the footage is good enough to the
  driver's eye, and our calibration is the first thing to fix. The base
  scene `tesla-fsd-intersection-splat` is private.
- PandaSet (`georghess/pandaset` mirror, CC BY 4.0): not a Tesla. Six
  cameras at 10 Hz with intrinsics and per-frame poses, GPS, LiDAR, 3D
  boxes; 103 scenes of 8 s, 432 MB each (cameras 101 MB). The 44.5 GB zip
  answers range requests, so one scene can be fetched alone. Use: a
  reference with known poses, to tell pose errors from pipeline errors,
  and labelled cars to score tracking against.
- NVIDIA PhysicalAI-Autonomous-Vehicles: seven cameras, LiDAR, 20 s clips,
  day and night; but gated, internal AV development only, no derivative
  works, 12 months. Skipped.
