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
| dashcam.tesla.com / in-car Dashcam app | No | Needed to decrypt clips when encryption is on. Check that downloads from it keep the SEI telemetry. |
| Tesla phone app export | No | Strips the SEI telemetry on iOS and Android (teslamotors/dashcam issues #10, #12). Do not use. |
| Tesla app Sentry "Live Camera" | Parked only | Phone app only, no API. |
| Fleet API / Fleet Telemetry | Data only | Speed, location, state; no video. Could feed a live HUD, not the 3D scene. |
| Raspberry Pi as USB gadget (teslausb) | About 1-2 min | The car writes to the Pi's emulated drive; the Pi uploads finished clips over Wi-Fi or a phone hotspot. By default it archives only Saved/Sentry clips and syncs at home; RecentClips needs configuring. Clips land only once their minute closes. |
| Our own cameras on the car | Yes | The only truly live route: phone or action cameras streaming to the Mac. Different lenses and no Tesla telemetry, so calibration starts over. |

## Encryption (firmware 2026.20 and later)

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

- [Not a Tesla App: dashcam encryption in 2026.20](https://www.notateslaapp.com/news/4225/tesla-enables-dashcam-clip-encryption-in-update-202620)
- [Not a Tesla App: web dashcam viewer](https://www.notateslaapp.com/news/4236/tesla-launches-new-web-based-dashcam-viewer)
- [Tesla Oracle: 2026.20 release notes](https://www.teslaoracle.com/2026/06/02/tesla-update-2026-20-improves-parental-controls-and-encrypts-dashcam-footage-release-notes-rollout-status/)
- [Tesery: dashcam.tesla.com and account-tied encryption](https://www.tesery.com/blogs/news/tesla-revolutionizes-dashcam-experience-with-new-secure-web-based-viewer)
- [marcone/teslausb](https://github.com/marcone/teslausb) and its [FAQ](https://github.com/marcone/teslausb/wiki/FAQ)
- [Tesla Fleet Telemetry docs](https://developer.tesla.com/docs/fleet-api/fleet-telemetry)
- [Tesla manual: USB drive requirements](https://www.tesla.com/ownersmanual/model3/en_sg/GUID-F311BBCA-2532-4D04-B88C-DBA784ADEE21.html)
- `~/code/dashsplat/research/01-tesla-cameras-and-reality-view.md` (camera
  sizes, SEI fields, app exports stripping SEI)
