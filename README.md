# tesla-dash-3d

Turns a Tesla's own dashcam clips into a 3D replay of the drive: your car from
behind and above, on the real street, with the traffic that was around it.

![A busy junction rebuilt in 3D from dashcam footage, seen from above and behind the car](docs/images/junction.jpg)

No photo was taken from up there. The car's six cameras only look outward, so
this whole view is rebuilt from what they saw. The blue strip is the path
ahead.

| ![Driving over a crossing at the same junction](docs/images/crossing.jpg) | ![Following two trucks on an open highway](docs/images/highway.jpg) |
|---|---|
| 18 seconds later, through the junction | Out on the highway |

> An independent hobby project, not affiliated with Tesla. The name is a
> working name.

## How a frame is built

The same moment three times, one layer at a time:

| 1. Detected | 2. Rebuilt | 3. Polished |
|---|---|---|
| ![Plain 3D scene with round green trees and simple cars](docs/images/junction-detected.jpg) | ![The real street in 3D, a little smeared, with car models on it](docs/images/junction-3d.jpg) | ![The same street, now clean and photo-like](docs/images/junction.jpg) |
| Models find the cars, lanes, lights and trees in the footage, and simple shapes stand in for them. | The footage itself calibrates the cameras. The road becomes one sharp ground picture and the street becomes Gaussian splats; moving cars are masked out and drawn back in as models. | A one-step diffusion model cleans up each rendered frame. |

## Try it

You need Rust, `ffmpeg` and the
[Hugging Face CLI](https://huggingface.co/docs/huggingface_hub/guides/cli).
This replays a public five-minute drive:

```sh
hf download cfahlgren1/tesla-fsd-drive-5min --repo-type dataset \
  --local-dir data/samples/public/cfahlgren1
cargo run --release -p tdash -- ingest data/samples/public/cfahlgren1
cargo run --release -p tdash-viewer -- data/drives/cfahlgren1 --start 62
```

That shows the car, its path and the video. Each step below adds a layer, and
the viewer shows whatever is there (`tdash` is `target/release/tdash`).

For your own drive, point `ingest` at the `TeslaCam` folder on the USB drive.
Use the files straight from the drive: phone app exports lose the speed and
steering data, and since firmware 2026.20 clips are encrypted unless you turn
that off. [More on footage](docs/research/01-footage-access.md).

| Layer | Command | Details |
|---|---|---|
| Lanes | `tdash lanes <drive>` | [perceive](crates/perceive/REPORT.md) |
| Cars, people, lights | `tdash objects <drive>` | [perceive](crates/perceive/REPORT.md) |
| Cameras and motion | `tdash calibrate <drive> --windows 3-16,82-92` | [calib](crates/calib/REPORT.md) |
| Car colours | `tdash paint <drive>` | |
| Street | `scripts/splat-drive.sh <drive>` | [splat](crates/splat/REPORT.md) |
| What stands beside the road | `tdash relief <drive>` | [splat](crates/splat/REPORT.md) |
| Road | `tdash ground <drive>` | [splat](crates/splat/REPORT.md) |
| All that is out of date | `tdash make <drive>` (`--dry` only says what) | |
| Check it all | `tdash check <drive>` | |
| Polished clip | `scripts/polish-clip.sh <drive> <start> <secs> <fps>` | [enhance](crates/enhance/REPORT.md) |
| Polished drive | `scripts/polish-drive.sh <drive>` | |

The models are downloaded separately ([which ones](THIRD_PARTY.md)), and the
street needs [Brush](https://github.com/ArthurBrussee/brush). It all runs on a
Mac with Apple silicon; a [rented NVIDIA GPU](scripts/colab/README.md) is
quicker:

| | M5 Pro (throttled to stay quiet) | NVIDIA L4 |
|---|---|---|
| Street, per 30 s of driving | about 40 min | 13 to 30 min |
| Polish, per frame | 12 to 22 s | 0.6 s |

### Viewer keys

`Space` play or pause, `←` `→` jump 5 s (with `Shift` 30 s), `↑` `↓` speed,
`V` change view, `C` change camera, `H` show all keys. Drag to look around,
scroll to zoom.

## Where it stands

- **Offline only.** Tesla offers no live feed of the cameras, so clips are
  read after the drive.
- **Tuned on one daytime drive** with six cameras (HW4). Night and
  four-camera (HW3) cars come later.
- **Rough edges.** Streets far from the car's path are smeared, tall trees
  blur from above, and polished video still flickers a little.

More: [status](docs/STATUS.md), [plan](docs/PLAN.md), and the
[rules for contributors and agents](AGENTS.md).

## Credits and licences

- Footage in the pictures:
  [cfahlgren1/tesla-fsd-drive-5min](https://huggingface.co/datasets/cfahlgren1/tesla-fsd-drive-5min),
  [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), rebuilt in 3D.
- Vehicle models by [DanielZhabotinsky](https://sketchfab.com/DanielZhabotinsky),
  [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), simplified and
  repainted.
- Inspired by [dashsplat](https://github.com/R44VC0RP/dashsplat).
- Our code is [Apache-2.0](LICENSE). The diffusion model ([Difix](https://huggingface.co/nvidia/difix))
  is for research and non-commercial use only. Everything else we use is in
  [THIRD_PARTY.md](THIRD_PARTY.md).
