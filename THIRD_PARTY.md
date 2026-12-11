# Third-party code, models and assets

Kept out of git unless noted; fetched or built locally.

| What | Where | Licence | Notes |
|---|---|---|---|
| openpilot driving model `driving_supercombo.onnx` | `data/models/openpilot/` (not in git), from [commaai/openpilot](https://github.com/commaai/openpilot) `openpilot/selfdrive/modeld/models/` | MIT (repository licence) | SHA-256 `962396e7909556af6a9c7bfb7ad6db01a8d2c8da0760379eb71efda004cb3548`. Used by `tdash lanes` |
| RF-DETR Nano, Small, Medium (COCO), ONNX exports `onnx-community/rfdetr_{nano,small,medium}-ONNX` | `data/models/rfdetr/` (not in git), from Hugging Face | Apache-2.0 | SHA-256: nano `9cbac6b1…7fee`, small `121cc147…b7f1`, medium `768928ac…2654`, medium int8 `7df405b4…c6c9`. Used by `tdash objects` (nano by default; medium for the day drive since the props pass) |
| HW4 camera mounts and fields of view | numbers in `crates/perceive/src/rig.rs`, from dashsplat's `pipeline/calib/REPORT.md` | Apache-2.0 (dashsplat) | Six numbers per camera, credited in the source |
| Depth Anything V2 Small, ONNX export `onnx-community/depth-anything-v2-small` (`onnx/model.onnx`) | `data/models/depth/depth_anything_v2_small.onnx` (not in git), from Hugging Face | Apache-2.0 (Small only; Base and Large are non-commercial) | SHA-256 `afb6a5c2…f10c`. Used by `tdash plants` and `tdash relief` |
| Difix (`nvidia/difix`): SD-Turbo UNet and a VAE with skip connections, one-step image fixer | `data/models/difix/` (not in git), from Hugging Face | NVIDIA License: research and evaluation only (non-commercial); built on SD-Turbo (Stability AI Community License) | For the M6 polish of rendered frames; not for any commercial use |
| Difix-ref (`nvidia/difix_ref`): the same with a real photograph as a second input; its UNet code in `crates/enhance/src/two_view/` is copied from candle-transformers 0.11.1 (MIT OR Apache-2.0) with one change | `data/models/difix_ref/` (not in git), from Hugging Face | as Difix: research and evaluation only (non-commercial) | `tdash enhance --refs` |
| Our own picture model (`quick.onnx`; the teacher's LoRA `teacher.pt`) | `data/models/picture/`, `<drive>/quick.onnx` (not in git), taught with `scripts/colab/` | as Difix, which taught it: research and evaluation only | The viewer's photo view (P) |
| DINOv2 ViT-S/14 (by `timm`) and LPIPS (VGG), as judges while teaching | fetched on the rented GPU only | Apache-2.0; BSD-2-Clause | Nothing of them is in the result |
| Brush (Gaussian splat training) | `~/code/brush` (outside the repo), built from [ArthurBrussee/brush](https://github.com/ArthurBrussee/brush) `d43bd1e` | Apache-2.0 | Trains splats from `tdash splat-prep` output; not linked into our code |
| `bevy_gaussian_splatting` 9.0.1 | crates.io | MIT OR Apache-2.0 | Draws the splats in the viewer |
| ONNX Runtime 1.31 | downloaded by the `ort` crate at build time | MIT | Runs the model |
| Inter (Light, Regular, SemiBold) | `apps/viewer/assets/fonts/` (in git) | SIL Open Font License 1.1 (`OFL.txt` alongside) | Overlay font |
| Six vehicle models by [DanielZhabotinsky](https://sketchfab.com/DanielZhabotinsky): Generic sedan 2010, '07 Generic Coupe, Generic SUV, High performance truck, Light Commercial Truck '07, Light Box Truck | `data/models/cars/` (not in git), from the Objaverse dataset (`allenai/objaverse`, ids `7fd6e15785fa`, `22abe5284d4c`, `2866efdfa943`, `91c3814711da`, `3be03b6a43aa`, `cbc508a5ad42`), baked with `scripts/bake-car.py` | CC BY 4.0 | Changed: one mesh per car, interior left out, repainted. Credit the artist wherever the result is shown |
| Public drive `cfahlgren1/tesla-fsd-drive-5min` | `data/samples/public/` (not in git) | CC BY 4.0 | Test footage |
| Public drive `TayZak/TeslaClip` | `data/samples/public/` (not in git) | none stated | Local testing only, never redistributed |

Rust crate licences are in `Cargo.lock`; all are permissive (MIT or Apache-2.0).
