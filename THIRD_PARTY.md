# Third-party code, models and assets

Kept out of git unless noted; fetched or built locally.

| What | Where | Licence | Notes |
|---|---|---|---|
| openpilot driving model `driving_supercombo.onnx` | `data/models/openpilot/` (not in git), from [commaai/openpilot](https://github.com/commaai/openpilot) `openpilot/selfdrive/modeld/models/` | MIT (repository licence) | SHA-256 `962396e7909556af6a9c7bfb7ad6db01a8d2c8da0760379eb71efda004cb3548`. Used by `tdash lanes` |
| RF-DETR Nano, Small, Medium (COCO), ONNX exports `onnx-community/rfdetr_{nano,small,medium}-ONNX` | `data/models/rfdetr/` (not in git), from Hugging Face | Apache-2.0 | SHA-256: nano `9cbac6b1…7fee`, small `121cc147…b7f1`, medium `768928ac…2654`, medium int8 `7df405b4…c6c9`. Used by `tdash objects` (nano by default; medium for the day drive since the props pass) |
| HW4 camera mounts and fields of view | numbers in `crates/perceive/src/rig.rs`, from dashsplat's `pipeline/calib/REPORT.md` | Apache-2.0 (dashsplat) | Six numbers per camera, credited in the source |
| Brush (Gaussian splat training) | `~/code/brush` (outside the repo), built from [ArthurBrussee/brush](https://github.com/ArthurBrussee/brush) `d43bd1e` | Apache-2.0 | Trains splats from `tdash splat-prep` output; not linked into our code |
| `bevy_gaussian_splatting` 9.0.1 | crates.io | MIT OR Apache-2.0 | Draws the splats in the viewer |
| ONNX Runtime 1.31 | downloaded by the `ort` crate at build time | MIT | Runs the model |
| Inter (Light, Regular, SemiBold) | `apps/viewer/assets/fonts/` (in git) | SIL Open Font License 1.1 (`OFL.txt` alongside) | Overlay font |
| Public drive `cfahlgren1/tesla-fsd-drive-5min` | `data/samples/public/` (not in git) | CC BY 4.0 | Test footage |
| Public drive `TayZak/TeslaClip` | `data/samples/public/` (not in git) | none stated | Local testing only, never redistributed |

Rust crate licences are in `Cargo.lock`; all are permissive (MIT or Apache-2.0).
