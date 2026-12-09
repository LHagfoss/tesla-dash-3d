# Third-party code, models and assets

Kept out of git unless noted; fetched or built locally.

| What | Where | Licence | Notes |
|---|---|---|---|
| openpilot driving model `driving_supercombo.onnx` | `data/models/openpilot/` (not in git), from [commaai/openpilot](https://github.com/commaai/openpilot) `openpilot/selfdrive/modeld/models/` | MIT (repository licence) | SHA-256 `962396e7909556af6a9c7bfb7ad6db01a8d2c8da0760379eb71efda004cb3548`. Used by `tdash lanes` |
| ONNX Runtime 1.31 | downloaded by the `ort` crate at build time | MIT | Runs the model |
| Inter (Light, Regular, SemiBold) | `apps/viewer/assets/fonts/` (in git) | SIL Open Font License 1.1 (`OFL.txt` alongside) | Overlay font |
| Public drive `cfahlgren1/tesla-fsd-drive-5min` | `data/samples/public/` (not in git) | CC BY 4.0 | Test footage |
| Public drive `TayZak/TeslaClip` | `data/samples/public/` (not in git) | none stated | Local testing only, never redistributed |

Rust crate licences are in `Cargo.lock`; all are permissive (MIT or Apache-2.0).
