# 0002: Diffusion is an inference-only final polish

Date: 2026-11-24. Status: accepted.

No model training. The last layer runs a fast pretrained one-step
image-to-image model (SD-Turbo class, through candle on Metal or ONNX
Runtime) on each rendered frame, frame in and frame out, to lift overall
quality. Geometry stays the job of the earlier layers: the model must not move
lane paint or objects, so it runs at low strength, optionally with the nearest
real camera frame as a reference. Flicker is measured, not assumed away.
