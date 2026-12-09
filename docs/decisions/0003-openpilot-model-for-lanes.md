# 0003: openpilot's driving model for lanes, edges and the lead car

Date: 2026-12-09. Status: accepted.

Lanes, road edges and the car ahead come from openpilot's driving model
(MIT) run on the front camera through ONNX Runtime, not from a lane
detector trained on TuSimple/CULane (dataset terms) or a model of our own.
It gives metric output (metres ahead and to the side) from one camera, with
temporal state, which is what the 3D view needs, and it runs at about 10 ms
a step on the M5 Pro's CPU. The camera differs from comma's, so frames are
warped into the model's virtual camera with our front calibration. On the
two public drives the lanes come out 3.1 m wide and land on the real paint
(`crates/perceive/REPORT.md`). Other cars around the ego car stay with
RF-DETR (M3b).
