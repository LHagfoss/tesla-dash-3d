# 02: Making the scene look real: how others do it, and our route

Researched 2026-12-08. Goal: go from the M2 viewer (a box car on a grey plane
with a fixed lane ribbon) towards the look of the v15 surround view: real
lanes, real cars, terrain, buildings, and eventually photographic detail.

## How the target itself works

- Tesla's v15 view is described as a generative model, not a scene of
  detected objects: the vision encoder feeds a separate model of about one
  billion parameters. That model denoises the previous frame into the next
  one, in batches of eight frames at 36 fps
  ([Not a Tesla App](https://www.notateslaapp.com/news/5068/how-teslas-fsd-v15-reality-view-actually-works-video)).
  Earlier talks describe feed-forward "generative Gaussian splats" in about
  220 ms (`~/code/dashsplat/research/01-tesla-cameras-and-reality-view.md`
  §1.2).
- Older Tesla screens (v10 to v14) were the cheap kind:
  - detected lanes, road edges and objects, drawn as clean models on a dark
    world;
  - map-based 3D terrain, added in a later update
    ([Not a Tesla App](https://www.notateslaapp.com/news/728/tesla-to-add-3d-terrain-to-visualizations)).

  We can match that look with per-frame perception and a renderer. The
  photographic look needs splats or a generative pass.

## How dashsplat (the initial project) does it

Source: `~/code/dashsplat/README.md`, `viewer/README.md`, `pipeline/*`.

| Layer | Method | Cost / result |
|---|---|---|
| Calibration and poses | Lenses, mounts and rolling shutter solved from the footage; 6-DoF poses from telemetry plus images | Weeks of agent work, tuned to one car. 0.8 to 1.0 px reprojection error |
| Road | 1-2 cm photographic "ground atlas" on a height mesh, 10.24 m tiles, every texel marked as observed or predicted | Looks best of everything. 53 % of ground within 40 m is predicted |
| Surroundings | Gaussian splats fitted to photos plus depth (DA3, MapAnything) and masks (Mask2Former) | 4 M splats. Trees smear; buildings don't read as buildings |
| Other cars | Tracked per camera and fitted as rigid models. The viewer draws "clean" stand-ins instead: a Model 3 glTF for saloons, procedural lofted bodies for SUVs, buses and lorries. Paint is taken from the tracked car's name or its scan | Clean models read better than scans |
| Ego car | Model 3 glTF (Sketchfab, CC BY 4.0). Environment-map reflections captured from the frame on screen, contact shadow, wheels steer and roll, lamps follow telemetry | Most of the "real" feel comes from lighting, not geometry |
| Generated view | Difix-ref (non-commercial) redraws the chase view from the render plus the nearest photo | 86-102 min per minute of video on an M5 Ultra |
| Viewer | three.js + Spark, streamed tiles, Live/Stitched/Memory modes, a HUD styled after the car's screen | 60 fps on an M5 Max |

Overall: 14 min (preview tier) to 52 min (full tier) of compute per minute of
driving, on a 96 GB machine. Several default models are non-commercial.

Lesson: the parts that give the most look for the least work are the clean
car models, the lighting and shadows, the blue path, and the photographic
ground. Splats and diffusion are the expensive last 20 %.

## Other projects and building blocks

| What | Gives us | Licence | Notes |
|---|---|---|---|
| openpilot driving model (`driving_supercombo.onnx`, 70 MB) ([repo](https://github.com/commaai/openpilot), [model analysis](https://arxiv.org/abs/2206.08176)) | From one front camera: 4 lane lines, 2 road edges, up to 3 lead cars and the planned path, in metres, out to 192 m. This is the content of the older car screens | MIT (repo licence; check the model files when downloading) | Expects two consecutive YUV frames warped to comma's camera (f = 2648 px at 1928x1208) and recurrent state. Our front camera is f ≈ 3639 px at 2896x1876 (ISPRS), so the warp is a homography. Its camera height and pitch differ from ours. Domain gap untested |
| RF-DETR N/S/M/L ([repo](https://github.com/roboflow/rf-detr)), D-FINE | Boxes and masks for car, truck, bus, bike and person, on every camera | Apache-2.0 (not XL/2XL) | Exports to ONNX. Place each car in 3D from the box bottom on the ground plane, using camera height and intrinsics. Track with a simple Kalman filter + IoU (M4) |
| Ultra-Fast-Lane-Detection | Lanes in the image | MIT code; weights trained on TuSimple/CULane, so dataset terms apply | Fallback if openpilot's lanes don't transfer |
| Depth Anything V2 Small; DA3METRIC-LARGE ([DA3](https://huggingface.co/depth-anything/da3-small)) | Per-pixel depth for objects off the ground plane, and for splats later | Apache-2.0 for V2 Small and DA3METRIC. DA3-Large/Giant are CC BY-NC | Avoid Ultralytics YOLO (AGPL), Mask2Former-Cityscapes, MapAnything and Difix (non-commercial) |
| OpenStreetMap via Overpass + SRTM/Copernicus DEM; `bevy-open-world` (bevy-osm, bevy-terrain) ([docs](https://docs.rs/crate/bevy-open-world/latest/source/README.md)), `par-osm-rust` | Roads, buildings (extruded footprints) and terrain around a GPS track | ODbL data (attribution required) | Only for drives with GPS. The night drive and the user's own footage have it; the public day drive does not. Crate maturity unchecked |
| `bevy_gaussian_splatting` 9.0.1 ([repo](https://github.com/mosure/bevy_gaussian_splatting)) | Splat rendering inside our viewer | Apache-2.0 | Targets Bevy 0.20, the version we pin. Training would use Brush (Rust) |
| Student rebuilds of the old car screen (WPI RBE549 P3) ([brief](https://rbe549.github.io/spring2025/proj/p3)) | The same recipe on dashcam video: detectors plus 3D boxes ([3D-BoundingBox](https://github.com/skhadem/3D-BoundingBox)) rendered in Blender | n/a | Confirms the cheap route gives the old-screen look |

No other open project rebuilds the new view from Tesla footage; dashsplat is
the one the press covers
([Radiance Fields](https://radiancefields.com/dashsplat-rebuilds-a-tesla-drive-in-gaussian-splats)).

## Our route, cheapest first

Each step is visible on its own and runs on the 24 GB M5 Pro.

1. **Look pass (no models, no downloads).**
   - Bevy renderer: PBR materials, soft shadows, SSAO, bloom, anti-aliasing,
     sky and fog. Check what Bevy 0.20 offers before writing any of it.
   - Ego car: a glTF model instead of primitives.
   - Lanes as solid paint with a fading blue path, cars as clean grey models,
     and a redesigned overlay.
   - Choose the car model with the naming rules in mind: either a CC0
     generic saloon, or a CC BY Model 3 with credit, as dashsplat did.
2. **Real images on the road.** Project the front camera onto the ground
   ahead (inverse perspective mapping):
   - camera height of about 1.4 m, pitch from the vanishing point,
     f ≈ 3639 px;
   - accumulate the frames into a road texture behind the car.

   This is a cheap version of dashsplat's ground atlas: real paint and
   asphalt under the car, at seconds per minute of driving, not hours.
3. **Lanes, edges, lead cars (M3a).** Run the openpilot model on the front
   camera through `ort` (CoreML); replace the fixed lane ribbon with its
   lanes and road edges. Measure how well it transfers before going further.
4. **All cars around (M3b/M4).** RF-DETR on all six cameras, ground-plane
   placement, tracking, clean stand-in models. For the day drive this needs
   the other five cameras (about 1.2 GB).
5. **Terrain and buildings for GPS drives.** OSM roads and buildings plus
   DEM terrain, as flat-shaded geometry in the old car-screen style.
6. **Photographic surroundings (M5).** Brush splats per short window,
   rendered with `bevy_gaussian_splatting`.
7. **Generative polish (M6).** As planned: one-step image-to-image on the
   rendered frame.

## Open questions

- Does the openpilot model hold up on Tesla's front camera after the warp?
  It was trained on comma devices mounted on many cars, so possibly yes.
  Only a test answers this.
- Ego car model: generic or Model 3 lookalike (licence and naming)?
- Bevy 0.20 render features and their cost on the M5 Pro: measure frame
  time once the look pass lands.
