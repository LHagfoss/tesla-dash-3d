//! The front camera's video laid on the road.
//!
//! Two layers, both assuming a flat road:
//! - live: a grid in front of the car whose texture coordinates project each
//!   ground point into the current front frame (inverse perspective
//!   mapping), so the road ahead shows the real paint and asphalt;
//! - memory: world-space tiles that keep the best view of each patch of road
//!   as the car drives over it, so the road under and behind the car is the
//!   real one too.
//!
//! The camera model is approximate: published focal length for HW4
//! (ISPRS 2026), an assumed one for HW3, and a mounting height and pitch
//! tuned by eye (keys `[` `]` pitch, `;` `'` height, `G` toggles the layer).

use crate::Replay;
use crate::atlas::RoadAtlas;
use crate::scene::{EgoCar, ShowPaint, world, yaw_of};
use crate::video::{Frame, VideoFeed, VideoFile};
use bevy::asset::RenderAssetUsages;
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::platform::collections::HashMap;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use std::fs::File;
use std::io::{BufRead, BufReader};
use std::path::Path;
use std::process::Command;
use tdash_core::Camera as Cam;
use tdash_core::objects::{Class, DETECTIONS_FILE, Placed, STAGE_DIR};

/// Restart the decoder when the frame lags playback by this much.
const MAX_LAG_S: f64 = 1.0;
/// Live grid: distances ahead of the camera, metres.
const NEAR_M: f32 = 5.0;
const FAR_M: f32 = 70.0;
const HALF_W_M: f32 = 16.0;
/// Memory tiles: size and resolution.
const TILE_M: f32 = 25.6;
const TILE_PX: usize = 320;
/// Ground patch written into the memory, metres ahead of the camera.
const MEM_NEAR: f32 = 6.0;
const MEM_FAR: f32 = 16.0;
const MEM_HALF_W: f32 = 7.0;
/// Tiles farther than this from the car are dropped, metres.
const KEEP_M: f32 = 450.0;
/// Minimum detector confidence for masking vehicles/people out of the road.
const MASK_MIN_SCORE: f32 = 0.4;
/// Nearest detection frame must be within this many seconds to be used alone.
const MASK_MAX_NEAREST_S: f64 = 0.25;
/// Maximum gap between two detection frames for corner interpolation.
const MASK_MAX_INTERP_GAP_S: f64 = 0.5;
/// Minimum IoU to treat two boxes in adjacent frames as the same object.
const MASK_MATCH_MIN_IOU: f32 = 0.2;
/// Pad each box side by this share of its width/height.
const MASK_GROW_FRAC: f32 = 0.08;
/// Extra downward padding as a share of source image height, for wheels/shadow.
const MASK_GROW_DOWN_FRAC: f32 = 0.008;
/// Cap the height-proportional downward padding for very tall close trucks.
const MASK_GROW_DOWN_CAP_FRAC: f32 = 0.025;
/// Soft alpha feather width in decoded live-frame pixels.
const LIVE_FEATHER_PX: f32 = 6.0;

#[derive(Clone, Copy, Debug)]
struct RawBox {
    /// Source-pixel box: x0, y0, x1, y1.
    bbox: [f32; 4],
    /// Class family, so car/truck/bus flicker still matches across frames.
    family: u8,
}

#[derive(Clone, Debug)]
struct MaskFrame {
    t_s: f64,
    boxes: Vec<RawBox>,
}

/// Normalized image-space box (0..=1).
#[derive(Clone, Copy, Debug, PartialEq)]
struct UvBox {
    u0: f32,
    v0: f32,
    u1: f32,
    v1: f32,
}

/// Front-camera object boxes from `stages/objects/detections.jsonl`, used to
/// keep non-road objects from smearing into the projected road and tiles.
#[derive(Resource, Default)]
pub struct FrontMasks {
    frames: Vec<MaskFrame>,
}

impl FrontMasks {
    pub fn load(drive_dir: &Path) -> FrontMasks {
        let path = drive_dir.join(STAGE_DIR).join(DETECTIONS_FILE);
        let Ok(file) = File::open(&path) else {
            return FrontMasks::default();
        };
        let mut raw: Vec<(f64, RawBox)> = Vec::new();
        for line in BufReader::new(file).lines().map_while(Result::ok) {
            let Ok(p) = serde_json::from_str::<Placed>(&line) else {
                continue;
            };
            if p.camera != Cam::Front || p.score < MASK_MIN_SCORE || !is_masked_class(p.class) {
                continue;
            }
            raw.push((
                p.t_s,
                RawBox {
                    bbox: p.bbox,
                    family: p.class.family(),
                },
            ));
        }
        let total = raw.len();
        let frames = group_frames(raw);
        if total > 0 {
            eprintln!(
                "groundcam masks: {total} front boxes across {} frames from {}",
                frames.len(),
                path.display()
            );
        }
        FrontMasks { frames }
    }

    /// Grown UV boxes at drive time `t_s`, interpolating matched objects
    /// between the two surrounding detection frames or falling back to the
    /// nearest frame within `MASK_MAX_NEAREST_S`.
    fn boxes_at(&self, t_s: f64, src_w: f32, src_h: f32) -> Vec<UvBox> {
        if self.frames.is_empty() || src_w <= 0.0 || src_h <= 0.0 {
            return Vec::new();
        }
        let i = self.frames.partition_point(|f| f.t_s <= t_s);
        let prev = i.checked_sub(1).and_then(|j| self.frames.get(j));
        let next = self.frames.get(i);

        let mut raw = Vec::new();
        match (prev, next) {
            (Some(a), Some(b))
                if b.t_s - a.t_s <= MASK_MAX_INTERP_GAP_S && b.t_s - a.t_s > 1e-6 =>
            {
                let alpha = ((t_s - a.t_s) / (b.t_s - a.t_s)) as f32;
                let mut pairs: Vec<(f32, usize, usize)> = Vec::new();
                for (ai, ab) in a.boxes.iter().enumerate() {
                    for (bi, bb) in b.boxes.iter().enumerate() {
                        if ab.family != bb.family {
                            continue;
                        }
                        let iou = box_iou(ab.bbox, bb.bbox);
                        if iou >= MASK_MATCH_MIN_IOU {
                            pairs.push((iou, ai, bi));
                        }
                    }
                }
                pairs.sort_by(|x, y| y.0.total_cmp(&x.0));
                let mut used_a = vec![false; a.boxes.len()];
                let mut used_b = vec![false; b.boxes.len()];
                for (_, ai, bi) in pairs {
                    if used_a[ai] || used_b[bi] {
                        continue;
                    }
                    used_a[ai] = true;
                    used_b[bi] = true;
                    raw.push(lerp_box(a.boxes[ai].bbox, b.boxes[bi].bbox, alpha));
                }
                let dt_a = t_s - a.t_s;
                let dt_b = b.t_s - t_s;
                if dt_a <= dt_b {
                    if dt_a <= MASK_MAX_NEAREST_S {
                        for (ai, ab) in a.boxes.iter().enumerate() {
                            if !used_a[ai] {
                                raw.push(ab.bbox);
                            }
                        }
                    }
                } else if dt_b <= MASK_MAX_NEAREST_S {
                    for (bi, bb) in b.boxes.iter().enumerate() {
                        if !used_b[bi] {
                            raw.push(bb.bbox);
                        }
                    }
                }
            }
            _ => {
                let nearest = match (prev, next) {
                    (Some(a), Some(b)) => {
                        if t_s - a.t_s <= b.t_s - t_s {
                            Some(a)
                        } else {
                            Some(b)
                        }
                    }
                    (Some(a), None) => Some(a),
                    (None, Some(b)) => Some(b),
                    (None, None) => None,
                };
                if let Some(f) = nearest
                    && (t_s - f.t_s).abs() <= MASK_MAX_NEAREST_S
                {
                    raw.extend(f.boxes.iter().map(|b| b.bbox));
                }
            }
        }
        raw.into_iter()
            .map(|b| grow_to_uv(b, src_w, src_h))
            .collect()
    }
}

fn is_masked_class(c: Class) -> bool {
    matches!(
        c,
        Class::Car | Class::Truck | Class::Bus | Class::Person | Class::Bicycle | Class::Motorcycle
    )
}

fn group_frames(mut raw: Vec<(f64, RawBox)>) -> Vec<MaskFrame> {
    raw.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut frames: Vec<MaskFrame> = Vec::new();
    for (t_s, b) in raw {
        if let Some(last) = frames.last_mut()
            && (t_s - last.t_s).abs() <= 1e-4
        {
            last.boxes.push(b);
            continue;
        }
        frames.push(MaskFrame {
            t_s,
            boxes: vec![b],
        });
    }
    frames
}

fn box_iou(a: [f32; 4], b: [f32; 4]) -> f32 {
    let ix0 = a[0].max(b[0]);
    let iy0 = a[1].max(b[1]);
    let ix1 = a[2].min(b[2]);
    let iy1 = a[3].min(b[3]);
    let iw = (ix1 - ix0).max(0.0);
    let ih = (iy1 - iy0).max(0.0);
    let inter = iw * ih;
    if inter <= 0.0 {
        return 0.0;
    }
    let area_a = (a[2] - a[0]).max(0.0) * (a[3] - a[1]).max(0.0);
    let area_b = (b[2] - b[0]).max(0.0) * (b[3] - b[1]).max(0.0);
    let denom = area_a + area_b - inter;
    if denom <= 0.0 { 0.0 } else { inter / denom }
}

fn lerp_box(a: [f32; 4], b: [f32; 4], alpha: f32) -> [f32; 4] {
    [
        a[0] + (b[0] - a[0]) * alpha,
        a[1] + (b[1] - a[1]) * alpha,
        a[2] + (b[2] - a[2]) * alpha,
        a[3] + (b[3] - a[3]) * alpha,
    ]
}

fn grow_to_uv(b: [f32; 4], src_w: f32, src_h: f32) -> UvBox {
    let bw = (b[2] - b[0]).max(0.0);
    let bh = (b[3] - b[1]).max(0.0);
    let pad_x = bw * MASK_GROW_FRAC;
    let pad_top = bh * MASK_GROW_FRAC;
    let pad_bot =
        (bh * MASK_GROW_FRAC).min(src_h * MASK_GROW_DOWN_CAP_FRAC) + src_h * MASK_GROW_DOWN_FRAC;
    UvBox {
        u0: ((b[0] - pad_x) / src_w).clamp(0.0, 1.0),
        v0: ((b[1] - pad_top) / src_h).clamp(0.0, 1.0),
        u1: ((b[2] + pad_x) / src_w).clamp(0.0, 1.0),
        v1: ((b[3] + pad_bot) / src_h).clamp(0.0, 1.0),
    }
}

fn in_any_box(boxes: &[UvBox], uv: Vec2) -> bool {
    boxes
        .iter()
        .any(|b| uv.x >= b.u0 && uv.x <= b.u1 && uv.y >= b.v0 && uv.y <= b.v1)
}

/// Hide the live projection inside each box and above its bottom (`v <= v1`),
/// with a short feathered border so the asphalt or memory tile blends in.
/// Rows above `min_v` are never sampled by the live grid and can be skipped.
fn apply_live_mask(rgba: &mut [u8], w: u32, h: u32, boxes: &[UvBox], min_v: f32) {
    if boxes.is_empty() || w == 0 || h == 0 {
        return;
    }
    let wf = w as f32;
    let hf = h as f32;
    let wu = w as usize;
    let hu = h as usize;
    let f = LIVE_FEATHER_PX;
    let iy0 = ((min_v * hf).floor().max(0.0) as usize).min(hu);
    for b in boxes {
        let x0 = b.u0 * wf;
        let x1 = b.u1 * wf;
        let y1 = b.v1 * hf;
        let ix0 = (x0 - f).floor().max(0.0) as usize;
        let ix1 = ((x1 + f).ceil().min(wf) as usize).min(wu);
        let iy1 = ((y1 + f).ceil().min(hf) as usize).min(hu);
        if iy1 <= iy0 || ix1 <= ix0 {
            continue;
        }
        let core_x0 = (x0.ceil().max(0.0) as usize).clamp(ix0, ix1);
        let core_x1 = (x1.floor().max(0.0) as usize).clamp(core_x0, ix1);
        let core_y1 = (y1.floor().max(0.0) as usize).clamp(iy0, iy1);
        // Core rows: only the narrow left/right strips need feather math.
        for y in iy0..core_y1 {
            let row = &mut rgba[y * wu * 4..(y + 1) * wu * 4];
            for x in ix0..core_x0 {
                let dx = x0 - (x as f32 + 0.5);
                if dx < f {
                    let a = ((dx / f) * 255.0).round() as u8;
                    let slot = &mut row[x * 4 + 3];
                    *slot = (*slot).min(a);
                }
            }
            for px in row[core_x0 * 4..core_x1 * 4].as_chunks_mut::<4>().0 {
                px[3] = 0;
            }
            for x in core_x1..ix1 {
                let dx = (x as f32 + 0.5) - x1;
                if dx < f {
                    let a = ((dx / f) * 255.0).round() as u8;
                    let slot = &mut row[x * 4 + 3];
                    *slot = (*slot).min(a);
                }
            }
        }
        // Bottom feather strip (at most `LIVE_FEATHER_PX` rows).
        for y in core_y1..iy1 {
            let dy = (y as f32 + 0.5 - y1).max(0.0);
            let row = &mut rgba[y * wu * 4..(y + 1) * wu * 4];
            for x in ix0..ix1 {
                let px = x as f32 + 0.5;
                let dx = (x0 - px).max(0.0).max(px - x1);
                let d = dx.hypot(dy);
                if d < f {
                    let a = ((d / f) * 255.0).round() as u8;
                    let slot = &mut row[x * 4 + 3];
                    *slot = (*slot).min(a);
                }
            }
        }
    }
}

fn probe_source_size(path: &Path) -> Option<(f32, f32)> {
    let out = Command::new("ffprobe")
        .args(["-v", "error", "-select_streams", "v:0"])
        .args(["-show_entries", "stream=width,height", "-of", "csv=p=0"])
        .arg(path)
        .output()
        .ok()?;
    let s = String::from_utf8_lossy(&out.stdout);
    let mut it = s.trim().split(',').map(|v| v.parse::<u32>().ok());
    let (w, h) = (it.next()??, it.next()??);
    Some((w as f32, h as f32))
}

fn source_size_for(src_size: Option<(f32, f32)>, frame: &Frame) -> (f32, f32) {
    if let Some(s) = src_size {
        return s;
    }
    if frame.width as f32 / frame.height.max(1) as f32 > 1.45 {
        (2896.0, 1876.0)
    } else {
        (1280.0, 960.0)
    }
}

pub struct GroundCamPlugin;

impl Plugin for GroundCamPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, setup.after(crate::scene::setup))
            .add_systems(
                Update,
                (keys, feed, (live, memory))
                    .chain()
                    .after(crate::advance_clock),
            );
    }
}

/// Front camera model, shared with the perception stages.
pub type Calib = tdash_core::camera::FrontCalib;

/// Projection onto the front frame, for the road layers.
trait Project {
    fn project(&self, p: Vec3, w: f32, h: f32) -> Option<Vec2>;
    fn weight(&self, uv: Vec2) -> f32;
}

impl Project for Calib {
    /// Where the ground point `p` (car frame) lands in the image, as UV.
    fn project(&self, p: Vec3, w: f32, h: f32) -> Option<Vec2> {
        let d = p - Vec3::new(0.0, self.height, -self.ahead);
        let (fwd, down, right) = (-d.z, -d.y, d.x);
        let (s, c) = self.pitch.sin_cos();
        let zc = fwd * c + down * s;
        let yc = -fwd * s + down * c;
        if zc <= 0.1 {
            return None;
        }
        let f = self.f_over_w * w;
        let (u, v) = if self.fisheye {
            let rho = right.hypot(yc);
            let theta = rho.atan2(zc);
            let r = f * theta / rho.max(1e-6);
            (w / 2.0 + right * r, h / 2.0 + yc * r)
        } else {
            (w / 2.0 + f * right / zc, h / 2.0 + f * yc / zc)
        };
        Some(Vec2::new(u / w, v / h))
    }

    /// Weight of a UV for blending: 0 outside the frame and on the bonnet,
    /// fading in near the edges.
    fn weight(&self, uv: Vec2) -> f32 {
        let edge =
            |x: f32, lo: f32, hi: f32| ((x - lo) / 0.04).min((hi - x) / 0.04).clamp(0.0, 1.0);
        edge(uv.x, 0.0, 1.0) * edge(uv.y, 0.0, self.hood_v)
    }
}

#[derive(Component)]
struct LiveGround;

#[derive(Component)]
struct Tile;

#[derive(Resource)]
struct GroundCam {
    feed: VideoFeed,
    files: Vec<VideoFile>,
    on: bool,
    calib: Option<Calib>,
    /// The calibration the live grid was built with.
    built: Option<(Calib, u32, u32)>,
    frame: Option<Frame>,
    /// A frame arrived that the live texture has not shown yet.
    fresh: bool,
    image: Handle<Image>,
    live_mat: Handle<StandardMaterial>,
    last_seek: f64,
    /// Drive time of the last frame written into the memory.
    mem_t: f64,
    tiles: HashMap<(i32, i32), (Entity, Handle<Image>)>,
    tile_mesh: Handle<Mesh>,
    /// Native front-camera dimensions (for normalizing detection boxes).
    src_size: Option<(f32, f32)>,
    /// Lowest UV.y sampled by the current live grid (skip sky rows above it).
    live_min_v: f32,
    mem_written: u64,
    mem_skipped: u64,
    mem_log_s: f32,
}

fn setup(
    mut commands: Commands,
    replay: Res<Replay>,
    mut images: ResMut<Assets<Image>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    car: Single<Entity, With<EgoCar>>,
    atlas: Res<RoadAtlas>,
) {
    let files = replay.video_files(Cam::Front);
    // The all-camera atlas, when there is one, shows the road instead.
    let on = !atlas.on && files.iter().any(|f| f.path.is_file());
    let src_size = files
        .iter()
        .find(|f| f.path.is_file())
        .and_then(|f| probe_source_size(&f.path));
    info!("camera ground: {} front files, on: {on}", files.len());
    let image = images.add(rgba_image(4, 4, &[0; 64]));
    let live_mat = materials.add(StandardMaterial {
        base_color_texture: Some(image.clone()),
        unlit: true,
        alpha_mode: AlphaMode::Blend,
        // Over the memory tiles, under the planned path.
        depth_bias: 10.0,
        ..default()
    });
    let live = commands
        .spawn((
            LiveGround,
            Mesh3d(meshes.add(Plane3d::default().mesh().size(0.01, 0.01))),
            MeshMaterial3d(live_mat.clone()),
            Transform::from_xyz(0.0, 0.025, 0.0),
            Visibility::Hidden,
            NotShadowCaster,
        ))
        .id();
    commands.entity(*car).add_child(live);
    let tile_mesh = meshes.add(Plane3d::default().mesh().size(TILE_M, TILE_M));
    commands.insert_resource(ShowPaint(!on && !atlas.on));
    commands.insert_resource(GroundCam {
        feed: VideoFeed::spawn(crate::video::DECODE_WIDTH),
        files,
        on,
        calib: None,
        built: None,
        frame: None,
        fresh: false,
        image,
        live_mat,
        last_seek: f64::MIN,
        mem_t: f64::MIN,
        tiles: HashMap::default(),
        tile_mesh,
        src_size,
        live_min_v: 0.0,
        mem_written: 0,
        mem_skipped: 0,
        mem_log_s: 0.0,
    });
}

fn rgba_image(w: u32, h: u32, data: &[u8]) -> Image {
    let mut img = Image::new_fill(
        Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        &[0, 0, 0, 0],
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    );
    img.data = Some(data.to_vec());
    img
}

fn keys(
    keys: Res<ButtonInput<KeyCode>>,
    mut g: ResMut<GroundCam>,
    mut paint: ResMut<ShowPaint>,
    mut atlas: ResMut<RoadAtlas>,
    mut commands: Commands,
) {
    if keys.just_pressed(KeyCode::KeyG) {
        let video = g.files.iter().any(|f| f.path.is_file());
        // Atlas, then the live front camera, then the painted road.
        if atlas.on {
            atlas.on = false;
            g.on = video;
        } else if g.on {
            g.on = false;
        } else if atlas.present {
            atlas.on = true;
        } else {
            g.on = video;
        }
        paint.0 = !g.on && !atlas.on;
        info!("road: atlas {}, camera ground {}", atlas.on, g.on);
        if !g.on {
            for (_, (e, _)) in g.tiles.drain() {
                commands.entity(e).despawn();
            }
        }
    }
    let Some(mut c) = g.calib else { return };
    let mut changed = true;
    if keys.just_pressed(KeyCode::BracketLeft) {
        c.pitch -= 0.1f32.to_radians();
    } else if keys.just_pressed(KeyCode::BracketRight) {
        c.pitch += 0.1f32.to_radians();
    } else if keys.just_pressed(KeyCode::Semicolon) {
        c.height -= 0.02;
    } else if keys.just_pressed(KeyCode::Quote) {
        c.height += 0.02;
    } else {
        changed = false;
    }
    if changed {
        info!(
            "front camera: pitch {:.1} deg, height {:.2} m",
            c.pitch.to_degrees(),
            c.height
        );
        g.calib = Some(c);
    }
}

/// Keep the front feed in step with playback and take its newest frame.
fn feed(time: Res<Time>, replay: Res<Replay>, mut g: ResMut<GroundCam>) {
    if !g.on {
        return;
    }
    let g = &mut *g;
    let now = time.elapsed_secs_f64();
    let t = replay.t;
    let shown = g.frame.as_ref().map(|f| f.t_s);
    let lagging = shown.is_none_or(|s| s < t - MAX_LAG_S || s > t + 0.25);
    if replay.jumped || replay.sought || (lagging && now - g.last_seek > MAX_LAG_S) {
        g.feed.seek(replay.target(), &g.files);
        g.last_seek = now;
    }
    if let Some(f) = g.feed.poll(t + 1.0 / 30.0) {
        if g.calib.is_none() {
            g.calib = Some(Calib::for_aspect(f.width as f32 / f.height as f32));
        }
        g.frame = Some(f);
        g.fresh = true;
    }
}

/// Update the live grid's texture, and rebuild the grid when the
/// calibration or frame size changes.
fn live(
    replay: Res<Replay>,
    masks: Res<FrontMasks>,
    mut g: ResMut<GroundCam>,
    mut images: ResMut<Assets<Image>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut grid: Single<(&Mesh3d, &mut Visibility), With<LiveGround>>,
) {
    let g = &mut *g;
    let in_sync = g
        .frame
        .as_ref()
        .is_some_and(|f| (f.t_s - replay.t).abs() < 0.5);
    *grid.1 = if g.on && in_sync {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    };
    let (Some(frame), Some(calib)) = (&g.frame, g.calib) else {
        return;
    };
    let key = (calib, frame.width, frame.height);
    let rebuilt = !g.built.is_some_and(|b| same(b, key));
    if rebuilt {
        g.built = Some(key);
        let (mesh, min_v) = live_mesh(&calib, frame.width as f32, frame.height as f32);
        g.live_min_v = (min_v - 0.02).clamp(0.0, 1.0);
        if let Some(mut m) = meshes.get_mut(&grid.0.0) {
            *m = mesh;
        }
    }
    if g.fresh || rebuilt {
        g.fresh = false;
        let (src_w, src_h) = source_size_for(g.src_size, frame);
        let boxes = masks.boxes_at(frame.t_s, src_w, src_h);
        let size = UVec2::new(frame.width, frame.height);
        let same_size = images.get(&g.image).is_some_and(|i| i.size() == size);
        if same_size {
            if let Some(mut img) = images.get_mut(&g.image) {
                let data = img.data.get_or_insert_with(|| vec![0; frame.rgba.len()]);
                if data.len() == frame.rgba.len() {
                    data.copy_from_slice(&frame.rgba);
                } else {
                    *data = frame.rgba.clone();
                }
                apply_live_mask(data, frame.width, frame.height, &boxes, g.live_min_v);
            }
        } else {
            // A new image (not a resized one), so the material rebinds it.
            let mut masked = frame.rgba.clone();
            apply_live_mask(&mut masked, frame.width, frame.height, &boxes, g.live_min_v);
            g.image = images.add(rgba_image(frame.width, frame.height, &masked));
            if let Some(mut m) = materials.get_mut(&g.live_mat) {
                m.base_color_texture = Some(g.image.clone());
            }
        }
    }
}

fn same(a: (Calib, u32, u32), b: (Calib, u32, u32)) -> bool {
    a.1 == b.1 && a.2 == b.2 && a.0.pitch == b.0.pitch && a.0.height == b.0.height
}

/// A ground grid ahead of the car with each vertex's UV in the front image.
/// Rows are spaced evenly in 1/distance (evenly in image rows), so the
/// linear interpolation between vertices stays close to the true mapping.
fn live_mesh(calib: &Calib, w: f32, h: f32) -> (Mesh, f32) {
    const ROWS: usize = 72;
    const COLS: usize = 49;
    let mut pos = Vec::new();
    let mut uv = Vec::new();
    let mut col = Vec::new();
    let mut min_v = 1.0f32;
    for r in 0..ROWS {
        let k = r as f32 / (ROWS - 1) as f32;
        let dist = 1.0 / (1.0 / NEAR_M + k * (1.0 / FAR_M - 1.0 / NEAR_M));
        for c in 0..COLS {
            let x = -HALF_W_M + 2.0 * HALF_W_M * c as f32 / (COLS - 1) as f32;
            let p = Vec3::new(x, 0.0, -calib.ahead - dist);
            let (tex, mut a) = match calib.project(p, w, h) {
                Some(t) => {
                    min_v = min_v.min(t.y);
                    (t, calib.weight(t))
                }
                None => (Vec2::ZERO, 0.0),
            };
            // Fade out far away, where a flat-road guess is least reliable.
            a *= ((FAR_M - dist) / 25.0).clamp(0.0, 1.0);
            pos.push(p.to_array());
            uv.push(tex.to_array());
            col.push([1.0, 1.0, 1.0, a]);
        }
    }
    let mut idx = Vec::new();
    for r in 0..ROWS - 1 {
        for c in 0..COLS - 1 {
            let a = (r * COLS + c) as u32;
            let (b, d, e) = (a + 1, a + COLS as u32, a + COLS as u32 + 1);
            // Rows run away from the car (-Z); counter-clockwise from above.
            idx.extend_from_slice(&[a, b, d, b, e, d]);
        }
    }
    let n = pos.len();
    let mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, pos)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, vec![[0.0, 1.0, 0.0]; n])
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uv)
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, col)
    .with_inserted_indices(Indices::U32(idx));
    (mesh, min_v)
}

/// Write the near road in the current frame into the world tiles.
fn memory(
    time: Res<Time>,
    replay: Res<Replay>,
    masks: Res<FrontMasks>,
    mut g: ResMut<GroundCam>,
    mut commands: Commands,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let g = &mut *g;
    let pose = replay.track.at(replay.t);
    let car_pos = world(&pose);
    // Drop tiles far from the car.
    let far: Vec<(i32, i32)> = g
        .tiles
        .keys()
        .filter(|&&(i, j)| tile_centre(i, j).distance(car_pos) > KEEP_M)
        .copied()
        .collect();
    for k in far {
        if let Some((e, _)) = g.tiles.remove(&k) {
            commands.entity(e).despawn();
        }
    }
    let (Some(frame), Some(calib)) = (&g.frame, g.calib) else {
        return;
    };
    // Only frames in step with the clock.
    if !g.on || (frame.t_s - replay.t).abs() > 0.2 || (frame.t_s - g.mem_t).abs() < 0.02 {
        return;
    }
    g.mem_t = frame.t_s;
    // The pose when the frame was taken, not now.
    let pose = replay.track.at(frame.t_s);
    let origin = world(&pose);
    let rot = yaw_of(&pose);
    let inv = rot.inverse();
    let (w, h) = (frame.width as f32, frame.height as f32);
    let (src_w, src_h) = source_size_for(g.src_size, frame);
    let boxes = masks.boxes_at(frame.t_s, src_w, src_h);

    // World bounding box of the patch.
    let mut lo = Vec2::splat(f32::MAX);
    let mut hi = Vec2::splat(f32::MIN);
    for (x, d) in [
        (-MEM_HALF_W, MEM_NEAR),
        (MEM_HALF_W, MEM_NEAR),
        (-MEM_HALF_W, MEM_FAR),
        (MEM_HALF_W, MEM_FAR),
    ] {
        let p = origin + rot * Vec3::new(x, 0.0, -calib.ahead - d);
        lo = lo.min(p.xz());
        hi = hi.max(p.xz());
    }
    let px = TILE_M / TILE_PX as f32;
    let (i0, j0) = (tile_of(lo.x), tile_of(lo.y));
    let (i1, j1) = (tile_of(hi.x), tile_of(hi.y));
    for i in i0..=i1 {
        for j in j0..=j1 {
            let (_, handle) = g.tiles.entry((i, j)).or_insert_with(|| {
                let img = images.add(rgba_image(
                    TILE_PX as u32,
                    TILE_PX as u32,
                    &vec![0; TILE_PX * TILE_PX * 4],
                ));
                let c = tile_centre(i, j);
                let e = commands
                    .spawn((
                        Tile,
                        Mesh3d(g.tile_mesh.clone()),
                        MeshMaterial3d(materials.add(StandardMaterial {
                            base_color_texture: Some(img.clone()),
                            unlit: true,
                            alpha_mode: AlphaMode::Blend,
                            ..default()
                        })),
                        Transform::from_xyz(c.x, 0.012, c.z),
                        NotShadowCaster,
                        NotShadowReceiver,
                    ))
                    .id();
                (e, img)
            });
            let Some(mut img) = images.get_mut(handle) else {
                continue;
            };
            let Some(data) = img.data.as_mut() else {
                continue;
            };
            let x0 = i as f32 * TILE_M;
            let z0 = j as f32 * TILE_M;
            // Pixel range of the patch inside this tile.
            let span = |a: f32, b: f32, o: f32| {
                let s = (((a - o) / px).floor().max(0.0)) as usize;
                let e = (((b - o) / px).ceil().max(0.0) as usize).min(TILE_PX);
                s..e
            };
            for v in span(lo.y, hi.y, z0) {
                for u in span(lo.x, hi.x, x0) {
                    let wp = Vec3::new(x0 + (u as f32 + 0.5) * px, 0.0, z0 + (v as f32 + 0.5) * px);
                    let cp = inv * (wp - origin);
                    let d = -cp.z - calib.ahead;
                    if !(MEM_NEAR..=MEM_FAR).contains(&d) || cp.x.abs() > MEM_HALF_W {
                        continue;
                    }
                    let Some(t) = calib.project(cp, w, h) else {
                        continue;
                    };
                    let wgt = calib.weight(t);
                    if wgt <= 0.0 {
                        continue;
                    }
                    if in_any_box(&boxes, t) {
                        g.mem_skipped += 1;
                        continue;
                    }
                    let Some(rgb) = sample(&frame.rgba, frame.width, frame.height, t) else {
                        continue;
                    };
                    g.mem_written += 1;
                    // Nearer views are sharper: let them win.
                    let near = 1.0 - (d - MEM_NEAR) / (MEM_FAR - MEM_NEAR);
                    let k = (wgt * (0.25 + 0.5 * near)).clamp(0.0, 1.0);
                    let o = (v * TILE_PX + u) * 4;
                    let old_a = data[o + 3] as f32 / 255.0;
                    // Fill empty texels outright, blend over filled ones.
                    let k = if old_a < 0.05 { 1.0 } else { k };
                    for (ch, &new) in rgb.iter().enumerate() {
                        let old = data[o + ch] as f32;
                        data[o + ch] = (old + (new - old) * k).round() as u8;
                    }
                    let a = (old_a.max(wgt * 0.95) * 255.0).round() as u8;
                    data[o + 3] = a;
                }
            }
        }
    }
    let now = time.elapsed_secs();
    let total = g.mem_written + g.mem_skipped;
    if total > 0 && now - g.mem_log_s >= 10.0 {
        g.mem_log_s = now;
        let pct = 100.0 * g.mem_skipped as f64 / total as f64;
        info!(
            "groundcam memory: {}/{total} texels skipped ({pct:.1}%)",
            g.mem_skipped
        );
    }
}

fn tile_of(x: f32) -> i32 {
    (x / TILE_M).floor() as i32
}

fn tile_centre(i: i32, j: i32) -> Vec3 {
    Vec3::new((i as f32 + 0.5) * TILE_M, 0.0, (j as f32 + 0.5) * TILE_M)
}

/// Bilinear sample of an RGBA frame at UV.
fn sample(rgba: &[u8], w: u32, h: u32, uv: Vec2) -> Option<[f32; 3]> {
    let x = uv.x * w as f32 - 0.5;
    let y = uv.y * h as f32 - 0.5;
    if x < 0.0 || y < 0.0 || x >= (w - 1) as f32 || y >= (h - 1) as f32 {
        return None;
    }
    let (x0, y0) = (x as usize, y as usize);
    let (fx, fy) = (x - x0 as f32, y - y0 as f32);
    let px = |xx: usize, yy: usize, c: usize| rgba[(yy * w as usize + xx) * 4 + c] as f32;
    let mut out = [0.0; 3];
    for (c, o) in out.iter_mut().enumerate() {
        let top = px(x0, y0, c) * (1.0 - fx) + px(x0 + 1, y0, c) * fx;
        let bot = px(x0, y0 + 1, c) * (1.0 - fx) + px(x0 + 1, y0 + 1, c) * fx;
        *o = top * (1.0 - fy) + bot * fy;
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn masks_from(entries: &[(f64, [f32; 4], Class)]) -> FrontMasks {
        let raw = entries
            .iter()
            .map(|&(t, bbox, c)| {
                (
                    t,
                    RawBox {
                        bbox,
                        family: c.family(),
                    },
                )
            })
            .collect();
        FrontMasks {
            frames: group_frames(raw),
        }
    }

    #[test]
    fn boxes_at_interpolates_matching_pair() {
        let m = masks_from(&[
            (1.0, [100.0, 200.0, 200.0, 300.0], Class::Car),
            (1.2, [120.0, 200.0, 220.0, 300.0], Class::Truck),
        ]);
        let got = m.boxes_at(1.1, 1000.0, 1000.0);
        assert_eq!(got.len(), 1);
        let expected = grow_to_uv([110.0, 200.0, 210.0, 300.0], 1000.0, 1000.0);
        assert!((got[0].u0 - expected.u0).abs() < 1e-5);
        assert!((got[0].u1 - expected.u1).abs() < 1e-5);
        assert!((got[0].v1 - expected.v1).abs() < 1e-5);
    }

    #[test]
    fn boxes_at_uses_nearest_within_window_and_empty_outside() {
        let m = masks_from(&[(2.0, [100.0, 100.0, 200.0, 200.0], Class::Car)]);
        assert_eq!(m.boxes_at(2.20, 1000.0, 1000.0).len(), 1);
        assert_eq!(m.boxes_at(1.80, 1000.0, 1000.0).len(), 1);
        assert!(m.boxes_at(2.30, 1000.0, 1000.0).is_empty());
        assert!(m.boxes_at(1.70, 1000.0, 1000.0).is_empty());
    }

    #[test]
    fn live_mask_hides_box_and_above_and_preserves_road_below() {
        let (w, h) = (100u32, 100u32);
        let mut rgba = vec![255u8; (w * h * 4) as usize];
        let b = UvBox {
            u0: 0.3,
            v0: 0.4,
            u1: 0.6,
            v1: 0.7,
        };
        apply_live_mask(&mut rgba, w, h, &[b], 0.0);
        let alpha = |x: usize, y: usize| rgba[(y * w as usize + x) * 4 + 3];
        // Inside the box.
        assert_eq!(alpha(45, 55), 0);
        // Above the box top, still inside horizontal span.
        assert_eq!(alpha(45, 10), 0);
        // Well below the box bottom (clean road in front of the car).
        assert_eq!(alpha(45, 85), 255);
        // Well outside horizontally.
        assert_eq!(alpha(10, 55), 255);
        // Memory box hit check.
        assert!(in_any_box(&[b], Vec2::new(0.45, 0.55)));
        assert!(!in_any_box(&[b], Vec2::new(0.45, 0.85)));
    }
}
