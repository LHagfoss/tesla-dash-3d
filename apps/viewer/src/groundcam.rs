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
use crate::scene::{EgoCar, ShowPaint, world, yaw_of};
use crate::video::{Frame, VideoFeed, VideoFile};
use bevy::asset::RenderAssetUsages;
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::platform::collections::HashMap;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use tdash_core::Camera as Cam;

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

/// Front camera intrinsics and mounting, in the car frame (forward -Z).
#[derive(Clone, Copy, Debug)]
pub struct Calib {
    /// Focal length as a share of the image width.
    pub f_over_w: f32,
    /// Equidistant fisheye (r = f θ) rather than pinhole.
    pub fisheye: bool,
    pub height: f32,
    /// Distance ahead of the car's middle, metres.
    pub ahead: f32,
    /// Downward tilt, radians.
    pub pitch: f32,
    /// Image rows below this share of the height show the bonnet.
    pub hood_v: f32,
}

impl Calib {
    /// Defaults by image shape: HW4's front is 2896x1876, HW3's 1280x960.
    fn for_aspect(aspect: f32) -> Calib {
        if aspect > 1.45 {
            // ISPRS 2026: f = 3638.7 px at 2896 px, equidistant fits best.
            Calib {
                f_over_w: 3638.7 / 2896.0,
                fisheye: true,
                height: 1.42,
                ahead: 0.35,
                // The road's vanishing point sits just below the image
                // centre on the public HW4 drive: tilted slightly up.
                pitch: -0.3f32.to_radians(),
                hood_v: 0.93,
            }
        } else {
            // HW3 "main" camera, about 50 degrees across (assumed).
            Calib {
                f_over_w: 0.5 / 25f32.to_radians().tan(),
                fisheye: false,
                height: 1.38,
                ahead: 0.35,
                pitch: 1.0f32.to_radians(),
                hood_v: 0.9,
            }
        }
    }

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
}

fn setup(
    mut commands: Commands,
    replay: Res<Replay>,
    mut images: ResMut<Assets<Image>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    car: Single<Entity, With<EgoCar>>,
) {
    let files = replay.video_files(Cam::Front);
    let on = files.iter().any(|f| f.path.is_file());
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
    commands.insert_resource(ShowPaint(!on));
    commands.insert_resource(GroundCam {
        feed: VideoFeed::spawn(),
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
    mut commands: Commands,
) {
    if keys.just_pressed(KeyCode::KeyG) && g.files.iter().any(|f| f.path.is_file()) {
        g.on = !g.on;
        paint.0 = !g.on;
        info!("camera ground on: {}", g.on);
        for (_, (e, _)) in g.tiles.drain() {
            commands.entity(e).despawn();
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
    if replay.jumped || (lagging && now - g.last_seek > MAX_LAG_S) {
        g.feed.seek(t, &g.files);
        g.last_seek = now;
        if replay.jumped {
            g.frame = None;
        }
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
    if g.fresh {
        g.fresh = false;
        let size = UVec2::new(frame.width, frame.height);
        let same_size = images.get(&g.image).is_some_and(|i| i.size() == size);
        if same_size {
            if let Some(mut img) = images.get_mut(&g.image) {
                img.data = Some(frame.rgba.clone());
            }
        } else {
            // A new image (not a resized one), so the material rebinds it.
            g.image = images.add(rgba_image(frame.width, frame.height, &frame.rgba));
            if let Some(mut m) = materials.get_mut(&g.live_mat) {
                m.base_color_texture = Some(g.image.clone());
            }
        }
    }
    let key = (calib, frame.width, frame.height);
    if g.built.is_some_and(|b| same(b, key)) {
        return;
    }
    g.built = Some(key);
    if let Some(mut m) = meshes.get_mut(&grid.0.0) {
        *m = live_mesh(&calib, frame.width as f32, frame.height as f32);
    }
}

fn same(a: (Calib, u32, u32), b: (Calib, u32, u32)) -> bool {
    a.1 == b.1 && a.2 == b.2 && a.0.pitch == b.0.pitch && a.0.height == b.0.height
}

/// A ground grid ahead of the car with each vertex's UV in the front image.
/// Rows are spaced evenly in 1/distance (evenly in image rows), so the
/// linear interpolation between vertices stays close to the true mapping.
fn live_mesh(calib: &Calib, w: f32, h: f32) -> Mesh {
    const ROWS: usize = 72;
    const COLS: usize = 49;
    let mut pos = Vec::new();
    let mut uv = Vec::new();
    let mut col = Vec::new();
    for r in 0..ROWS {
        let k = r as f32 / (ROWS - 1) as f32;
        let dist = 1.0 / (1.0 / NEAR_M + k * (1.0 / FAR_M - 1.0 / NEAR_M));
        for c in 0..COLS {
            let x = -HALF_W_M + 2.0 * HALF_W_M * c as f32 / (COLS - 1) as f32;
            let p = Vec3::new(x, 0.0, -calib.ahead - dist);
            let (tex, mut a) = match calib.project(p, w, h) {
                Some(t) => (t, calib.weight(t)),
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
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, pos)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, vec![[0.0, 1.0, 0.0]; n])
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uv)
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, col)
    .with_inserted_indices(Indices::U32(idx))
}

/// Write the near road in the current frame into the world tiles.
fn memory(
    replay: Res<Replay>,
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
                    let Some(rgb) = sample(&frame.rgba, frame.width, frame.height, t) else {
                        continue;
                    };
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
