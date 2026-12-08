//! The 3D world: ground and road along the path, lane paint, the planned
//! path ahead, the ego car, sky and light, and the camera rig.
//!
//! World axes: +X east, -Z north, +Y up (Bevy's forward is -Z).

use crate::car::{self, CarLamps, Spin, Steer};
use crate::{Replay, Scrubbing, mouse_look};
use bevy::anti_alias::taa::TemporalAntiAliasing;
use bevy::asset::RenderAssetUsages;
use bevy::camera::Exposure;
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
use bevy::light::atmosphere::ScatteringMedium;
use bevy::light::{
    Atmosphere, AtmosphereEnvironmentMapLight, CascadeShadowConfigBuilder, NotShadowCaster,
    light_consts::lux,
};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::pbr::{AtmosphereSettings, ScreenSpaceAmbientOcclusion};
use bevy::post_process::bloom::Bloom;
use bevy::prelude::*;
use bevy::render::view::Msaa;
use bevy::window::PrimaryWindow;
use tdash_core::Autopilot;
use tdash_core::track::Pose;

/// Lane width used for the road and its paint, metres.
pub const LANE_W: f32 = 3.7;
/// Path resampling step, metres.
const STEP_M: f64 = 1.0;
/// Steering wheel degrees per degree of road-wheel angle (typical ratio).
const STEERING_RATIO: f32 = 15.0;
const NIGHT_SKY: Color = Color::srgb(0.012, 0.016, 0.026);
/// Blue of the planned path while the car steers itself.
pub const ASSIST_BLUE: Color = Color::srgb(0.16, 0.48, 1.0);

pub struct ScenePlugin;

impl Plugin for ScenePlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Rig>()
            .add_systems(Startup, setup)
            .add_systems(
                Update,
                (move_car, camera_rig, path_ahead, lane_paint).after(crate::advance_clock),
            );
    }
}

/// Day or night look, chosen at start (from the clip time or `--night`).
#[derive(Resource, Clone, Copy)]
pub struct Look {
    pub night: bool,
}

/// The path resampled every `STEP_M`, for the road meshes.
#[derive(Resource)]
pub struct Path {
    pub points: Vec<PathPoint>,
}

pub struct PathPoint {
    pub t_s: f64,
    pub pos: Vec3,
    /// Unit vector pointing to the left of the direction of travel.
    pub left: Vec3,
    /// Distance along the path, metres.
    pub dist: f32,
}

impl Path {
    /// Distance driven at drive time `t`, metres.
    pub fn dist_at(&self, t: f64) -> f32 {
        let i = self.points.partition_point(|p| p.t_s <= t);
        match (
            i.checked_sub(1).map(|k| &self.points[k]),
            self.points.get(i),
        ) {
            (Some(a), Some(b)) => {
                let f = ((t - a.t_s) / (b.t_s - a.t_s).max(1e-6)) as f32;
                a.dist + (b.dist - a.dist) * f
            }
            (Some(a), None) => a.dist,
            (None, _) => 0.0,
        }
    }
}

#[derive(Component)]
pub struct EgoCar;

#[derive(Component)]
struct Headlight;

#[derive(Component)]
struct PathAhead;

/// The drawn lane paint; hidden while the camera ground shows real paint.
#[derive(Component)]
pub struct LanePaint;

/// Whether drawn lane paint is shown (off while the camera ground is on).
#[derive(Resource)]
pub struct ShowPaint(pub bool);

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum View {
    #[default]
    Chase,
    Orbit,
    Top,
}

#[derive(Resource)]
pub struct Rig {
    pub view: View,
    yaw: f32,
    pitch: f32,
    dist: f32,
    focus: Vec3,
}

impl Default for Rig {
    fn default() -> Self {
        Rig {
            view: View::Chase,
            yaw: 0.0,
            pitch: 0.35,
            dist: 14.0,
            focus: Vec3::ZERO,
        }
    }
}

pub fn world(p: &Pose) -> Vec3 {
    Vec3::new(p.east as f32, 0.0, -(p.north as f32))
}

/// Rotation that turns Bevy's forward (-Z) to the pose's heading.
pub fn yaw_of(p: &Pose) -> Quat {
    Quat::from_rotation_y(-(p.heading as f32))
}

pub fn setup(
    mut commands: Commands,
    replay: Res<Replay>,
    look: Res<Look>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut media: ResMut<Assets<ScatteringMedium>>,
) {
    let path = resample(&replay);
    let night = look.night;

    // Ground sized to the drive plus a margin.
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for p in &path.points {
        lo = lo.min(p.pos);
        hi = hi.max(p.pos);
    }
    let center = (lo + hi) / 2.0;
    let size = (hi - lo).max(Vec3::splat(1.0)) + Vec3::splat(4000.0);
    commands.spawn((
        Mesh3d(meshes.add(Plane3d::default().mesh().size(size.x, size.z))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: if night {
                Color::srgb(0.035, 0.04, 0.045)
            } else {
                Color::srgb(0.4, 0.42, 0.39)
            },
            perceptual_roughness: 1.0,
            reflectance: 0.2,
            ..default()
        })),
        Transform::from_xyz(center.x, -0.03, center.z),
    ));

    // Asphalt: three lanes wide, plus a lighter shoulder band.
    let asphalt = |m: &mut Assets<StandardMaterial>, c: Color| {
        m.add(StandardMaterial {
            base_color: c,
            perceptual_roughness: 0.92,
            reflectance: 0.3,
            ..default()
        })
    };
    let mut road = Strips::default();
    road.add(&path.points, 0.0, LANE_W * 3.0 + 1.6, -0.012, None);
    commands.spawn((
        Mesh3d(meshes.add(road.mesh())),
        MeshMaterial3d(asphalt(&mut materials, Color::srgb(0.42, 0.42, 0.41))),
    ));
    let mut road = Strips::default();
    road.add(&path.points, 0.0, LANE_W * 3.0, -0.008, None);
    commands.spawn((
        Mesh3d(meshes.add(road.mesh())),
        MeshMaterial3d(asphalt(&mut materials, Color::srgb(0.27, 0.275, 0.28))),
    ));

    // Lane paint: dashed lines between the lanes, solid edge lines.
    let mut paint = Strips::default();
    for side in [-1.0, 1.0] {
        paint.add(
            &path.points,
            side * LANE_W / 2.0,
            0.13,
            0.0,
            Some((3.0, 12.0)),
        );
        paint.add(&path.points, side * LANE_W * 1.5, 0.15, 0.0, None);
    }
    commands.spawn((
        LanePaint,
        Mesh3d(meshes.add(paint.mesh())),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.85, 0.86, 0.84),
            perceptual_roughness: 0.6,
            emissive: if night {
                LinearRgba::rgb(0.25, 0.25, 0.25)
            } else {
                LinearRgba::BLACK
            },
            ..default()
        })),
        NotShadowCaster,
    ));

    commands.spawn((
        PathAhead,
        Mesh3d(meshes.add(Strips::default().mesh())),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::WHITE,
            unlit: true,
            alpha_mode: AlphaMode::Blend,
            // Drawn after the camera ground layers (sorts as closer).
            depth_bias: 100.0,
            ..default()
        })),
        Transform::from_xyz(0.0, 0.04, 0.0),
        NotShadowCaster,
    ));
    commands.insert_resource(path);

    let mut lamps = None;
    commands
        .spawn((EgoCar, Transform::default(), Visibility::default()))
        .with_children(|c| {
            lamps = Some(car::spawn(
                c,
                &car::SALOON,
                &car::PEARL,
                &mut meshes,
                &mut materials,
            ));
            if night {
                for sx in [-0.6, 0.6] {
                    c.spawn((
                        Headlight,
                        SpotLight {
                            color: Color::srgb(1.0, 0.95, 0.86),
                            intensity: 2.0e6,
                            range: 120.0,
                            inner_angle: 0.18,
                            outer_angle: 0.5,
                            shadow_maps_enabled: false,
                            ..default()
                        },
                        Transform::from_xyz(sx, 0.65, -2.3)
                            .looking_at(Vec3::new(sx * 1.5, 0.0, -30.0), Vec3::Y),
                    ));
                }
            }
        });
    if let Some(l) = lamps {
        commands.insert_resource(EgoLamps(l));
    }

    let shadows = CascadeShadowConfigBuilder {
        first_cascade_far_bound: 12.0,
        maximum_distance: 160.0,
        ..default()
    }
    .build();
    if night {
        commands.insert_resource(ClearColor(NIGHT_SKY));
        commands.insert_resource(GlobalAmbientLight {
            color: Color::srgb(0.6, 0.7, 1.0),
            brightness: 60.0,
            ..default()
        });
        commands.spawn((
            DirectionalLight {
                color: Color::srgb(0.7, 0.8, 1.0),
                illuminance: 2.0,
                shadow_maps_enabled: false,
                ..default()
            },
            Transform::from_xyz(-20.0, 60.0, 30.0).looking_at(Vec3::ZERO, Vec3::Y),
        ));
    } else {
        commands.insert_resource(GlobalAmbientLight::NONE);
        commands.spawn(Atmosphere::earth(media.add(ScatteringMedium::default())));
        // Sun 38 degrees up, from the south-west.
        commands.spawn((
            DirectionalLight {
                illuminance: lux::RAW_SUNLIGHT,
                shadow_maps_enabled: true,
                ..default()
            },
            shadows,
            Transform::from_rotation(Quat::from_euler(EulerRot::YXZ, 2.4, -0.66, 0.0)),
        ));
    }

    let mut cam = commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(0.0, 6.0, 14.0).looking_at(Vec3::ZERO, Vec3::Y),
        Msaa::Off,
        TemporalAntiAliasing::default(),
        ScreenSpaceAmbientOcclusion::default(),
        Bloom::NATURAL,
    ));
    if night {
        cam.insert((
            Exposure { ev100: 4.0 },
            DistanceFog {
                color: NIGHT_SKY,
                falloff: FogFalloff::Linear {
                    start: 60.0,
                    end: 400.0,
                },
                ..default()
            },
        ));
    } else {
        cam.insert((
            Exposure::SUNLIGHT,
            AtmosphereSettings::default(),
            AtmosphereEnvironmentMapLight::default(),
        ));
    }
}

#[derive(Resource)]
struct EgoLamps(CarLamps);

/// Flat strips laid along the path, collected into one mesh. Vertex colours
/// carry per-vertex tint and alpha.
#[derive(Default)]
pub struct Strips {
    pos: Vec<[f32; 3]>,
    color: Vec<[f32; 4]>,
    idx: Vec<u32>,
}

impl Strips {
    /// A strip `width` wide centred `offset` metres to the left of the path,
    /// `y` above the ground; `dash` is `(on, period)` in metres.
    pub fn add(
        &mut self,
        points: &[PathPoint],
        offset: f32,
        width: f32,
        y: f32,
        dash: Option<(f32, f32)>,
    ) {
        let mut prev: Option<u32> = None;
        for p in points {
            let on = dash.is_none_or(|(on, period)| p.dist.rem_euclid(period) <= on);
            if !on {
                prev = None;
                continue;
            }
            let c = p.pos + p.left * offset + Vec3::Y * y;
            let i = self.push(c, p.left, width, [1.0; 4]);
            if let Some(j) = prev {
                self.quad(j, i);
            }
            prev = Some(i);
        }
    }

    /// Two vertices across the strip at `c`; returns the first index.
    pub fn push(&mut self, c: Vec3, left: Vec3, width: f32, color: [f32; 4]) -> u32 {
        let i = self.pos.len() as u32;
        self.pos.push((c + left * width / 2.0).to_array());
        self.pos.push((c - left * width / 2.0).to_array());
        self.color.extend_from_slice(&[color, color]);
        i
    }

    /// Join the vertex pairs starting at `a` and `b`, counter-clockwise from
    /// above.
    pub fn quad(&mut self, a: u32, b: u32) {
        let (l0, r0, l1, r1) = (a, a + 1, b, b + 1);
        self.idx.extend_from_slice(&[l0, r0, l1, r0, r1, l1]);
    }

    pub fn mesh(self) -> Mesh {
        let n = self.pos.len();
        Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, self.pos)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, vec![[0.0, 1.0, 0.0]; n])
        .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, vec![[0.0, 0.0]; n])
        .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, self.color)
        .with_inserted_indices(Indices::U32(self.idx))
    }
}

/// The track resampled every `STEP_M` of distance.
fn resample(replay: &Replay) -> Path {
    let mut points: Vec<PathPoint> = Vec::new();
    let mut dist = 0.0f64;
    let mut last: Option<&Pose> = None;
    for p in &replay.track.poses {
        if let Some(l) = last {
            let d = (p.east - l.east).hypot(p.north - l.north);
            if d < STEP_M {
                continue;
            }
            dist += d;
        }
        last = Some(p);
        let h = p.heading as f32;
        points.push(PathPoint {
            t_s: p.t_s,
            pos: world(p),
            // Forward is (sin h, 0, -cos h); left is forward turned 90° CCW.
            left: Vec3::new(-h.cos(), 0.0, -h.sin()),
            dist: dist as f32,
        });
    }
    Path { points }
}

fn move_car(
    replay: Res<Replay>,
    path: Res<Path>,
    look: Res<Look>,
    lamps: Res<EgoLamps>,
    time: Res<Time>,
    mut car: Single<&mut Transform, (With<EgoCar>, Without<Steer>, Without<Spin>)>,
    mut steer: Query<&mut Transform, (With<Steer>, Without<Spin>)>,
    mut spin: Query<&mut Transform, (With<Spin>, Without<Steer>)>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let pose = replay.track.at(replay.t);
    car.translation = world(&pose);
    car.rotation = yaw_of(&pose);

    let s = replay.sample();
    // Positive steering turns right; a right turn is a negative yaw here.
    let angle = (-s.steering_deg / STEERING_RATIO)
        .clamp(-35.0, 35.0)
        .to_radians();
    for mut w in &mut steer {
        w.rotation = Quat::from_rotation_y(angle);
    }
    // Rolling forward turns the top of the wheel forward (-Z): negative X.
    let roll = -path.dist_at(replay.t) / car::SALOON.wheel_r;
    for mut w in &mut spin {
        w.rotation = Quat::from_rotation_x(roll);
    }

    let blink_on = (time.elapsed_secs() * 3.0).fract() < 0.55;
    let l = &lamps.0;
    let set = |materials: &mut Assets<StandardMaterial>, h: &Handle<StandardMaterial>, c| {
        if let Some(mut m) = materials.get_mut(h) {
            m.emissive = c;
        }
    };
    let on = |b: bool, c: LinearRgba| if b { c } else { LinearRgba::BLACK };
    // Emissive values are in nits; tail lamps glow faintly at night.
    let tail = if look.night { 400.0 } else { 0.0 };
    let brake = if s.brake { 30_000.0 } else { tail };
    set(&mut materials, &l.brake, LinearRgba::rgb(brake, 0.0, 0.0));
    let amber = LinearRgba::rgb(20_000.0, 7_000.0, 0.0);
    set(
        &mut materials,
        &l.blink_left,
        on(s.blinker_left && blink_on, amber),
    );
    set(
        &mut materials,
        &l.blink_right,
        on(s.blinker_right && blink_on, amber),
    );
    let head = if look.night { 20_000.0 } else { 3_000.0 };
    set(
        &mut materials,
        &l.head,
        LinearRgba::rgb(head, head, head * 1.05),
    );
}

/// The planned path: a ribbon from under the car forward, blue while the car
/// steers itself, fading out with distance.
fn path_ahead(
    replay: Res<Replay>,
    path: Res<Path>,
    mut meshes: ResMut<Assets<Mesh>>,
    ribbon: Single<&Mesh3d, With<PathAhead>>,
) {
    let s = replay.sample();
    let assisted = s.autopilot != Autopilot::None;
    let here = path.dist_at(replay.t);
    // About 6 s of travel, at least 25 m.
    let reach = (f64::from(s.speed_mps) * 6.0).max(25.0) as f32;
    let rgb = if assisted {
        ASSIST_BLUE.to_linear()
    } else {
        LinearRgba::rgb(0.6, 0.62, 0.66)
    };
    let peak = if assisted { 0.85 } else { 0.35 };
    let pts = &path.points;
    let lo = pts.partition_point(|p| p.dist < here + 1.0);
    let hi = pts.partition_point(|p| p.dist < here + reach);
    let mut strips = Strips::default();
    let mut prev = None;
    for p in &pts[lo..hi] {
        let f = ((p.dist - here) / reach).clamp(0.0, 1.0);
        // Fade in over the first metres, out towards the end.
        let a = peak * (f * 8.0).min(1.0) * (1.0 - f).powf(1.5);
        let i = strips.push(p.pos, p.left, 1.1, [rgb.red, rgb.green, rgb.blue, a]);
        if let Some(j) = prev {
            strips.quad(j, i);
        }
        prev = Some(i);
    }
    if let Some(mut m) = meshes.get_mut(&ribbon.0) {
        *m = strips.mesh();
    }
}

fn lane_paint(show: Res<ShowPaint>, mut paint: Single<&mut Visibility, With<LanePaint>>) {
    if show.is_changed() {
        **paint = if show.0 {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        };
    }
}

fn camera_rig(
    replay: Res<Replay>,
    time: Res<Time>,
    keys: Res<ButtonInput<KeyCode>>,
    buttons: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    scrubbing: Res<Scrubbing>,
    window: Single<&Window, With<PrimaryWindow>>,
    mut rig: ResMut<Rig>,
    mut cam: Single<&mut Transform, With<Camera3d>>,
) {
    let pose = replay.track.at(replay.t);
    let car = world(&pose);
    let heading = pose.heading as f32;
    let fwd = Vec3::new(heading.sin(), 0.0, -heading.cos());

    if keys.just_pressed(KeyCode::KeyV) {
        rig.view = match rig.view {
            View::Chase => View::Orbit,
            View::Orbit => View::Top,
            View::Top => View::Chase,
        };
    }
    let (drag, wheel) = if scrubbing.0 {
        (Vec2::ZERO, 0.0)
    } else {
        mouse_look(&motion, &scroll, &buttons, &window)
    };
    if drag != Vec2::ZERO && rig.view == View::Chase {
        // Dragging leaves the chase view where it is and starts orbiting.
        rig.view = View::Orbit;
        rig.yaw = -heading;
        info!("drag {drag:?}: orbit view");
    }
    rig.dist = (rig.dist * (1.0 - wheel * 0.1)).clamp(4.0, 400.0);
    rig.yaw -= drag.x * 0.005;
    rig.pitch = (rig.pitch + drag.y * 0.004).clamp(0.05, 1.5);

    let smooth = 1.0 - (-time.delta_secs() * 6.0).exp();
    let (eye, look) = match rig.view {
        View::Chase => {
            let k = rig.dist / 14.0;
            (
                car - fwd * 11.0 * k + Vec3::Y * 4.4 * k,
                car + fwd * 12.0 + Vec3::Y * 0.6,
            )
        }
        View::Orbit => {
            let off = Vec3::new(
                rig.yaw.sin() * rig.pitch.cos(),
                rig.pitch.sin(),
                rig.yaw.cos() * rig.pitch.cos(),
            );
            (car + off * rig.dist, car + Vec3::Y * 0.8)
        }
        View::Top => (
            car + Vec3::Y * rig.dist * 4.0 + fwd * 0.01,
            car + fwd * rig.dist * 0.6,
        ),
    };
    if replay.jumped {
        rig.focus = look;
        cam.translation = eye;
    } else {
        rig.focus = rig.focus.lerp(look, smooth);
        cam.translation = cam.translation.lerp(eye, smooth);
    }
    let focus = rig.focus;
    cam.look_at(focus, Vec3::Y);
}
