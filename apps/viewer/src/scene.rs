//! The 3D world: ground and road along the path, lane paint, the planned
//! path ahead, the ego car, and sky and light.
//!
//! World axes: +X east, -Z north, +Y up (Bevy's forward is -Z).

use crate::Replay;
use crate::car::{self, CarLamps, Spin, Steer};
use crate::glass::{self, GlassMaterial};
use crate::models;
use bevy::anti_alias::taa::TemporalAntiAliasing;
use bevy::asset::RenderAssetUsages;
use bevy::camera::Exposure;
use bevy::core_pipeline::tonemapping::Tonemapping;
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
/// Overcast sky, as the cameras saw it (what splat training paints it).
const GREY_SKY: Color = Color::srgb(0.651, 0.671, 0.682);
/// The photographed road lies this high, and cars stand on it, metres.
pub const ON_ROAD_M: f32 = 0.02;
const NIGHT_SKY: Color = Color::srgb(0.012, 0.016, 0.026);
/// Blue of the planned path while the car steers itself.
pub const ASSIST_BLUE: Color = Color::srgb(0.16, 0.48, 1.0);

pub struct ScenePlugin;

impl Plugin for ScenePlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, setup).add_systems(
            Update,
            (move_car, path_ahead, lane_paint).after(crate::advance_clock),
        );
    }
}

/// Day or night look, chosen at start (from the clip time or `--night`).
#[derive(Resource, Clone, Copy)]
pub struct Look {
    pub night: bool,
    /// A grey day, with a flat sky and soft light.
    pub overcast: bool,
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
pub struct PathAhead;

/// The ground under everything, in the photographed land's colour.
#[derive(Component)]
pub struct PhotoLand(pub Color);

/// The drawn lane paint; hidden while the camera ground shows real paint.
#[derive(Component)]
pub struct LanePaint;

/// Whether drawn lane paint is shown (off while the camera ground is on).
#[derive(Resource)]
pub struct ShowPaint(pub bool);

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
    mut images: ResMut<Assets<Image>>,
    mut glass_materials: ResMut<Assets<GlassMaterial>>,
    window: Single<&Window, With<PrimaryWindow>>,
    drive_dir: Option<Res<crate::road::RoadDriveDir>>,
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
    // The photographed land's colour, where there is one.
    let land = drive_dir.and_then(|d| crate::road::photo_land(&d));
    let mut ground = commands.spawn((
        Mesh3d(meshes.add(Plane3d::default().mesh().size(size.x, size.z))),
        MeshMaterial3d(materials.add(match land {
            Some([r, g, b]) => StandardMaterial {
                base_color: Color::srgb_u8(r, g, b),
                unlit: true,
                ..default()
            },
            None => StandardMaterial {
                base_color: if night {
                    Color::srgb(0.035, 0.04, 0.045)
                } else {
                    Color::srgb(0.4, 0.42, 0.39)
                },
                perceptual_roughness: 1.0,
                reflectance: 0.2,
                ..default()
            },
        })),
        Transform::from_xyz(center.x, -0.03, center.z),
    ));
    if let Some([r, g, b]) = land {
        ground.insert(PhotoLand(Color::srgb_u8(r, g, b)));
    }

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
            let model = models::load(&["sedan"], &mut meshes, &mut images, &mut materials);
            lamps = Some(match model.as_ref().and_then(|m| m.first()) {
                Some(m) => {
                    let paint = materials.add(StandardMaterial {
                        base_color: car::PEARL.color,
                        metallic: 0.1,
                        perceptual_roughness: 0.32,
                        clearcoat: 1.0,
                        clearcoat_perceptual_roughness: 0.08,
                        double_sided: true,
                        cull_mode: None,
                        ..default()
                    });
                    m.spawn(c, &paint);
                    car::spawn_shadow(c, &car::SALOON, &mut meshes, &mut materials);
                    let at = Vec3::new(0.55, 0.95, m.length / 2.0 - 0.06);
                    car::spawn_tail_lamps(c, at, &mut meshes, &mut materials)
                }
                None => car::spawn(c, &car::SALOON, &car::PEARL, &mut meshes, &mut materials),
            });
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
            brightness: 18.0,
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
    } else if look.overcast {
        commands.insert_resource(ClearColor(GREY_SKY));
        commands.insert_resource(GlobalAmbientLight::NONE);
        // The brightest part of the cloud: high up, soft.
        commands.spawn((
            DirectionalLight {
                illuminance: 4000.0,
                shadow_maps_enabled: true,
                ..default()
            },
            shadows,
            Transform::from_rotation(Quat::from_euler(EulerRot::YXZ, 2.4, -1.25, 0.0)),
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

    let main_cam = commands
        .spawn((
            Camera3d::default(),
            IsDefaultUiCamera,
            Transform::from_xyz(0.0, 6.0, 14.0).looking_at(Vec3::ZERO, Vec3::Y),
            Msaa::Off,
            TemporalAntiAliasing::default(),
            ScreenSpaceAmbientOcclusion::default(),
            Bloom::NATURAL,
        ))
        .id();
    // The overlay's frosted glass sees the same scene, without post effects.
    let backdrop = glass::spawn(
        &mut commands,
        main_cam,
        &window,
        &mut images,
        &mut glass_materials,
    );
    for cam in [main_cam, backdrop] {
        let mut cam = commands.entity(cam);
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
        } else if look.overcast {
            // The road and the splats are photographs, already graded.
            cam.insert((
                Exposure::OVERCAST,
                Tonemapping::None,
                EnvironmentMapLight {
                    intensity: 5200.0,
                    ..EnvironmentMapLight::hemispherical_gradient(
                        &mut images,
                        Color::srgb(0.85, 0.87, 0.89),
                        // Cars are seen from behind and the side: a dimmer
                        // horizon makes white ones grey.
                        Color::srgb(0.80, 0.81, 0.82),
                        Color::srgb(0.42, 0.43, 0.43),
                    )
                },
                DistanceFog {
                    color: GREY_SKY,
                    falloff: FogFalloff::Linear {
                        start: 90.0,
                        end: 500.0,
                    },
                    ..default()
                },
            ));
        } else {
            cam.insert((Exposure::SUNLIGHT, AtmosphereSettings::default()));
        }
    }
    if !night && !look.overcast {
        commands
            .entity(main_cam)
            .insert(AtmosphereEnvironmentMapLight::default());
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

    pub fn mesh(mut self) -> Mesh {
        if self.idx.is_empty() {
            // The renderer warns of a mesh with nothing in it, every frame.
            self.push(Vec3::ZERO, Vec3::ZERO, 0.0, [0.0; 4]);
            self.idx = vec![0, 1, 1];
        }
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

/// A longer hole in the telemetry is left as one, seconds.
const PATH_GAP_S: f64 = 3.0;

/// The track resampled every `STEP_M` of distance.
fn resample(replay: &Replay) -> Path {
    let mut points: Vec<PathPoint> = Vec::new();
    let mut dist = 0.0f64;
    let mut last: Option<Pose> = None;
    // Between two clips half a second of telemetry is missing: filled in.
    let gaps = replay.track.poses.windows(2).flat_map(|w| {
        let gap = w[1].t_s - w[0].t_s;
        let n = if gap < PATH_GAP_S {
            (gap / 0.04).ceil() as usize
        } else {
            1
        };
        (0..n.max(1)).map(move |k| w[0].t_s + gap * k as f64 / n.max(1) as f64)
    });
    let poses = gaps.map(|t| replay.track.at(t));
    for p in poses.chain(replay.track.poses.last().copied()) {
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
            pos: world(&p),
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
    mut car: Single<&mut Transform, (With<EgoCar>, Without<Steer>, Without<Spin>)>,
    mut steer: Query<&mut Transform, (With<Steer>, Without<Spin>)>,
    mut spin: Query<&mut Transform, (With<Spin>, Without<Steer>)>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let pose = replay.track.at(replay.t);
    car.translation = world(&pose) + Vec3::Y * ON_ROAD_M;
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

    // By the drive's clock, so every render of a moment shows the same.
    let blink_on = (replay.t * 3.0).fract() < 0.55;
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

/// Drawn paint shows only when neither the camera ground nor the model's
/// lanes are on.
fn lane_paint(
    show: Res<ShowPaint>,
    lanes: Res<crate::lanes::ModelLanes>,
    mut paint: Single<&mut Visibility, With<LanePaint>>,
) {
    if show.is_changed() || lanes.is_changed() {
        **paint = if show.0 && !lanes.on {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        };
    }
}
