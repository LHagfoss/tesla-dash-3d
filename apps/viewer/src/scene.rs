//! The 3D world: flat ground, the driven lane as a ribbon, the ego car built
//! from primitives, lane gizmos and the camera rig.
//!
//! World axes: +X east, -Z north, +Y up (Bevy's forward is -Z).

use crate::{Replay, Scrubbing, mouse_look};
use bevy::asset::RenderAssetUsages;
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use tdash_core::Autopilot;
use tdash_core::track::Pose;

/// Lane width used for the ribbon and its edge lines, metres.
const LANE_W: f32 = 3.7;
/// Path resampling step, metres.
const STEP_M: f64 = 1.0;
/// Steering wheel degrees per degree of road-wheel angle (typical ratio).
const STEERING_RATIO: f32 = 15.0;
const BACKGROUND: Color = Color::srgb(0.075, 0.085, 0.105);

pub struct ScenePlugin;

impl Plugin for ScenePlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(ClearColor(BACKGROUND))
            .insert_resource(GlobalAmbientLight {
                color: Color::WHITE,
                brightness: 350.0,
                ..default()
            })
            .init_resource::<Rig>()
            .add_systems(Startup, setup)
            .add_systems(
                Update,
                (move_car, camera_rig, draw_lanes).after(crate::advance_clock),
            );
    }
}

/// The path resampled every `STEP_M`, for the ribbon and the gizmos.
#[derive(Resource)]
struct Path {
    points: Vec<PathPoint>,
}

struct PathPoint {
    t_s: f64,
    pos: Vec3,
    /// Unit vector pointing to the left of the direction of travel.
    left: Vec3,
    /// Distance along the path, metres.
    dist: f32,
}

#[derive(Component)]
struct EgoCar;

#[derive(Component)]
struct FrontWheel;

#[derive(Resource)]
struct CarLights {
    brake: Handle<StandardMaterial>,
    blink_left: Handle<StandardMaterial>,
    blink_right: Handle<StandardMaterial>,
}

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
fn yaw_of(p: &Pose) -> Quat {
    Quat::from_rotation_y(-(p.heading as f32))
}

fn setup(
    mut commands: Commands,
    replay: Res<Replay>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let path = resample(&replay);

    // Ground sized to the drive plus a margin.
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for p in &path.points {
        lo = lo.min(p.pos);
        hi = hi.max(p.pos);
    }
    let center = (lo + hi) / 2.0;
    let size = (hi - lo).max(Vec3::splat(1.0)) + Vec3::splat(2000.0);
    commands.spawn((
        Mesh3d(meshes.add(Plane3d::default().mesh().size(size.x, size.z))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.11, 0.12, 0.14),
            perceptual_roughness: 1.0,
            ..default()
        })),
        Transform::from_xyz(center.x, -0.02, center.z),
    ));

    commands.spawn((
        Mesh3d(meshes.add(ribbon(&path.points, LANE_W * 3.0, 0.0))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.16, 0.17, 0.2),
            perceptual_roughness: 0.95,
            ..default()
        })),
    ));
    commands.spawn((
        Mesh3d(meshes.add(ribbon(&path.points, LANE_W, 0.005))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.2, 0.215, 0.25),
            perceptual_roughness: 0.9,
            ..default()
        })),
    ));
    commands.insert_resource(path);

    spawn_car(&mut commands, &mut meshes, &mut materials);

    commands.spawn((
        DirectionalLight {
            illuminance: 4000.0,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_xyz(30.0, 60.0, 20.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    commands.spawn((
        Camera3d::default(),
        Transform::from_xyz(0.0, 6.0, 14.0).looking_at(Vec3::ZERO, Vec3::Y),
        DistanceFog {
            color: BACKGROUND,
            falloff: FogFalloff::Linear {
                start: 120.0,
                end: 600.0,
            },
            ..default()
        },
    ));
}

fn spawn_car(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) {
    let paint = materials.add(StandardMaterial {
        base_color: Color::srgb(0.88, 0.89, 0.92),
        perceptual_roughness: 0.35,
        metallic: 0.2,
        ..default()
    });
    let glass = materials.add(StandardMaterial {
        base_color: Color::srgb(0.06, 0.07, 0.09),
        perceptual_roughness: 0.15,
        ..default()
    });
    let tyre = materials.add(StandardMaterial {
        base_color: Color::srgb(0.03, 0.03, 0.035),
        perceptual_roughness: 0.9,
        ..default()
    });
    let lamp = |materials: &mut Assets<StandardMaterial>, c: Color| {
        materials.add(StandardMaterial {
            base_color: c,
            emissive: LinearRgba::BLACK,
            ..default()
        })
    };
    let lights = CarLights {
        brake: lamp(materials, Color::srgb(0.35, 0.02, 0.02)),
        blink_left: lamp(materials, Color::srgb(0.35, 0.2, 0.0)),
        blink_right: lamp(materials, Color::srgb(0.35, 0.2, 0.0)),
    };

    let wheel = meshes.add(Cylinder::new(0.36, 0.26));
    let wheel_rot = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
    commands
        .spawn((EgoCar, Transform::default(), Visibility::default()))
        .with_children(|car| {
            // Body: 1.9 m wide, 4.75 m long, forward is -Z.
            car.spawn((
                Mesh3d(meshes.add(Cuboid::new(1.9, 0.75, 4.75))),
                MeshMaterial3d(paint.clone()),
                Transform::from_xyz(0.0, 0.7, 0.0),
            ));
            car.spawn((
                Mesh3d(meshes.add(Cuboid::new(1.6, 0.55, 2.5))),
                MeshMaterial3d(glass),
                Transform::from_xyz(0.0, 1.33, 0.25),
            ));
            car.spawn((
                Mesh3d(meshes.add(Cuboid::new(1.5, 0.08, 1.6))),
                MeshMaterial3d(paint),
                Transform::from_xyz(0.0, 1.62, 0.35),
            ));
            for x in [-0.88, 0.88] {
                car.spawn((
                    Mesh3d(wheel.clone()),
                    MeshMaterial3d(tyre.clone()),
                    Transform::from_xyz(x, 0.36, 1.45).with_rotation(wheel_rot),
                ));
                car.spawn((
                    FrontWheel,
                    Transform::from_xyz(x, 0.36, -1.45),
                    Visibility::default(),
                ))
                .with_child((
                    Mesh3d(wheel.clone()),
                    MeshMaterial3d(tyre.clone()),
                    Transform::from_rotation(wheel_rot),
                ));
            }
            let lamp_mesh = meshes.add(Cuboid::new(0.5, 0.1, 0.05));
            for x in [-0.6, 0.6] {
                car.spawn((
                    Mesh3d(lamp_mesh.clone()),
                    MeshMaterial3d(lights.brake.clone()),
                    Transform::from_xyz(x, 0.9, 2.38),
                ));
            }
            let blink_mesh = meshes.add(Cuboid::new(0.12, 0.1, 0.3));
            for (x, mat) in [(-0.96, &lights.blink_left), (0.96, &lights.blink_right)] {
                for z in [-2.2, 2.2] {
                    car.spawn((
                        Mesh3d(blink_mesh.clone()),
                        MeshMaterial3d(mat.clone()),
                        Transform::from_xyz(x, 0.85, z),
                    ));
                }
            }
        });
    commands.insert_resource(lights);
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

/// A flat strip `width` wide along the path, `y` above the ground.
fn ribbon(points: &[PathPoint], width: f32, y: f32) -> Mesh {
    let mut pos = Vec::with_capacity(points.len() * 2);
    for p in points {
        let base = p.pos + Vec3::Y * y;
        pos.push((base + p.left * width / 2.0).to_array());
        pos.push((base - p.left * width / 2.0).to_array());
    }
    let normals = vec![[0.0, 1.0, 0.0]; pos.len()];
    let mut idx = Vec::with_capacity(points.len() * 6);
    for i in 0..points.len().saturating_sub(1) as u32 {
        let (l0, r0, l1, r1) = (2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 3);
        // Counter-clockwise seen from above (+Y).
        idx.extend_from_slice(&[l0, r0, l1, r0, r1, l1]);
    }
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, pos)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_indices(Indices::U32(idx))
}

fn move_car(
    replay: Res<Replay>,
    lights: Res<CarLights>,
    time: Res<Time>,
    mut car: Single<&mut Transform, (With<EgoCar>, Without<FrontWheel>)>,
    mut wheels: Query<&mut Transform, With<FrontWheel>>,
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
    for mut w in &mut wheels {
        w.rotation = Quat::from_rotation_y(angle);
    }

    let blink_on = (time.elapsed_secs() * 3.0).fract() < 0.55;
    let set = |materials: &mut Assets<StandardMaterial>, h: &Handle<StandardMaterial>, on, c| {
        if let Some(mut m) = materials.get_mut(h) {
            m.emissive = if on { c } else { LinearRgba::BLACK };
        }
    };
    set(
        &mut materials,
        &lights.brake,
        s.brake,
        LinearRgba::rgb(12.0, 0.2, 0.2),
    );
    let amber = LinearRgba::rgb(10.0, 4.0, 0.0);
    set(
        &mut materials,
        &lights.blink_left,
        s.blinker_left && blink_on,
        amber,
    );
    set(
        &mut materials,
        &lights.blink_right,
        s.blinker_right && blink_on,
        amber,
    );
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
    }
    rig.dist = (rig.dist * (1.0 - wheel * 0.1)).clamp(4.0, 400.0);
    rig.yaw -= drag.x * 0.005;
    rig.pitch = (rig.pitch + drag.y * 0.004).clamp(0.05, 1.5);

    let smooth = 1.0 - (-time.delta_secs() * 6.0).exp();
    let (eye, look) = match rig.view {
        View::Chase => {
            let k = rig.dist / 14.0;
            (
                car - fwd * 12.0 * k + Vec3::Y * 4.8 * k,
                car + fwd * 10.0 + Vec3::Y * 0.8,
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

/// Lane edges as dashes, and the path ahead (blue while the car steers
/// itself), drawn only near the car.
fn draw_lanes(replay: Res<Replay>, path: Res<Path>, mut gizmos: Gizmos) {
    let pts = &path.points;
    if pts.len() < 2 {
        return;
    }
    let i = pts
        .partition_point(|p| p.t_s <= replay.t)
        .min(pts.len() - 1);
    let here = pts[i].dist;
    let lo = pts.partition_point(|p| p.dist < here - 80.0);
    let hi = pts.partition_point(|p| p.dist < here + 250.0);
    let near = &pts[lo..hi];

    let edge = Color::srgba(0.85, 0.88, 0.95, 0.75);
    for w in near.windows(2) {
        // 3 m dashes every 9 m.
        if w[0].dist.rem_euclid(9.0) > 3.0 {
            continue;
        }
        for side in [1.0, -1.0] {
            let off = Vec3::Y * 0.03;
            gizmos.line(
                w[0].pos + w[0].left * side * LANE_W / 2.0 + off,
                w[1].pos + w[1].left * side * LANE_W / 2.0 + off,
                edge,
            );
        }
    }

    let assisted = replay.sample().autopilot != Autopilot::None;
    let ahead = if assisted {
        Color::srgb(0.25, 0.55, 1.0)
    } else {
        Color::srgba(0.7, 0.72, 0.78, 0.6)
    };
    let car = world(&replay.track.at(replay.t));
    let start = pts.partition_point(|p| p.t_s <= replay.t);
    let end = pts.partition_point(|p| p.dist < here + 120.0);
    gizmos.linestrip(
        std::iter::once(car + Vec3::Y * 0.04).chain(
            pts[start.min(end)..end]
                .iter()
                .map(|p| p.pos + Vec3::Y * 0.04),
        ),
        ahead,
    );
}
