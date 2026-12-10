//! The traffic lights that faced us (`tdash lights`), each showing what it
//! showed. The splats have them too, but with every colour of half a
//! minute at once: ours hang in the same place and cover them.

use crate::Replay;
use crate::scene::{world, yaw_of};
use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use std::f32::consts::FRAC_PI_2;
use std::path::Path;
use tdash_core::objects::{LIGHTS_FILE, Lamp, Light, STAGE_DIR};
use tdash_core::track::Pose;

/// Head, metres: width, height, depth.
const HEAD: Vec3 = Vec3::new(0.46, 1.16, 0.3);
const LAMP_R: f32 = 0.135;
const LAMP_GAP: f32 = 0.35;
/// Lamps grow a little far off, so their colour still shows.
const GROW_FROM_M: f32 = 35.0;
const GROW_MAX: f32 = 1.6;

pub struct LightsPlugin {
    lights: Vec<Light>,
}

impl LightsPlugin {
    pub fn new(drive_dir: &Path) -> LightsPlugin {
        let lights = std::fs::read(drive_dir.join(STAGE_DIR).join(LIGHTS_FILE))
            .ok()
            .and_then(|b| serde_json::from_slice(&b).ok())
            .unwrap_or_default();
        LightsPlugin { lights }
    }
}

#[derive(Resource)]
struct Found(Vec<Light>);

/// A whole traffic light.
#[derive(Component)]
pub struct Head;

/// Which lamp of which light.
#[derive(Component)]
struct LampOf(usize, Lamp);

#[derive(Resource)]
struct Glow {
    off: Handle<StandardMaterial>,
    on: [Handle<StandardMaterial>; 3],
}

impl Plugin for LightsPlugin {
    fn build(&self, app: &mut App) {
        if self.lights.is_empty() {
            return;
        }
        info!("{} traffic lights", self.lights.len());
        app.insert_resource(Found(self.lights.clone()))
            .add_systems(Startup, setup)
            .add_systems(Update, show.after(crate::advance_clock));
    }
}

fn setup(
    mut commands: Commands,
    found: Res<Found>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let plain = |m: &mut Assets<StandardMaterial>, c: Color| {
        m.add(StandardMaterial {
            base_color: c,
            unlit: true,
            ..default()
        })
    };
    let glow = Glow {
        off: plain(&mut materials, Color::srgb(0.1, 0.1, 0.1)),
        on: [
            plain(&mut materials, Color::srgb(1.0, 0.2, 0.16)),
            plain(&mut materials, Color::srgb(1.0, 0.75, 0.2)),
            plain(&mut materials, Color::srgb(0.2, 1.0, 0.65)),
        ],
    };
    let housing = plain(&mut materials, Color::srgb(0.06, 0.065, 0.06));
    let head = meshes.add(Cuboid::from_size(HEAD));
    let lamp = meshes.add(Cylinder::new(LAMP_R, 0.04));
    for (i, l) in found.0.iter().enumerate() {
        let pose = Pose {
            t_s: l.from,
            east: l.east,
            north: l.north,
            heading: l.heading,
        };
        commands
            .spawn((
                Head,
                Transform::from_translation(world(&pose) + Vec3::Y * l.up as f32)
                    .with_rotation(yaw_of(&pose)),
                Visibility::default(),
            ))
            .with_children(|c| {
                c.spawn((
                    Mesh3d(head.clone()),
                    MeshMaterial3d(housing.clone()),
                    NotShadowCaster,
                ));
                for (k, which) in [Lamp::Red, Lamp::Yellow, Lamp::Green]
                    .into_iter()
                    .enumerate()
                {
                    c.spawn((
                        LampOf(i, which),
                        Mesh3d(lamp.clone()),
                        MeshMaterial3d(glow.off.clone()),
                        Transform::from_xyz(0.0, (1.0 - k as f32) * LAMP_GAP, HEAD.z / 2.0)
                            .with_rotation(Quat::from_rotation_x(FRAC_PI_2)),
                        NotShadowCaster,
                    ));
                }
            });
    }
    commands.insert_resource(glow);
}

fn show(
    replay: Res<Replay>,
    found: Res<Found>,
    glow: Res<Glow>,
    mut lamps: Query<(
        &LampOf,
        &mut MeshMaterial3d<StandardMaterial>,
        &mut Transform,
    )>,
) {
    let car = replay.track.at(replay.t);
    for (of, mut material, mut tf) in &mut lamps {
        let l = &found.0[of.0];
        let i = l.states.partition_point(|s| s.0 <= replay.t);
        let lit = l
            .states
            .get(i.saturating_sub(1))
            .is_some_and(|s| s.1 == of.1);
        let want = match (lit, of.1) {
            (false, _) => &glow.off,
            (true, Lamp::Red) => &glow.on[0],
            (true, Lamp::Yellow) => &glow.on[1],
            (true, Lamp::Green) => &glow.on[2],
        };
        if material.0 != *want {
            material.0 = want.clone();
        }
        let far = (l.east - car.east).hypot(l.north - car.north) as f32;
        let grow = if lit {
            (far / GROW_FROM_M).clamp(1.0, GROW_MAX)
        } else {
            1.0
        };
        tf.scale = Vec3::new(grow, 1.0, grow);
    }
}
