//! Road users from the `objects` stage (`tdash objects`: RF-DETR on every
//! camera, tracked), drawn as clean stand-ins: saloons for cars, blocks for
//! trucks and buses, capsules for people and cyclists. `O` toggles.
//!
//! Stand-ins come from fixed pools spawned at start, so playback never
//! spawns or despawns meshes.

use crate::Replay;
use crate::car;
use crate::scene::{world, yaw_of};
use bevy::platform::collections::HashMap;
use bevy::prelude::*;
use std::path::Path;
use tdash_core::objects::{Class, ObjectTrack, STAGE_DIR, TRACKS_FILE, Tracks};
use tdash_core::track::{Pose, angle_diff_deg};

/// Show a track this long before its first and after its last point.
const EDGE_S: f64 = 0.25;
/// Hide a track across gaps longer than this between points.
const GAP_S: f64 = 1.5;
const CARS: usize = 48;
const BIGS: usize = 12;
const SMALLS: usize = 16;

pub struct ObjectsPlugin;

impl Plugin for ObjectsPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, setup)
            .add_systems(Update, (toggle, draw).chain().after(crate::advance_clock));
    }
}

#[derive(Resource)]
pub struct Objects {
    tracks: Vec<ObjectTrack>,
    pub on: bool,
    /// Track id to the pooled entity showing it.
    shown: HashMap<u32, Entity>,
}

impl Objects {
    pub fn load(drive_dir: &Path) -> Objects {
        let path = drive_dir.join(STAGE_DIR).join(TRACKS_FILE);
        let tracks = std::fs::read(&path)
            .ok()
            .and_then(|b| serde_json::from_slice::<Tracks>(&b).ok())
            .map(|t| t.tracks)
            .unwrap_or_default();
        if !tracks.is_empty() {
            eprintln!("objects: {} tracks from {}", tracks.len(), path.display());
        }
        let on = !tracks.is_empty();
        Objects {
            tracks,
            on,
            shown: HashMap::new(),
        }
    }

    pub fn active(&self) -> bool {
        self.on && !self.tracks.is_empty()
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Car,
    Big,
    Small,
}

fn kind_of(c: Class) -> Kind {
    match c {
        Class::Car => Kind::Car,
        Class::Truck | Class::Bus => Kind::Big,
        Class::Person | Class::Bicycle | Class::Motorcycle => Kind::Small,
    }
}

#[derive(Component)]
struct Pooled(Kind);

const STAND_IN: car::Paint = car::Paint {
    color: Color::srgb(0.07, 0.075, 0.085),
    metallic: 0.0,
    clearcoat: 0.15,
};

fn setup(
    mut commands: Commands,
    objects: Res<Objects>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if objects.tracks.is_empty() {
        return;
    }
    for _ in 0..CARS {
        commands
            .spawn((Pooled(Kind::Car), Transform::default(), Visibility::Hidden))
            .with_children(|c| {
                car::spawn(c, &car::SALOON, &STAND_IN, &mut meshes, &mut materials);
            });
    }
    let matte = materials.add(StandardMaterial {
        base_color: Color::srgb(0.16, 0.165, 0.175),
        perceptual_roughness: 0.55,
        ..default()
    });
    // Unit block, scaled per object; its base sits on the ground.
    let block = meshes.add(Cuboid::new(1.0, 1.0, 1.0));
    for _ in 0..BIGS {
        commands
            .spawn((Pooled(Kind::Big), Transform::default(), Visibility::Hidden))
            .with_child((
                Mesh3d(block.clone()),
                MeshMaterial3d(matte.clone()),
                Transform::from_xyz(0.0, 0.5, 0.0),
            ));
    }
    let capsule = meshes.add(Capsule3d::new(0.25, 1.2));
    for _ in 0..SMALLS {
        commands
            .spawn((
                Pooled(Kind::Small),
                Transform::default(),
                Visibility::Hidden,
            ))
            .with_child((
                Mesh3d(capsule.clone()),
                MeshMaterial3d(matte.clone()),
                Transform::from_xyz(0.0, 0.85, 0.0),
            ));
    }
}

fn toggle(keys: Res<ButtonInput<KeyCode>>, mut objects: ResMut<Objects>) {
    if keys.just_pressed(KeyCode::KeyO) && !objects.tracks.is_empty() {
        objects.on = !objects.on;
    }
}

/// Position and heading of `track` at `t`, if it is visible then.
fn sample(track: &ObjectTrack, t: f64) -> Option<Pose> {
    let p = &track.points;
    let (first, last) = (p.first()?, p.last()?);
    if t < first.t_s - EDGE_S || t > last.t_s + EDGE_S {
        return None;
    }
    let i = p.partition_point(|q| q.t_s <= t);
    let pose = |q: &tdash_core::objects::TrackPoint| Pose {
        t_s: t,
        east: q.east,
        north: q.north,
        heading: q.heading,
    };
    match i {
        0 => Some(pose(first)),
        i if i == p.len() => Some(pose(last)),
        i => {
            let (a, b) = (&p[i - 1], &p[i]);
            if b.t_s - a.t_s > GAP_S {
                return None;
            }
            let f = (t - a.t_s) / (b.t_s - a.t_s).max(1e-6);
            let dh = angle_diff_deg(a.heading.to_degrees(), b.heading.to_degrees());
            Some(Pose {
                t_s: t,
                east: a.east + (b.east - a.east) * f,
                north: a.north + (b.north - a.north) * f,
                heading: a.heading + (dh * f).to_radians(),
            })
        }
    }
}

fn draw(
    replay: Res<Replay>,
    mut objects: ResMut<Objects>,
    mut pool: Query<(Entity, &Pooled, &mut Transform, &mut Visibility)>,
) {
    if objects.tracks.is_empty() {
        return;
    }
    let t = replay.t;
    let visible: Vec<(u32, Kind, Class, Pose)> = if objects.on {
        objects
            .tracks
            .iter()
            .filter_map(|tr| sample(tr, t).map(|p| (tr.id, kind_of(tr.class), tr.class, p)))
            .collect()
    } else {
        Vec::new()
    };

    // Free entities whose track is gone; keep the rest on their track.
    let objects = &mut *objects;
    objects
        .shown
        .retain(|id, _| visible.iter().any(|v| v.0 == *id));
    let taken: Vec<Entity> = objects.shown.values().copied().collect();
    let mut free: Vec<(Entity, Kind)> = pool
        .iter()
        .filter(|(e, ..)| !taken.contains(e))
        .map(|(e, k, ..)| (e, k.0))
        .collect();
    for (id, kind, ..) in &visible {
        if objects.shown.contains_key(id) {
            continue;
        }
        if let Some(i) = free.iter().position(|f| f.1 == *kind) {
            objects.shown.insert(*id, free.swap_remove(i).0);
        }
    }
    for (_, _, _, mut vis) in &mut pool {
        *vis = Visibility::Hidden;
    }
    for (id, _, class, pose) in &visible {
        let Some(&e) = objects.shown.get(id) else {
            continue;
        };
        let Ok((_, _, mut tf, mut vis)) = pool.get_mut(e) else {
            continue;
        };
        tf.translation = world(pose);
        tf.rotation = yaw_of(pose);
        tf.scale = match class {
            Class::Truck | Class::Bus => {
                let (l, w, h) = class.size();
                Vec3::new(w, h, l)
            }
            _ => Vec3::ONE,
        };
        *vis = Visibility::Inherited;
    }
}
