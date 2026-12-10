//! Trees and bushes along the road (`tdash plants`): a trunk and a crown
//! for each tree, a low mound for each bush, in the colour the cameras saw
//! them. `T` toggles.

use bevy::prelude::*;
use std::path::Path;

const STAGE_FILE: &str = "stages/plants/plants.json";
/// Colours are rounded to this step (0-255) so plants share materials and
/// draw in batches.
const COLOUR_STEP: f32 = 12.0;

#[derive(Clone, Copy, Debug)]
struct Plant {
    tree: bool,
    east: f32,
    north: f32,
    height: f32,
    radius: f32,
    colour: [u8; 3],
}

pub struct PlantsPlugin {
    plants: Vec<Plant>,
}

impl PlantsPlugin {
    pub fn new(drive_dir: &Path) -> PlantsPlugin {
        PlantsPlugin {
            plants: load(&drive_dir.join(STAGE_FILE)),
        }
    }
}

fn load(path: &Path) -> Vec<Plant> {
    let Ok(bytes) = std::fs::read(path) else {
        return Vec::new();
    };
    let Ok(serde_json::Value::Array(list)) = serde_json::from_slice(&bytes) else {
        return Vec::new();
    };
    list.iter()
        .filter_map(|p| {
            let c = p["colour"].as_array()?;
            let ch = |i: usize| c.get(i).and_then(|v| v.as_u64()).map(|v| v.min(255) as u8);
            Some(Plant {
                tree: p["kind"].as_str()? == "tree",
                east: p["east"].as_f64()? as f32,
                north: p["north"].as_f64()? as f32,
                height: p["height"].as_f64()? as f32,
                radius: p["radius"].as_f64()? as f32,
                colour: [ch(0)?, ch(1)?, ch(2)?],
            })
        })
        .collect()
}

#[derive(Resource)]
struct Plants(Vec<Plant>);

#[derive(Component)]
struct PlantsRoot;

impl Plugin for PlantsPlugin {
    fn build(&self, app: &mut App) {
        if self.plants.is_empty() {
            return;
        }
        info!("plants: {} trees and bushes", self.plants.len());
        app.insert_resource(Plants(self.plants.clone()))
            .add_systems(Startup, spawn)
            .add_systems(Update, toggle);
    }
}

fn spawn(
    mut commands: Commands,
    plants: Res<Plants>,
    real: Res<crate::real::Real>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    // Unit shapes, scaled per plant.
    let trunk = meshes.add(Cylinder::new(0.5, 1.0).mesh().resolution(8));
    let crown = meshes.add(Sphere::new(1.0).mesh().ico(2).expect("small ico sphere"));
    let bark = materials.add(StandardMaterial {
        base_color: Color::srgb(0.30, 0.24, 0.18),
        perceptual_roughness: 0.95,
        ..default()
    });
    let mut leaves: std::collections::HashMap<[u8; 3], Handle<StandardMaterial>> =
        std::collections::HashMap::new();
    let root = commands
        .spawn((
            PlantsRoot,
            Transform::default(),
            Visibility::default(),
            Name::new("plants"),
        ))
        .id();
    for p in &plants.0 {
        if real.covers(p.east.into(), p.north.into()) {
            continue;
        }
        let key = p
            .colour
            .map(|c| ((f32::from(c) / COLOUR_STEP).round() * COLOUR_STEP).min(255.0) as u8);
        let leaf = leaves
            .entry(key)
            .or_insert_with(|| {
                // The camera colour is lit already; a little darker and more
                // saturated reads as foliage under the scene's own light.
                let c = key.map(|v| f32::from(v) / 255.0);
                let mean = (c[0] + c[1] + c[2]) / 3.0;
                let c = c.map(|v| ((v - mean) * 1.3 + mean) * 0.8);
                materials.add(StandardMaterial {
                    base_color: Color::srgb(c[0], c[1], c[2]),
                    perceptual_roughness: 0.9,
                    ..default()
                })
            })
            .clone();
        let at = Vec3::new(p.east, 0.0, -p.north);
        // A small turn and lean per plant from its position, so rows of
        // them do not look stamped.
        let jitter = ((p.east * 12.9898 + p.north * 78.233).sin() * 43758.547).fract();
        let turn = Quat::from_rotation_y(jitter * std::f32::consts::TAU);
        let h = p.height.max(0.6);
        if p.tree {
            // Roadside trees here are mostly tall and thin (pines, palms):
            // a long trunk and a crown over the top half, no wider than a
            // fifth of the height.
            let trunk_h = h * 0.55;
            let trunk_r = (0.08 + 0.015 * h).min(0.35);
            commands.spawn((
                Mesh3d(trunk.clone()),
                MeshMaterial3d(bark.clone()),
                Transform::from_translation(at + Vec3::Y * trunk_h / 2.0).with_scale(Vec3::new(
                    trunk_r * 2.0,
                    trunk_h,
                    trunk_r * 2.0,
                )),
                ChildOf(root),
            ));
            // The crown: a tall ellipsoid over the trunk's top, with a
            // second smaller one for a less regular outline.
            let crown_h = h * 0.55;
            let r = p.radius.min(0.2 * h + 0.4);
            commands.spawn((
                Mesh3d(crown.clone()),
                MeshMaterial3d(leaf.clone()),
                Transform::from_translation(at + Vec3::Y * (h - crown_h / 2.0))
                    .with_rotation(turn)
                    .with_scale(Vec3::new(r, crown_h / 2.0, r * (0.85 + 0.3 * jitter))),
                ChildOf(root),
            ));
            let side = turn * Vec3::X * r * 0.45;
            commands.spawn((
                Mesh3d(crown.clone()),
                MeshMaterial3d(leaf.clone()),
                Transform::from_translation(at + side + Vec3::Y * (h - crown_h * 0.65))
                    .with_scale(Vec3::new(r * 0.7, crown_h * 0.33, r * 0.7)),
                ChildOf(root),
            ));
        } else {
            commands.spawn((
                Mesh3d(crown.clone()),
                MeshMaterial3d(leaf),
                Transform::from_translation(at + Vec3::Y * h * 0.4)
                    .with_rotation(turn)
                    .with_scale(Vec3::new(
                        p.radius,
                        h * 0.6,
                        p.radius * (0.8 + 0.4 * jitter),
                    )),
                ChildOf(root),
            ));
        }
    }
    info!("plants: {} leaf colours", leaves.len());
}

fn toggle(keys: Res<ButtonInput<KeyCode>>, mut root: Single<&mut Visibility, With<PlantsRoot>>) {
    if keys.just_pressed(KeyCode::KeyT) {
        **root = match **root {
            Visibility::Hidden => Visibility::Inherited,
            _ => Visibility::Hidden,
        };
    }
}
