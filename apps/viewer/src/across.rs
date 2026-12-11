//! The road across the median, as `tdash across` found it from the cars on
//! it, where the photo road shows none. It comes and goes with that.

use crate::atlas::{ACROSS_FIRST, AtlasRoot, Ground, InOrder};
use bevy::asset::RenderAssetUsages;
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use serde::Deserialize;
use std::path::{Path, PathBuf};

pub const FILE: &str = "stages/across/across.json";
/// Posts to a piece; the next begins with the last one's end.
const PIECE: usize = 40;
/// Height above the land and the coarse ground, metres.
const LIFT_M: f32 = 0.008;
/// Across it: how far over, how solid, and how bright. The wheels polish
/// two lanes dark between paler edges.
const PROFILE: [(f32, f32, f32); 9] = [
    (0.0, 0.0, 1.0),
    (0.07, 1.0, 1.02),
    (0.17, 1.0, 1.06),
    (0.3, 1.0, 0.94),
    (0.5, 1.0, 1.08),
    (0.7, 1.0, 0.94),
    (0.83, 1.0, 1.06),
    (0.93, 1.0, 1.02),
    (1.0, 0.0, 1.0),
];

#[derive(Deserialize)]
struct Across {
    strips: Vec<Vec<Post>>,
}

#[derive(Deserialize)]
struct Post {
    /// East, north.
    near: [f32; 2],
    far: [f32; 2],
    color: [u8; 3],
    here: f32,
}

pub struct AcrossPlugin {
    file: PathBuf,
}

impl AcrossPlugin {
    pub fn new(drive_dir: &Path) -> AcrossPlugin {
        AcrossPlugin {
            file: drive_dir.join(FILE),
        }
    }
}

#[derive(Resource)]
struct Found(Across);

impl Plugin for AcrossPlugin {
    fn build(&self, app: &mut App) {
        let Some(found) = std::fs::read(&self.file)
            .ok()
            .and_then(|b| serde_json::from_slice::<Across>(&b).ok())
        else {
            return;
        };
        app.insert_resource(Found(found))
            .add_systems(Update, setup.run_if(resource_exists::<Found>));
    }
}

/// Once the atlas is there to lay it on.
fn setup(
    mut commands: Commands,
    found: Res<Found>,
    root: Single<Entity, With<AtlasRoot>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<Ground>>,
) {
    let material = materials.add(Ground {
        base: StandardMaterial {
            unlit: true,
            alpha_mode: AlphaMode::Blend,
            depth_bias: ACROSS_FIRST,
            ..default()
        },
        extension: InOrder {},
    });
    for strip in &found.0.strips {
        for from in (0..strip.len().saturating_sub(1)).step_by(PIECE) {
            let posts = &strip[from..(from + PIECE + 1).min(strip.len())];
            if posts.iter().all(|p| p.here < 0.01) {
                continue;
            }
            let at = world(posts[posts.len() / 2].near);
            commands.spawn((
                Mesh3d(meshes.add(mesh(posts, at))),
                MeshMaterial3d(material.clone()),
                Transform::from_translation(at),
                NotShadowCaster,
                NotShadowReceiver,
                ChildOf(*root),
            ));
        }
    }
    commands.remove_resource::<Found>();
}

fn world(p: [f32; 2]) -> Vec3 {
    // World x is east and z is south.
    Vec3::new(p[0], LIFT_M, -p[1])
}

fn mesh(posts: &[Post], from: Vec3) -> Mesh {
    let (mut pos, mut color) = (Vec::new(), Vec::new());
    for p in posts {
        let c = Color::srgb_u8(p.color[0], p.color[1], p.color[2]).to_linear();
        for (over, solid, bright) in PROFILE {
            let at = world(p.near).lerp(world(p.far), over) - from;
            pos.push(at.to_array());
            color.push([
                c.red * bright,
                c.green * bright,
                c.blue * bright,
                solid * p.here,
            ]);
        }
    }
    let wide = PROFILE.len() as u32;
    let mut ix: Vec<u32> = Vec::new();
    for i in 0..(posts.len().max(1) - 1) as u32 {
        for k in 0..wide - 1 {
            // Near the car and behind, further on, the same one further out.
            let (a, b) = (i * wide + k, (i + 1) * wide + k);
            ix.extend([a, b, a + 1, a + 1, b, b + 1]);
        }
    }
    let normals = vec![[0.0, 1.0, 0.0]; pos.len()];
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, pos)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, color)
    .with_inserted_indices(Indices::U32(ix))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_faces_up() {
        // Northbound, the other road to the west.
        let post = |north: f32| Post {
            near: [-10.0, north],
            far: [-20.0, north],
            color: [100, 100, 100],
            here: 1.0,
        };
        let m = mesh(&[post(0.0), post(2.0)], Vec3::ZERO);
        let Some(bevy::mesh::VertexAttributeValues::Float32x3(p)) =
            m.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            panic!("positions");
        };
        let Some(Indices::U32(ix)) = m.indices() else {
            panic!("indices");
        };
        let [a, b, c] = [0, 1, 2].map(|k| Vec3::from_array(p[ix[k] as usize]));
        assert!((b - a).cross(c - a).y > 0.0);
    }
}
