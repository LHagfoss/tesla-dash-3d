//! What stands along the road (barriers, low walls), as `tdash ground`
//! painted it: upright pictures on its line. They come and go with the
//! photo road.

use crate::atlas::{AtlasRoot, read_tile, tile_image, with_mips};
use bevy::asset::RenderAssetUsages;
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use serde::Deserialize;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::sync::mpsc::{Receiver, channel};

const DIR: &str = "stages/ground";
/// Pictures are this many columns wide, with a post at every one in this
/// many, the first at the left edge.
const COLS: f32 = 256.0;
const POST: f32 = 16.0;
/// How thick a wall is, metres.
const THICK_M: f32 = 0.25;

#[derive(Deserialize)]
struct Manifest {
    #[serde(default)]
    walls: Vec<Wall>,
}

#[derive(Deserialize)]
struct Wall {
    /// East, north, how high.
    posts: Vec<[f32; 3]>,
    left: bool,
}

pub struct WallsPlugin {
    dir: PathBuf,
}

impl WallsPlugin {
    pub fn new(drive_dir: &Path) -> WallsPlugin {
        WallsPlugin {
            dir: drive_dir.join(DIR),
        }
    }
}

#[derive(Resource)]
struct Decoded(Mutex<Receiver<(Mesh, Image)>>);

impl Plugin for WallsPlugin {
    fn build(&self, app: &mut App) {
        let walls = std::fs::read(self.dir.join("ground.json"))
            .ok()
            .and_then(|b| serde_json::from_slice::<Manifest>(&b).ok())
            .map_or(Vec::new(), |m| m.walls);
        if walls.is_empty() {
            return;
        }
        info!("walls: {} stretches", walls.len());
        let (send, decoded) = channel();
        let dir = self.dir.join("walls");
        std::thread::Builder::new()
            .name("walls".into())
            .spawn(move || {
                for (i, wall) in walls.iter().enumerate() {
                    let path = dir.join(format!("{i}.png"));
                    match read_tile(&path) {
                        Ok((size, rgba)) => {
                            let (size, data, levels) = with_mips(rgba, size);
                            let image = tile_image(size, data, levels);
                            if send.send((mesh(wall), image)).is_err() {
                                break;
                            }
                        }
                        Err(e) => warn!("walls: {}: {e}", path.display()),
                    }
                }
            })
            .expect("spawning the wall loader");
        app.insert_resource(Decoded(Mutex::new(decoded)))
            .add_systems(Update, show);
    }
}

fn show(
    mut commands: Commands,
    decoded: Res<Decoded>,
    root: Single<Entity, With<AtlasRoot>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let Ok(decoded) = decoded.0.lock() else {
        return;
    };
    for (mesh, image) in decoded.try_iter() {
        let material = materials.add(StandardMaterial {
            base_color_texture: Some(images.add(image)),
            unlit: true,
            cull_mode: None,
            ..default()
        });
        commands.spawn((
            Mesh3d(meshes.add(mesh)),
            MeshMaterial3d(material),
            NotShadowCaster,
            NotShadowReceiver,
            ChildOf(*root),
        ));
    }
}

/// The face towards the road, the top, and the back, along the posts.
fn mesh(wall: &Wall) -> Mesh {
    let at: Vec<Vec2> = wall.posts.iter().map(|p| Vec2::new(p[0], p[1])).collect();
    let mut pos = Vec::new();
    let mut uv = Vec::new();
    for (i, (p, post)) in at.iter().zip(&wall.posts).enumerate() {
        let run = (at[(i + 1).min(at.len() - 1)] - at[i.saturating_sub(1)]).normalize_or_zero();
        // Away from the road.
        let out = if wall.left { run.perp() } else { -run.perp() } * THICK_M;
        let u = i as f32 * POST / COLS;
        let up = post[2];
        for (o, h, v) in [
            (Vec2::ZERO, 0.0, 0.995),
            (Vec2::ZERO, up, 0.005),
            (out, up, 0.03),
            (out, 0.0, 0.995),
        ] {
            // World x is east and z is south.
            pos.push([p.x + o.x, h, -(p.y + o.y)]);
            uv.push([u, v]);
        }
    }
    let mut ix: Vec<u32> = Vec::new();
    for i in 0..(at.len().max(1) - 1) as u32 {
        for k in 0..3 {
            let (a, b) = (i * 4 + k, i * 4 + k + 4);
            ix.extend([a, a + 1, b, b, a + 1, b + 1]);
        }
    }
    let normals = vec![[0.0, 1.0, 0.0]; pos.len()];
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, pos)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, normals)
    .with_inserted_attribute(Mesh::ATTRIBUTE_UV_0, uv)
    .with_inserted_indices(Indices::U32(ix))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_wall_is_thick_away_from_the_road() {
        // Running north, to the left of the road: it goes on to the west.
        let wall = Wall {
            posts: vec![[0.0, 0.0, 1.0], [0.0, 1.6, 1.0]],
            left: true,
        };
        let mesh = mesh(&wall);
        let Some(bevy::mesh::VertexAttributeValues::Float32x3(p)) =
            mesh.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            panic!("positions");
        };
        assert_eq!(p.len(), 8);
        assert!((p[2][0] + THICK_M).abs() < 1e-6 && p[2][1] == 1.0);
        assert!((p[4][2] + 1.6).abs() < 1e-6);
    }
}
