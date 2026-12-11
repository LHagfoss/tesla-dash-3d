//! The photographic road atlas from all six cameras (`tdash ground`), laid
//! on the ground as 25.6 m tiles streamed in around the car.
//!
//! Under it lies a coarse one that reaches further and has no holes.
//! Tiles are decoded on a worker thread with their mipmaps (averaged by
//! alpha, so the edge of what was seen does not darken far away) and drawn
//! unlit: the photograph already holds the light. `G` cycles the atlas, the
//! live front camera and the plain painted road.

use crate::Replay;
use crate::scene::world;
use bevy::asset::RenderAssetUsages;
use bevy::image::{ImageAddressMode, ImageSampler, ImageSamplerDescriptor};
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::mesh::MeshVertexBufferLayoutRef;
use bevy::pbr::{
    ExtendedMaterial, MaterialExtension, MaterialExtensionKey, MaterialExtensionPipeline,
};
use bevy::platform::collections::{HashMap, HashSet};
use bevy::prelude::*;
use bevy::render::render_resource::{
    AsBindGroup, Extent3d, RenderPipelineDescriptor, SpecializedMeshPipelineError,
    TextureDimension, TextureFormat,
};
use std::fs::File;
use std::io::BufReader;
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};

const STAGE_DIR: &str = "stages/ground";
const MANIFEST_FILE: &str = "ground.json";
/// Tiles whose centre is this close to the car are loaded, and dropped
/// past the second distance, metres.
const LOAD_M: f32 = 220.0;
const DROP_M: f32 = 280.0;
/// Threads decoding tiles, and decodes asked for at once.
const DECODERS: usize = 4;
const IN_FLIGHT: usize = 16;
/// Height above the road surface, metres; the coarse ground under it.
const LIFT_M: f32 = 0.015;
const WIDE_LIFT_M: f32 = 0.004;
/// The ground is drawn before the splats, which leave no depth behind: a
/// tile drawn after them paints over every bush with ground behind it.
/// Larger than any distance in the scene. Only for the order ([`InOrder`]).
const FIRST: f32 = -5000.0;
const WIDE_FIRST: f32 = -8000.0;
/// The road across the median ([`crate::across`]) goes between the two.
pub const ACROSS_FIRST: f32 = -6500.0;

/// A tile: east, north, and whether it is of the coarse ground.
type Key = (i32, i32, bool);

/// Whether the drive has an atlas and whether it is shown.
#[derive(Resource)]
pub struct RoadAtlas {
    pub present: bool,
    pub on: bool,
}

pub struct AtlasPlugin {
    found: Option<Found>,
}

#[derive(Clone)]
struct Found {
    dir: PathBuf,
    tile_m: f32,
    tiles: Vec<Key>,
}

impl AtlasPlugin {
    pub fn new(drive_dir: &Path) -> AtlasPlugin {
        AtlasPlugin {
            found: find(&drive_dir.join(STAGE_DIR)),
        }
    }
}

fn find(dir: &Path) -> Option<Found> {
    let bytes = std::fs::read(dir.join(MANIFEST_FILE)).ok()?;
    let doc: serde_json::Value = serde_json::from_slice(&bytes).ok()?;
    let tile_m = doc["tile_m"].as_f64()? as f32;
    let list = |name: &str, wide: bool| -> Vec<Key> {
        doc[name]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|t| Some((t[0].as_i64()? as i32, t[1].as_i64()? as i32, wide)))
            .collect()
    };
    let tiles = [list("tiles", false), list("wide", true)].concat();
    Some(Found {
        dir: dir.to_path_buf(),
        tile_m,
        tiles,
    })
}

/// A decoded tile: its key, size and every mip level, largest first.
type Decoded = (Key, u32, Vec<u8>, u32);

#[derive(Resource)]
struct Streamer {
    found: Found,
    to_worker: Sender<Key>,
    from_worker: Mutex<Receiver<Decoded>>,
    pending: HashSet<Key>,
    shown: HashMap<Key, Entity>,
    mesh: Handle<Mesh>,
    root: Entity,
}

#[derive(Component)]
pub struct AtlasRoot;

/// Takes the depth bias back out of the drawing, leaving only its part in
/// the order. How much a unit of it is depends on the card: on NVIDIA a
/// tile reaching the camera sank a metre, under the painted ground.
#[derive(Asset, AsBindGroup, TypePath, Clone, Default)]
pub struct InOrder {}

impl MaterialExtension for InOrder {
    fn specialize(
        _: &MaterialExtensionPipeline,
        descriptor: &mut RenderPipelineDescriptor,
        _: &MeshVertexBufferLayoutRef,
        _: MaterialExtensionKey<Self>,
    ) -> Result<(), SpecializedMeshPipelineError> {
        if let Some(d) = &mut descriptor.depth_stencil {
            d.bias = default();
        }
        Ok(())
    }
}

pub type Ground = ExtendedMaterial<StandardMaterial, InOrder>;

impl Plugin for AtlasPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(RoadAtlas {
            present: self.found.is_some(),
            on: self.found.is_some(),
        });
        let Some(found) = self.found.clone() else {
            return;
        };
        info!(
            "road atlas: {} tiles of {} m in {}",
            found.tiles.len(),
            found.tile_m,
            found.dir.display()
        );
        app.add_plugins(MaterialPlugin::<Ground>::default())
            .insert_resource(Pending(Some(found)))
            .add_systems(Startup, setup)
            .add_systems(Update, (stream, show).after(crate::advance_clock));
    }
}

#[derive(Resource)]
struct Pending(Option<Found>);

fn setup(mut commands: Commands, mut pending: ResMut<Pending>, mut meshes: ResMut<Assets<Mesh>>) {
    let Some(found) = pending.0.take() else {
        return;
    };
    let (to_worker, jobs) = channel::<Key>();
    let (done, from_worker) = channel::<Decoded>();
    let dir = found.dir.clone();
    let jobs = Arc::new(Mutex::new(jobs));
    for _ in 0..DECODERS {
        let (jobs, done, dir) = (jobs.clone(), done.clone(), dir.clone());
        std::thread::Builder::new()
            .name("road-atlas".into())
            .spawn(move || {
                loop {
                    let Some(key) = jobs.lock().ok().and_then(|j| j.recv().ok()) else {
                        break;
                    };
                    let path = dir
                        .join(if key.2 { "wide" } else { "tiles" })
                        .join(format!("{}_{}.png", key.0, key.1));
                    match decode(&path) {
                        Ok((size, data, levels)) => {
                            if done.send((key, size, data, levels)).is_err() {
                                break;
                            }
                        }
                        Err(e) => warn!("road atlas: {}: {e}", path.display()),
                    }
                }
            })
            .expect("spawning an atlas loader");
    }
    let mesh = meshes.add(tile_mesh(found.tile_m));
    let root = commands
        .spawn((
            AtlasRoot,
            Transform::default(),
            Visibility::default(),
            Name::new("road atlas"),
        ))
        .id();
    commands.insert_resource(Streamer {
        found,
        to_worker,
        from_worker: Mutex::new(from_worker),
        pending: HashSet::default(),
        shown: HashMap::default(),
        mesh,
        root,
    });
}

/// A flat tile centred on its origin; UV (0, 0) at the north-west corner,
/// as `tdash ground` writes its rows (north first) and columns (west first).
fn tile_mesh(size: f32) -> Mesh {
    let mut mesh = Plane3d::default().mesh().size(size, size).build();
    let uv: Vec<[f32; 2]> = match mesh.attribute(Mesh::ATTRIBUTE_POSITION) {
        Some(bevy::mesh::VertexAttributeValues::Float32x3(p)) => p
            .iter()
            .map(|p| [p[0] / size + 0.5, p[2] / size + 0.5])
            .collect(),
        _ => Vec::new(),
    };
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uv);
    mesh
}

fn centre(key: Key, tile_m: f32) -> Vec3 {
    // World x is east and z is south.
    Vec3::new(
        (key.0 as f32 + 0.5) * tile_m,
        0.0,
        -(key.1 as f32 + 0.5) * tile_m,
    )
}

/// Ask for the tiles near the car, take the decoded ones, drop far ones.
fn stream(
    mut commands: Commands,
    replay: Res<Replay>,
    atlas: Res<RoadAtlas>,
    mut s: ResMut<Streamer>,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<Ground>>,
) {
    if !atlas.on {
        return;
    }
    let s = &mut *s;
    let car = world(&replay.track.at(replay.t));
    let tile_m = s.found.tile_m;
    let far: Vec<Key> = s
        .shown
        .keys()
        .filter(|&&k| centre(k, tile_m).distance(car) > DROP_M)
        .copied()
        .collect();
    for k in far {
        if let Some(e) = s.shown.remove(&k) {
            commands.entity(e).despawn();
        }
    }
    // Nearest first.
    let mut want: Vec<(f32, Key)> = s
        .found
        .tiles
        .iter()
        .map(|&k| (centre(k, tile_m).distance(car), k))
        .filter(|&(d, k)| d < LOAD_M && !s.shown.contains_key(&k) && !s.pending.contains(&k))
        .collect();
    want.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (_, k) in want {
        if s.pending.len() >= IN_FLIGHT {
            break;
        }
        if s.to_worker.send(k).is_ok() {
            s.pending.insert(k);
        }
    }
    let decoded: Vec<Decoded> = match s.from_worker.lock() {
        Ok(rx) => rx.try_iter().collect(),
        Err(_) => Vec::new(),
    };
    for (key, size, data, levels) in decoded {
        s.pending.remove(&key);
        if centre(key, tile_m).distance(car) > DROP_M || s.shown.contains_key(&key) {
            continue;
        }
        let image = images.add(tile_image(size, data, levels));
        let material = materials.add(Ground {
            base: StandardMaterial {
                base_color_texture: Some(image),
                unlit: true,
                alpha_mode: AlphaMode::Blend,
                depth_bias: if key.2 { WIDE_FIRST } else { FIRST },
                ..default()
            },
            extension: InOrder {},
        });
        let c = centre(key, tile_m);
        let e = commands
            .spawn((
                Mesh3d(s.mesh.clone()),
                MeshMaterial3d(material),
                Transform::from_xyz(c.x, if key.2 { WIDE_LIFT_M } else { LIFT_M }, c.z),
                NotShadowCaster,
                NotShadowReceiver,
                ChildOf(s.root),
            ))
            .id();
        s.shown.insert(key, e);
    }
}

fn show(atlas: Res<RoadAtlas>, mut root: Single<&mut Visibility, With<AtlasRoot>>) {
    let want = if atlas.on {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    };
    if **root != want {
        **root = want;
    }
}

pub fn tile_image(size: u32, data: Vec<u8>, levels: u32) -> Image {
    let mut img = Image::new_uninit(
        Extent3d {
            width: size,
            height: size,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.data = Some(data);
    img.texture_descriptor.mip_level_count = levels;
    let mut sampler = ImageSamplerDescriptor::linear();
    sampler.set_address_mode(ImageAddressMode::ClampToEdge);
    sampler.set_anisotropic_filter(16);
    img.sampler = ImageSampler::Descriptor(sampler);
    img
}

/// A square RGBA PNG and its mip chain, each level averaged by alpha.
fn decode(path: &Path) -> anyhow::Result<(u32, Vec<u8>, u32)> {
    let (size, buf) = read_tile(path)?;
    Ok(with_mips(buf, size))
}

/// The side and the pixels of a square RGBA PNG.
pub fn read_tile(path: &Path) -> anyhow::Result<(u32, Vec<u8>)> {
    read_png(BufReader::new(File::open(path)?))
}

/// [`read_tile`] from any reader.
pub fn read_png(r: impl std::io::BufRead + std::io::Seek) -> anyhow::Result<(u32, Vec<u8>)> {
    let mut reader = png::Decoder::new(r).read_info()?;
    let mut buf = vec![0; reader.output_buffer_size().unwrap_or(0)];
    let info = reader.next_frame(&mut buf)?;
    buf.truncate(info.buffer_size());
    let size = info.width;
    if info.color_type != png::ColorType::Rgba || info.height != size || !size.is_power_of_two() {
        anyhow::bail!("not a square RGBA tile with a power-of-two side");
    }
    Ok((size, buf))
}

/// `level0` followed by every smaller level down to 1x1.
pub fn with_mips(level0: Vec<u8>, size: u32) -> (u32, Vec<u8>, u32) {
    let mut out = level0;
    let mut start = 0usize;
    let mut s = size as usize;
    let mut levels = 1;
    while s > 1 {
        let h = s / 2;
        let mut next = vec![0u8; h * h * 4];
        for y in 0..h {
            for x in 0..h {
                let mut acc = [0u32; 4];
                for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                    let i = start + ((2 * y + dy) * s + 2 * x + dx) * 4;
                    let a = u32::from(out[i + 3]);
                    for k in 0..3 {
                        acc[k] += u32::from(out[i + k]) * (a + 1);
                    }
                    acc[3] += a;
                }
                let wsum = acc[3] + 4;
                let o = (y * h + x) * 4;
                for k in 0..3 {
                    next[o + k] = (acc[k] / wsum) as u8;
                }
                next[o + 3] = (acc[3] / 4) as u8;
            }
        }
        start = out.len();
        out.extend_from_slice(&next);
        s = h;
        levels += 1;
    }
    (size, out, levels)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mips_weigh_by_alpha() {
        // A 2x2: one opaque red texel, three transparent black ones.
        let level0 = vec![
            255, 0, 0, 255, 0, 0, 0, 0, //
            0, 0, 0, 0, 0, 0, 0, 0,
        ];
        let (_, data, levels) = with_mips(level0, 2);
        assert_eq!(levels, 2);
        let top = &data[16..20];
        assert!(top[0] > 250, "{top:?}");
        assert_eq!(top[3], 63);
    }

    #[test]
    fn tile_uv_starts_north_west() {
        let mesh = tile_mesh(10.0);
        let Some(bevy::mesh::VertexAttributeValues::Float32x3(p)) =
            mesh.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            panic!("positions");
        };
        let Some(bevy::mesh::VertexAttributeValues::Float32x2(uv)) =
            mesh.attribute(Mesh::ATTRIBUTE_UV_0)
        else {
            panic!("uvs");
        };
        for (p, uv) in p.iter().zip(uv) {
            // West (x low) is u 0; north (z low, as z is south) is v 0.
            assert_eq!(uv[0] == 0.0, p[0] < 0.0);
            assert_eq!(uv[1] == 0.0, p[2] < 0.0);
        }
    }
}
