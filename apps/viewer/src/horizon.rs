//! What lies far off (`tdash horizon`): trees, buildings and clouds all
//! round, behind everything else, where there was only flat grey.

use crate::Replay;
use crate::glass::Backdrop;
use crate::scene::Look;
use bevy::asset::{RenderAssetUsages, embedded_asset};
use bevy::camera::visibility::NoFrustumCulling;
use bevy::image::{ImageAddressMode, ImageSampler, ImageSamplerDescriptor};
use bevy::light::{NotShadowCaster, NotShadowReceiver};
use bevy::mesh::MeshVertexBufferLayoutRef;
use bevy::pbr::{MaterialPipeline, MaterialPipelineKey};
use bevy::prelude::*;
use bevy::render::render_resource::{
    AsBindGroup, Extent3d, RenderPipelineDescriptor, SpecializedMeshPipelineError,
    TextureDimension, TextureFormat,
};
use bevy::shader::ShaderRef;
use serde::Deserialize;
use std::fs::File;
use std::io::BufReader;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::sync::mpsc::{Receiver, channel};

const DIR: &str = "stages/horizon";
/// Half a side of the box it is hung on, past the edge of the land, metres.
const FAR_M: f32 = 20_000.0;
/// Rows of a picture, below its horizon, that show the land far off.
const LAND_ROWS: std::ops::Range<usize> = 2..12;

#[derive(Deserialize)]
struct Manifest {
    top_deg: f32,
    bottom_deg: f32,
    pictures: Vec<Picture>,
}

#[derive(Deserialize)]
struct Picture {
    t_s: f64,
    file: String,
}

pub struct HorizonPlugin {
    dir: PathBuf,
}

impl HorizonPlugin {
    pub fn new(drive_dir: &Path) -> HorizonPlugin {
        HorizonPlugin {
            dir: drive_dir.join(DIR),
        }
    }
}

#[derive(AsBindGroup, Asset, TypePath, Clone)]
struct Far {
    #[uniform(0)]
    span: Vec4,
    #[texture(1)]
    #[sampler(2)]
    here: Handle<Image>,
    #[texture(3)]
    #[sampler(4)]
    ahead: Handle<Image>,
}

impl Material for Far {
    fn fragment_shader() -> ShaderRef {
        "embedded://tdash_viewer/horizon.wesl".into()
    }

    fn enable_shadows() -> bool {
        false
    }

    /// Seen from within.
    fn specialize(
        _: &MaterialPipeline,
        descriptor: &mut RenderPipelineDescriptor,
        _: &MeshVertexBufferLayoutRef,
        _: MaterialPipelineKey<Self>,
    ) -> Result<(), SpecializedMeshPipelineError> {
        descriptor.primitive.cull_mode = None;
        Ok(())
    }
}

#[derive(Resource)]
struct Pictures {
    span: Vec4,
    /// When each was taken, and it, once loaded, with the land's colour.
    list: Vec<(f64, Option<(Handle<Image>, Vec3)>)>,
    decoded: Mutex<Receiver<(usize, Image, Vec3)>>,
    dome: Option<Entity>,
}

impl Plugin for HorizonPlugin {
    fn build(&self, app: &mut App) {
        let Some(found) = std::fs::read(self.dir.join("horizon.json"))
            .ok()
            .and_then(|b| serde_json::from_slice::<Manifest>(&b).ok())
        else {
            return;
        };
        // Photographs of a grey day: no use by night or in the sun.
        let overcast = app
            .world()
            .get_resource::<Look>()
            .is_some_and(|l| l.overcast);
        if !overcast || found.pictures.is_empty() {
            return;
        }
        info!("horizon: {} pictures", found.pictures.len());
        let now = app.world().get_resource::<Replay>().map_or(0.0, |r| r.t);
        let (send, decoded) = channel();
        let dir = self.dir.clone();
        // Where the horizon is in a picture, as a share of its height.
        let bottom = found.top_deg / (found.top_deg - found.bottom_deg);
        // Those around the start first.
        let mut order: Vec<(usize, f64, String)> = found
            .pictures
            .iter()
            .enumerate()
            .map(|(i, p)| (i, (p.t_s - now).abs(), p.file.clone()))
            .collect();
        order.sort_by(|a, b| a.1.total_cmp(&b.1));
        std::thread::Builder::new()
            .name("horizon".into())
            .spawn(move || {
                for (i, _, file) in order {
                    let path = dir.join(file);
                    match read(&path, bottom) {
                        Ok((image, land)) => {
                            if send.send((i, image, land)).is_err() {
                                break;
                            }
                        }
                        Err(e) => warn!("horizon: {}: {e}", path.display()),
                    }
                }
            })
            .expect("spawning the horizon loader");
        embedded_asset!(app, "horizon.wesl");
        app.add_plugins(MaterialPlugin::<Far>::default())
            .insert_resource(Pictures {
                span: Vec4::new(
                    found.top_deg.to_radians(),
                    found.bottom_deg.to_radians(),
                    0.0,
                    0.0,
                ),
                list: found.pictures.iter().map(|p| (p.t_s, None)).collect(),
                decoded: Mutex::new(decoded),
                dome: None,
            })
            .add_systems(Update, show.after(crate::advance_clock));
    }
}

/// A picture, and the colour (linear) of the land along its horizon.
fn read(path: &Path, horizon: f32) -> anyhow::Result<(Image, Vec3)> {
    let mut reader = png::Decoder::new(BufReader::new(File::open(path)?)).read_info()?;
    let mut buf = vec![0; reader.output_buffer_size().unwrap_or(0)];
    let info = reader.next_frame(&mut buf)?;
    anyhow::ensure!(info.color_type == png::ColorType::Rgb, "not an RGB picture");
    let rgba: Vec<u8> = buf[..info.buffer_size()]
        .as_chunks::<3>()
        .0
        .iter()
        .flat_map(|p| [p[0], p[1], p[2], 255])
        .collect();
    let row = info.width as usize * 4;
    let at = (horizon * info.height as f32) as usize;
    let rows = LAND_ROWS.start + at..(LAND_ROWS.end + at).min(info.height as usize);
    let land = &rgba[rows.start * row..rows.end * row];
    let sum: Vec3 = land
        .as_chunks::<4>()
        .0
        .iter()
        .map(|p| {
            let c = Color::srgb_u8(p[0], p[1], p[2]).to_linear();
            Vec3::new(c.red, c.green, c.blue)
        })
        .sum();
    let land = sum / (land.len() / 4).max(1) as f32;
    let mut image = Image::new(
        Extent3d {
            width: info.width,
            height: info.height,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        rgba,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    let mut sampler = ImageSamplerDescriptor::linear();
    sampler.address_mode_u = ImageAddressMode::Repeat;
    image.sampler = ImageSampler::Descriptor(sampler);
    Ok((image, land))
}

fn show(
    mut commands: Commands,
    replay: Res<Replay>,
    mut pics: ResMut<Pictures>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<Far>>,
    cam: Single<&GlobalTransform, (With<Camera3d>, Without<Backdrop>)>,
    mut fogs: Query<&mut DistanceFog>,
    mut domes: Query<(&mut Transform, &MeshMaterial3d<Far>)>,
) {
    let new: Vec<(usize, Image, Vec3)> = match pics.decoded.lock() {
        Ok(d) => d.try_iter().collect(),
        Err(_) => return,
    };
    for (i, image, land) in new {
        pics.list[i].1 = Some((images.add(image), land));
    }
    let Some(((here, near), (ahead, next), mix)) = around(&pics.list, replay.t) else {
        return;
    };
    // The land far off fades into what stands at its end, not into the sky.
    let land = near.lerp(next, mix);
    for mut fog in &mut fogs {
        fog.color = Color::linear_rgb(land.x, land.y, land.z);
    }
    let far = Far {
        span: pics.span.with_z(mix),
        here,
        ahead,
    };
    let at = cam.translation();
    let Some(dome) = pics.dome else {
        let id = commands
            .spawn((
                Mesh3d(meshes.add(Cuboid::from_length(2.0 * FAR_M))),
                MeshMaterial3d(materials.add(far)),
                Transform::from_translation(at),
                NoFrustumCulling,
                NotShadowCaster,
                NotShadowReceiver,
            ))
            .id();
        pics.dome = Some(id);
        return;
    };
    let Ok((mut place, material)) = domes.get_mut(dome) else {
        return;
    };
    place.translation = at;
    let same = materials
        .get(&material.0)
        .is_some_and(|m| m.span == far.span && m.here == far.here && m.ahead == far.ahead);
    if !same && let Some(mut m) = materials.get_mut(&material.0) {
        *m = far;
    }
}

/// The loaded pictures before and after a moment, and how far it is from
/// the one to the other.
fn around<T: Clone>(list: &[(f64, Option<T>)], t: f64) -> Option<(T, T, f32)> {
    let there = || {
        list.iter()
            .filter_map(|(at, p)| p.as_ref().map(|p| (*at, p)))
    };
    let before = there().rfind(|(at, _)| *at <= t);
    let after = there().find(|(at, _)| *at > t);
    match (before, after) {
        (Some((a, p)), Some((b, q))) => {
            Some((p.clone(), q.clone(), ((t - a) / (b - a).max(1e-6)) as f32))
        }
        (Some((_, p)), None) | (None, Some((_, p))) => Some((p.clone(), p.clone(), 0.0)),
        (None, None) => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_pictures_around_a_moment() {
        let list = [(0.0, Some('a')), (10.0, None), (20.0, Some('c'))];
        assert_eq!(around(&list, 5.0), Some(('a', 'c', 0.25)));
        assert_eq!(around(&list, -1.0), Some(('a', 'a', 0.0)));
        assert_eq!(around(&list, 30.0), Some(('c', 'c', 0.0)));
        assert_eq!(around::<char>(&[(0.0, None)], 0.0), None);
    }
}
