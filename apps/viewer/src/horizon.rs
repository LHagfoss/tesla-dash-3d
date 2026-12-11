//! What lies far off (`tdash horizon`): trees, buildings and clouds all
//! round, behind everything else, where there was only flat grey.

use crate::Replay;
use crate::glass::Backdrop;
use crate::scene::{Look, PhotoLand, world};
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
const LAND_ROWS: std::ops::Range<usize> = 2..16;
/// How far round its colour is smoothed, degrees.
const SOFT_DEG: f32 = 8.0;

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
    /// Elevation of the pictures' top and bottom rows (radians), how far the
    /// second has come in, and whether it is laid on the ground.
    #[uniform(0)]
    span: Vec4,
    /// Where the two were taken, on the ground (x, z, x, z).
    #[uniform(5)]
    from: Vec4,
    /// The colour of the ground close by (linear).
    #[uniform(6)]
    land: Vec4,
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
    /// When each was taken, and what it shows, once loaded.
    list: Vec<(f64, Option<Seen>)>,
    decoded: Mutex<Receiver<(usize, Image, Vec3)>>,
}

#[derive(Component)]
struct Dome;

#[derive(Clone)]
struct Seen {
    picture: Handle<Image>,
    /// The land's colour along the horizon (linear).
    land: Vec3,
    /// Where it was taken.
    from: Vec3,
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
    let mut rgba: Vec<u8> = buf[..info.buffer_size()]
        .as_chunks::<3>()
        .0
        .iter()
        .flat_map(|p| [p[0], p[1], p[2], 255])
        .collect();
    let (w, h) = (info.width as usize, info.height as usize);
    let at = (horizon * h as f32) as usize;
    let rows = LAND_ROWS.start + at..(LAND_ROWS.end + at).min(h);
    let columns: Vec<Vec3> = (0..w)
        .map(|x| {
            let sum: Vec3 = rows
                .clone()
                .map(|y| {
                    let p = &rgba[(y * w + x) * 4..][..3];
                    let c = Color::srgb_u8(p[0], p[1], p[2]).to_linear();
                    Vec3::new(c.red, c.green, c.blue)
                })
                .sum();
            sum / rows.len().max(1) as f32
        })
        .collect();
    let land = columns.iter().sum::<Vec3>() / w.max(1) as f32;
    // The last row, never seen, carries the land's colour all round for the
    // ground to take.
    let reach = (SOFT_DEG / 360.0 * w as f32) as usize;
    for (x, c) in soft(&columns, reach).iter().enumerate() {
        let [r, g, b, _] = Color::linear_rgb(c.x, c.y, c.z).to_srgba().to_u8_array();
        rgba[((h - 1) * w + x) * 4..][..3].copy_from_slice(&[r, g, b]);
    }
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

/// Smoothed all the way round, over so many either way.
fn soft(ring: &[Vec3], reach: usize) -> Vec<Vec3> {
    let n = ring.len();
    let wide = 2 * reach + 1;
    let mut sum: Vec3 = (0..wide).map(|k| ring[(k + n - reach % n) % n]).sum();
    (0..n)
        .map(|x| {
            let here = sum / wide as f32;
            sum += ring[(x + reach + 1) % n] - ring[(x + n - reach % n) % n];
            here
        })
        .collect()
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
    mut dome: Query<&mut Transform, With<Dome>>,
    hung: Query<&MeshMaterial3d<Far>>,
    ground: Query<(Entity, &PhotoLand), Without<MeshMaterial3d<Far>>>,
) {
    let new: Vec<(usize, Image, Vec3)> = match pics.decoded.lock() {
        Ok(d) => d.try_iter().collect(),
        Err(_) => return,
    };
    for (i, image, land) in new {
        let from = world(&replay.track.at(pics.list[i].0));
        let picture = images.add(image);
        pics.list[i].1 = Some(Seen {
            picture,
            land,
            from,
        });
    }
    let Some((here, ahead, mix)) = around(&pics.list, replay.t) else {
        return;
    };
    // The land far off fades into what stands at its end, not into the sky.
    let land = here.land.lerp(ahead.land, mix);
    for mut fog in &mut fogs {
        fog.color = Color::linear_rgb(land.x, land.y, land.z);
    }
    let far = Far {
        span: pics.span.with_z(mix),
        from: Vec4::new(here.from.x, here.from.z, ahead.from.x, ahead.from.z),
        land: Vec4::ZERO,
        here: here.picture,
        ahead: ahead.picture,
    };
    let at = cam.translation();
    match dome.single_mut() {
        Ok(mut place) => place.translation = at,
        Err(_) => {
            commands.spawn((
                Dome,
                Mesh3d(meshes.add(Cuboid::from_length(2.0 * FAR_M))),
                MeshMaterial3d(materials.add(far.clone())),
                Transform::from_translation(at),
                NoFrustumCulling,
                NotShadowCaster,
                NotShadowReceiver,
            ));
        }
    }
    for (id, land) in &ground {
        let c = land.0.to_linear();
        let laid = Far {
            span: far.span.with_w(1.0),
            land: Vec4::new(c.red, c.green, c.blue, 1.0),
            ..far.clone()
        };
        commands
            .entity(id)
            .remove::<MeshMaterial3d<StandardMaterial>>()
            .insert(MeshMaterial3d(materials.add(laid)));
    }
    for material in &hung {
        let Some(was) = materials.get(&material.0) else {
            continue;
        };
        let now = Far {
            span: far.span.with_w(was.span.w),
            land: was.land,
            ..far.clone()
        };
        let same = was.span == now.span && was.here == now.here && was.ahead == now.ahead;
        if !same && let Some(mut m) = materials.get_mut(&material.0) {
            *m = now;
        }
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
    fn colours_are_smoothed_all_round() {
        let mut ring = vec![Vec3::ZERO; 10];
        ring[0] = Vec3::ONE;
        let got: Vec<f32> = soft(&ring, 1).iter().map(|c| c.x * 3.0).collect();
        for (x, v) in got.iter().enumerate() {
            let want = if [9, 0, 1].contains(&x) { 1.0 } else { 0.0 };
            assert!((v - want).abs() < 1e-4, "{got:?}");
        }
    }

    #[test]
    fn the_pictures_around_a_moment() {
        let list = [(0.0, Some('a')), (10.0, None), (20.0, Some('c'))];
        assert_eq!(around(&list, 5.0), Some(('a', 'c', 0.25)));
        assert_eq!(around(&list, -1.0), Some(('a', 'a', 0.0)));
        assert_eq!(around(&list, 30.0), Some(('c', 'c', 0.0)));
        assert_eq!(around::<char>(&[(0.0, None)], 0.0), None);
    }
}
