//! Downloaded vehicle models (`data/models/cars/*.glb`, not in git; see
//! `THIRD_PARTY.md`). They are baked beforehand by `scripts/bake-car.py`
//! into one mesh in the car frame with a primitive per material, so only
//! that much of the format is read here. Without the files the viewer
//! falls back to the vehicles built in code.

use crate::atlas;
use anyhow::{Context, Result, anyhow};
use bevy::asset::RenderAssetUsages;
use bevy::image::{ImageAddressMode, ImageSampler, ImageSamplerDescriptor};
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::{
    Assets, ChildSpawnerCommands, Color, Handle, Image, Mesh, Mesh3d, MeshMaterial3d,
    StandardMaterial, default, warn,
};
use serde_json::Value;
use std::path::Path;

const DIR: &str = "data/models/cars";

pub struct Model {
    /// Nose to tail, metres.
    pub length: f32,
    pub width: f32,
    parts: Vec<Part>,
}

struct Part {
    mesh: Handle<Mesh>,
    material: Handle<StandardMaterial>,
    /// Bodywork, painted per vehicle.
    body: bool,
}

/// The models named, or `None` unless all of them are there.
pub fn load(
    names: &[&str],
    meshes: &mut Assets<Mesh>,
    images: &mut Assets<Image>,
    materials: &mut Assets<StandardMaterial>,
) -> Option<Vec<Model>> {
    names
        .iter()
        .map(|n| {
            let path = Path::new(DIR).join(format!("{n}.glb"));
            let bytes = std::fs::read(&path).ok()?;
            match read(&bytes, meshes, images, materials) {
                Ok(m) => Some(m),
                Err(e) => {
                    warn!("{}: {e:#}", path.display());
                    None
                }
            }
        })
        .collect()
}

impl Model {
    /// Adds the model's parts under `parent`; its bodywork takes `paint`.
    pub fn spawn(&self, parent: &mut ChildSpawnerCommands, paint: &Handle<StandardMaterial>) {
        for p in &self.parts {
            let material = if p.body { paint } else { &p.material };
            parent.spawn((Mesh3d(p.mesh.clone()), MeshMaterial3d(material.clone())));
        }
    }
}

fn read(
    bytes: &[u8],
    meshes: &mut Assets<Mesh>,
    images: &mut Assets<Image>,
    materials: &mut Assets<StandardMaterial>,
) -> Result<Model> {
    let word = |at: usize| -> Result<usize> {
        let b = bytes.get(at..at + 4).context("cut short")?;
        Ok(u32::from_le_bytes(b.try_into()?) as usize)
    };
    let n = word(12)?;
    let doc: Value = serde_json::from_slice(bytes.get(20..20 + n).context("cut short")?)?;
    let bin = bytes.get(28 + n..).context("cut short")?;
    let view = |i: &Value| -> Result<&[u8]> {
        let v = &doc["bufferViews"][index(i)?];
        let at = v["byteOffset"].as_u64().unwrap_or(0) as usize;
        let len = index(&v["byteLength"])?;
        bin.get(at..at + len).context("a view outside the file")
    };
    let accessor = |i: &Value| view(&doc["accessors"][index(i)?]["bufferView"]);
    let floats = |i: &Value| -> Result<Vec<f32>> {
        Ok(accessor(i)?
            .chunks_exact(4)
            .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
            .collect())
    };

    let mut textures = Vec::new();
    for t in doc["textures"].as_array().unwrap_or(&Vec::new()) {
        let png = view(&doc["images"][index(&t["source"])?]["bufferView"])?;
        let (size, rgba) = atlas::read_png(std::io::Cursor::new(png))?;
        let (size, data, levels) = atlas::with_mips(rgba, size);
        let mut image = atlas::tile_image(size, data, levels);
        let mut sampler = ImageSamplerDescriptor::linear();
        sampler.set_address_mode(ImageAddressMode::Repeat);
        sampler.set_anisotropic_filter(8);
        image.sampler = ImageSampler::Descriptor(sampler);
        textures.push(images.add(image));
    }

    let mut parts = Vec::new();
    let (mut front, mut back, mut side) = (f32::MAX, f32::MIN, 0.0f32);
    for p in doc["meshes"][0]["primitives"]
        .as_array()
        .ok_or_else(|| anyhow!("no mesh"))?
    {
        let positions = floats(&p["attributes"]["POSITION"])?;
        for p in positions.chunks_exact(3) {
            front = front.min(p[2]);
            back = back.max(p[2]);
            side = side.max(p[0].abs());
        }
        let m = &doc["materials"][index(&p["material"])?];
        let name = m["name"].as_str().unwrap_or("").to_lowercase();
        let pbr = &m["pbrMetallicRoughness"];
        let texture = pbr["baseColorTexture"]["index"]
            .as_u64()
            .and_then(|i| textures.get(i as usize).cloned());
        let clear = m["alphaMode"] == "BLEND";
        if clear && texture.is_some() {
            // Glass over the lamps.
            continue;
        }
        let factor: Vec<f32> = pbr["baseColorFactor"]
            .as_array()
            .map(|a| a.iter().map(|v| v.as_f64().unwrap_or(1.0) as f32).collect())
            .unwrap_or_else(|| vec![1.0; 4]);
        // The textures are drawn bright; wheels come out white.
        let dim = if texture.is_some() { 0.55 } else { 1.0 };
        let shiny = ["chrome", "metall", "rim"].iter().any(|s| name.contains(s));
        let material = StandardMaterial {
            base_color: if clear {
                // Windows: dark, as nothing is inside.
                Color::srgb(0.03, 0.035, 0.04)
            } else {
                Color::linear_rgb(factor[0] * dim, factor[1] * dim, factor[2] * dim)
            },
            base_color_texture: texture,
            perceptual_roughness: if clear {
                0.08
            } else if shiny {
                0.3
            } else {
                0.65
            },
            double_sided: true,
            cull_mode: None,
            ..default()
        };
        let mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, triples(&positions))
        .with_inserted_attribute(
            Mesh::ATTRIBUTE_NORMAL,
            triples(&floats(&p["attributes"]["NORMAL"])?),
        )
        .with_inserted_attribute(
            Mesh::ATTRIBUTE_UV_0,
            floats(&p["attributes"]["TEXCOORD_0"])?
                .chunks_exact(2)
                .map(|c| [c[0], c[1]])
                .collect::<Vec<_>>(),
        )
        .with_inserted_indices(Indices::U32(
            accessor(&p["indices"])?
                .chunks_exact(4)
                .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
                .collect(),
        ));
        parts.push(Part {
            mesh: meshes.add(mesh),
            material: materials.add(material),
            body: name.ends_with("body"),
        });
    }
    Ok(Model {
        length: back - front,
        width: 2.0 * side,
        parts,
    })
}

fn index(v: &Value) -> Result<usize> {
    Ok(v.as_u64().ok_or_else(|| anyhow!("a missing number"))? as usize)
}

fn triples(v: &[f32]) -> Vec<[f32; 3]> {
    v.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect()
}
