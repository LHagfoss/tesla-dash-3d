//! Vehicles built in code: a lofted body (rounded sections along the length,
//! narrower glasshouse above the beltline), wheels that steer and roll, and
//! lamps driven by telemetry. No third-party models.
//!
//! Car frame: forward is -Z, right is +X, up is +Y, origin on the ground
//! under the middle of the body.

use bevy::asset::RenderAssetUsages;
use bevy::light::NotShadowCaster;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use std::f32::consts::{FRAC_PI_2, TAU};

/// The shape of one kind of vehicle. Profiles are `(s, value)` knots, `s`
/// running from the front tip (0) to the rear tip (1); heights in metres.
pub struct Shape {
    pub length: f32,
    pub wheelbase: f32,
    pub track: f32,
    pub wheel_r: f32,
    pub top: &'static [(f32, f32)],
    pub bottom: &'static [(f32, f32)],
    pub half_w: &'static [(f32, f32)],
    pub belt: &'static [(f32, f32)],
    /// Where the windscreen and rear window are, as `s` ranges.
    pub screens: [(f32, f32); 2],
}

/// A mid-size saloon: 4.72 m long, 1.85 m wide, 1.44 m tall.
pub const SALOON: Shape = Shape {
    length: 4.72,
    wheelbase: 2.875,
    track: 1.58,
    wheel_r: 0.335,
    top: &[
        (0.0, 0.56),
        (0.03, 0.72),
        (0.1, 0.83),
        (0.27, 0.93),
        (0.45, 1.42),
        (0.66, 1.44),
        (0.84, 1.1),
        (0.94, 1.04),
        (1.0, 0.88),
    ],
    bottom: &[(0.0, 0.34), (0.07, 0.19), (0.93, 0.19), (1.0, 0.4)],
    half_w: &[
        (0.0, 0.6),
        (0.04, 0.85),
        (0.13, 0.925),
        (0.86, 0.925),
        (0.97, 0.86),
        (1.0, 0.72),
    ],
    belt: &[(0.0, 0.74), (0.27, 0.93), (0.7, 0.99), (1.0, 0.96)],
    screens: [(0.27, 0.47), (0.64, 0.86)],
};

const STATIONS: usize = 120;
const RING: usize = 96;
/// Superellipse exponent of the cross-section: higher is boxier.
const ROUNDNESS: f32 = 5.0;
/// Glasshouse half-width at the roof, as a share of the body half-width.
const TUMBLEHOME: f32 = 0.7;

fn profile(knots: &[(f32, f32)], s: f32) -> f32 {
    let i = knots.partition_point(|k| k.0 <= s);
    if i == 0 {
        return knots[0].1;
    }
    if i == knots.len() {
        return knots[i - 1].1;
    }
    let (a, b) = (knots[i - 1], knots[i]);
    let t = ((s - a.0) / (b.0 - a.0)).clamp(0.0, 1.0);
    // Smoothstep between knots keeps the surface free of creases.
    let t = t * t * (3.0 - 2.0 * t);
    a.1 + (b.1 - a.1) * t
}

/// Body and glass meshes of `shape`.
pub fn body_meshes(shape: &Shape) -> (Mesh, Mesh) {
    let mut pos = Vec::with_capacity(STATIONS * RING + 2);
    let mut glassy = Vec::with_capacity(STATIONS * RING);
    for i in 0..STATIONS {
        let s = i as f32 / (STATIONS - 1) as f32;
        let z = -shape.length / 2.0 + s * shape.length;
        let (top, bottom) = (profile(shape.top, s), profile(shape.bottom, s));
        let (hw, belt) = (profile(shape.half_w, s), profile(shape.belt, s));
        let screen = shape.screens.iter().any(|&(a, b)| s > a && s < b);
        let cabin = top > belt + 0.12;
        let sill = belt + 0.03;
        let at = |j: usize| {
            let phi = j as f32 / RING as f32 * TAU;
            let se = |v: f32| v.signum() * v.abs().powf(2.0 / ROUNDNESS);
            let (cx, cy) = (se(phi.cos()), se(phi.sin()));
            (cx, cy, (top + bottom) / 2.0 + cy * (top - bottom) / 2.0)
        };
        // The vertex nearest the window sill on each side sits on it, so
        // the glass ends in a line instead of steps.
        let on_sill = [0..RING / 4, RING / 4..RING / 2].map(|side| {
            side.min_by(|&a, &b| {
                let off = |j| (at(j).2 - sill).abs();
                off(a).total_cmp(&off(b))
            })
        });
        for j in 0..RING {
            let (cx, cy, mut y) = at(j);
            if cabin && on_sill.contains(&Some(j)) {
                y = sill;
            }
            let above = ((y - belt) / (top - belt).max(0.05)).clamp(0.0, 1.0);
            let x = hw * cx * (1.0 - (1.0 - TUMBLEHOME) * above);
            pos.push([x, y, z]);
            // Glass: the cabin above the beltline, but a painted roof
            // between the screens.
            let roof = !screen && cy > 0.9 && cx.abs() < 0.8;
            glassy.push(cabin && y >= sill && !roof);
        }
    }
    let mut body_idx = Vec::new();
    let mut glass_idx = Vec::new();
    for i in 0..STATIONS - 1 {
        for j in 0..RING {
            let a = (i * RING + j) as u32;
            let b = (i * RING + (j + 1) % RING) as u32;
            let (c, d) = (a + RING as u32, b + RING as u32);
            let glass = [a, b, c, d].iter().all(|&k| glassy[k as usize]);
            let out = if glass { &mut glass_idx } else { &mut body_idx };
            // Outward-facing winding: the ring runs counter-clockwise seen
            // from behind (+Z), stations run backwards along +Z.
            out.extend_from_slice(&[a, b, c, b, d, c]);
        }
    }
    // Caps at both ends, fanned from the section's centre.
    for (station, flip) in [(0, true), (STATIONS - 1, false)] {
        let ring = station * RING;
        let centre =
            (0..RING).fold(Vec3::ZERO, |acc, j| acc + Vec3::from(pos[ring + j])) / RING as f32;
        let c = pos.len() as u32;
        pos.push(centre.to_array());
        for j in 0..RING {
            let a = (ring + j) as u32;
            let b = (ring + (j + 1) % RING) as u32;
            if flip {
                body_idx.extend_from_slice(&[c, b, a]);
            } else {
                body_idx.extend_from_slice(&[c, a, b]);
            }
        }
    }
    let mesh = |idx: Vec<u32>| {
        Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, pos.clone())
        .with_inserted_indices(Indices::U32(idx))
        .with_computed_smooth_normals()
    };
    (mesh(body_idx), mesh(glass_idx))
}

/// A dark patch the size of the car that fades out around it.
fn contact_shadow(shape: &Shape) -> Mesh {
    let half = Vec2::new(profile(shape.half_w, 0.5), shape.length / 2.0);
    let rings = [(0.9, 0.7), (1.08, 0.6), (1.3, 0.28), (1.75, 0.0)];
    let around = 40;
    let mut pos = vec![[0.0, 0.0, 0.0]];
    let mut colour = vec![[0.0, 0.0, 0.0, 0.65]];
    for (scale, alpha) in rings {
        // The fade is as wide at the sides as at the ends.
        let r = half + Vec2::splat((scale - 1.0) * half.x);
        for k in 0..around {
            let a = k as f32 / around as f32 * TAU;
            let se = |v: f32| v.signum() * v.abs().powf(0.5);
            pos.push([r.x * se(a.cos()), 0.0, r.y * se(a.sin())]);
            colour.push([0.0, 0.0, 0.0, alpha]);
        }
    }
    let mut idx = Vec::new();
    for k in 0..around {
        let n = (k + 1) % around;
        idx.extend([0, 1 + n, 1 + k]);
        for ring in 0..rings.len() as u32 - 1 {
            let (a, b) = (1 + ring * around + k, 1 + ring * around + n);
            idx.extend([a, b, a + around, b, b + around, a + around]);
        }
    }
    let up = vec![[0.0, 1.0, 0.0]; pos.len()];
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, pos)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, up)
    .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, colour)
    .with_inserted_indices(Indices::U32(idx))
}

/// Paint and lamp materials of a car, so systems can change them.
#[derive(Component, Clone)]
pub struct CarLamps {
    pub paint: Handle<StandardMaterial>,
    pub brake: Handle<StandardMaterial>,
    pub blink_left: Handle<StandardMaterial>,
    pub blink_right: Handle<StandardMaterial>,
    pub head: Handle<StandardMaterial>,
}

/// A wheel's steering pivot (front wheels only steer).
#[derive(Component)]
pub struct Steer;

/// A wheel's spinning part.
#[derive(Component)]
pub struct Spin;

pub struct Paint {
    pub color: Color,
    pub metallic: f32,
    /// Lacquer strength; high values mirror the sky and read as light paint.
    pub clearcoat: f32,
}

pub const PEARL: Paint = Paint {
    color: Color::srgb(0.86, 0.87, 0.89),
    metallic: 0.35,
    clearcoat: 1.0,
};

/// The photographed road takes no shadows: a soft dark patch under the car
/// keeps it on the ground.
pub fn spawn_shadow(
    parent: &mut ChildSpawnerCommands,
    shape: &Shape,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) {
    let under = materials.add(StandardMaterial {
        base_color: Color::WHITE,
        unlit: true,
        alpha_mode: AlphaMode::Blend,
        depth_bias: 50.0,
        ..default()
    });
    parent.spawn((
        Mesh3d(meshes.add(contact_shadow(shape))),
        MeshMaterial3d(under),
        crate::layers::Shadow,
        Transform::from_xyz(0.0, 0.06, 0.0),
        NotShadowCaster,
    ));
}

/// Lamps in the place of a downloaded model's own, so ours can light up.
pub fn spawn_tail_lamps(
    parent: &mut ChildSpawnerCommands,
    at: Vec3,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) -> CarLamps {
    let mut lamp = |c: Color| {
        materials.add(StandardMaterial {
            base_color: c,
            perceptual_roughness: 0.2,
            ..default()
        })
    };
    let lamps = CarLamps {
        paint: lamp(PEARL.color),
        brake: lamp(Color::srgb(0.3, 0.015, 0.02)),
        blink_left: lamp(Color::srgb(0.3, 0.16, 0.02)),
        blink_right: lamp(Color::srgb(0.3, 0.16, 0.02)),
        head: lamp(Color::srgb(0.75, 0.78, 0.8)),
    };
    let tail = meshes.add(Cuboid::new(0.3, 0.05, 0.04));
    let blink = meshes.add(Cuboid::new(0.1, 0.05, 0.04));
    for (sx, blinker) in [(-1.0, &lamps.blink_left), (1.0, &lamps.blink_right)] {
        for (mesh, lamp, x) in [(&tail, &lamps.brake, at.x), (&blink, blinker, at.x + 0.2)] {
            parent.spawn((
                Mesh3d(mesh.clone()),
                MeshMaterial3d(lamp.clone()),
                Transform::from_xyz(sx * x, at.y, at.z),
                NotShadowCaster,
            ));
        }
    }
    lamps
}

/// Spawn a car with `shape` as a child of `parent`; returns its lamps.
pub fn spawn(
    parent: &mut ChildSpawnerCommands,
    shape: &Shape,
    paint: &Paint,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) -> CarLamps {
    let (body, glass) = body_meshes(shape);
    let paint = materials.add(StandardMaterial {
        base_color: paint.color,
        metallic: paint.metallic,
        perceptual_roughness: 0.32,
        clearcoat: paint.clearcoat,
        clearcoat_perceptual_roughness: 0.08,
        ..default()
    });
    let glass_mat = materials.add(StandardMaterial {
        base_color: Color::srgb(0.02, 0.025, 0.03),
        perceptual_roughness: 0.06,
        reflectance: 0.6,
        ..default()
    });
    parent.spawn((Mesh3d(meshes.add(body)), MeshMaterial3d(paint.clone())));
    spawn_shadow(parent, shape, meshes, materials);
    parent.spawn((Mesh3d(meshes.add(glass)), MeshMaterial3d(glass_mat)));

    let tyre = materials.add(StandardMaterial {
        base_color: Color::srgb(0.025, 0.025, 0.028),
        perceptual_roughness: 0.85,
        ..default()
    });
    let rim = materials.add(StandardMaterial {
        base_color: Color::srgb(0.55, 0.57, 0.6),
        metallic: 0.9,
        perceptual_roughness: 0.3,
        ..default()
    });
    let arch = materials.add(StandardMaterial {
        base_color: Color::srgb(0.015, 0.015, 0.018),
        perceptual_roughness: 1.0,
        ..default()
    });
    let r = shape.wheel_r;
    let tyre_mesh = meshes.add(Cylinder::new(r, 0.23));
    let rim_mesh = meshes.add(Cylinder::new(r * 0.66, 0.02));
    let arch_mesh = meshes.add(Cylinder::new(r * 1.18, 0.02));
    // Cylinders stand on Y; turn them so their axis is X.
    let side = Quat::from_rotation_z(FRAC_PI_2);
    let half_track = shape.track / 2.0;
    let body_hw = profile(shape.half_w, 0.5);
    for front in [true, false] {
        let z = if front { -1.0 } else { 1.0 } * shape.wheelbase / 2.0 - 0.06;
        for sx in [-1.0f32, 1.0] {
            // The tyre's outer face sits just outside the body.
            let x = sx * (body_hw - 0.1).max(half_track);
            parent.spawn((
                Mesh3d(arch_mesh.clone()),
                MeshMaterial3d(arch.clone()),
                Transform::from_xyz(sx * (body_hw + 0.002), r, z).with_rotation(side),
                NotShadowCaster,
            ));
            let mut pivot = parent.spawn((Transform::from_xyz(x, r, z), Visibility::default()));
            if front {
                pivot.insert(Steer);
            }
            pivot.with_children(|p| {
                p.spawn((Spin, Transform::default(), Visibility::default()))
                    .with_children(|w| {
                        w.spawn((
                            Mesh3d(tyre_mesh.clone()),
                            MeshMaterial3d(tyre.clone()),
                            Transform::from_rotation(side),
                        ));
                        w.spawn((
                            Mesh3d(rim_mesh.clone()),
                            MeshMaterial3d(rim.clone()),
                            Transform::from_xyz(sx * 0.115, 0.0, 0.0).with_rotation(side),
                        ));
                        // A spoke, so the rolling shows.
                        w.spawn((
                            Mesh3d(meshes.add(Cuboid::new(0.025, r * 1.2, 0.07))),
                            MeshMaterial3d(arch.clone()),
                            Transform::from_xyz(sx * 0.128, 0.0, 0.0),
                        ));
                    });
            });
        }
    }

    let lamp = |materials: &mut Assets<StandardMaterial>, c: Color| {
        materials.add(StandardMaterial {
            base_color: c,
            perceptual_roughness: 0.2,
            ..default()
        })
    };
    let lamps = CarLamps {
        paint,
        brake: lamp(materials, Color::srgb(0.3, 0.015, 0.02)),
        blink_left: lamp(materials, Color::srgb(0.3, 0.16, 0.02)),
        blink_right: lamp(materials, Color::srgb(0.3, 0.16, 0.02)),
        head: lamp(materials, Color::srgb(0.75, 0.78, 0.8)),
    };
    let rear = shape.length / 2.0;
    let rear_y = profile(shape.belt, 0.98) - 0.06;
    let tail = meshes.add(Cuboid::new(0.42, 0.07, 0.06));
    let head = meshes.add(Cuboid::new(0.34, 0.06, 0.08));
    let blink = meshes.add(Cuboid::new(0.12, 0.05, 0.06));
    let head_y = profile(shape.top, 0.04) - 0.08;
    for sx in [-1.0f32, 1.0] {
        let blinker = if sx < 0.0 {
            &lamps.blink_left
        } else {
            &lamps.blink_right
        };
        parent.spawn((
            Mesh3d(tail.clone()),
            MeshMaterial3d(lamps.brake.clone()),
            Transform::from_xyz(sx * 0.55, rear_y, rear - 0.05),
            NotShadowCaster,
        ));
        parent.spawn((
            Mesh3d(blink.clone()),
            MeshMaterial3d(blinker.clone()),
            Transform::from_xyz(sx * 0.82, rear_y, rear - 0.12),
            NotShadowCaster,
        ));
        parent.spawn((
            Mesh3d(head.clone()),
            MeshMaterial3d(lamps.head.clone()),
            Transform::from_xyz(sx * 0.6, head_y, -rear + 0.16)
                .with_rotation(Quat::from_rotation_y(sx * 0.25)),
            NotShadowCaster,
        ));
        parent.spawn((
            Mesh3d(blink.clone()),
            MeshMaterial3d(blinker.clone()),
            Transform::from_xyz(sx * 0.8, head_y, -rear + 0.3),
            NotShadowCaster,
        ));
        // Mirror.
        parent.spawn((
            Mesh3d(meshes.add(Cuboid::new(0.2, 0.12, 0.1))),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: Color::srgb(0.03, 0.03, 0.035),
                perceptual_roughness: 0.4,
                ..default()
            })),
            Transform::from_xyz(sx * 1.0, profile(shape.belt, 0.33) + 0.05, -0.78),
        ));
    }
    lamps
}
