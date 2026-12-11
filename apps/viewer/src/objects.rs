//! Road users from the `objects` stage (`tdash objects`: RF-DETR on every
//! camera, tracked), drawn as clean stand-ins: saloons for cars, blocks for
//! trucks and buses, capsules for people and cyclists, and simple street
//! furniture (traffic lights on poles or mast arms, stop signs, hydrants).
//! `O` toggles.
//!
//! Stand-ins come from fixed pools spawned at start, so playback never
//! spawns or despawns meshes.

use crate::Replay;
use crate::car;
use crate::models;
use crate::scene::{world, yaw_of};
use bevy::platform::collections::HashMap;
use bevy::prelude::*;
use std::f32::consts::FRAC_PI_2;
use std::path::Path;
use tdash_core::objects::{Class, ObjectTrack, STAGE_DIR, TRACKS_FILE, TrackPoint, Tracks};
use tdash_core::track::{Pose, angle_diff_deg};

/// Show a track this long before its first and after its last point,
/// coasting at its speed there.
const EDGE_S: f64 = 0.2;
/// Ease a stand-in in or out over this duration at track ends and gaps.
const FADE_S: f64 = 0.2;
/// Speed at a track's end is taken over this long, seconds.
const COAST_FIT_S: f64 = 0.5;
/// Hide a track across gaps longer than this between points.
const GAP_S: f64 = 1.3;
/// Nominal dimensions of `car::SALOON` (length, width, height) in metres.
const SALOON_SIZE: (f32, f32, f32) = (4.72, 1.85, 1.44);
/// Nominal height of the `Small` stand-in capsule (`Capsule3d::new(0.25, 1.2)`).
const CAPSULE_HEIGHT: f32 = 1.7;
const CARS: usize = 48;
const BIGS: usize = 12;
const SMALLS: usize = 16;
const LIGHTS: usize = 24;
const SIGNS: usize = 8;
const HYDRANTS: usize = 8;
/// Furniture stays on screen this long after it was last seen (it is
/// usually passed, or overhead and out of view, not gone).
const PROP_LINGER_S: f64 = 8.0;
/// A light closer than this to our path hangs over the road, from a mast
/// arm reaching out from a pole beside it, metres.
const OVER_ROAD_M: f32 = 6.5;
/// Two cars whose middles are closer than this along and across the road
/// are one car followed twice, metres.
const DOUBLE_M: (f64, f64) = (3.8, 1.6);
/// What is left of a track cut short is drawn from this many points.
const MIN_POINTS: usize = 5;

pub struct ObjectsPlugin;

impl Plugin for ObjectsPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, setup)
            .add_systems(Update, (toggle, draw).chain().after(crate::advance_clock));
    }
}

/// The downloaded models (see [`models`]) and how many of each stand by.
const MODELS: [(&str, usize); 6] = [
    ("sedan", 28),
    ("coupe", 12),
    ("suv", 28),
    ("pickup", 14),
    ("van", 12),
    ("box", 10),
];

/// A vehicle too tall for an SUV is a pickup, or a van if it is taller than
/// this, metres.
const PICKUP_MAX_M: f32 = 2.2;

/// Which of [`MODELS`] a vehicle is drawn as, by its class and height:
/// between a saloon's and an SUV's, some of each.
fn model_for(t: &ObjectTrack) -> Option<usize> {
    let h = t.size_or_default().2;
    Some(match t.class {
        Class::Car if h < 1.47 || (h < 1.56 && t.id % 2 == 0) => usize::from(t.id % 10 == 0),
        Class::Car if h < 1.85 => 2,
        Class::Car if h < PICKUP_MAX_M => 3,
        Class::Car => 4,
        Class::Truck if h < 2.6 => 4,
        Class::Truck | Class::Bus => 5,
        _ => return None,
    })
}

#[derive(Resource)]
pub struct Objects {
    /// Lengths of the downloaded models, when they are there.
    models: Vec<f32>,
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
            models: Vec::new(),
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
pub enum Kind {
    /// One of [`MODELS`].
    Model(usize),
    Car,
    Big,
    Small,
    Light,
    Sign,
    Hydrant,
}

fn kind_of(c: Class) -> Kind {
    match c {
        Class::Car => Kind::Car,
        Class::Truck | Class::Bus => Kind::Big,
        Class::Person | Class::Bicycle | Class::Motorcycle => Kind::Small,
        Class::TrafficLight => Kind::Light,
        Class::StopSign => Kind::Sign,
        Class::FireHydrant => Kind::Hydrant,
    }
}

#[derive(Component)]
pub struct Pooled(Kind);

/// The parts of a pooled light or sign moved per object: the pole, the arm
/// out to the light, and the light or plate itself.
#[derive(Component)]
struct Parts {
    pole: Entity,
    arm: Entity,
    head: Entity,
}

/// Where a light or sign's parts go, in the pooled entity's frame (origin
/// at the foot of the pole, -Z along the road, +X to the right).
struct Layout {
    pole_h: f32,
    /// From the pole to the head, sideways, metres.
    reach: f32,
    head_h: f32,
}

/// The material that shows a stand-in's own colour.
#[derive(Component)]
struct Bodywork(Handle<StandardMaterial>);

/// Bodywork of vehicles whose colour is not known.
const PLAIN: Color = Color::srgb(0.32, 0.33, 0.35);

const STAND_IN: car::Paint = car::Paint {
    color: PLAIN,
    metallic: 0.0,
    clearcoat: 0.0,
};

fn setup(
    mut commands: Commands,
    mut objects: ResMut<Objects>,
    mut images: ResMut<Assets<Image>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if objects.tracks.is_empty() {
        return;
    }
    let names = MODELS.map(|m| m.0);
    let found = models::load(&names, &mut meshes, &mut images, &mut materials).unwrap_or_default();
    for (i, model) in found.iter().enumerate() {
        for _ in 0..MODELS[i].1 {
            let paint = materials.add(StandardMaterial {
                base_color: PLAIN,
                // No clear coat: under the sky's light it lays a pale
                // grey over any colour, black cars included.
                perceptual_roughness: 0.3,
                double_sided: true,
                cull_mode: None,
                ..default()
            });
            commands
                .spawn((
                    Pooled(Kind::Model(i)),
                    Bodywork(paint.clone()),
                    Transform::default(),
                    Visibility::Hidden,
                ))
                .with_children(|c| {
                    model.spawn(c, &paint);
                    c.spawn((
                        Transform::from_scale(Vec3::new(
                            model.width / SALOON_SIZE.1,
                            1.0,
                            model.length / SALOON_SIZE.0,
                        )),
                        Visibility::Inherited,
                    ))
                    .with_children(|c| {
                        car::spawn_shadow(c, &car::SALOON, &mut meshes, &mut materials);
                    });
                });
        }
    }
    objects.models = found.iter().map(|m| m.length).collect();
    for _ in 0..CARS {
        let mut paint = None;
        let mut car = commands.spawn((Pooled(Kind::Car), Transform::default(), Visibility::Hidden));
        car.with_children(|c| {
            let lamps = car::spawn(c, &car::SALOON, &STAND_IN, &mut meshes, &mut materials);
            paint = Some(lamps.paint);
        });
        if let Some(p) = paint {
            car.insert(Bodywork(p));
        }
    }
    let matte = materials.add(StandardMaterial {
        base_color: Color::srgb(0.16, 0.165, 0.175),
        perceptual_roughness: 0.55,
        ..default()
    });
    let screen = materials.add(StandardMaterial {
        base_color: Color::srgb(0.02, 0.025, 0.03),
        perceptual_roughness: 0.1,
        ..default()
    });
    // Unit block, scaled per object; its base sits on the ground.
    let block = meshes.add(Cuboid::new(1.0, 1.0, 1.0));
    for _ in 0..BIGS {
        let paint = materials.add(StandardMaterial {
            base_color: PLAIN,
            perceptual_roughness: 0.5,
            ..default()
        });
        // A box body, a lower cab in front of it, and the dark gap with
        // the wheels underneath, as shares of the length, width, height.
        commands
            .spawn((
                Pooled(Kind::Big),
                Bodywork(paint.clone()),
                Transform::default(),
                Visibility::Hidden,
            ))
            .with_children(|b| {
                for (mat, at, size) in [
                    (
                        &paint,
                        Vec3::new(0.0, 0.58, 0.12),
                        Vec3::new(1.0, 0.84, 0.76),
                    ),
                    (
                        &paint,
                        Vec3::new(0.0, 0.42, -0.38),
                        Vec3::new(0.9, 0.5, 0.24),
                    ),
                    (
                        &screen,
                        Vec3::new(0.0, 0.6, -0.4),
                        Vec3::new(0.86, 0.22, 0.17),
                    ),
                    (&matte, Vec3::new(0.0, 0.1, 0.0), Vec3::new(0.82, 0.2, 0.9)),
                ] {
                    b.spawn((
                        Mesh3d(block.clone()),
                        MeshMaterial3d(mat.clone()),
                        Transform::from_translation(at).with_scale(size),
                    ));
                }
            });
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

    // Street furniture: unit parts, placed and stretched per object.
    let metal = materials.add(StandardMaterial {
        base_color: Color::srgb(0.22, 0.225, 0.23),
        perceptual_roughness: 0.45,
        metallic: 0.6,
        ..default()
    });
    let housing = materials.add(StandardMaterial {
        base_color: Color::srgb(0.05, 0.05, 0.055),
        perceptual_roughness: 0.6,
        ..default()
    });
    let lamp = |m: &mut Assets<StandardMaterial>, c: Color| {
        m.add(StandardMaterial {
            base_color: c,
            emissive: LinearRgba::from(c) * 0.6,
            ..default()
        })
    };
    let lamps = [
        lamp(&mut materials, Color::srgb(0.55, 0.08, 0.06)),
        lamp(&mut materials, Color::srgb(0.55, 0.38, 0.05)),
        lamp(&mut materials, Color::srgb(0.06, 0.45, 0.2)),
    ];
    let red = materials.add(StandardMaterial {
        base_color: Color::srgb(0.62, 0.06, 0.06),
        perceptual_roughness: 0.4,
        ..default()
    });
    let rod = meshes.add(Cylinder::new(0.08, 1.0));
    let beam = meshes.add(Cuboid::new(1.0, 0.12, 0.12));
    let box_ = meshes.add(Cuboid::new(0.36, 1.0, 0.28));
    let lens = meshes.add(Sphere::new(0.1));
    let plate = meshes.add(Cylinder::new(0.4, 0.04).mesh().resolution(8));
    let hydrant = meshes.add(Capsule3d::new(0.16, 0.45));
    for kind in [Kind::Light, Kind::Sign] {
        let n = if kind == Kind::Light { LIGHTS } else { SIGNS };
        for _ in 0..n {
            let pole = commands
                .spawn((Mesh3d(rod.clone()), MeshMaterial3d(metal.clone())))
                .id();
            let arm = commands
                .spawn((Mesh3d(beam.clone()), MeshMaterial3d(metal.clone())))
                .id();
            let head = if kind == Kind::Light {
                commands
                    .spawn((Mesh3d(box_.clone()), MeshMaterial3d(housing.clone())))
                    .with_children(|h| {
                        for (k, m) in lamps.iter().enumerate() {
                            h.spawn((
                                Mesh3d(lens.clone()),
                                MeshMaterial3d(m.clone()),
                                Transform::from_xyz(0.0, 0.3 - 0.3 * k as f32, 0.12),
                            ));
                        }
                    })
                    .id()
            } else {
                // The octagon faces back down the road, at oncoming traffic.
                commands
                    .spawn((
                        Mesh3d(plate.clone()),
                        MeshMaterial3d(red.clone()),
                        Transform::from_rotation(Quat::from_rotation_x(FRAC_PI_2)),
                    ))
                    .id()
            };
            commands
                .spawn((
                    Pooled(kind),
                    Parts { pole, arm, head },
                    Transform::default(),
                    Visibility::Hidden,
                ))
                .add_children(&[pole, arm, head]);
        }
    }
    for _ in 0..HYDRANTS {
        commands
            .spawn((
                Pooled(Kind::Hydrant),
                Transform::default(),
                Visibility::Hidden,
            ))
            .with_child((
                Mesh3d(hydrant.clone()),
                MeshMaterial3d(red.clone()),
                Transform::from_xyz(0.0, 0.38, 0.0),
            ));
    }
}

/// Where the parts of a light or sign go. `right` is how far right of our
/// path the head was seen, metres.
fn layout(class: Class, elev: f32, right: f32) -> Layout {
    let (_, _, h) = class.size();
    if class == Class::TrafficLight && right.abs() < OVER_ROAD_M {
        // Over the road: a mast arm from a pole at the roadside.
        let side = if right >= 0.0 { 1.0 } else { -1.0 };
        let pole_x = side * OVER_ROAD_M.max(right.abs() + 1.0);
        Layout {
            pole_h: elev + h / 2.0 + 0.3,
            reach: right - pole_x,
            head_h: elev,
        }
    } else {
        Layout {
            pole_h: (elev - h / 2.0).max(0.5),
            reach: 0.0,
            head_h: elev,
        }
    }
}

impl Objects {
    /// Leaves out the lights, signs and parked cars the splats show.
    pub fn drop_props(&mut self, real: &crate::real::Real, path: &tdash_core::track::Track) {
        self.tracks.retain(|t| {
            !((t.class.is_prop() || t.parked_aside(path))
                && t.points.iter().any(|p| real.covers(p.east, p.north)))
        });
    }

    /// Cuts a vehicle's track short where it stands inside another one or
    /// inside our own car: the same car followed twice. The one followed
    /// longer stays.
    pub fn drop_doubles(&mut self, ours: &tdash_core::track::Track) {
        let vehicle = |t: &ObjectTrack| matches!(t.class, Class::Car | Class::Truck | Class::Bus);
        self.tracks
            .sort_by_key(|t| std::cmp::Reverse(t.points.len()));
        for i in 0..self.tracks.len() {
            let (kept, rest) = self.tracks.split_at_mut(i);
            let t = &mut rest[0];
            if !vehicle(t) {
                continue;
            }
            t.points.retain(|p| {
                let me = ours.at(p.t_s);
                !inside(p, me.east, me.north, me.heading)
                    && !kept.iter().filter(|k| vehicle(k)).any(|k| {
                        sample(k, p.t_s).is_some_and(|(q, _)| inside(p, q.east, q.north, q.heading))
                    })
            });
        }
        self.tracks.retain(|t| t.points.len() >= MIN_POINTS);
    }
}

/// Whether a car's middle is inside another one's body, or nearly.
fn inside(p: &TrackPoint, east: f64, north: f64, heading: f64) -> bool {
    let (de, dn) = (p.east - east, p.north - north);
    let (sin, cos) = heading.sin_cos();
    let (along, across) = (de * sin + dn * cos, de * cos - dn * sin);
    along.abs() < DOUBLE_M.0 && across.abs() < DOUBLE_M.1
}

fn toggle(keys: Res<ButtonInput<KeyCode>>, mut objects: ResMut<Objects>) {
    if keys.just_pressed(KeyCode::KeyO) && !objects.tracks.is_empty() {
        objects.on = !objects.on;
    }
}

/// Position, heading and smoothstep fade `(0..=1)` of `track` at `t`, if
/// visible. Tracks split into continuous segments across gaps > `GAP_S`,
/// easing in over `FADE_S` at each segment's start and out at its end.
fn sample(track: &ObjectTrack, t: f64) -> Option<(Pose, f32)> {
    let p = &track.points;
    let (first, last) = (p.first()?, p.last()?);
    if track.class.is_prop() {
        // Fixed in place: seen once, kept until well past.
        let (t0, t1) = (first.t_s - EDGE_S, last.t_s + PROP_LINGER_S);
        let u = ((t - t0).min(t1 - t) / FADE_S).clamp(0.0, 1.0) as f32;
        if u <= 1e-4 {
            return None;
        }
        let q = &p[p.len() / 2];
        let pose = Pose {
            t_s: t,
            east: q.east,
            north: q.north,
            heading: q.heading,
        };
        return Some((pose, u * u * (3.0 - 2.0 * u)));
    }
    if t < first.t_s - EDGE_S || t > last.t_s + EDGE_S {
        return None;
    }
    let i = p.partition_point(|q| q.t_s <= t);
    // Before a segment starts or after it ends: where it was heading, at
    // its speed there, so a car drives in and out instead of stalling.
    let coast = |k: usize, other: usize| {
        let (q, r) = (&p[k], &p[other]);
        let dt = r.t_s - q.t_s;
        let (ve, vn) = if dt.abs() > 1e-3 {
            ((r.east - q.east) / dt, (r.north - q.north) / dt)
        } else {
            (0.0, 0.0)
        };
        Pose {
            t_s: t,
            east: q.east + ve * (t - q.t_s),
            north: q.north + vn * (t - q.t_s),
            heading: q.heading,
        }
    };
    // The point about `COAST_FIT_S` into a segment from `k`, towards `to`.
    let inward = |k: usize, to: usize| {
        let mut j = k;
        while j != to && (p[j].t_s - p[k].t_s).abs() < COAST_FIT_S {
            j = if to > k { j + 1 } else { j - 1 };
        }
        j
    };
    let (lo, hi, pose) = match i {
        0 => {
            let end = segment_end(p, 0);
            (0, end, coast(0, inward(0, end)))
        }
        i if i == p.len() => {
            let start = segment_start(p, p.len() - 1);
            (
                start,
                p.len() - 1,
                coast(p.len() - 1, inward(p.len() - 1, start)),
            )
        }
        i => {
            let (a, b) = (&p[i - 1], &p[i]);
            if b.t_s - a.t_s > GAP_S {
                if t <= a.t_s + EDGE_S {
                    let start = segment_start(p, i - 1);
                    (start, i - 1, coast(i - 1, inward(i - 1, start)))
                } else if t >= b.t_s - EDGE_S {
                    let end = segment_end(p, i);
                    (i, end, coast(i, inward(i, end)))
                } else {
                    return None;
                }
            } else {
                let f = (t - a.t_s) / (b.t_s - a.t_s).max(1e-6);
                let dh = angle_diff_deg(a.heading.to_degrees(), b.heading.to_degrees());
                let pose = Pose {
                    t_s: t,
                    east: a.east + (b.east - a.east) * f,
                    north: a.north + (b.north - a.north) * f,
                    heading: a.heading + (dh * f).to_radians(),
                };
                (segment_start(p, i - 1), segment_end(p, i), pose)
            }
        }
    };
    let t_in = (t - (p[lo].t_s - EDGE_S)) / FADE_S;
    let t_out = ((p[hi].t_s + EDGE_S) - t) / FADE_S;
    let u = t_in.min(t_out).clamp(0.0, 1.0) as f32;
    if u <= 1e-4 {
        return None;
    }
    let ease = u * u * (3.0 - 2.0 * u);
    Some((pose, ease))
}

fn segment_start(p: &[tdash_core::objects::TrackPoint], mut idx: usize) -> usize {
    while idx > 0 && p[idx].t_s - p[idx - 1].t_s <= GAP_S {
        idx -= 1;
    }
    idx
}

fn segment_end(p: &[tdash_core::objects::TrackPoint], mut idx: usize) -> usize {
    while idx + 1 < p.len() && p[idx + 1].t_s - p[idx].t_s <= GAP_S {
        idx += 1;
    }
    idx
}

fn stand_in_scale(class: Class, size: (f32, f32, f32), ease: f32) -> Vec3 {
    let (l, w, h) = size;
    let base = match class {
        Class::Car => Vec3::new(w / SALOON_SIZE.1, h / SALOON_SIZE.2, l / SALOON_SIZE.0),
        Class::Truck | Class::Bus => Vec3::new(w, h, l),
        Class::Person | Class::Bicycle | Class::Motorcycle => Vec3::splat(h / CAPSULE_HEIGHT),
        Class::TrafficLight | Class::StopSign | Class::FireHydrant => Vec3::ONE,
    };
    base * ease
}

fn draw(
    replay: Res<Replay>,
    mut objects: ResMut<Objects>,
    mut pool: Query<(Entity, &Pooled, &mut Transform, &mut Visibility)>,
    props: Query<&Parts>,
    eye: Query<&GlobalTransform, With<Camera3d>>,
    mut part_tf: Query<&mut Transform, Without<Pooled>>,
    bodies: Query<&Bodywork>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if objects.tracks.is_empty() {
        return;
    }
    let t = replay.t;
    type Shown = (u32, Kind, Class, (f32, f32, f32), Pose, f32, Option<f32>);
    let visible: Vec<Shown> = if objects.on {
        objects
            .tracks
            .iter()
            .filter_map(|tr| {
                sample(tr, t).map(|(p, ease)| {
                    (
                        tr.id,
                        match model_for(tr) {
                            Some(m) if m < objects.models.len() => Kind::Model(m),
                            _ => kind_of(tr.class),
                        },
                        tr.class,
                        tr.size_or_default(),
                        p,
                        ease,
                        tr.elev,
                    )
                })
            })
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
            let e = free.swap_remove(i).0;
            objects.shown.insert(*id, e);
            let colour = objects.tracks.iter().find(|t| t.id == *id);
            let colour = colour
                .and_then(|t| t.paint)
                .map_or(PLAIN, |[r, g, b]| Color::srgb_u8(r, g, b));
            if let Ok(body) = bodies.get(e)
                && let Some(mut m) = materials.get_mut(&body.0)
            {
                m.base_color = colour;
            }
        }
    }
    for (_, _, _, mut vis) in &mut pool {
        *vis = Visibility::Hidden;
    }
    for (id, kind, class, size, pose, ease, elev) in &visible {
        let Some(&e) = objects.shown.get(id) else {
            continue;
        };
        let Ok((_, _, mut tf, mut vis)) = pool.get_mut(e) else {
            continue;
        };
        tf.translation = world(pose) + Vec3::Y * crate::scene::ON_ROAD_M;
        tf.rotation = yaw_of(pose);
        tf.scale = match kind {
            // The same shape all over, only so much bigger or smaller.
            Kind::Model(m) => Vec3::splat((size.0 / objects.models[*m]).clamp(0.9, 1.15) * ease),
            _ => stand_in_scale(*class, *size, *ease),
        };
        // Zoomed in, the view is down among the cars behind us: not through
        // the inside of one.
        let in_the_way = eye.iter().any(|g| {
            let d = g.translation() - tf.translation;
            d.y < size.2 + 1.0 && d.xz().length() < size.0 / 2.0 + 1.5
        });
        if in_the_way && !class.is_prop() {
            continue;
        }
        *vis = Visibility::Inherited;
        let Ok(parts) = props.get(e) else {
            continue;
        };
        // Sideways offset from our path where it passes the object.
        let ego = replay.track.at(pose.t_s.min(replay.end));
        let near = replay.track.at(closest_time(&replay.track, pose, ego.t_s));
        let (sh, ch) = near.heading.sin_cos();
        let right = ((pose.east - near.east) * ch - (pose.north - near.north) * sh) as f32;
        let elev = elev.unwrap_or(class.size().2 / 2.0 + 2.0).max(1.0);
        let l = layout(*class, elev, right);
        // The root sits at the pole's foot, turned along the road.
        tf.translation = world(&Pose {
            east: pose.east - f64::from(l.reach) * ch,
            north: pose.north + f64::from(l.reach) * sh,
            ..*pose
        });
        tf.rotation = yaw_of(&near);
        if let Ok(mut p) = part_tf.get_mut(parts.pole) {
            *p = Transform::from_xyz(0.0, l.pole_h / 2.0, 0.0)
                .with_scale(Vec3::new(1.0, l.pole_h, 1.0));
        }
        if let Ok(mut a) = part_tf.get_mut(parts.arm) {
            *a = Transform::from_xyz(l.reach / 2.0, l.pole_h - 0.15, 0.0).with_scale(Vec3::new(
                l.reach.abs().max(0.01),
                1.0,
                1.0,
            ));
        }
        if let Ok(mut h) = part_tf.get_mut(parts.head) {
            h.translation = Vec3::new(l.reach, l.head_h, 0.0);
        }
    }
}

/// Time near `guess` at which our path passes closest to `p`.
fn closest_time(track: &tdash_core::track::Track, p: &Pose, guess: f64) -> f64 {
    let d = |t: f64| {
        let q = track.at(t);
        (q.east - p.east).hypot(q.north - p.north)
    };
    let (mut best, mut best_d) = (guess, d(guess));
    let mut step = 8.0;
    while step > 0.05 {
        for c in [best - step, best + step] {
            let dc = d(c);
            if dc < best_d {
                (best, best_d) = (c, dc);
            }
        }
        step /= 2.0;
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use tdash_core::objects::TrackPoint;

    fn pt(t_s: f64) -> TrackPoint {
        TrackPoint {
            t_s,
            east: 0.0,
            north: t_s * 10.0,
            heading: 0.0,
        }
    }

    #[test]
    fn sample_fades_at_ends_and_across_gaps() {
        let tr = ObjectTrack {
            id: 1,
            class: Class::Car,
            score: 0.9,
            size: None,
            elev: None,
            paint: None,
            points: vec![pt(10.0), pt(11.0), pt(12.0), pt(15.0), pt(16.0)],
        };
        // Before start edge: hidden.
        assert!(sample(&tr, 9.79).is_none());
        // Mid fade-in (start edge 9.8, +0.1 s = half of 0.2 s fade),
        // already driving at the track's 10 m/s.
        let (p_in, f_in) = sample(&tr, 9.9).unwrap();
        assert!((f_in - 0.5).abs() < 1e-4, "fade in {f_in}");
        assert!((p_in.north - 99.0).abs() < 1e-6, "coasting in {p_in:?}");
        // Steady middle of first segment.
        let (_, f_mid) = sample(&tr, 11.0).unwrap();
        assert!((f_mid - 1.0).abs() < 1e-4);
        // Mid fade-out into gap (end edge 12.2, -0.1 s = 12.1), still
        // driving on.
        let (p_out, f_gap_out) = sample(&tr, 12.1).unwrap();
        assert!((f_gap_out - 0.5).abs() < 1e-4, "gap fade out {f_gap_out}");
        assert!((p_out.north - 121.0).abs() < 1e-6, "coasting out {p_out:?}");
        // Inside gap: hidden.
        assert!(sample(&tr, 13.5).is_none());
        // Mid fade-in after gap (start edge 14.8, +0.1 s = 14.9).
        let (_, f_gap_in) = sample(&tr, 14.9).unwrap();
        assert!((f_gap_in - 0.5).abs() < 1e-4, "gap fade in {f_gap_in}");
        // After end edge: hidden.
        assert!(sample(&tr, 16.21).is_none());
    }
}
