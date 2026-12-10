//! Lane lines, road edges and the car ahead from the `lanes` stage
//! (openpilot's driving model on the front camera, `tdash lanes`), drawn
//! around the ego car. `L` toggles the layer.
//!
//! The model reports each step relative to the front camera; the replay is
//! offline, so the layer averages the steps just before and after the
//! current time, which steadies the lines without making them lag.

use crate::Replay;
use crate::car;
use crate::scene::{Strips, world, yaw_of};
use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use std::path::Path;
use tdash_core::camera::FrontCalib;
use tdash_core::lanes::{FRAMES_FILE, LaneFrame, POINTS, STAGE_DIR, x_of};

/// Half-width of the averaging window, seconds.
const SMOOTH_S: f64 = 0.15;
/// Lines fade out between these distances ahead, metres.
const FADE_FROM: f32 = 45.0;
const FADE_TO: f32 = 80.0;
/// Lines continue this far behind the camera, along the car.
const BEHIND_M: f32 = 6.0;
/// Show the lead car above this probability.
const LEAD_MIN: f32 = 0.5;

pub struct LanesPlugin;

impl Plugin for LanesPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, setup)
            .add_systems(Update, (toggle, draw).chain().after(crate::advance_clock));
    }
}

/// The stage's records, if the drive has them.
#[derive(Resource)]
pub struct ModelLanes {
    frames: Vec<LaneFrame>,
    pub on: bool,
}

impl ModelLanes {
    pub fn load(drive_dir: &Path) -> ModelLanes {
        let path = drive_dir.join(STAGE_DIR).join(FRAMES_FILE);
        let frames: Vec<LaneFrame> = std::fs::read_to_string(&path)
            .map(|s| {
                s.lines()
                    .filter_map(|l| serde_json::from_str(l).ok())
                    .collect()
            })
            .unwrap_or_default();
        if !frames.is_empty() {
            eprintln!(
                "lanes: {} model steps from {}",
                frames.len(),
                path.display()
            );
        }
        let on = !frames.is_empty();
        ModelLanes { frames, on }
    }

    pub fn available(&self) -> bool {
        !self.frames.is_empty()
    }

    #[cfg(test)]
    pub fn from_frames(frames: Vec<LaneFrame>) -> ModelLanes {
        let on = !frames.is_empty();
        ModelLanes { frames, on }
    }

    /// Steps within the window around `t`, with triangular weights.
    pub fn around(&self, t: f64) -> Vec<(&LaneFrame, f32)> {
        let lo = self.frames.partition_point(|f| f.t_s < t - SMOOTH_S);
        let hi = self.frames.partition_point(|f| f.t_s <= t + SMOOTH_S);
        let mut out: Vec<_> = self.frames[lo..hi]
            .iter()
            .map(|f| (f, (1.0 - ((f.t_s - t).abs() / SMOOTH_S) as f32).max(0.05)))
            .collect();
        if out.is_empty() {
            // Between steps further apart than the window: take the nearest.
            let i = lo.min(self.frames.len().saturating_sub(1));
            if let Some(f) = self.frames.get(i)
                && (f.t_s - t).abs() < 1.0
            {
                out.push((f, 1.0));
            }
        }
        out
    }

    /// Smoothed near-car road edges at `t`: `([left_y, right_y], [left_std, right_std])`
    /// in the model's camera frame (y positive to the right).
    pub fn road_edges_at(&self, t: f64) -> Option<([f32; 2], [f32; 2])> {
        let win = self.around(t);
        if win.is_empty() {
            return None;
        }
        let edge = |e: usize| {
            mean(&win, |f| {
                f.edges
                    .get(e)
                    .and_then(|v| v.first())
                    .copied()
                    .unwrap_or(0.0)
            })
        };
        let std = |e: usize| mean(&win, |f| f.edge_stds.get(e).copied().unwrap_or(10.0));
        Some(([edge(0), edge(1)], [std(0), std(1)]))
    }
}

#[derive(Component)]
struct LaneMesh;

#[derive(Component)]
struct LeadCar;

const LEAD_PAINT: car::Paint = car::Paint {
    color: Color::srgb(0.07, 0.075, 0.085),
    metallic: 0.0,
    clearcoat: 0.15,
};

fn setup(
    mut commands: Commands,
    lanes: Res<ModelLanes>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if !lanes.available() {
        return;
    }
    commands.spawn((
        LaneMesh,
        Mesh3d(meshes.add(Strips::default().mesh())),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::WHITE,
            unlit: true,
            alpha_mode: AlphaMode::Blend,
            // Over the camera ground and the path ribbon.
            depth_bias: 120.0,
            ..default()
        })),
        Transform::from_xyz(0.0, 0.05, 0.0),
        NotShadowCaster,
    ));
    commands
        .spawn((LeadCar, Transform::default(), Visibility::Hidden))
        .with_children(|c| {
            car::spawn(c, &car::SALOON, &LEAD_PAINT, &mut meshes, &mut materials);
        });
}

fn toggle(keys: Res<ButtonInput<KeyCode>>, mut lanes: ResMut<ModelLanes>) {
    if keys.just_pressed(KeyCode::KeyL) && lanes.available() {
        lanes.on = !lanes.on;
    }
}

/// Weighted mean of one line's lateral offsets over the window.
fn mean_line(win: &[(&LaneFrame, f32)], pick: impl Fn(&LaneFrame) -> &[f32]) -> [f32; POINTS] {
    let mut out = [0.0; POINTS];
    let mut wsum = 0.0;
    for (f, w) in win {
        for (o, y) in out.iter_mut().zip(pick(f)) {
            *o += y * w;
        }
        wsum += w;
    }
    out.map(|v| v / wsum.max(1e-6))
}

fn mean(win: &[(&LaneFrame, f32)], pick: impl Fn(&LaneFrame) -> f32) -> f32 {
    let (s, w) = win
        .iter()
        .fold((0.0, 0.0), |(s, ws), (f, w)| (s + pick(f) * w, ws + w));
    s / w.max(1e-6)
}

fn draw(
    replay: Res<Replay>,
    lanes: Res<ModelLanes>,
    mut meshes: ResMut<Assets<Mesh>>,
    mesh: Option<Single<&Mesh3d, With<LaneMesh>>>,
    lead: Option<Single<(&mut Transform, &mut Visibility), With<LeadCar>>>,
    objects: Res<crate::objects::Objects>,
    real: Res<crate::real::Real>,
) {
    let (Some(mesh), Some(lead)) = (mesh, lead) else {
        return;
    };
    let (mut lead_tf, mut lead_vis) = lead.into_inner();
    let win = if lanes.on {
        lanes.around(replay.t)
    } else {
        Vec::new()
    };

    let pose = replay.track.at(replay.t);
    let yaw = yaw_of(&pose);
    let fwd = yaw * Vec3::NEG_Z;
    let right = yaw * Vec3::X;
    // The model's origin is the front camera.
    let ahead = FrontCalib::for_aspect(1.5).ahead;
    let cam = world(&pose) + fwd * ahead;
    let at = |x: f32, y: f32| cam + fwd * x + right * y;

    let mut strips = Strips::default();
    // The photographed road has its own lines.
    if !win.is_empty() && !real.covers(pose.east, pose.north) {
        let mut line = |ys: &[f32; POINTS], width: f32, rgb: [f32; 3], alpha: f32| {
            if alpha < 0.02 {
                return;
            }
            let fade = |x: f32| {
                let far = 1.0 - ((x - FADE_FROM) / (FADE_TO - FADE_FROM)).clamp(0.0, 1.0);
                let near = ((x + BEHIND_M) / 3.0).clamp(0.0, 1.0);
                alpha * far * near
            };
            let mut prev = strips.push(
                at(-BEHIND_M, ys[0]),
                right * -1.0,
                width,
                [rgb[0], rgb[1], rgb[2], 0.0],
            );
            for (i, &y) in ys.iter().enumerate() {
                let x = x_of(i);
                if x > FADE_TO {
                    break;
                }
                let c = [rgb[0], rgb[1], rgb[2], fade(x)];
                let k = strips.push(at(x, y), right * -1.0, width, c);
                strips.quad(prev, k);
                prev = k;
            }
        };
        for l in 0..4 {
            let ys = mean_line(&win, |f| &f.lines[l]);
            let prob = mean(&win, |f| f.line_probs[l]);
            let std = mean(&win, |f| f.line_stds[l]);
            // Confident lines solid, doubtful ones faint.
            let alpha = 0.9 * ((prob - 0.3) / 0.4).clamp(0.0, 1.0) * (1.2 - std).clamp(0.2, 1.0);
            line(&ys, 0.14, [0.95, 0.96, 0.98], alpha);
        }
        for e in 0..2 {
            let ys = mean_line(&win, |f| &f.edges[e]);
            let std = mean(&win, |f| f.edge_stds[e]);
            let alpha = 0.55 * (1.5 - std).clamp(0.0, 1.0);
            line(&ys, 0.3, [0.85, 0.35, 0.3], alpha);
        }
    }
    if let Some(mut m) = meshes.get_mut(&mesh.0) {
        *m = strips.mesh();
    }

    // The car ahead: openpilot's lead distance is to its rear bumper.
    let leads: Vec<_> = win
        .iter()
        .filter_map(|(f, w)| f.lead.map(|l| (l, *w)))
        .collect();
    let wsum: f32 = leads.iter().map(|(_, w)| w).sum();
    let prob = leads.iter().map(|(l, w)| l.prob * w).sum::<f32>() / wsum.max(1e-6);
    // The objects layer already shows the car ahead.
    if wsum > 0.0 && prob > LEAD_MIN && !objects.active() {
        let x = leads.iter().map(|(l, w)| l.x * w).sum::<f32>() / wsum;
        let y = leads.iter().map(|(l, w)| l.y * w).sum::<f32>() / wsum;
        lead_tf.translation = at(x + car::SALOON.length / 2.0, y);
        lead_tf.rotation = yaw;
        *lead_vis = Visibility::Inherited;
    } else {
        *lead_vis = Visibility::Hidden;
    }
}
