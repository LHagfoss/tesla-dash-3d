//! Draws what the car's own cameras saw (`--shot` with `--eyes`): the
//! viewer stands where each stood, for pairs of drawing and photograph to
//! train the picture model on (`tdash pairs`).

use crate::scene::{EgoCar, PathAhead};
use crate::{Shot, glass};
use anyhow::{Context, Result};
use bevy::camera::visibility::VisibilitySystems;
use bevy::prelude::*;
use serde::Deserialize;
use std::fs;
use std::path::Path;

/// One picture: drive time, the eye and where it looks in the world, and
/// the opening angle, top to bottom, radians.
#[derive(Deserialize)]
pub struct Eye {
    pub name: String,
    pub t: f64,
    pub at: [f32; 3],
    pub ahead: [f32; 3],
    pub fov: f32,
}

pub fn read(path: &Path) -> Result<Vec<Eye>> {
    let data = Context::with_context(fs::read(path), || path.display().to_string())?;
    Ok(serde_json::from_slice(&data)?)
}

pub struct EyesPlugin;

impl Plugin for EyesPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(
            PostUpdate,
            (
                stand.before(TransformSystems::Propagate),
                bare.before(VisibilitySystems::VisibilityPropagate),
            ),
        );
    }
}

fn stand(
    shot: Res<Shot>,
    mut cams: Query<(&mut Transform, &mut Projection), (With<Camera3d>, Without<glass::Backdrop>)>,
) {
    let Some(eye) = shot.eyes.get(shot.now as usize) else {
        return;
    };
    for (mut place, mut lens) in &mut cams {
        let at = Vec3::from(eye.at);
        *place = Transform::from_translation(at).looking_to(Vec3::from(eye.ahead), Vec3::Y);
        if let Projection::Perspective(p) = &mut *lens {
            p.fov = eye.fov;
            p.near = 0.05;
        }
    }
}

/// The cameras are on our car, so it is not in the way.
fn bare(mut own: Query<&mut Visibility, Or<(With<EgoCar>, With<PathAhead>)>>) {
    for mut v in &mut own {
        *v = Visibility::Hidden;
    }
}
