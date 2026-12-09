//! Gaussian splats of the surroundings (M5), trained with Brush on short
//! windows of the drive (`tdash splat-prep`, then Brush) and drawn with
//! `bevy_gaussian_splatting`. `S` toggles.
//!
//! Each window folder (`stages/splat/w<from>-<secs>/`) holds `splat.ply`
//! (Brush's export) in the window's own frame, the viewer's axes relative
//! to `origin.json`.

use bevy::prelude::*;
use bevy_gaussian_splatting::Planar;
use bevy_gaussian_splatting::io::ply::parse_ply_3d;
use bevy_gaussian_splatting::{
    CloudSettings, GaussianCamera, GaussianSplattingPlugin, PlanarGaussian3d,
    PlanarGaussian3dHandle,
};
use std::fs;
use std::io::BufReader;
use std::path::{Path, PathBuf};

/// Brush's export, copied next to the window's `transforms.json`.
pub const SPLAT_FILE: &str = "splat.ply";
const STAGE_DIR: &str = "stages/splat";

pub struct SplatsPlugin {
    windows: Vec<(PathBuf, [f64; 2])>,
}

impl SplatsPlugin {
    pub fn new(drive_dir: &Path) -> SplatsPlugin {
        SplatsPlugin {
            windows: find(drive_dir),
        }
    }
}

#[derive(Resource)]
struct Windows(Vec<(PathBuf, [f64; 2])>);

#[derive(Component)]
struct Splat;

impl Plugin for SplatsPlugin {
    fn build(&self, app: &mut App) {
        if self.windows.is_empty() {
            return;
        }
        app.add_plugins(GaussianSplattingPlugin)
            .insert_resource(Windows(self.windows.clone()))
            .add_systems(PostStartup, (load, mark_camera))
            .add_systems(Update, toggle);
    }
}

/// Windows with a trained splat, and their origins (east, north).
fn find(drive_dir: &Path) -> Vec<(PathBuf, [f64; 2])> {
    let Ok(dirs) = fs::read_dir(drive_dir.join(STAGE_DIR)) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for dir in dirs.flatten().map(|d| d.path()) {
        let ply = dir.join(SPLAT_FILE);
        let origin = fs::read(dir.join("origin.json"))
            .ok()
            .and_then(|b| serde_json::from_slice::<serde_json::Value>(&b).ok());
        let Some(o) = origin else { continue };
        let (Some(e), Some(n)) = (o["east"].as_f64(), o["north"].as_f64()) else {
            continue;
        };
        if ply.is_file() {
            out.push((ply, [e, n]));
        }
    }
    out
}

fn load(
    mut commands: Commands,
    windows: Res<Windows>,
    mut clouds: ResMut<Assets<PlanarGaussian3d>>,
) {
    for (ply, [e, n]) in &windows.0 {
        let cloud = fs::File::open(ply)
            .map(BufReader::new)
            .and_then(|mut r| parse_ply_3d(&mut r));
        let cloud = match cloud {
            Ok(c) => c,
            Err(err) => {
                warn!("splats: {}: {err}", ply.display());
                continue;
            }
        };
        info!("splats: {} from {}", cloud.len(), ply.display());
        commands.spawn((
            Splat,
            PlanarGaussian3dHandle(clouds.add(cloud)),
            CloudSettings::default(),
            Transform::from_xyz(*e as f32, 0.0, -(*n as f32)),
        ));
    }
}

/// The main view draws the splats; the glass backdrop does not.
fn mark_camera(
    mut commands: Commands,
    cams: Query<Entity, (With<Camera3d>, With<IsDefaultUiCamera>)>,
) {
    for cam in &cams {
        // Temporal anti-aliasing has no motion for the splats and turns
        // the whole view black once they are drawn; the rest stays.
        commands
            .entity(cam)
            .insert(GaussianCamera::default())
            .remove::<bevy::anti_alias::taa::TemporalAntiAliasing>();
    }
}

fn toggle(keys: Res<ButtonInput<KeyCode>>, mut splats: Query<&mut Visibility, With<Splat>>) {
    if keys.just_pressed(KeyCode::KeyS) {
        for mut v in &mut splats {
            *v = match *v {
                Visibility::Hidden => Visibility::Inherited,
                _ => Visibility::Hidden,
            };
        }
    }
}
