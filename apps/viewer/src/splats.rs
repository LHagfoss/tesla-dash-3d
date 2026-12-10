//! Gaussian splats of the surroundings (M5), trained with Brush on short
//! windows of the drive (`tdash splat-prep`, then Brush) and drawn with
//! `bevy_gaussian_splatting`. `S` toggles. Windows load on a worker
//! thread once the car comes within 150 m of their stretch of road and are
//! dropped again past 230 m, so a whole drive of windows fits.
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
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};

/// Brush's export, copied next to the window's `transforms.json`.
pub const SPLAT_FILE: &str = "splat.ply";
const STAGE_DIR: &str = "stages/splat";

/// Windows whose path passes this close to the car are loaded, and dropped
/// past the second distance, metres.
const LOAD_M: f32 = 150.0;
const DROP_M: f32 = 230.0;

/// Whether splats are still coming in: a window is being parsed, or one
/// was added less than [`SETTLE_S`] ago (the first frames after a big
/// cloud lands can come out black while it uploads and sorts). Frame
/// capture (`--shot`) waits on it.
#[derive(Resource, Default)]
pub struct SplatsBusy {
    pub loading: bool,
    /// App time of the last window added, seconds.
    pub added_at: Option<f32>,
}

/// Seconds a newly added window is given before frames are captured.
pub const SETTLE_S: f32 = 3.0;

impl SplatsBusy {
    pub fn busy(&self, now: f32) -> bool {
        self.loading || self.added_at.is_some_and(|t| now < t + SETTLE_S)
    }
}

/// A spot on the drive's path and when the car first came by.
struct Step {
    t: f64,
    at: Vec3,
}

/// Distance between [`Step`]s, metres.
const STEP_M: f32 = 2.0;

/// The path as steps; standing still adds none.
fn way(replay: &crate::Replay) -> Vec<Step> {
    let mut out: Vec<Step> = Vec::new();
    let mut t = replay.start;
    while t < replay.end {
        let at = crate::scene::world(&replay.track.at(t));
        if out.last().is_none_or(|s| s.at.distance(at) >= STEP_M) {
            out.push(Step { t, at });
        }
        t += 0.1;
    }
    out
}

/// Leaves out of window `i` what lies along another window's stretch of
/// the road: that one saw it from close by, and twice the street is a blur.
fn own_part(cloud: PlanarGaussian3d, i: usize, list: &[Window], way: &[Step]) -> PlanarGaussian3d {
    let me = &list[i];
    let within = |w: &Window, t: f64| t >= w.from && t < w.from + w.secs;
    // Only the steps around the window can be nearest to what it saw.
    let near: Vec<(Vec2, bool)> = way
        .iter()
        .filter(|s| s.t > me.from - 40.0 && s.t < me.from + me.secs + 40.0)
        .map(|s| {
            let others = !within(me, s.t) && list.iter().any(|w| within(w, s.t));
            (Vec2::new(s.at.x, s.at.z), others)
        })
        .collect();
    let (ox, oz) = (me.origin[0] as f32, -(me.origin[1] as f32));
    cloud
        .iter()
        .filter(|g| {
            let p = g.position_visibility.position;
            let at = Vec2::new(p[0] + ox, p[2] + oz);
            near.iter()
                .min_by(|a, b| {
                    a.0.distance_squared(at)
                        .total_cmp(&b.0.distance_squared(at))
                })
                .is_none_or(|s| !s.1)
        })
        .collect()
}

/// One trained window: its splat, origin (east, north) and drive times.
#[derive(Clone)]
struct Window {
    ply: PathBuf,
    origin: [f64; 2],
    from: f64,
    secs: f64,
}

pub struct SplatsPlugin {
    windows: Vec<Window>,
}

impl SplatsPlugin {
    pub fn new(drive_dir: &Path) -> SplatsPlugin {
        SplatsPlugin {
            windows: find(drive_dir),
        }
    }
}

#[derive(Resource)]
struct Windows {
    list: Vec<Window>,
    /// Points along each window's stretch of the path, viewer frame.
    paths: Vec<Vec<Vec3>>,
    /// Loaded windows and their entities; windows being parsed.
    shown: Vec<Option<Entity>>,
    loading: Vec<bool>,
    hidden: bool,
    way: Arc<Vec<Step>>,
    from_worker: Mutex<Receiver<(usize, Option<PlanarGaussian3d>)>>,
    to_main: Sender<(usize, Option<PlanarGaussian3d>)>,
}

#[derive(Component)]
struct Splat;

impl Plugin for SplatsPlugin {
    fn build(&self, app: &mut App) {
        if self.windows.is_empty() {
            return;
        }
        info!("splats: {} trained windows", self.windows.len());
        app.add_plugins(GaussianSplattingPlugin)
            .insert_resource(Found(self.windows.clone()))
            .init_resource::<SplatsBusy>()
            .add_systems(PostStartup, (setup, mark_camera))
            .add_systems(Update, (stream, toggle).after(crate::advance_clock));
    }
}

#[derive(Resource)]
struct Found(Vec<Window>);

/// Windows with a trained splat.
fn find(drive_dir: &Path) -> Vec<Window> {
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
            out.push(Window {
                ply,
                origin: [e, n],
                from: o["from"].as_f64().unwrap_or(0.0),
                secs: o["secs"].as_f64().unwrap_or(0.0),
            });
        }
    }
    // Old-recipe windows are fog next to whole-street ones.
    let whole = |w: &Window| w.ply.with_file_name(".whole").is_file();
    if out.iter().any(whole) {
        out.retain(whole);
    }
    out.sort_by(|a, b| a.from.total_cmp(&b.from));
    out
}

fn setup(mut commands: Commands, found: Res<Found>, replay: Res<crate::Replay>) {
    let list = found.0.clone();
    let paths = list
        .iter()
        .map(|w| {
            let n = (w.secs.ceil() as usize).max(1);
            (0..=n)
                .map(|k| {
                    crate::scene::world(&replay.track.at(w.from + w.secs * k as f64 / n as f64))
                })
                .collect()
        })
        .collect();
    let (to_main, from_worker) = channel();
    commands.insert_resource(Windows {
        shown: vec![None; list.len()],
        loading: vec![false; list.len()],
        list,
        paths,
        hidden: false,
        way: Arc::new(way(&replay)),
        from_worker: Mutex::new(from_worker),
        to_main,
    });
}

/// Load the windows near the car on a worker thread, drop far ones.
fn stream(
    mut commands: Commands,
    time: Res<Time>,
    replay: Res<crate::Replay>,
    mut w: ResMut<Windows>,
    mut busy: ResMut<SplatsBusy>,
    mut clouds: ResMut<Assets<PlanarGaussian3d>>,
) {
    let w = &mut *w;
    let car = crate::scene::world(&replay.track.at(replay.t));
    for i in 0..w.list.len() {
        let d = w.paths[i]
            .iter()
            .map(|p| p.distance(car))
            .fold(f32::MAX, f32::min);
        if d > DROP_M
            && let Some(e) = w.shown[i].take()
        {
            commands.entity(e).despawn();
            info!("splats: dropped {}", w.list[i].ply.display());
        } else if d < LOAD_M && w.shown[i].is_none() && !w.loading[i] {
            w.loading[i] = true;
            let ply = w.list[i].ply.clone();
            let (list, way) = (w.list.clone(), w.way.clone());
            let tx = w.to_main.clone();
            std::thread::spawn(move || {
                let cloud = fs::File::open(&ply)
                    .map(BufReader::new)
                    .and_then(|mut r| parse_ply_3d(&mut r));
                let cloud = match cloud {
                    Ok(c) => Some(own_part(c, i, &list, &way)),
                    Err(err) => {
                        warn!("splats: {}: {err}", ply.display());
                        None
                    }
                };
                let _ = tx.send((i, cloud));
            });
        }
    }
    let done: Vec<_> = match w.from_worker.lock() {
        Ok(rx) => rx.try_iter().collect(),
        Err(_) => Vec::new(),
    };
    for (i, cloud) in done {
        // One that does not read stays "loading": trying again won't help.
        let Some(cloud) = cloud else { continue };
        w.loading[i] = false;
        let win = &w.list[i];
        info!("splats: {} from {}", cloud.len(), win.ply.display());
        let [e, n] = win.origin;
        let id = commands
            .spawn((
                Splat,
                PlanarGaussian3dHandle(clouds.add(cloud)),
                CloudSettings::default(),
                Transform::from_xyz(e as f32, 0.0, -(n as f32)),
                if w.hidden {
                    Visibility::Hidden
                } else {
                    Visibility::Inherited
                },
            ))
            .id();
        w.shown[i] = Some(id);
        busy.added_at = Some(time.elapsed_secs());
    }
    busy.loading = w.loading.iter().any(|&l| l);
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

fn toggle(
    keys: Res<ButtonInput<KeyCode>>,
    mut w: ResMut<Windows>,
    mut splats: Query<&mut Visibility, With<Splat>>,
) {
    if keys.just_pressed(KeyCode::KeyS) {
        w.hidden = !w.hidden;
        for mut v in &mut splats {
            *v = match *v {
                Visibility::Hidden => Visibility::Inherited,
                _ => Visibility::Hidden,
            };
        }
    }
}
