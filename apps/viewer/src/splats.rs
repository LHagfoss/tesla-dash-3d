//! Gaussian splats of the surroundings (M5), trained with Brush on short
//! windows of the drive (`tdash splat-prep`, then Brush) and drawn with
//! `bevy_gaussian_splatting`. `S` toggles. Windows load on a worker
//! thread, the nearest first, and are kept, so jumping back and forth does
//! not read them again; one shows from 150 m of its stretch of road until
//! 230 m past it.
//!
//! Each window folder (`stages/splat/w<from>-<secs>/`) holds `splat.ply`
//! (Brush's export) in the window's own frame, the viewer's axes relative
//! to `origin.json`.

use bevy::prelude::*;
use bevy_gaussian_splatting::Planar;
use bevy_gaussian_splatting::io::ply::parse_ply_3d;
use bevy_gaussian_splatting::{
    CloudSettings, Gaussian3d, GaussianCamera, GaussianSplattingPlugin, PlanarGaussian3d,
    PlanarGaussian3dHandle,
};
use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};

/// Brush's export, copied next to the window's `transforms.json`.
pub const SPLAT_FILE: &str = "splat.ply";
const STAGE_DIR: &str = "stages/splat";

/// Windows whose path passes this close to the car are shown, and hidden
/// again past the second distance, metres.
const LOAD_M: f32 = 150.0;
const DROP_M: f32 = 230.0;

/// Splats kept in memory at most, beyond the ones shown: 96 bytes each, in
/// memory and again on the GPU, so about 3 GB.
const KEEP: u64 = 16_000_000;
/// Bytes per splat in Brush's export.
const PLY_SPLAT: u64 = 236;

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

/// Reads Brush's export. Twenty times as fast as the plugin's own reader,
/// which looks every number of every splat up by name (and mixes some of
/// the colours up); that one still takes what is not floats throughout.
fn read_ply(path: &Path) -> std::io::Result<Vec<Gaussian3d>> {
    let data = fs::read(path)?;
    match parse_floats(&data) {
        Some(splats) => Ok(splats),
        None => Ok(parse_ply_3d(&mut &data[..])?.iter().collect()),
    }
}

fn parse_floats(data: &[u8]) -> Option<Vec<Gaussian3d>> {
    /// Colour by direction, numbers past the first per colour: the first
    /// degree. Finer ones guess wildly from where no camera looked, and
    /// the chase camera is such a place: confetti in the bushes.
    const KEEP_SH: usize = 3;
    const END: &[u8] = b"end_header\n";
    /// Spherical harmonics past the first, per colour.
    const REST: usize = 15;
    let head = data
        .windows(END.len())
        .take(1 << 16)
        .position(|w| w == END)?;
    let body = &data[head + END.len()..];
    let text = std::str::from_utf8(&data[..head]).ok()?;
    if !text.contains("format binary_little_endian") || text.matches("\nelement").count() != 1 {
        return None;
    }
    let mut at = HashMap::new();
    for line in text.lines() {
        if let Some(prop) = line.strip_prefix("property ") {
            at.insert(prop.strip_prefix("float ")?, at.len() * 4);
        }
    }
    let size = at.len() * 4;
    let find = |names: &[&str]| -> Option<Vec<usize>> {
        names.iter().map(|n| at.get(n).copied()).collect()
    };
    let pos = find(&["x", "y", "z"])?;
    let scale = find(&["scale_0", "scale_1", "scale_2"])?;
    let rot = find(&["rot_0", "rot_1", "rot_2", "rot_3"])?;
    let dc = find(&["f_dc_0", "f_dc_1", "f_dc_2"])?;
    let opacity = *at.get("opacity")?;
    let rest = (0..REST * 3)
        .map(|i| at.get(&*format!("f_rest_{i}")).copied())
        .collect::<Option<Vec<_>>>()?;
    let splats = body.chunks_exact(size).map(|b| {
        let f = |o: usize| f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        let mut g = Gaussian3d::default();
        let p = &mut g.position_visibility.position;
        (0..3).for_each(|k| p[k] = f(pos[k]));
        let logs = [f(scale[0]), f(scale[1]), f(scale[2])];
        let mean = logs.iter().sum::<f32>() / 3.0;
        // How far from round, as the plugin has it.
        let most = bevy_gaussian_splatting::io::ply::MAX_SIZE_VARIANCE;
        (0..3).for_each(|k| {
            g.scale_opacity.scale[k] = logs[k].max(mean - most).min(mean + most).exp();
        });
        g.scale_opacity.opacity = 1.0 / (1.0 + (-f(opacity)).exp());
        let q = Vec4::new(f(rot[0]), f(rot[1]), f(rot[2]), f(rot[3]));
        g.rotation.rotation = (q / q.length()).to_array();
        for c in 0..3 {
            g.spherical_harmonic.set(c, f(dc[c]));
            for k in 0..KEEP_SH {
                g.spherical_harmonic
                    .set((k + 1) * 3 + c, f(rest[c * REST + k]));
            }
        }
        g
    });
    Some(splats.collect())
}

/// Leaves out of window `i` what lies along another window's stretch of
/// the road: that one saw it from close by, and twice the street is a blur.
fn own_part(cloud: &mut Vec<Gaussian3d>, i: usize, list: &[Window], way: &[Step]) {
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
    // Half-metre squares: the splats of one belong together.
    let mut mine: HashMap<(i32, i32), bool> = HashMap::new();
    cloud.retain(|g| {
        let p = g.position_visibility.position;
        let at = Vec2::new(p[0] + ox, p[2] + oz);
        let cell = (at * 2.0).floor().as_ivec2();
        *mine.entry((cell.x, cell.y)).or_insert_with(|| {
            near.iter()
                .min_by(|a, b| {
                    a.0.distance_squared(at)
                        .total_cmp(&b.0.distance_squared(at))
                })
                .is_none_or(|s| !s.1)
        })
    });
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
    /// About how many splats each holds.
    counts: Vec<u64>,
    /// Windows in memory, shown ones' entities, ones being parsed, and
    /// ones that do not read.
    kept: Vec<Option<Handle<PlanarGaussian3d>>>,
    shown: Vec<Option<Entity>>,
    loading: Vec<bool>,
    failed: Vec<bool>,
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
        counts: list
            .iter()
            .map(|w| fs::metadata(&w.ply).map_or(0, |m| m.len() / PLY_SPLAT))
            .collect(),
        kept: vec![None; list.len()],
        shown: vec![None; list.len()],
        loading: vec![false; list.len()],
        failed: vec![false; list.len()],
        list,
        paths,
        hidden: false,
        way: Arc::new(way(&replay)),
        from_worker: Mutex::new(from_worker),
        to_main,
    });
}

impl Windows {
    /// Reads window `i` on a worker thread.
    fn read(&mut self, i: usize) {
        self.loading[i] = true;
        let ply = self.list[i].ply.clone();
        let (list, way) = (self.list.clone(), self.way.clone());
        let tx = self.to_main.clone();
        std::thread::spawn(move || {
            let cloud = match read_ply(&ply) {
                Ok(mut c) => {
                    own_part(&mut c, i, &list, &way);
                    Some(c.into())
                }
                Err(err) => {
                    warn!("splats: {}: {err}", ply.display());
                    None
                }
            };
            let _ = tx.send((i, cloud));
        });
    }

    /// Whether window `i` fits next to the nearer ones in memory; `order`
    /// is nearest first. Lets go of farther ones to make room.
    fn fit(&mut self, i: usize, order: &[(f32, usize)]) -> bool {
        let mut sum = 0;
        let mut fits = false;
        for &(_, k) in order {
            sum += self.counts[k];
            if k == i {
                fits = sum <= KEEP;
            }
            if sum > KEEP && self.shown[k].is_none() {
                self.kept[k] = None;
            }
        }
        fits
    }
}

/// Show the windows near the car and read the rest behind it, the nearest
/// first.
fn stream(
    mut commands: Commands,
    time: Res<Time>,
    replay: Res<crate::Replay>,
    shot: Option<Res<crate::Shot>>,
    mut w: ResMut<Windows>,
    mut busy: ResMut<SplatsBusy>,
    mut clouds: ResMut<Assets<PlanarGaussian3d>>,
) {
    let w = &mut *w;
    let done: Vec<_> = match w.from_worker.lock() {
        Ok(rx) => rx.try_iter().collect(),
        Err(_) => Vec::new(),
    };
    for (i, cloud) in done {
        w.loading[i] = false;
        match cloud {
            Some(cloud) => {
                info!("splats: {} from {}", cloud.len(), w.list[i].ply.display());
                w.kept[i] = Some(clouds.add(cloud));
            }
            // Trying again won't help.
            None => w.failed[i] = true,
        }
    }

    let car = crate::scene::world(&replay.track.at(replay.t));
    let mut order: Vec<(f32, usize)> = w
        .paths
        .iter()
        .map(|path| {
            path.iter()
                .map(|p| p.distance(car))
                .fold(f32::MAX, f32::min)
        })
        .zip(0..)
        .collect();
    order.sort_by(|a, b| a.0.total_cmp(&b.0));

    for &(d, i) in &order {
        if d > DROP_M
            && let Some(e) = w.shown[i].take()
        {
            commands.entity(e).despawn();
        } else if d < LOAD_M && w.shown[i].is_none() && !w.failed[i] {
            if let Some(cloud) = &w.kept[i] {
                let [e, n] = w.list[i].origin;
                let id = commands
                    .spawn((
                        Splat,
                        PlanarGaussian3dHandle(cloud.clone()),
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
            } else if !w.loading[i] {
                w.read(i);
            }
        }
    }
    busy.loading = order
        .iter()
        .any(|&(d, i)| w.loading[i] && d < LOAD_M && !w.failed[i]);

    // Nothing to wait for: read ahead, one at a time.
    if shot.is_none()
        && !w.loading.contains(&true)
        && let Some(&(_, i)) = order
            .iter()
            .find(|o| w.kept[o.1].is_none() && !w.failed[o.1])
        && w.fit(i, &order)
    {
        w.read(i);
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

#[cfg(test)]
mod tests {
    use super::*;

    /// The quick reader gives what the plugin's does.
    #[test]
    fn same_as_the_plugin() {
        let mut names: Vec<String> = ["x", "y", "z", "scale_0", "scale_1", "scale_2", "opacity"]
            .map(String::from)
            .to_vec();
        names.extend((0..4).map(|i| format!("rot_{i}")));
        names.extend((0..3).map(|i| format!("f_dc_{i}")));
        names.extend((0..45).map(|i| format!("f_rest_{i}")));
        let mut ply = String::from("ply\nformat binary_little_endian 1.0\nelement vertex 2\n");
        for n in &names {
            ply += &format!("property float {n}\n");
        }
        ply += "end_header\n";
        let mut ply = ply.into_bytes();
        for i in 0..2 * names.len() {
            ply.extend(((i as f32 * 0.7).sin() * 6.0).to_le_bytes());
        }
        let theirs = parse_ply_3d(&mut &ply[..]).expect("theirs");
        let ours = parse_floats(&ply).expect("ours");
        assert_eq!(ours.len(), 2);
        for (o, t) in ours.iter().zip(theirs.iter()) {
            assert_eq!(o.position_visibility, t.position_visibility);
            // Only the first colour: the plugin mixes the next ones up.
            let sh = |g: &Gaussian3d| g.spherical_harmonic.coefficients;
            assert_eq!(sh(o)[..3], sh(&t)[..3]);
            assert_eq!(o.scale_opacity, t.scale_opacity);
            let d: Vec<f32> = (0..4)
                .map(|k| (o.rotation.rotation[k] - t.rotation.rotation[k]).abs())
                .collect();
            assert!(d.iter().all(|d| *d < 1e-6));
        }
    }
}
