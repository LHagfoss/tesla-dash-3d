//! Replay an ingested drive in 3D: the car on its path, a synced camera
//! video and a telemetry overlay. Reads a drive folder written by
//! `tdash ingest`.

// Bevy systems take their data as many typed parameters by design.
#![allow(clippy::type_complexity, clippy::too_many_arguments)]

mod atlas;
mod camera;
mod car;
mod glass;
mod groundcam;
mod hud;
mod lanes;
mod layers;
mod lights;
mod models;
mod objects;
mod plants;
mod prefs;
mod real;
mod road;
mod scene;
mod splats;
mod surround;
mod video;

use anyhow::{Result, anyhow, bail};
use bevy::app::ScheduleRunnerPlugin;
use bevy::camera::RenderTarget;
use bevy::diagnostic::{DiagnosticsStore, FrameTimeDiagnosticsPlugin};
use bevy::prelude::*;
use bevy::render::render_resource::TextureFormat;
use bevy::render::view::screenshot::{Screenshot, save_to_disk};
use bevy::window::PrimaryWindow;
use bevy::winit::WinitPlugin;
use clap::Parser;
use std::path::PathBuf;
use std::time::Duration;
use tdash_core::track::Track;
use tdash_core::{Camera as Cam, Drive, Sample};

#[derive(Parser)]
#[command(about = "Replay an ingested drive in 3D")]
struct Args {
    /// A drive folder from `tdash ingest`, e.g. data/drives/<id>
    drive: PathBuf,
    /// Start this many seconds into the drive
    #[arg(long, default_value_t = 0.0)]
    start: f64,
    /// Night look (default: from the clip's local time, day if unknown)
    #[arg(long, conflicts_with = "day")]
    night: bool,
    /// Day look
    #[arg(long)]
    day: bool,
    /// Save one frame to this PNG once the scene has settled, then quit
    /// (paused at --start; for checks without a screen)
    #[arg(long)]
    shot: Option<PathBuf>,
    /// With --shot: press V this many times first (1 orbit, 2 top)
    #[arg(long, default_value_t = 0)]
    shot_view: u32,
    /// With --shot: hide the overlay (cards, player, video), for frames
    /// that go on to `tdash enhance`
    #[arg(long)]
    shot_clean: bool,
    /// With --shot: save this many frames, `<stem>-NN.png`, moving the
    /// replay on by --shot-step seconds between them
    #[arg(long, default_value_t = 1)]
    shots: u32,
    #[arg(long, default_value_t = 0.1)]
    shot_step: f64,
    /// With --shot: real seconds between frames, for the scene to settle
    #[arg(long, default_value_t = 1.0)]
    shot_gap: f32,
    /// With --shot: which layer of the picture to save (see `layers.rs`)
    #[arg(long, value_enum, default_value_t = layers::Layer::All)]
    layer: layers::Layer,
    /// With --shot: draw without a window (a machine with no display)
    #[arg(long, requires = "shot")]
    offscreen: bool,
}

/// Where `--offscreen` draws.
#[derive(Resource)]
struct Offscreen(Handle<Image>);

/// Points the main camera at an image as big as the window would be.
fn draw_offscreen(
    mut commands: Commands,
    window: Single<&Window, With<PrimaryWindow>>,
    cam: Single<Entity, (With<Camera3d>, With<IsDefaultUiCamera>)>,
    mut images: ResMut<Assets<Image>>,
) {
    let size = window.physical_size();
    let image = images.add(Image::new_target_texture(
        size.x,
        size.y,
        TextureFormat::Rgba8UnormSrgb,
        None,
    ));
    commands
        .entity(*cam)
        .insert(RenderTarget::Image(image.clone().into()));
    commands.insert_resource(Offscreen(image));
}

/// Frames to save without a screen: the first after `wait` seconds, then
/// one every `gap` seconds with the replay moved on by `step` each; then
/// quit.
#[derive(Resource)]
struct Shot {
    path: PathBuf,
    views: u32,
    wait: f32,
    gap: f32,
    count: u32,
    taken: u32,
    /// Replay time of the first frame.
    base: f64,
    step: f64,
    clean: bool,
}

impl Shot {
    fn path_for(&self, i: u32) -> PathBuf {
        if self.count <= 1 {
            return self.path.clone();
        }
        let stem = self
            .path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("shot");
        // Wide enough for every frame, so names sort in order.
        let width = (self.count - 1).max(10).ilog10() as usize + 1;
        self.path.with_file_name(format!("{stem}-{i:0width$}.png"))
    }
}

fn shoot(
    mut commands: Commands,
    time: Res<Time>,
    mut shot: ResMut<Shot>,
    mut rig: ResMut<camera::Rig>,
    mut replay: ResMut<Replay>,
    mut ui: Query<&mut Visibility, (With<Node>, Without<ChildOf>)>,
    mut exit: MessageWriter<AppExit>,
    splats: Option<Res<splats::SplatsBusy>>,
    offscreen: Option<Res<Offscreen>>,
) {
    if shot.clean {
        for mut v in &mut ui {
            *v = Visibility::Hidden;
        }
    }
    if shot.views > 0 && time.elapsed_secs() > 1.0 {
        shot.views -= 1;
        rig.cycle = true;
        return;
    }
    let t = time.elapsed_secs();
    let k = shot.taken;
    // Hold every remaining capture back while splats come in.
    if k < shot.count && splats.is_some_and(|s| s.busy(t)) {
        shot.wait += time.delta_secs();
        return;
    }
    if k < shot.count {
        let due = shot.wait + shot.gap * k as f32;
        // Move the replay on a moment after the last capture, leaving the
        // rest of the gap for the scene to settle.
        let want = shot.base + shot.step * f64::from(k);
        if k > 0 && t > due - shot.gap * 0.7 && replay.t != want {
            replay.t = want;
            replay.jumped = true;
        }
        if t > due {
            let path = shot.path_for(k);
            commands
                .spawn(match &offscreen {
                    Some(o) => Screenshot::image(o.0.clone()),
                    None => Screenshot::primary_window(),
                })
                .observe(save_to_disk(path));
            shot.taken += 1;
        }
    } else if t > shot.wait + shot.gap * (shot.count - 1) as f32 + 2.0 {
        // A busy GPU can take its time over the last one.
        let last = shot.path_for(shot.count - 1);
        let saved = last.metadata().is_ok_and(|m| {
            m.modified()
                .ok()
                .and_then(|w| w.elapsed().ok())
                .is_some_and(|d| d.as_secs_f32() > 0.5 && d.as_secs_f32() < t)
        });
        if saved || t > shot.wait + shot.gap * shot.count as f32 + 60.0 {
            exit.write(AppExit::Success);
        }
    }
}

/// Whether the drive's first clip was recorded at night, from TeslaCam's
/// `YYYY-MM-DD_HH-MM-SS` local stamp; `None` when the name has no time.
fn stamp_is_night(stamp: &str) -> Option<bool> {
    let hour: u32 = stamp.get(11..13)?.parse().ok()?;
    Some(!(7..18).contains(&hour))
}

/// The loaded drive and the playback clock.
#[derive(Resource)]
pub struct Replay {
    pub drive: Drive,
    pub samples: Vec<Sample>,
    pub track: Track,
    /// Current drive time, seconds.
    pub t: f64,
    pub start: f64,
    pub end: f64,
    pub playing: bool,
    pub speed: f64,
    /// Set when the clock jumps, so the video restarts.
    pub jumped: bool,
    /// Camera shown in the video panel.
    pub camera: Cam,
}

impl Replay {
    /// The latest sample at or before `t`.
    pub fn sample(&self) -> &Sample {
        let i = self.samples.partition_point(|s| s.t_s <= self.t);
        &self.samples[i.saturating_sub(1)]
    }

    /// Play or pause; playing from the end starts over.
    pub fn toggle_play(&mut self) {
        if !self.playing && self.t >= self.end {
            let s = self.start;
            self.seek(s);
        }
        self.playing = !self.playing;
    }

    /// Next playback speed in the 0.25x to 16x cycle.
    pub fn cycle_speed(&mut self) {
        self.speed = if self.speed >= 16.0 {
            0.25
        } else {
            self.speed * 2.0
        };
    }

    pub fn seek(&mut self, t: f64) {
        self.t = t.clamp(self.start, self.end);
        self.jumped = true;
    }

    /// Video files of `camera` across the drive, in time order.
    pub fn video_files(&self, camera: Cam) -> Vec<video::VideoFile> {
        self.drive
            .clips
            .iter()
            .filter_map(|set| {
                let f = set.files.iter().find(|f| f.camera == camera)?;
                Some(video::VideoFile {
                    start_s: set.file_start_s(f),
                    path: PathBuf::from(&f.path),
                })
            })
            .collect()
    }
}

fn main() -> Result<()> {
    let args = Args::parse();
    let drive = tdash_ingest::read_drive(&args.drive)?;
    let samples = tdash_ingest::read_telemetry(&args.drive)?;
    if samples.is_empty() {
        bail!("{} has no telemetry samples", args.drive.display());
    }
    let track = Track::from_samples(&samples);
    let start = samples[0].t_s;
    let end = samples.last().ok_or_else(|| anyhow!("no samples"))?.t_s;
    let camera = if drive.cameras.contains(&Cam::Front) {
        Cam::Front
    } else {
        *drive
            .cameras
            .first()
            .ok_or_else(|| anyhow!("drive lists no cameras"))?
    };
    let replay = Replay {
        t: (start + args.start).clamp(start, end),
        start,
        end,
        playing: args.shot.is_none(),
        speed: 1.0,
        jumped: true,
        camera,
        drive,
        samples,
        track,
    };
    let title = format!("tdash: {}", replay.drive.id);
    let night = if args.night {
        true
    } else if args.day {
        false
    } else {
        replay
            .drive
            .clips
            .first()
            .and_then(|c| stamp_is_night(&c.stamp))
            .unwrap_or(false)
    };

    let real = real::Real::load(&args.drive, &replay.track);
    let mut objects = objects::Objects::load(&args.drive);
    objects.drop_props(&real, &replay.track);
    objects.drop_doubles(&replay.track);

    let mut app = App::new();
    let plugins = DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window {
            title,
            resolution: (1600, 900).into(),
            // macOS: the scene runs under a see-through title bar,
            // which still drags the window.
            titlebar_transparent: true,
            fullsize_content_view: true,
            titlebar_show_title: false,
            ..default()
        }),
        ..default()
    });
    if args.offscreen {
        // The window entity stays, for its size, but nothing opens it.
        app.add_plugins(plugins.disable::<WinitPlugin>())
            .add_plugins(ScheduleRunnerPlugin::run_loop(Duration::ZERO))
            .add_systems(PostStartup, draw_offscreen);
    } else {
        app.add_plugins(plugins);
    }
    app.add_plugins(FrameTimeDiagnosticsPlugin::default())
        .insert_resource(replay)
        .insert_resource(scene::Look {
            night,
            overcast: !night && real.any(),
        })
        .insert_resource(lanes::ModelLanes::load(&args.drive))
        .insert_resource(objects)
        .insert_resource(real)
        .insert_resource(groundcam::FrontMasks::load(&args.drive))
        .add_plugins((
            prefs::PrefsPlugin,
            scene::ScenePlugin,
            road::RoadPlugin::new(args.drive.clone()),
            atlas::AtlasPlugin::new(&args.drive),
            camera::CameraPlugin,
            glass::GlassPlugin,
            groundcam::GroundCamPlugin,
            lanes::LanesPlugin,
            lights::LightsPlugin::new(&args.drive),
            objects::ObjectsPlugin,
            splats::SplatsPlugin::new(&args.drive),
            plants::PlantsPlugin::new(&args.drive),
            surround::SurroundPlugin::new(&args.drive),
            hud::HudPlugin,
            layers::LayersPlugin(args.layer),
        ))
        .add_systems(Update, (keys, advance_clock).chain())
        .add_systems(PostUpdate, |mut r: ResMut<Replay>| r.jumped = false)
        .add_systems(Last, log_frame_time)
        .add_systems(Update, shoot.run_if(resource_exists::<Shot>));
    if let Some(path) = args.shot.clone() {
        let base = app.world().resource::<Replay>().t;
        app.insert_resource(Shot {
            path,
            views: args.shot_view,
            wait: 6.0,
            gap: args.shot_gap,
            count: args.shots.max(1),
            taken: 0,
            base,
            step: args.shot_step,
            clean: args.shot_clean,
        });
    }
    app.run();
    Ok(())
}

fn advance_clock(time: Res<Time>, mut r: ResMut<Replay>) {
    if r.playing {
        r.t += time.delta_secs_f64() * r.speed;
        if r.t >= r.end {
            r.t = r.end;
            r.playing = false;
        }
    }
}

fn keys(keys: Res<ButtonInput<KeyCode>>, mut r: ResMut<Replay>) {
    if keys.just_pressed(KeyCode::Space) {
        r.toggle_play();
    }
    let step = if keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight) {
        30.0
    } else {
        5.0
    };
    if keys.just_pressed(KeyCode::ArrowRight) {
        let t = r.t + step;
        r.seek(t);
    }
    if keys.just_pressed(KeyCode::ArrowLeft) {
        let t = r.t - step;
        r.seek(t);
    }
    if keys.just_pressed(KeyCode::Home) {
        let s = r.start;
        r.seek(s);
    }
    if keys.just_pressed(KeyCode::ArrowUp) {
        r.speed = (r.speed * 2.0).min(16.0);
    }
    if keys.just_pressed(KeyCode::ArrowDown) {
        r.speed = (r.speed / 2.0).max(0.125);
    }
    if keys.just_pressed(KeyCode::KeyC) {
        let cams = &r.drive.cameras;
        let i = cams.iter().position(|&c| c == r.camera).unwrap_or(0);
        r.camera = cams[(i + 1) % cams.len()];
    }
}

/// Logs the average frame time every 10 s, for the report.
fn log_frame_time(time: Res<Time>, store: Res<DiagnosticsStore>, mut last: Local<f32>) {
    let now = time.elapsed_secs();
    if now - *last < 10.0 {
        return;
    }
    *last = now;
    if let Some(d) = store.get(&FrameTimeDiagnosticsPlugin::FRAME_TIME)
        && let (Some(avg), Some(fps)) = (
            d.average(),
            store
                .get(&FrameTimeDiagnosticsPlugin::FPS)
                .and_then(|f| f.average()),
        )
    {
        info!("frame time {avg:.1} ms ({fps:.0} fps)");
    }
}
