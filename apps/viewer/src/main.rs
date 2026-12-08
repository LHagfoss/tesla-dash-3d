//! Replay an ingested drive in 3D: the car on its path, a synced camera
//! video and a telemetry overlay. Reads a drive folder written by
//! `tdash ingest`.

// Bevy systems take their data as many typed parameters by design.
#![allow(clippy::type_complexity, clippy::too_many_arguments)]

mod car;
mod groundcam;
mod hud;
mod scene;
mod video;

use anyhow::{Result, anyhow, bail};
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use clap::Parser;
use std::path::PathBuf;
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
        playing: true,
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

    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title,
                resolution: (1600, 900).into(),
                ..default()
            }),
            ..default()
        }))
        .insert_resource(replay)
        .insert_resource(scene::Look { night })
        .init_resource::<Scrubbing>()
        .add_plugins((
            scene::ScenePlugin,
            groundcam::GroundCamPlugin,
            hud::HudPlugin,
        ))
        .add_systems(Update, (keys, timeline_scrub, advance_clock).chain())
        .add_systems(PostUpdate, |mut r: ResMut<Replay>| r.jumped = false)
        .run();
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
        if r.t >= r.end {
            let s = r.start;
            r.seek(s);
        }
        r.playing = !r.playing;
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

/// Whether a drag that began on the timeline is in progress.
#[derive(Resource, Default)]
pub struct Scrubbing(pub bool);

/// Height of the clickable timeline strip at the bottom of the window.
pub const TIMELINE_PX: f32 = 28.0;

/// Whether the cursor is over the timeline strip.
pub fn over_timeline(window: &Window) -> Option<f32> {
    let p = window.cursor_position()?;
    (p.y >= window.height() - TIMELINE_PX).then(|| (p.x / window.width()).clamp(0.0, 1.0))
}

fn timeline_scrub(
    window: Single<&Window, With<PrimaryWindow>>,
    buttons: Res<ButtonInput<MouseButton>>,
    mut r: ResMut<Replay>,
    mut scrubbing: ResMut<Scrubbing>,
) {
    if buttons.just_pressed(MouseButton::Left) {
        scrubbing.0 = over_timeline(&window).is_some();
    }
    if !buttons.pressed(MouseButton::Left) {
        scrubbing.0 = false;
    }
    if scrubbing.0
        && let Some(p) = window.cursor_position()
    {
        let f = (p.x / window.width()).clamp(0.0, 1.0) as f64;
        let t = r.start + f * (r.end - r.start);
        r.seek(t);
    }
}

/// Mouse input for the orbit camera, shared with `scene`.
pub fn mouse_look(
    motion: &AccumulatedMouseMotion,
    scroll: &AccumulatedMouseScroll,
    buttons: &ButtonInput<MouseButton>,
    window: &Window,
) -> (Vec2, f32) {
    let on_bar = over_timeline(window).is_some();
    let drag =
        if !on_bar && (buttons.pressed(MouseButton::Left) || buttons.pressed(MouseButton::Right)) {
            motion.delta
        } else {
            Vec2::ZERO
        };
    (drag, scroll.delta.y)
}
