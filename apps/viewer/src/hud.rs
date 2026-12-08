//! Overlay: telemetry readout, timeline and the synced camera video.

use crate::video::{VideoFeed, VideoFile};
use crate::{Replay, TIMELINE_PX, scene::Rig};
use bevy::asset::RenderAssetUsages;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use tdash_core::{Autopilot, Camera as Cam, Gear};

/// Width of the video panel, logical pixels.
const PANEL_W: f32 = 520.0;
/// Restart the decoder when the shown frame lags playback by this much.
const MAX_LAG_S: f64 = 1.0;

pub struct HudPlugin;

impl Plugin for HudPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, setup).add_systems(
            Update,
            (readout, timeline, video).after(crate::advance_clock),
        );
    }
}

#[derive(Component)]
struct Speed;
#[derive(Component)]
struct Info;
#[derive(Component)]
struct Clock;
#[derive(Component)]
struct TimelineFill;
#[derive(Component)]
struct Panel;
#[derive(Component)]
struct PanelLabel;

/// Video panel state, owned by the `video` system.
#[derive(Resource)]
struct Video {
    feed: VideoFeed,
    image: Handle<Image>,
    size: (u32, u32),
    camera: Option<Cam>,
    files: Vec<VideoFile>,
    /// Drive time of the frame on screen.
    shown_t: Option<f64>,
    /// Real time of the last restart, so a slow decoder is not restarted
    /// every frame.
    last_seek: f64,
}

fn text_font(px: f32) -> TextFont {
    TextFont {
        font_size: FontSize::Px(px),
        ..default()
    }
}

fn setup(mut commands: Commands, mut images: ResMut<Assets<Image>>) {
    let image = images.add(blank(16, 10));
    commands.insert_resource(Video {
        feed: VideoFeed::spawn(),
        image: image.clone(),
        size: (16, 10),
        camera: None,
        files: Vec::new(),
        shown_t: None,
        last_seek: f64::MIN,
    });

    let dim = Color::srgba(0.8, 0.83, 0.9, 0.85);
    commands
        .spawn(Node {
            position_type: PositionType::Absolute,
            top: px(18),
            left: px(22),
            flex_direction: FlexDirection::Column,
            row_gap: px(4),
            ..default()
        })
        .with_children(|c| {
            c.spawn((Speed, Text::new("--"), text_font(54.0), TextColor::WHITE));
            c.spawn((Info, Text::new(""), text_font(17.0), TextColor(dim)));
        });

    commands
        .spawn(Node {
            position_type: PositionType::Absolute,
            top: px(18),
            right: px(18),
            flex_direction: FlexDirection::Column,
            row_gap: px(4),
            ..default()
        })
        .with_children(|c| {
            c.spawn((
                Panel,
                ImageNode::new(image),
                Node {
                    width: px(PANEL_W),
                    height: px(PANEL_W * 10.0 / 16.0),
                    ..default()
                },
            ));
            c.spawn((PanelLabel, Text::new(""), text_font(14.0), TextColor(dim)));
        });

    commands.spawn((
        Clock,
        Text::new(""),
        text_font(15.0),
        TextColor(dim),
        Node {
            position_type: PositionType::Absolute,
            left: px(22),
            bottom: px(TIMELINE_PX + 8.0),
            ..default()
        },
    ));

    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                left: px(0),
                right: px(0),
                bottom: px(0),
                height: px(TIMELINE_PX),
                padding: UiRect::axes(px(0), px(10)),
                ..default()
            },
            BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.35)),
        ))
        .with_children(|c| {
            c.spawn((
                Node {
                    width: percent(100),
                    height: percent(100),
                    ..default()
                },
                BackgroundColor(Color::srgba(1.0, 1.0, 1.0, 0.12)),
            ))
            .with_child((
                TimelineFill,
                Node {
                    width: percent(0),
                    height: percent(100),
                    ..default()
                },
                BackgroundColor(Color::srgb(0.25, 0.55, 1.0)),
            ));
        });
}

fn blank(w: u32, h: u32) -> Image {
    Image::new_fill(
        Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        &[10, 11, 14, 255],
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
    )
}

fn readout(
    replay: Res<Replay>,
    rig: Res<Rig>,
    mut speed: Single<&mut Text, (With<Speed>, Without<Info>, Without<Clock>)>,
    mut info: Single<&mut Text, (With<Info>, Without<Speed>, Without<Clock>)>,
    mut clock: Single<&mut Text, (With<Clock>, Without<Speed>, Without<Info>)>,
) {
    let s = replay.sample();
    let kmh = f64::from(s.speed_mps) * 3.6;
    speed.0 = format!("{kmh:.0} km/h");

    let gear = match s.gear {
        Gear::Park => "P",
        Gear::Drive => "D",
        Gear::Reverse => "R",
        Gear::Neutral => "N",
    };
    let assist = match s.autopilot {
        Autopilot::None => "manual",
        Autopilot::SelfDriving => "self-driving",
        Autopilot::Autosteer => "autosteer",
        Autopilot::Tacc => "cruise",
    };
    let steer = match s.steering_deg {
        d if d > 0.5 => format!("{d:.0} deg right"),
        d if d < -0.5 => format!("{:.0} deg left", -d),
        _ => "straight".into(),
    };
    let signal = match (s.blinker_left, s.blinker_right) {
        (true, true) => "  hazards",
        (true, false) => "  signal left",
        (false, true) => "  signal right",
        _ => "",
    };
    info.0 = format!(
        "{:.0} mph   gear {gear}   {assist}\nsteering {steer}\naccelerator {:.0}%{}{signal}",
        kmh / 1.609_344,
        s.accelerator,
        if s.brake { "   BRAKE" } else { "" },
    );

    let state = if replay.playing { "playing" } else { "paused" };
    clock.0 = format!(
        "{} / {}   {state} {}x   view {:?}      \
         Space play | Left/Right 5 s (Shift 30 s) | Up/Down speed | C camera | V view | \
         drag orbit | scroll zoom",
        mmss(replay.t - replay.start),
        mmss(replay.end - replay.start),
        replay.speed,
        rig.view,
    );
}

fn mmss(s: f64) -> String {
    let s = s.max(0.0);
    format!("{}:{:04.1}", (s / 60.0) as u64, s % 60.0)
}

fn timeline(replay: Res<Replay>, mut fill: Single<&mut Node, With<TimelineFill>>) {
    let f = (replay.t - replay.start) / (replay.end - replay.start).max(1e-9);
    fill.width = percent((f * 100.0) as f32);
}

fn video(
    time: Res<Time>,
    replay: Res<Replay>,
    mut v: ResMut<Video>,
    mut images: ResMut<Assets<Image>>,
    mut panel: Single<&mut Node, With<Panel>>,
    mut label: Single<&mut Text, With<PanelLabel>>,
) {
    let now = time.elapsed_secs_f64();
    let t = replay.t;
    let v = &mut *v;
    if v.camera != Some(replay.camera) {
        v.camera = Some(replay.camera);
        v.files = replay.video_files(replay.camera);
        v.shown_t = None;
        v.last_seek = f64::MIN;
    }
    let lagging = v.shown_t.is_none_or(|s| s < t - MAX_LAG_S || s > t + 0.25);
    if replay.jumped || (lagging && now - v.last_seek > MAX_LAG_S) {
        v.feed.seek(t, &v.files);
        v.last_seek = now;
        if replay.jumped {
            v.shown_t = None;
        }
    }

    let missing = v.files.iter().all(|f| !f.path.is_file());
    label.0 = if missing {
        format!("{}: video not on disk", replay.camera.file_suffix())
    } else {
        format!("{}   (C to switch camera)", replay.camera.file_suffix())
    };

    // Allow one frame of lead so a paused seek still shows its frame.
    if let Some(frame) = v.feed.poll(t + 1.0 / 30.0) {
        v.shown_t = Some(frame.t_s);
        if v.size != (frame.width, frame.height) {
            v.size = (frame.width, frame.height);
            let mut img = blank(frame.width, frame.height);
            img.data = Some(frame.rgba);
            images.insert(&v.image, img).ok();
            panel.height = px(PANEL_W * frame.height as f32 / frame.width as f32);
        } else if let Some(mut img) = images.get_mut(&v.image) {
            img.data = Some(frame.rgba);
        }
    }
}
