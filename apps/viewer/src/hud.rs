//! Overlay: driving card, synced camera video, timeline with the assisted
//! stretches, and a key help line.

use crate::scene::{ASSIST_BLUE, Rig};
use crate::video::{VideoFeed, VideoFile};
use crate::{Replay, TIMELINE_PX};
use bevy::asset::RenderAssetUsages;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use tdash_core::{Autopilot, Camera as Cam, Gear};

/// Width of the video panel, logical pixels.
const PANEL_W: f32 = 520.0;
/// Restart the decoder when the shown frame lags playback by this much.
const MAX_LAG_S: f64 = 1.0;

const CARD: Color = Color::srgba(0.05, 0.06, 0.075, 0.72);
const TEXT: Color = Color::srgb(0.95, 0.96, 0.97);
const DIM: Color = Color::srgba(0.78, 0.81, 0.86, 0.7);
const FAINT: Color = Color::srgba(0.78, 0.81, 0.86, 0.32);
const GREEN: Color = Color::srgb(0.2, 0.85, 0.4);
const RED: Color = Color::srgb(0.95, 0.25, 0.22);

pub struct HudPlugin;

impl Plugin for HudPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, setup).add_systems(
            Update,
            (readout, timeline, video, help).after(crate::advance_clock),
        );
    }
}

#[derive(Component)]
struct Speed;
#[derive(Component)]
struct GearLetter(Gear);
#[derive(Component)]
struct Assist;
#[derive(Component)]
struct AssistDot;
#[derive(Component)]
struct Detail;
#[derive(Component)]
struct Brake;
#[derive(Component)]
struct Blinker(bool);
#[derive(Component)]
struct Clock;
#[derive(Component)]
struct Help;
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

#[derive(Resource)]
struct Fonts {
    light: Handle<Font>,
    regular: Handle<Font>,
    bold: Handle<Font>,
}

impl Fonts {
    fn light(&self, px: f32) -> TextFont {
        font(&self.light, px)
    }
    fn regular(&self, px: f32) -> TextFont {
        font(&self.regular, px)
    }
    fn bold(&self, px: f32) -> TextFont {
        font(&self.bold, px)
    }
}

fn font(h: &Handle<Font>, px: f32) -> TextFont {
    TextFont {
        font: h.clone().into(),
        font_size: FontSize::Px(px),
        ..default()
    }
}

fn card() -> (BackgroundColor, Node) {
    (
        BackgroundColor(CARD),
        Node {
            flex_direction: FlexDirection::Column,
            padding: UiRect::axes(px(20), px(14)),
            row_gap: px(6),
            border_radius: BorderRadius::all(px(16)),
            ..default()
        },
    )
}

fn setup(
    mut commands: Commands,
    mut fonts: ResMut<Assets<Font>>,
    replay: Res<Replay>,
    mut images: ResMut<Assets<Image>>,
) {
    // Inter (SIL OFL 1.1, assets/fonts/OFL.txt), built into the binary.
    let mut load = |bytes: &[u8]| fonts.add(Font::from_bytes(bytes.to_vec()));
    let f = Fonts {
        light: load(include_bytes!("../assets/fonts/Inter-Light.ttf")),
        regular: load(include_bytes!("../assets/fonts/Inter-Regular.ttf")),
        bold: load(include_bytes!("../assets/fonts/Inter-SemiBold.ttf")),
    };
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

    // Driving card, top left.
    let (bg, mut node) = card();
    node.position_type = PositionType::Absolute;
    node.top = px(18);
    node.left = px(18);
    node.min_width = px(250);
    commands.spawn((bg, node)).with_children(|c| {
        c.spawn(Node {
            column_gap: px(14),
            ..default()
        })
        .with_children(|row| {
            for g in [Gear::Park, Gear::Reverse, Gear::Neutral, Gear::Drive] {
                let l = match g {
                    Gear::Park => "P",
                    Gear::Reverse => "R",
                    Gear::Neutral => "N",
                    Gear::Drive => "D",
                };
                row.spawn((GearLetter(g), Text::new(l), f.bold(15.0), TextColor(FAINT)));
            }
            row.spawn(Node {
                flex_grow: 1.0,
                ..default()
            });
            row.spawn((
                Blinker(true),
                Text::new("←"),
                f.bold(17.0),
                TextColor(FAINT),
            ));
            row.spawn((
                Blinker(false),
                Text::new("→"),
                f.bold(17.0),
                TextColor(FAINT),
            ));
        });
        c.spawn(Node {
            align_items: AlignItems::Baseline,
            column_gap: px(8),
            ..default()
        })
        .with_children(|row| {
            row.spawn((Speed, Text::new("--"), f.light(72.0), TextColor(TEXT)));
            row.spawn((Text::new("km/h"), f.regular(16.0), TextColor(DIM)));
        });
        c.spawn(Node {
            align_items: AlignItems::Center,
            column_gap: px(8),
            ..default()
        })
        .with_children(|row| {
            row.spawn((
                AssistDot,
                Node {
                    width: px(9),
                    height: px(9),
                    border_radius: BorderRadius::all(px(5)),
                    ..default()
                },
                BackgroundColor(FAINT),
            ));
            row.spawn((Assist, Text::new(""), f.bold(16.0), TextColor(TEXT)));
            row.spawn(Node {
                flex_grow: 1.0,
                ..default()
            });
            row.spawn((
                Brake,
                Text::new("BRAKE"),
                f.bold(12.0),
                TextColor(RED),
                Visibility::Hidden,
            ));
        });
        c.spawn((Detail, Text::new(""), f.regular(14.0), TextColor(DIM)));
    });

    // Camera card, top right.
    let (bg, mut node) = card();
    node.position_type = PositionType::Absolute;
    node.top = px(18);
    node.right = px(18);
    node.padding = UiRect::all(px(8));
    commands.spawn((bg, node)).with_children(|c| {
        c.spawn((
            Panel,
            ImageNode::new(image),
            Node {
                width: px(PANEL_W),
                height: px(PANEL_W * 10.0 / 16.0),
                border_radius: BorderRadius::all(px(10)),
                ..default()
            },
        ));
        c.spawn((
            PanelLabel,
            Text::new(""),
            f.regular(13.0),
            TextColor(DIM),
            Node {
                margin: UiRect::axes(px(6), px(2)),
                ..default()
            },
        ));
    });

    // Clock and key help, bottom left.
    commands
        .spawn(Node {
            position_type: PositionType::Absolute,
            left: px(20),
            bottom: px(TIMELINE_PX + 10.0),
            flex_direction: FlexDirection::Column,
            row_gap: px(4),
            ..default()
        })
        .with_children(|c| {
            c.spawn((Help, Text::new(""), f.regular(13.0), TextColor(FAINT)));
            c.spawn((Clock, Text::new(""), f.regular(15.0), TextColor(DIM)));
        });

    // Timeline: the assisted stretches in blue, the played part brighter.
    let span = (replay.end - replay.start).max(1e-9);
    let mut assisted: Vec<(f64, f64)> = Vec::new();
    for s in &replay.samples {
        if s.autopilot == Autopilot::None {
            continue;
        }
        match assisted.last_mut() {
            Some(last) if s.t_s - last.1 < 0.5 => last.1 = s.t_s,
            _ => assisted.push((s.t_s, s.t_s)),
        }
    }
    commands
        .spawn(Node {
            position_type: PositionType::Absolute,
            left: px(0),
            right: px(0),
            bottom: px(0),
            height: px(TIMELINE_PX),
            padding: UiRect::axes(px(20), px(11)),
            ..default()
        })
        .with_children(|c| {
            c.spawn((
                Node {
                    width: percent(100),
                    height: percent(100),
                    border_radius: BorderRadius::all(px(3)),
                    ..default()
                },
                BackgroundColor(Color::srgba(1.0, 1.0, 1.0, 0.14)),
            ))
            .with_children(|bar| {
                for (a, b) in assisted {
                    bar.spawn((
                        Node {
                            position_type: PositionType::Absolute,
                            left: percent(((a - replay.start) / span * 100.0) as f32),
                            width: percent(((b - a) / span * 100.0) as f32),
                            height: percent(100),
                            ..default()
                        },
                        BackgroundColor(ASSIST_BLUE.with_alpha(0.45)),
                    ));
                }
                bar.spawn((
                    TimelineFill,
                    Node {
                        position_type: PositionType::Absolute,
                        width: percent(0),
                        height: percent(100),
                        border_radius: BorderRadius::all(px(3)),
                        ..default()
                    },
                    BackgroundColor(Color::srgba(1.0, 1.0, 1.0, 0.55)),
                ));
            });
        });
    commands.insert_resource(f);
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
    time: Res<Time>,
    mut texts: ParamSet<(
        Single<&mut Text, With<Speed>>,
        Single<(&mut Text, &mut TextColor), With<Assist>>,
        Single<&mut Text, With<Detail>>,
        Single<&mut Text, With<Clock>>,
    )>,
    mut gears: Query<(&GearLetter, &mut TextColor), Without<Assist>>,
    mut blinkers: Query<(&Blinker, &mut TextColor), (Without<GearLetter>, Without<Assist>)>,
    mut dot: Single<&mut BackgroundColor, With<AssistDot>>,
    mut brake: Single<&mut Visibility, With<Brake>>,
) {
    let s = replay.sample();
    let kmh = f64::from(s.speed_mps) * 3.6;
    texts.p0().0 = format!("{kmh:.0}");

    for (g, mut c) in &mut gears {
        c.0 = if g.0 == s.gear { TEXT } else { FAINT };
    }
    let blink_on = (time.elapsed_secs() * 3.0).fract() < 0.55;
    for (b, mut c) in &mut blinkers {
        let on = if b.0 { s.blinker_left } else { s.blinker_right };
        c.0 = if on && blink_on { GREEN } else { FAINT };
    }

    let (label, color) = match s.autopilot {
        Autopilot::None => ("Manual", FAINT),
        Autopilot::SelfDriving => ("Self-driving", ASSIST_BLUE),
        Autopilot::Autosteer => ("Autosteer", ASSIST_BLUE),
        Autopilot::Tacc => ("Cruise control", ASSIST_BLUE),
    };
    {
        let mut a = texts.p1();
        a.0.0 = label.into();
        a.1.0 = if s.autopilot == Autopilot::None {
            DIM
        } else {
            TEXT
        };
    }
    dot.0 = color;
    **brake = if s.brake {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    };

    let steer = match s.steering_deg {
        d if d > 0.5 => format!("{d:.0}° right"),
        d if d < -0.5 => format!("{:.0}° left", -d),
        _ => "straight".into(),
    };
    texts.p2().0 = format!(
        "{:.0} mph  ·  steering {steer}  ·  pedal {:.0}%",
        kmh / 1.609_344,
        s.accelerator,
    );

    let state = if replay.playing { "" } else { "  ·  paused" };
    texts.p3().0 = format!(
        "{} / {}  ·  {}×  ·  {:?} view{state}",
        mmss(replay.t - replay.start),
        mmss(replay.end - replay.start),
        replay.speed,
        rig.view,
    );
}

fn help(
    keys: Res<ButtonInput<KeyCode>>,
    mut shown: Local<bool>,
    mut text: Single<&mut Text, With<Help>>,
) {
    if keys.just_pressed(KeyCode::KeyH) {
        *shown = !*shown;
    }
    text.0 = if *shown {
        "Space play  ·  ←/→ 5 s (Shift 30 s)  ·  ↑/↓ speed  ·  C camera  ·  V view  ·  \
         G camera on road  ·  [ ] pitch  ·  ; ' height  ·  drag orbit  ·  scroll zoom  ·  H hide"
            .into()
    } else {
        "H keys".into()
    };
}

fn mmss(s: f64) -> String {
    let s = s.max(0.0);
    format!("{}:{:02}", (s / 60.0) as u64, (s % 60.0) as u64)
}

fn timeline(replay: Res<Replay>, mut fill: Single<&mut Node, With<TimelineFill>>) {
    let f = (replay.t - replay.start) / (replay.end - replay.start).max(1e-9);
    fill.width = percent((f * 100.0) as f32);
}

fn camera_name(c: Cam) -> &'static str {
    match c {
        Cam::Front => "Front",
        Cam::Back => "Rear",
        Cam::LeftRepeater => "Left repeater",
        Cam::RightRepeater => "Right repeater",
        Cam::LeftPillar => "Left pillar",
        Cam::RightPillar => "Right pillar",
    }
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
    let name = camera_name(replay.camera);
    label.0 = if missing {
        format!("{name} camera  ·  not on disk")
    } else {
        format!("{name} camera  ·  C to switch")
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
