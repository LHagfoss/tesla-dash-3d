//! Overlay: driving card, synced camera video, timeline with the assisted
//! stretches, and a key help line.

use crate::Replay;
use crate::camera::Rig;
use crate::scene::ASSIST_BLUE;
use crate::video::{VideoFeed, VideoFile};
use bevy::asset::RenderAssetUsages;
use bevy::picking::hover::Hovered;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use bevy::ui::RelativeCursorPosition;
use bevy::ui_widgets::{Activate, Button};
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
        app.init_resource::<Scrub>()
            .add_systems(Startup, setup)
            .add_observer(activate)
            .add_systems(Update, scrub.before(crate::advance_clock))
            .add_systems(
                Update,
                (readout, transport, video, help, hover).after(crate::advance_clock),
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
struct Help;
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
    commands
        .spawn((bg, node, RelativeCursorPosition::default()))
        .with_children(|c| {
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
    commands
        .spawn((
            bg,
            node,
            Button,
            Hovered::default(),
            Act::Camera,
            RelativeCursorPosition::default(),
        ))
        .with_children(|c| {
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

    // Key help, bottom left above the bar.
    commands.spawn((
        Help,
        Text::new(""),
        f.regular(13.0),
        TextColor(FAINT),
        Node {
            position_type: PositionType::Absolute,
            left: px(24),
            bottom: px(BAR_H + 30.0),
            ..default()
        },
    ));

    transport_bar(&mut commands, &f, &replay, &mut images);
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
    time: Res<Time>,
    mut texts: ParamSet<(
        Single<&mut Text, With<Speed>>,
        Single<(&mut Text, &mut TextColor), With<Assist>>,
        Single<&mut Text, With<Detail>>,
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
         G camera on road  ·  [ ] pitch  ·  ; ' height  ·  drag turn  ·  right drag pan  ·  \
         scroll or pinch zoom  ·  R reset view  ·  H hide"
            .into()
    } else {
        "H keys".into()
    };
}

fn mmss(s: f64) -> String {
    let s = s.max(0.0);
    format!("{}:{:02}", (s / 60.0) as u64, (s % 60.0) as u64)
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

// Transport bar: play button, times, the timeline and the speed and view
// buttons, in one card along the bottom.

/// Height of the bar card, logical pixels.
const BAR_H: f32 = 56.0;
const RAIL: Color = Color::srgba(1.0, 1.0, 1.0, 0.16);
const PLAYED: Color = Color::srgba(1.0, 1.0, 1.0, 0.82);
const BUTTON: Color = Color::srgba(1.0, 1.0, 1.0, 0.07);
const BUTTON_HOVER: Color = Color::srgba(1.0, 1.0, 1.0, 0.16);

/// What a clickable overlay element does.
#[derive(Component, Clone, Copy, PartialEq, Eq)]
enum Act {
    Play,
    Speed,
    View,
    Camera,
}

#[derive(Component)]
struct PlayIcon;
#[derive(Component)]
struct PauseIcon;
#[derive(Component)]
struct Elapsed;
#[derive(Component)]
struct Total;
#[derive(Component)]
struct SpeedLabel;
#[derive(Component)]
struct ViewLabel;
/// The timeline's hit area: taller than the rail so it is easy to grab.
#[derive(Component)]
struct Track;
#[derive(Component)]
struct Rail;
#[derive(Component)]
struct Played;
#[derive(Component)]
struct Knob;
#[derive(Component)]
struct Tip;
#[derive(Component)]
struct TipText;

/// Assisted stretches of the drive, as drive times.
#[derive(Resource)]
struct Assisted(Vec<(f64, f64)>);

/// Timeline drag state.
#[derive(Resource, Default)]
struct Scrub {
    active: bool,
    /// Last time sought to, and when (real seconds), to limit decoder restarts.
    sought: f64,
    at: f64,
    /// Eased hover amount, 0 to 1, for the rail and knob size.
    hover: f32,
}

fn transport_bar(commands: &mut Commands, f: &Fonts, replay: &Replay, images: &mut Assets<Image>) {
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
    let span = (replay.end - replay.start).max(1e-9);
    let play = images.add(play_icon(48));

    let pill = |w: f32| Node {
        min_width: px(w),
        height: px(32),
        padding: UiRect::axes(px(12), px(0)),
        justify_content: JustifyContent::Center,
        align_items: AlignItems::Center,
        border_radius: BorderRadius::all(px(16)),
        ..default()
    };

    commands
        .spawn((
            BackgroundColor(CARD),
            RelativeCursorPosition::default(),
            Node {
                position_type: PositionType::Absolute,
                left: px(18),
                right: px(18),
                bottom: px(18),
                height: px(BAR_H),
                padding: UiRect::axes(px(10), px(0)),
                align_items: AlignItems::Center,
                column_gap: px(14),
                border_radius: BorderRadius::all(px(BAR_H / 2.0)),
                ..default()
            },
        ))
        .with_children(|bar| {
            // Play / pause.
            bar.spawn((
                Button,
                Hovered::default(),
                Act::Play,
                BackgroundColor(BUTTON),
                Node {
                    width: px(38),
                    height: px(38),
                    justify_content: JustifyContent::Center,
                    align_items: AlignItems::Center,
                    column_gap: px(4),
                    border_radius: BorderRadius::all(px(19)),
                    ..default()
                },
            ))
            .with_children(|b| {
                b.spawn((
                    PlayIcon,
                    ImageNode::new(play),
                    Node {
                        width: px(16),
                        height: px(16),
                        margin: UiRect::left(px(2)),
                        ..default()
                    },
                ));
                for _ in 0..2 {
                    b.spawn((
                        PauseIcon,
                        BackgroundColor(TEXT),
                        Node {
                            width: px(4),
                            height: px(14),
                            border_radius: BorderRadius::all(px(1)),
                            ..default()
                        },
                    ));
                }
            });

            bar.spawn((
                Elapsed,
                Text::new("0:00"),
                f.regular(14.0),
                TextColor(TEXT),
                Node {
                    min_width: px(40),
                    ..default()
                },
            ));

            // Timeline.
            bar.spawn((
                Track,
                RelativeCursorPosition::default(),
                Node {
                    flex_grow: 1.0,
                    height: px(BAR_H),
                    ..default()
                },
            ))
            .with_children(|t| {
                t.spawn((
                    Rail,
                    BackgroundColor(RAIL),
                    Node {
                        position_type: PositionType::Absolute,
                        left: px(0),
                        right: px(0),
                        top: percent(50),
                        height: px(4),
                        margin: UiRect::top(px(-2)),
                        border_radius: BorderRadius::all(px(3)),
                        overflow: Overflow::clip(),
                        ..default()
                    },
                ))
                .with_children(|rail| {
                    for &(a, b) in &assisted {
                        rail.spawn((
                            BackgroundColor(ASSIST_BLUE.with_alpha(0.6)),
                            Node {
                                position_type: PositionType::Absolute,
                                left: percent(((a - replay.start) / span * 100.0) as f32),
                                width: percent(((b - a) / span * 100.0) as f32),
                                height: percent(100),
                                ..default()
                            },
                        ));
                    }
                    rail.spawn((
                        Played,
                        BackgroundColor(PLAYED),
                        Node {
                            position_type: PositionType::Absolute,
                            width: percent(0),
                            height: percent(100),
                            ..default()
                        },
                    ));
                });
                t.spawn((
                    Knob,
                    BackgroundColor(Color::WHITE),
                    BoxShadow::new(Color::BLACK.with_alpha(0.4), px(0), px(1), px(0), px(4)),
                    Node {
                        position_type: PositionType::Absolute,
                        top: percent(50),
                        width: px(12),
                        height: px(12),
                        margin: UiRect::new(px(-6), px(0), px(-6), px(0)),
                        border_radius: BorderRadius::all(px(8)),
                        ..default()
                    },
                ));
                t.spawn((
                    Tip,
                    Visibility::Hidden,
                    Node {
                        position_type: PositionType::Absolute,
                        bottom: percent(78),
                        width: px(160),
                        margin: UiRect::left(px(-80)),
                        justify_content: JustifyContent::Center,
                        ..default()
                    },
                ))
                .with_children(|tip| {
                    tip.spawn((
                        BackgroundColor(Color::srgba(0.05, 0.06, 0.075, 0.92)),
                        Node {
                            padding: UiRect::axes(px(9), px(4)),
                            border_radius: BorderRadius::all(px(7)),
                            ..default()
                        },
                    ))
                    .with_children(|b| {
                        b.spawn((TipText, Text::new(""), f.regular(12.0), TextColor(TEXT)));
                    });
                });
            });

            bar.spawn((
                Total,
                Text::new(mmss(span)),
                f.regular(14.0),
                TextColor(DIM),
                Node {
                    min_width: px(40),
                    ..default()
                },
            ));
            bar.spawn((
                Button,
                Hovered::default(),
                Act::Speed,
                BackgroundColor(BUTTON),
                pill(52.0),
            ))
            .with_children(|b| {
                b.spawn((SpeedLabel, Text::new("1×"), f.bold(13.0), TextColor(TEXT)));
            });
            bar.spawn((
                Button,
                Hovered::default(),
                Act::View,
                BackgroundColor(BUTTON),
                pill(76.0),
            ))
            .with_children(|b| {
                b.spawn((ViewLabel, Text::new(""), f.bold(13.0), TextColor(TEXT)));
            });
        });
    commands.insert_resource(Assisted(assisted));
}

/// A rounded play triangle, white on transparent, anti-aliased.
fn play_icon(n: u32) -> Image {
    let s = n as f32;
    let pts = [
        Vec2::new(0.2, 0.1) * s,
        Vec2::new(0.2, 0.9) * s,
        Vec2::new(0.9, 0.5) * s,
    ];
    let mut data = vec![0u8; (n * n * 4) as usize];
    for y in 0..n {
        for x in 0..n {
            let p = Vec2::new(x as f32 + 0.5, y as f32 + 0.5);
            // Signed distance to the triangle (inside is positive), with
            // a small inset so the corners read as rounded.
            let mut d = f32::MAX;
            for i in 0..3 {
                let (a, b) = (pts[i], pts[(i + 1) % 3]);
                let e = (b - a).normalize();
                let inward = Vec2::new(-e.y, e.x);
                d = d.min((p - a).dot(inward));
            }
            let alpha = (d - 1.0).clamp(0.0, 1.0);
            let i = ((y * n + x) * 4) as usize;
            data[i..i + 4].copy_from_slice(&[255, 255, 255, (alpha * 255.0) as u8]);
        }
    }
    let mut img = blank(n, n);
    img.data = Some(data);
    img
}

fn activate(ev: On<Activate>, acts: Query<&Act>, mut replay: ResMut<Replay>, mut rig: ResMut<Rig>) {
    let Ok(act) = acts.get(ev.entity) else {
        return;
    };
    match act {
        Act::Play => replay.toggle_play(),
        Act::Speed => replay.cycle_speed(),
        Act::View => rig.cycle = true,
        Act::Camera => {
            let cams = &replay.drive.cameras;
            let k = cams.iter().position(|&c| c == replay.camera).unwrap_or(0);
            replay.camera = cams[(k + 1) % cams.len()];
        }
    }
}

fn hover(mut q: Query<(&Hovered, &Act, &mut BackgroundColor), Changed<Hovered>>) {
    for (h, act, mut bg) in &mut q {
        if *act != Act::Camera {
            bg.0 = if h.get() { BUTTON_HOVER } else { BUTTON };
        }
    }
}

/// Drag on the timeline to seek. Decoders restart on every seek, so while
/// dragging seek at most every 60 ms.
fn scrub(
    time: Res<Time>,
    mouse: Res<ButtonInput<MouseButton>>,
    track: Single<&RelativeCursorPosition, With<Track>>,
    mut replay: ResMut<Replay>,
    mut s: ResMut<Scrub>,
) {
    let x = track.normalized.map(|p| (p.x + 0.5).clamp(0.0, 1.0) as f64);
    if mouse.just_pressed(MouseButton::Left) && track.cursor_over() {
        s.active = true;
    }
    if !s.active {
        return;
    }
    let released = !mouse.pressed(MouseButton::Left);
    if let Some(x) = x {
        let t = replay.start + x * (replay.end - replay.start);
        let now = time.elapsed_secs_f64();
        if released || ((t - s.sought).abs() > 0.05 && now - s.at > 0.06) {
            replay.seek(t);
            s.sought = t;
            s.at = now;
        }
    }
    if released {
        s.active = false;
    }
}

fn transport(
    time: Res<Time>,
    replay: Res<Replay>,
    rig: Res<Rig>,
    assisted: Res<Assisted>,
    mut s: ResMut<Scrub>,
    track: Single<&RelativeCursorPosition, With<Track>>,
    mut texts: ParamSet<(
        Single<&mut Text, With<Elapsed>>,
        Single<&mut Text, With<SpeedLabel>>,
        Single<&mut Text, With<ViewLabel>>,
        Single<&mut Text, With<TipText>>,
    )>,
    mut nodes: ParamSet<(
        Single<&mut Node, With<Played>>,
        Single<&mut Node, With<Knob>>,
        Single<&mut Node, With<Rail>>,
        Single<(&mut Node, &mut Visibility), With<Tip>>,
    )>,
    mut play: Single<&mut Visibility, (With<PlayIcon>, Without<Tip>)>,
    mut pause: Query<&mut Visibility, (With<PauseIcon>, Without<PlayIcon>, Without<Tip>)>,
) {
    let span = (replay.end - replay.start).max(1e-9);
    let f = ((replay.t - replay.start) / span).clamp(0.0, 1.0) as f32;
    let hovering = track.cursor_over() || s.active;
    let k = 1.0 - (-time.delta_secs() * 14.0).exp();
    s.hover += (f32::from(u8::from(hovering)) - s.hover) * k;
    let h = s.hover;

    nodes.p0().width = percent(f * 100.0);
    {
        let mut knob = nodes.p1();
        let d = 12.0 + 4.0 * h;
        knob.left = percent(f * 100.0);
        knob.width = px(d);
        knob.height = px(d);
        knob.margin = UiRect::new(px(-d / 2.0), px(0), px(-d / 2.0), px(0));
    }
    {
        let mut rail = nodes.p2();
        let t = 4.0 + 3.0 * h;
        rail.height = px(t);
        rail.margin = UiRect::top(px(-t / 2.0));
    }

    // Hover tip: the time under the cursor, and the assist state there.
    let x = track.normalized.map(|p| (p.x + 0.5).clamp(0.0, 1.0));
    match x.filter(|_| hovering) {
        Some(x) => {
            let t = replay.start + f64::from(x) * span;
            let on = assisted.0.iter().any(|&(a, b)| t >= a && t <= b);
            let tag = if on { "  ·  assisted" } else { "" };
            texts.p3().0 = format!("{}{tag}", mmss(t - replay.start));
            let mut tip = nodes.p3();
            tip.0.left = percent(x * 100.0);
            *tip.1 = Visibility::Inherited;
        }
        None => *nodes.p3().1 = Visibility::Hidden,
    }

    texts.p0().0 = mmss(replay.t - replay.start);
    texts.p1().0 = match replay.speed {
        s if s < 1.0 => format!("{s}×"),
        s => format!("{s:.0}×"),
    };
    texts.p2().0 = rig.view.name().into();
    **play = if replay.playing {
        Visibility::Hidden
    } else {
        Visibility::Inherited
    };
    for mut v in &mut pause {
        *v = if replay.playing {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        };
    }
}
