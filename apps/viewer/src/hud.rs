//! Overlay: driving card, synced camera video, the playback bar with the
//! assisted stretches, and a key help line. Cards are frosted glass
//! (`glass.rs`).

use crate::Replay;
use crate::camera::Rig;
use crate::glass::{Glass, GlassMaterial};
use crate::prefs::{PANEL_MIN_W, Prefs};
use crate::scene::ASSIST_BLUE;
use crate::video::{VideoFeed, VideoFile};
use bevy::asset::RenderAssetUsages;
use bevy::picking::hover::Hovered;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use bevy::text::{FontFeatureTag, FontFeatures, LineHeight};
use bevy::ui::RelativeCursorPosition;
use bevy::ui_widgets::{Activate, Button};
use bevy::window::{CursorIcon, PrimaryWindow, SystemCursorIcon};
use tdash_core::{Autopilot, Camera as Cam, Gear};

/// Restart the decoder when the shown frame lags playback by this much.
const MAX_LAG_S: f64 = 1.0;
/// Gap between the overlay and the window edge.
const EDGE: f32 = 18.0;
/// Top of the upper cards: below the see-through title bar, whose area
/// drags the window and holds the window buttons.
const TOP: f32 = 40.0;

const TEXT: Color = Color::srgb(0.95, 0.96, 0.97);
const DIM: Color = Color::srgba(0.82, 0.85, 0.9, 0.72);
const FAINT: Color = Color::srgba(0.82, 0.85, 0.9, 0.34);
const GREEN: Color = Color::srgb(0.2, 0.85, 0.4);
const RED: Color = Color::srgb(0.95, 0.25, 0.22);

pub struct HudPlugin;

impl Plugin for HudPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Scrub>()
            .init_resource::<PickerOpen>()
            .init_resource::<Resize>()
            .add_systems(Startup, setup.after(crate::scene::setup))
            .add_observer(activate)
            .add_systems(Update, (scrub, resize_panel).before(crate::advance_clock))
            .add_systems(
                Update,
                (readout, transport, video, help, hover, cursor, pick).after(crate::advance_clock),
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
/// The keys box, shown with H.
#[derive(Component)]
struct Help;
/// The small "H  Keys" pill shown while the box is hidden.
#[derive(Component)]
struct HelpMini;
/// Camera picker over the video, opened by clicking the video.
#[derive(Component)]
struct Picker;
#[derive(Component)]
struct CameraCard;
#[derive(Component)]
struct Panel;
#[derive(Component)]
struct PanelLabel;
/// Resize handle in the video card's bottom-left corner.
#[derive(Component)]
struct Grip;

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

/// Video panel resize drag.
#[derive(Resource, Default)]
struct Resize {
    /// Cursor position and panel width when the drag started.
    from: Option<(Vec2, f32)>,
    /// Width while dragging; written to `Prefs` on release.
    width: Option<f32>,
    /// Eased grip visibility, 0 to 1.
    shown: f32,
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

/// Inter with tabular figures, so changing numbers keep their width.
fn font(h: &Handle<Font>, px: f32) -> TextFont {
    TextFont {
        font: h.clone().into(),
        font_size: FontSize::Px(px),
        font_features: FontFeatures::builder()
            .enable(FontFeatureTag::TABULAR_FIGURES)
            .build(),
        ..default()
    }
}

/// A one-line label whose box is just the text height, so flex centring
/// lines it up with icons and other labels.
fn label(text: impl Into<String>, font: TextFont, color: Color) -> impl Bundle {
    (
        Text::new(text),
        font,
        TextColor(color),
        LineHeight::RelativeToFont(1.0),
    )
}

fn card(glass: &Glass) -> (MaterialNode<GlassMaterial>, Node, BoxShadow) {
    (
        MaterialNode(glass.card.clone()),
        Node {
            flex_direction: FlexDirection::Column,
            padding: UiRect::axes(px(20), px(14)),
            row_gap: px(6),
            border_radius: BorderRadius::all(px(18)),
            ..default()
        },
        shadow(),
    )
}

fn shadow() -> BoxShadow {
    BoxShadow::new(Color::BLACK.with_alpha(0.3), px(0), px(6), px(0), px(22))
}

fn setup(
    mut commands: Commands,
    mut fonts: ResMut<Assets<Font>>,
    replay: Res<Replay>,
    prefs: Res<Prefs>,
    glass: Res<Glass>,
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
    let (bg, mut node, sh) = card(&glass);
    node.position_type = PositionType::Absolute;
    node.top = px(TOP);
    node.left = px(EDGE);
    node.min_width = px(250);
    commands
        .spawn((bg, node, sh, RelativeCursorPosition::default()))
        .with_children(|c| {
            c.spawn(Node {
                column_gap: px(14),
                align_items: AlignItems::Center,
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
                    row.spawn((GearLetter(g), label(l, f.bold(15.0), FAINT)));
                }
                row.spawn(Node {
                    flex_grow: 1.0,
                    ..default()
                });
                row.spawn((Blinker(true), label("←", f.bold(17.0), FAINT)));
                row.spawn((Blinker(false), label("→", f.bold(17.0), FAINT)));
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
                row.spawn((Assist, label("", f.bold(16.0), TEXT)));
                row.spawn(Node {
                    flex_grow: 1.0,
                    ..default()
                });
                row.spawn((Brake, label("BRAKE", f.bold(12.0), RED), Visibility::Hidden));
            });
            c.spawn((Detail, label("", f.regular(14.0), DIM)));
        });

    // Camera card, top right: the video, its name and a switch button. The
    // bottom-left corner resizes it.
    let (bg, mut node, sh) = card(&glass);
    node.position_type = PositionType::Absolute;
    node.top = px(TOP);
    node.right = px(EDGE);
    node.padding = UiRect::all(px(8));
    node.row_gap = px(8);
    let w = prefs.panel_w;
    let grip = images.add(grip_icon(36));
    commands
        .spawn((bg, node, sh, CameraCard, RelativeCursorPosition::default()))
        .with_children(|c| {
            c.spawn((
                Panel,
                ImageNode::new(image),
                RelativeCursorPosition::default(),
                Node {
                    width: px(w),
                    height: px(w * 10.0 / 16.0),
                    border_radius: BorderRadius::all(px(11)),
                    overflow: Overflow::clip(),
                    ..default()
                },
            ))
            .with_children(|p| picker(p, &f, &replay.drive.cameras));
            c.spawn(Node {
                align_items: AlignItems::Center,
                justify_content: JustifyContent::SpaceBetween,
                padding: UiRect::new(px(8), px(0), px(2), px(2)),
                ..default()
            })
            .with_children(|row| {
                row.spawn((PanelLabel, label("", f.regular(13.0), DIM)));
                row.spawn((
                    label("Click to switch", f.regular(12.0), FAINT),
                    Node {
                        margin: UiRect::right(px(8)),
                        ..default()
                    },
                ));
            });
            c.spawn((
                Grip,
                RelativeCursorPosition::default(),
                ImageNode::new(grip).with_color(Color::WHITE.with_alpha(0.0)),
                Node {
                    position_type: PositionType::Absolute,
                    left: px(0),
                    bottom: px(0),
                    width: px(22),
                    height: px(22),
                    ..default()
                },
            ));
        });

    // Keys, bottom left: a box with a key column and what it does, or a
    // small pill while hidden.
    let (bg, mut node, sh) = card(&glass);
    node.position_type = PositionType::Absolute;
    node.left = px(EDGE);
    node.bottom = px(EDGE);
    node.padding = UiRect::new(px(16), px(16), px(14), px(14));
    node.row_gap = px(7);
    node.display = if prefs.help {
        Display::Flex
    } else {
        Display::None
    };
    commands
        .spawn((Help, bg, node, sh, RelativeCursorPosition::default()))
        .with_children(|c| {
            c.spawn((
                label("Keys", f.bold(13.0), TEXT),
                Node {
                    margin: UiRect::bottom(px(4)),
                    ..default()
                },
            ));
            for (key, what) in KEYS {
                c.spawn(Node {
                    align_items: AlignItems::Center,
                    column_gap: px(12),
                    ..default()
                })
                .with_children(|row| {
                    row.spawn(Node {
                        width: px(84),
                        column_gap: px(4),
                        ..default()
                    })
                    .with_children(|keys| {
                        for k in key.split(' ') {
                            keys.spawn((
                                BackgroundColor(Color::srgba(1.0, 1.0, 1.0, 0.12)),
                                Node {
                                    min_width: px(22),
                                    height: px(20),
                                    padding: UiRect::axes(px(6), px(0)),
                                    justify_content: JustifyContent::Center,
                                    align_items: AlignItems::Center,
                                    border_radius: BorderRadius::all(px(5)),
                                    ..default()
                                },
                            ))
                            .with_children(|k_| {
                                k_.spawn(label(k.replace('_', " "), f.regular(11.0), TEXT));
                            });
                        }
                    });
                    row.spawn(label(what, f.regular(12.5), DIM));
                });
            }
        });
    let (bg, mut node, sh) = card(&glass);
    node.position_type = PositionType::Absolute;
    node.left = px(EDGE);
    node.bottom = px(EDGE);
    node.padding = UiRect::axes(px(12), px(8));
    node.border_radius = BorderRadius::all(px(12));
    node.display = if prefs.help {
        Display::None
    } else {
        Display::Flex
    };
    commands
        .spawn((HelpMini, bg, node, sh, RelativeCursorPosition::default()))
        .with_children(|c| {
            c.spawn(label("H  Keys", f.regular(12.0), DIM));
        });

    transport_bar(&mut commands, &f, &glass, &replay, &mut images);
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
    let kmh = (f64::from(s.speed_mps) * 3.6).abs();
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

/// Key column (keycaps split on spaces, `_` for a space inside one) and
/// what it does.
const KEYS: [(&str, &str); 11] = [
    ("Space", "Play or pause"),
    ("← →", "Back or ahead 5 s, Shift 30 s"),
    ("↑ ↓", "Faster or slower"),
    ("Drag", "Turn the view"),
    ("Right_drag", "Pan (or two-finger scroll)"),
    ("Pinch", "Zoom (or wheel, Cmd + scroll)"),
    ("R", "Reset the view"),
    ("V", "Chase, top or free view"),
    ("C", "Next camera (or click the video)"),
    ("G", "Video on the road"),
    ("H", "Hide this"),
];

fn help(
    keys: Res<ButtonInput<KeyCode>>,
    mut prefs: ResMut<Prefs>,
    mut full: Single<&mut Node, (With<Help>, Without<HelpMini>)>,
    mut mini: Single<&mut Node, (With<HelpMini>, Without<Help>)>,
) {
    if keys.just_pressed(KeyCode::KeyH) {
        prefs.help = !prefs.help;
    }
    let (a, b) = if prefs.help {
        (Display::Flex, Display::None)
    } else {
        (Display::None, Display::Flex)
    };
    if full.display != a {
        full.display = a;
        mini.display = b;
    }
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
    prefs: Res<Prefs>,
    resize: Res<Resize>,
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
    let want = if missing {
        format!("{name} camera  ·  not on disk")
    } else {
        format!("{name} camera")
    };
    if label.0 != want {
        label.0 = want;
    }

    // Allow one frame of lead so a paused seek still shows its frame.
    if let Some(frame) = v.feed.poll(t + 1.0 / 30.0) {
        v.shown_t = Some(frame.t_s);
        if v.size != (frame.width, frame.height) {
            v.size = (frame.width, frame.height);
            let mut img = blank(frame.width, frame.height);
            img.data = Some(frame.rgba);
            images.insert(&v.image, img).ok();
        } else if let Some(mut img) = images.get_mut(&v.image) {
            img.data = Some(frame.rgba);
        }
    }

    let w = resize.width.unwrap_or(prefs.panel_w);
    let h = w * v.size.1 as f32 / v.size.0.max(1) as f32;
    if panel.width != px(w) || panel.height != px(h) {
        panel.width = px(w);
        panel.height = px(h);
    }
}

/// Drag the video card's bottom-left corner to resize it; the card is
/// anchored top right, so moving left or down makes it bigger.
fn resize_panel(
    time: Res<Time>,
    mouse: Res<ButtonInput<MouseButton>>,
    window: Single<&Window, With<PrimaryWindow>>,
    grip: Single<(&RelativeCursorPosition, &mut ImageNode), With<Grip>>,
    card: Single<&RelativeCursorPosition, With<CameraCard>>,
    v: Res<Video>,
    mut prefs: ResMut<Prefs>,
    mut r: ResMut<Resize>,
) {
    let (grip_pos, mut grip_img) = grip.into_inner();
    let cursor = window.cursor_position();
    if mouse.just_pressed(MouseButton::Left)
        && grip_pos.cursor_over()
        && let Some(c) = cursor
    {
        r.from = Some((c, prefs.panel_w));
    }
    if let Some((start, w0)) = r.from {
        let aspect = v.size.0 as f32 / v.size.1.max(1) as f32;
        if let Some(c) = cursor {
            let d = c - start;
            let grow = (-d.x).max(d.y * aspect);
            let max = (window.width() - 2.0 * EDGE - 300.0).max(PANEL_MIN_W);
            r.width = Some((w0 + grow).clamp(PANEL_MIN_W, max));
        }
        if !mouse.pressed(MouseButton::Left) {
            if let Some(w) = r.width.take() {
                prefs.panel_w = w.round();
            }
            r.from = None;
        }
    }

    let want = if card.cursor_over() || r.from.is_some() {
        1.0
    } else {
        0.0
    };
    let k = 1.0 - (-time.delta_secs() * 12.0).exp();
    r.shown += (want - r.shown) * k;
    let a = r.shown * if grip_pos.cursor_over() { 0.9 } else { 0.45 };
    grip_img.color = Color::WHITE.with_alpha(a);
}

// Playback bar: play button, times, the timeline and the speed and view
// buttons, in one compact glass card at the bottom right.

/// Height of the bar card, logical pixels.
const BAR_H: f32 = 52.0;
/// Width of the bar: a compact floating player, not a video scrubber
/// across the window.
const BAR_W: f32 = 600.0;
/// Timeline thickness at rest and under the cursor.
const RAIL_H: f32 = 8.0;
const RAIL_HOVER_H: f32 = 14.0;
const RAIL: Color = Color::srgba(1.0, 1.0, 1.0, 0.2);
const PLAYED: Color = Color::srgba(1.0, 1.0, 1.0, 0.92);
/// Buttons are borderless: only a soft fill under the cursor.
const BUTTON: Color = Color::NONE;
const BUTTON_HOVER: Color = Color::srgba(1.0, 1.0, 1.0, 0.12);

/// What a clickable overlay element does.
#[derive(Component, Clone, Copy, PartialEq, Eq)]
enum Act {
    Play,
    Speed,
    View,
    /// Show this camera in the video card.
    Pick(Cam),
}

#[derive(Component)]
struct PlayIcon;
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
struct Tip;
#[derive(Component)]
struct TipText;

/// Play and pause icon images.
#[derive(Resource)]
struct Icons {
    play: Handle<Image>,
    pause: Handle<Image>,
}

/// Assisted stretches of the drive, as drive times.
#[derive(Resource)]
struct Assisted(Vec<(f64, f64)>);

/// Timeline drag state.
#[derive(Resource, Default)]
struct Scrub {
    active: bool,
    /// Whether playback was running when the drag began.
    resume: bool,
    /// Last time sought to.
    sought: f64,
    /// Eased hover amount, 0 to 1, for the rail and knob size.
    hover: f32,
}

fn pill(h: f32) -> (BackgroundColor, Node) {
    (
        BackgroundColor(BUTTON),
        Node {
            height: px(h),
            padding: UiRect::axes(px(10), px(0)),
            justify_content: JustifyContent::Center,
            align_items: AlignItems::Center,
            border_radius: BorderRadius::all(px(h * 0.3)),
            ..default()
        },
    )
}

fn transport_bar(
    commands: &mut Commands,
    f: &Fonts,
    glass: &Glass,
    replay: &Replay,
    images: &mut Assets<Image>,
) {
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
    let icons = Icons {
        play: images.add(play_icon(48)),
        pause: images.add(pause_icon(48)),
    };
    let time_label = |text: String, justify, color| {
        (
            label(text, f.regular(13.0), color),
            TextLayout::justify(justify),
            Node {
                width: px(42),
                ..default()
            },
        )
    };

    commands
        .spawn((
            MaterialNode(glass.card.clone()),
            shadow(),
            RelativeCursorPosition::default(),
            Node {
                position_type: PositionType::Absolute,
                right: px(EDGE),
                width: px(BAR_W),
                bottom: px(EDGE),
                height: px(BAR_H),
                padding: UiRect::new(px(10), px(12), px(0), px(0)),
                align_items: AlignItems::Center,
                column_gap: px(12),
                border_radius: BorderRadius::all(px(BAR_H / 2.0)),
                ..default()
            },
        ))
        .with_children(|bar| {
            // Play / pause: a bare white glyph, a soft disc under the cursor.
            bar.spawn((
                Button,
                Hovered::default(),
                Act::Play,
                BackgroundColor(BUTTON),
                Node {
                    width: px(40),
                    height: px(40),
                    flex_shrink: 0.0,
                    justify_content: JustifyContent::Center,
                    align_items: AlignItems::Center,
                    border_radius: BorderRadius::all(px(20)),
                    ..default()
                },
            ))
            .with_children(|b| {
                b.spawn((
                    PlayIcon,
                    ImageNode::new(icons.play.clone()).with_color(TEXT),
                    Node {
                        width: px(22),
                        height: px(22),
                        ..default()
                    },
                ));
            });

            bar.spawn((Elapsed, time_label("0:00".into(), Justify::Right, TEXT)));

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
                        height: px(RAIL_H),
                        margin: UiRect::top(px(-RAIL_H / 2.0)),
                        border_radius: BorderRadius::all(px(RAIL_HOVER_H)),
                        overflow: Overflow::clip(),
                        ..default()
                    },
                ))
                .with_children(|rail| {
                    for &(a, b) in &assisted {
                        rail.spawn((
                            BackgroundColor(ASSIST_BLUE.with_alpha(0.65)),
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
                    Tip,
                    Visibility::Hidden,
                    Node {
                        position_type: PositionType::Absolute,
                        bottom: percent(82),
                        width: px(160),
                        margin: UiRect::left(px(-80)),
                        justify_content: JustifyContent::Center,
                        ..default()
                    },
                ))
                .with_children(|tip| {
                    tip.spawn((
                        BackgroundColor(Color::srgba(0.04, 0.045, 0.055, 0.94)),
                        shadow(),
                        Node {
                            padding: UiRect::axes(px(10), px(6)),
                            border_radius: BorderRadius::all(px(8)),
                            ..default()
                        },
                    ))
                    .with_children(|b| {
                        b.spawn((TipText, label("", f.regular(12.0), TEXT)));
                    });
                });
            });

            bar.spawn((Total, time_label(mmss(span), Justify::Left, DIM)));
            bar.spawn((Button, Hovered::default(), Act::Speed, pill(34.0)))
                .with_children(|b| {
                    b.spawn((
                        SpeedLabel,
                        label("1×", f.regular(14.0), TEXT),
                        TextLayout::justify(Justify::Center),
                        Node {
                            min_width: px(30),
                            ..default()
                        },
                    ));
                });
            bar.spawn((Button, Hovered::default(), Act::View, pill(34.0)))
                .with_children(|b| {
                    b.spawn((
                        ViewLabel,
                        label("", f.regular(14.0), TEXT),
                        TextLayout::justify(Justify::Center),
                        Node {
                            min_width: px(44),
                            ..default()
                        },
                    ));
                });
        });
    commands.insert_resource(Assisted(assisted));
    commands.insert_resource(icons);
}

/// A white-on-transparent icon from a signed distance function in unit
/// coordinates (inside negative), anti-aliased over one pixel.
fn sdf_icon(n: u32, sdf: impl Fn(Vec2) -> f32) -> Image {
    let s = n as f32;
    let mut data = vec![0u8; (n * n * 4) as usize];
    for y in 0..n {
        for x in 0..n {
            let p = Vec2::new(x as f32 + 0.5, y as f32 + 0.5) / s;
            let alpha = (0.5 - sdf(p) * s).clamp(0.0, 1.0);
            let i = ((y * n + x) * 4) as usize;
            data[i..i + 4].copy_from_slice(&[255, 255, 255, (alpha * 255.0) as u8]);
        }
    }
    let mut img = blank(n, n);
    img.data = Some(data);
    img
}

/// Distance from `p` to the segment `a`-`b`.
fn segment(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let ab = b - a;
    let t = ((p - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

/// A play triangle with softly rounded corners, nudged right of centre so
/// it looks centred.
fn play_icon(n: u32) -> Image {
    let r = 0.06;
    let pts = [
        Vec2::new(0.26 + r, 0.14 + r * 1.6),
        Vec2::new(0.26 + r, 0.86 - r * 1.6),
        Vec2::new(0.88 - r * 1.8, 0.5),
    ];
    sdf_icon(n, |p| {
        // Exact distance to the triangle, negative inside, less the radius.
        let mut d = f32::MAX;
        let mut inside = true;
        for i in 0..3 {
            let (a, b) = (pts[i], pts[(i + 1) % 3]);
            d = d.min(segment(p, a, b));
            let e = b - a;
            inside &= Vec2::new(-e.y, e.x).dot(p - a) <= 0.0;
        }
        if inside { -d - r } else { d - r }
    })
}

/// Two rounded bars.
fn pause_icon(n: u32) -> Image {
    sdf_icon(n, |p| {
        let bar = |cx: f32| segment(p, Vec2::new(cx, 0.24), Vec2::new(cx, 0.76)) - 0.09;
        bar(0.33).min(bar(0.67))
    })
}

/// Two diagonal strokes for a bottom-left resize corner.
fn grip_icon(n: u32) -> Image {
    sdf_icon(n, |p| {
        let a = segment(p, Vec2::new(0.22, 0.42), Vec2::new(0.58, 0.78)) - 0.035;
        let b = segment(p, Vec2::new(0.22, 0.66), Vec2::new(0.34, 0.78)) - 0.035;
        a.min(b)
    })
}

fn activate(
    ev: On<Activate>,
    acts: Query<&Act>,
    mut replay: ResMut<Replay>,
    mut rig: ResMut<Rig>,
    mut picker_open: ResMut<PickerOpen>,
) {
    let Ok(act) = acts.get(ev.entity) else {
        return;
    };
    match act {
        Act::Play => replay.toggle_play(),
        Act::Speed => replay.cycle_speed(),
        Act::View => rig.cycle = true,
        Act::Pick(c) => {
            replay.camera = *c;
            picker_open.1 = true;
        }
    }
}

fn hover(mut q: Query<(&Hovered, &Act, &mut BackgroundColor), Changed<Hovered>>) {
    for (h, act, mut bg) in &mut q {
        if matches!(act, Act::Pick(_)) {
            continue; // coloured by `pick`
        }
        bg.0 = if h.get() { BUTTON_HOVER } else { BUTTON };
    }
}

/// Whether the camera picker is open, and whether a camera was just
/// picked (which closes it).
#[derive(Resource, Default)]
struct PickerOpen(bool, bool);

/// The picker: the six cameras laid out as they sit on the car, over a
/// dimmed video. Cameras missing from the drive are shown but disabled.
fn picker(p: &mut ChildSpawnerCommands, f: &Fonts, have: &[Cam]) {
    use Cam::*;
    let rows = [
        [LeftPillar, Front, RightPillar],
        [LeftRepeater, Back, RightRepeater],
    ];
    p.spawn((
        Picker,
        Visibility::Hidden,
        BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.5)),
        Node {
            position_type: PositionType::Absolute,
            left: px(0),
            right: px(0),
            top: px(0),
            bottom: px(0),
            flex_direction: FlexDirection::Column,
            justify_content: JustifyContent::Center,
            padding: UiRect::all(px(14)),
            row_gap: px(10),
            ..default()
        },
    ))
    .with_children(|g| {
        for row in rows {
            g.spawn(Node {
                column_gap: px(10),
                flex_grow: 1.0,
                ..default()
            })
            .with_children(|r| {
                for cam in row {
                    let on = have.contains(&cam);
                    let mut e = r.spawn((
                        BackgroundColor(PICK),
                        Node {
                            flex_grow: 1.0,
                            flex_basis: px(0),
                            justify_content: JustifyContent::Center,
                            align_items: AlignItems::Center,
                            border_radius: BorderRadius::all(px(10)),
                            ..default()
                        },
                    ));
                    e.with_children(|b| {
                        let c = if on { TEXT } else { FAINT };
                        b.spawn((
                            label(camera_name(cam), f.regular(13.0), c),
                            TextLayout::justify(Justify::Center),
                        ));
                    });
                    if on {
                        e.insert((Button, Hovered::default(), Act::Pick(cam)));
                    }
                }
            });
        }
    });
}

const PICK: Color = Color::srgba(0.12, 0.12, 0.13, 0.55);
const PICK_HOVER: Color = Color::srgba(0.3, 0.3, 0.32, 0.7);

/// Click the video to open the picker. The current camera's tile is lit
/// blue.
fn pick(
    mouse: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    replay: Res<Replay>,
    mut open: ResMut<PickerOpen>,
    panel: Single<&RelativeCursorPosition, With<Panel>>,
    mut picker: Single<&mut Visibility, With<Picker>>,
    mut tiles: Query<(&Act, &Hovered, &mut BackgroundColor)>,
) {
    // Clicking the video only opens it (a double click must not close it
    // again); a pick, a click elsewhere or Escape closes it.
    // A pick closes the picker, sometimes in the same frame as its press
    // (a quick tap), so that press must not reopen it.
    if std::mem::take(&mut open.1) {
        open.0 = false;
    } else if mouse.just_pressed(MouseButton::Left) {
        open.0 = panel.cursor_over();
    }
    if keys.just_pressed(KeyCode::Escape) {
        open.0 = false;
    }
    let v = if open.0 {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    };
    if **picker != v {
        **picker = v;
    }
    for (a, h, mut bg) in &mut tiles {
        let Act::Pick(c) = *a else { continue };
        bg.0 = if c == replay.camera {
            ASSIST_BLUE.with_alpha(0.75)
        } else if h.get() {
            PICK_HOVER
        } else {
            PICK
        };
    }
}

/// Pointer over buttons and the timeline, a resize arrow on the grip.
fn cursor(
    mut commands: Commands,
    window: Single<Entity, With<PrimaryWindow>>,
    buttons: Query<&Hovered, With<Act>>,
    track: Single<&RelativeCursorPosition, With<Track>>,
    grip: Single<&RelativeCursorPosition, With<Grip>>,
    panel: Single<&RelativeCursorPosition, With<Panel>>,
    resize: Res<Resize>,
    scrub: Res<Scrub>,
    mut last: Local<Option<SystemCursorIcon>>,
) {
    let icon = if grip.cursor_over() || resize.from.is_some() {
        SystemCursorIcon::NeswResize
    } else if buttons.iter().any(|h| h.get())
        || track.cursor_over()
        || panel.cursor_over()
        || scrub.active
    {
        SystemCursorIcon::Pointer
    } else {
        SystemCursorIcon::Default
    };
    if *last != Some(icon) {
        *last = Some(icon);
        commands.entity(*window).insert(CursorIcon::from(icon));
    }
}

/// Drag on the timeline to seek. Playback holds while dragging and resumes
/// on release; the video feeds drop seeks they cannot keep up with.
fn scrub(
    mouse: Res<ButtonInput<MouseButton>>,
    track: Single<&RelativeCursorPosition, With<Track>>,
    mut replay: ResMut<Replay>,
    mut s: ResMut<Scrub>,
) {
    let x = track.normalized.map(|p| (p.x + 0.5).clamp(0.0, 1.0) as f64);
    if mouse.just_pressed(MouseButton::Left) && track.cursor_over() {
        s.active = true;
        s.resume = replay.playing;
        s.sought = f64::NAN;
        replay.playing = false;
    }
    if !s.active {
        return;
    }
    let released = !mouse.pressed(MouseButton::Left);
    if let Some(x) = x {
        let t = replay.start + x * (replay.end - replay.start);
        if (t - s.sought).abs() > 1e-3 || s.sought.is_nan() {
            replay.seek(t);
            s.sought = t;
        }
    }
    if released {
        s.active = false;
        replay.playing = s.resume && replay.t < replay.end;
    }
}

fn transport(
    time: Res<Time>,
    replay: Res<Replay>,
    rig: Res<Rig>,
    assisted: Res<Assisted>,
    icons: Res<Icons>,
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
        Single<&mut Node, With<Rail>>,
        Single<(&mut Node, &mut Visibility), With<Tip>>,
    )>,
    mut play: Single<&mut ImageNode, With<PlayIcon>>,
) {
    let span = (replay.end - replay.start).max(1e-9);
    let f = ((replay.t - replay.start) / span).clamp(0.0, 1.0) as f32;
    let hovering = track.cursor_over() || s.active;
    let k = 1.0 - (-time.delta_secs() * 14.0).exp();
    s.hover += (f32::from(u8::from(hovering)) - s.hover) * k;
    let h = s.hover;

    nodes.p0().width = percent(f * 100.0);
    {
        let mut rail = nodes.p1();
        let t = RAIL_H + (RAIL_HOVER_H - RAIL_H) * h;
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
            let mut tip = nodes.p2();
            tip.0.left = percent(x * 100.0);
            *tip.1 = Visibility::Inherited;
        }
        None => *nodes.p2().1 = Visibility::Hidden,
    }

    let set = |t: &mut Text, v: String| {
        if t.0 != v {
            t.0 = v;
        }
    };
    set(&mut texts.p0(), mmss(replay.t - replay.start));
    let speed = match replay.speed {
        s if s < 1.0 => format!("{s}×"),
        s => format!("{s:.0}×"),
    };
    set(&mut texts.p1(), speed);
    set(&mut texts.p2(), rig.view.name().into());
    let icon = if replay.playing {
        &icons.pause
    } else {
        &icons.play
    };
    if play.image != *icon {
        play.image = icon.clone();
    }
}
