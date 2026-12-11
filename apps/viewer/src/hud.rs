//! Overlay: driving card, synced camera video, the playback bar with the
//! assisted stretches, and a key help line. Cards are frosted glass
//! (`glass.rs`).

use crate::Replay;
use crate::camera::{Rig, View};
use crate::glass::{Glass, GlassMaterial};
use crate::prefs::{PANEL_MIN_W, Prefs};
use crate::preview::Preview;
use crate::scene::ASSIST_BLUE;
use crate::video::{DECODE_WIDTH, THUMB_WIDTH, VideoFeed, VideoFile};
use bevy::asset::RenderAssetUsages;
use bevy::picking::hover::Hovered;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use bevy::text::{FontFeatureTag, FontFeatures, LineHeight};
use bevy::ui::RelativeCursorPosition;
use bevy::ui_widgets::{Activate, Button};
use bevy::window::{CursorIcon, PrimaryWindow, SystemCursorIcon};
use tdash_core::{Autopilot, Camera as Cam, Gear};

/// Restart the decoder when its frames lag playback by this much, but not
/// sooner than [`RESTART_S`] after the last time.
const MAX_LAG_S: f64 = 1.0;
const RESTART_S: f64 = 1.5;
/// With a scrubbing preview: start the decoder once seeking has been
/// quiet for this long, and show its frames only this close to the clock.
const QUIET_S: f64 = 0.2;
const SHARP_S: f64 = 0.2;
/// Gap between the overlay and the window edge.
const EDGE: f32 = 18.0;
/// Top of the upper cards: below the see-through title bar, whose area
/// drags the window and holds the window buttons.
const TOP: f32 = 40.0;
/// Corner radius of the cards: soft, not pill-like.
const RADIUS: f32 = 10.0;
/// Padding inside the video card; the video's radius is the card's less
/// this, so the corners run parallel.
const PANEL_PAD: f32 = 6.0;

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

/// One camera's video kept in step with playback, drawn into an image.
struct Stream {
    feed: VideoFeed,
    image: Handle<Image>,
    size: (u32, u32),
    files: Vec<VideoFile>,
    /// Drive time of the decoder's newest frame.
    shown_t: Option<f64>,
    /// Real time of the last restart, so a slow decoder is not restarted
    /// every frame.
    last_seek: f64,
    /// Real time at which to restart for a jump.
    seek_at: Option<f64>,
    /// Small pictures to show while the decoder is on its way, and the one
    /// on screen.
    preview: Option<Preview>,
    on_screen: Option<(usize, usize)>,
}

impl Stream {
    fn new(width: u32, image: Handle<Image>, files: Vec<VideoFile>) -> Stream {
        Stream {
            feed: VideoFeed::spawn(width),
            image,
            size: (16, 10),
            files,
            shown_t: None,
            last_seek: f64::MIN,
            seek_at: None,
            preview: None,
            on_screen: None,
        }
    }

    fn switch(&mut self, files: Vec<VideoFile>, preview: Option<Preview>) {
        self.files = files;
        self.shown_t = None;
        self.last_seek = f64::MIN;
        self.preview = preview;
        self.on_screen = None;
    }

    fn on_disk(&self) -> bool {
        self.files.iter().any(|f| f.path.is_file())
    }

    /// Restart the decoder after a jump or when it lags, and show the
    /// frame due at the clock, or the preview's until there is one.
    fn update(&mut self, now: f64, replay: &Replay, images: &mut Assets<Image>) {
        let t = replay.t;
        let small = self.preview.as_mut().and_then(|p| p.find(t));
        if replay.jumped || replay.sought {
            self.seek_at = Some(if small.is_some() { now + QUIET_S } else { now });
        }
        let lagging = self
            .shown_t
            .is_none_or(|s| s < t - MAX_LAG_S || s > t + 0.25);
        let due = match self.seek_at {
            Some(at) => now >= at,
            None => replay.goal.is_none() && lagging && now - self.last_seek > RESTART_S,
        };
        if due {
            self.feed.seek(replay.target(), &self.files);
            self.last_seek = now;
            if self.seek_at.take().is_some() {
                self.shown_t = None;
            }
        }
        let near = |s: f64| small.is_none() || (s - t).abs() < SHARP_S;
        // Allow one frame of lead so a paused seek still shows its frame.
        if let Some(frame) = self.feed.poll(t + 1.0 / 30.0) {
            self.shown_t = Some(frame.t_s);
            if near(frame.t_s) {
                self.on_screen = None;
                self.show(images, (frame.width, frame.height), frame.rgba);
                return;
            }
        }
        let sharp = self.on_screen.is_none() && self.shown_t.is_some_and(near);
        if !sharp
            && small != self.on_screen
            && let Some(id) = small
            && let Some(p) = self.preview.as_mut().and_then(|p| p.decode(id))
        {
            self.on_screen = Some(p.id);
            self.show(images, (p.width, p.height), p.rgba);
        }
    }

    fn show(&mut self, images: &mut Assets<Image>, size: (u32, u32), rgba: Vec<u8>) {
        if self.size != size {
            self.size = size;
            let mut img = blank(size.0, size.1);
            img.data = Some(rgba);
            images.insert(&self.image, img).ok();
        } else if let Some(mut img) = images.get_mut(&self.image) {
            img.data = Some(rgba);
        }
    }
}

/// The video card's stream, owned by the `video` system.
#[derive(Resource)]
struct Video {
    stream: Stream,
    camera: Option<Cam>,
}

/// The picker's tiles: one image per camera, and streams only while the
/// picker is open.
#[derive(Resource)]
struct Thumbs {
    images: Vec<(Cam, Handle<Image>)>,
    /// Each open stream and its eased fade-in, 0 until its first frame.
    streams: Vec<(Cam, Stream, f32)>,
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
            border_radius: BorderRadius::all(px(RADIUS)),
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
        stream: Stream::new(DECODE_WIDTH, image.clone(), Vec::new()),
        camera: None,
    });
    let thumbs = Thumbs {
        images: Cam::ALL
            .iter()
            .map(|&c| (c, images.add(blank(16, 10))))
            .collect(),
        streams: Vec::new(),
    };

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
    node.padding = UiRect::all(px(PANEL_PAD));
    node.row_gap = px(6);
    let w = prefs.panel_w;
    let grip = images.add(grip_icon(36));
    commands
        .spawn((bg, node, sh, CameraCard, RelativeCursorPosition::default()))
        .with_children(|c| {
            c.spawn((
                Panel,
                ImageNode::new(image).with_mode(NodeImageMode::Stretch),
                RelativeCursorPosition::default(),
                Node {
                    width: px(w),
                    height: px(w * 10.0 / 16.0),
                    border_radius: BorderRadius::all(px(RADIUS - PANEL_PAD)),
                    ..default()
                },
            ))
            .with_children(|p| picker(p, &f, &replay.drive.cameras, &thumbs));
            c.spawn(Node {
                align_items: AlignItems::Center,
                justify_content: JustifyContent::SpaceBetween,
                padding: UiRect::new(px(6), px(0), px(0), px(2)),
                ..default()
            })
            .with_children(|row| {
                row.spawn((PanelLabel, label("", f.regular(13.0), DIM)));
                row.spawn((
                    label("Click for all cameras", f.regular(12.0), FAINT),
                    Node {
                        margin: UiRect::right(px(6)),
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
                                    border_radius: BorderRadius::all(px(4)),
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
    node.flex_direction = FlexDirection::Row;
    node.align_items = AlignItems::Center;
    node.column_gap = px(8);
    node.padding = UiRect::new(px(10), px(8), px(7), px(7));
    node.border_radius = BorderRadius::all(px(8));
    node.display = if prefs.help {
        Display::None
    } else {
        Display::Flex
    };
    let kbd = images.add(keyboard_icon(48));
    commands
        .spawn((HelpMini, bg, node, sh, RelativeCursorPosition::default()))
        .with_children(|c| {
            c.spawn((
                ImageNode::new(kbd).with_color(DIM),
                Node {
                    width: px(18),
                    height: px(18),
                    ..default()
                },
            ));
            c.spawn(label("Keys", f.regular(12.0), DIM));
            c.spawn((
                BackgroundColor(Color::srgba(1.0, 1.0, 1.0, 0.12)),
                Node {
                    min_width: px(20),
                    height: px(18),
                    justify_content: JustifyContent::Center,
                    align_items: AlignItems::Center,
                    border_radius: BorderRadius::all(px(4)),
                    ..default()
                },
            ))
            .with_children(|k| {
                k.spawn(label("H", f.regular(11.0), TEXT));
            });
        });

    transport_bar(&mut commands, &f, &glass, &replay, &mut images);
    commands.insert_resource(f);
    commands.insert_resource(thumbs);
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
const KEYS: [(&str, &str); 17] = [
    ("Space", "Play or pause"),
    ("← →", "Back or ahead 5 s, Shift 30 s"),
    ("↑ ↓", "Faster or slower"),
    ("Drag", "Turn the view"),
    ("Right_drag", "Pan (or two-finger scroll)"),
    ("Pinch", "Zoom (or wheel, Cmd + scroll)"),
    ("R", "Reset the view"),
    ("V", "Chase, top or free view"),
    ("C", "Next camera (or click the video)"),
    ("G", "Road: photo, video, paint"),
    ("L", "Lanes and car ahead (model)"),
    ("O", "Cars and people around (model)"),
    ("T", "Trees and bushes"),
    ("Y", "Terrain around the road"),
    ("S", "Splats of the roadside"),
    ("P", "As a photograph (our model)"),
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
    panel: Single<(&mut Node, &mut ImageNode), With<Panel>>,
    mut label: Single<&mut Text, With<PanelLabel>>,
) {
    let v = &mut *v;
    if v.camera != Some(replay.camera) {
        v.camera = Some(replay.camera);
        let files = replay.video_files(replay.camera);
        let preview = replay
            .previews
            .as_ref()
            .map(|dir| Preview::new(dir, files.clone(), replay.t));
        v.stream.switch(files, preview);
    }
    let now = time.elapsed_secs_f64();
    v.stream.update(now, &replay, &mut images);

    let name = camera_name(replay.camera);
    let want = if v.stream.on_disk() {
        format!("{name} camera")
    } else {
        format!("{name} camera  ·  not on disk")
    };
    if label.0 != want {
        label.0 = want;
    }

    let (sw, sh) = v.stream.size;
    let w = resize.width.unwrap_or(prefs.panel_w);
    let h = w * sh as f32 / sw.max(1) as f32;
    let (mut node, mut img) = panel.into_inner();
    if node.width != px(w) || node.height != px(h) {
        node.width = px(w);
        node.height = px(h);
    }
    let rect = crop(sw as f32, sh as f32, w / h.max(1.0), replay.camera);
    if img.rect != Some(rect) {
        img.rect = Some(rect);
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
        let (sw, sh) = v.stream.size;
        let aspect = sw as f32 / sh.max(1) as f32;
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
/// Timeline thickness at rest and while dragging it.
const RAIL_H: f32 = 10.0;
const RAIL_DRAG_H: f32 = 16.0;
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
/// Speed shown next to the speed icon when it is not 1×.
#[derive(Component)]
struct SpeedLabel;
#[derive(Component)]
struct ViewIcon;
/// A button's hover tip; its text is `TipLabel`.
#[derive(Component)]
struct ButtonTip;
#[derive(Component)]
struct TipLabel(Act);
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

/// Icon images for the bar's buttons.
#[derive(Resource)]
struct Icons {
    play: Handle<Image>,
    pause: Handle<Image>,
    chase: Handle<Image>,
    orbit: Handle<Image>,
    top: Handle<Image>,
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
    /// Eased drag amount, 0 to 1, for the rail thickness.
    grow: f32,
}

/// A square icon button with a tip above it on hover.
fn icon_button(
    bar: &mut ChildSpawnerCommands,
    f: &Fonts,
    act: Act,
    icon: Handle<Image>,
    extra: impl FnOnce(&mut ChildSpawnerCommands),
) -> Entity {
    let mut e = bar.spawn((
        Button,
        Hovered::default(),
        act,
        BackgroundColor(BUTTON),
        Node {
            min_width: px(36),
            height: px(36),
            flex_shrink: 0.0,
            padding: UiRect::axes(px(8), px(0)),
            column_gap: px(4),
            justify_content: JustifyContent::Center,
            align_items: AlignItems::Center,
            border_radius: BorderRadius::all(px(8)),
            ..default()
        },
    ));
    e.with_children(|b| {
        let mut i = b.spawn((
            ImageNode::new(icon).with_color(TEXT),
            Node {
                width: px(20),
                height: px(20),
                ..default()
            },
        ));
        if act == Act::View {
            i.insert(ViewIcon);
        }
        extra(b);
        b.spawn((
            ButtonTip,
            Visibility::Hidden,
            Node {
                position_type: PositionType::Absolute,
                bottom: px(46),
                left: percent(50),
                width: px(140),
                margin: UiRect::left(px(-70)),
                justify_content: JustifyContent::Center,
                ..default()
            },
        ))
        .with_children(|tip| {
            tip.spawn((
                BackgroundColor(TIP_BG),
                shadow(),
                Node {
                    padding: UiRect::axes(px(10), px(6)),
                    border_radius: BorderRadius::all(px(6)),
                    ..default()
                },
            ))
            .with_children(|t| {
                t.spawn((TipLabel(act), label("", f.regular(12.0), TEXT)));
            });
        });
    });
    e.id()
}

const TIP_BG: Color = Color::srgba(0.04, 0.045, 0.055, 0.94);

fn transport_bar(
    commands: &mut Commands,
    f: &Fonts,
    glass: &Glass,
    replay: &Replay,
    images: &mut Assets<Image>,
) {
    // Stretches closer than half a percent of the drive merge, so the
    // rounded segments do not leave a notch in the rail.
    let span = (replay.end - replay.start).max(1e-9);
    let join = (span * 0.005).max(0.5);
    let mut assisted: Vec<(f64, f64)> = Vec::new();
    for s in &replay.samples {
        if s.autopilot == Autopilot::None {
            continue;
        }
        match assisted.last_mut() {
            Some(last) if s.t_s - last.1 < join => last.1 = s.t_s,
            _ => assisted.push((s.t_s, s.t_s)),
        }
    }
    let icons = Icons {
        play: images.add(play_icon(48)),
        pause: images.add(pause_icon(48)),
        chase: images.add(chase_icon(48)),
        orbit: images.add(orbit_icon(48)),
        top: images.add(top_icon(48)),
    };
    let gauge = images.add(gauge_icon(48));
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
                padding: UiRect::new(px(8), px(8), px(0), px(0)),
                align_items: AlignItems::Center,
                column_gap: px(10),
                border_radius: BorderRadius::all(px(RADIUS + 2.0)),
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
                    width: px(38),
                    height: px(38),
                    flex_shrink: 0.0,
                    justify_content: JustifyContent::Center,
                    align_items: AlignItems::Center,
                    border_radius: BorderRadius::all(px(8)),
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
                        border_radius: BorderRadius::all(px(RAIL_DRAG_H)),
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
                                border_radius: BorderRadius::all(px(RAIL_DRAG_H)),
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
                            border_radius: BorderRadius::all(px(RAIL_DRAG_H)),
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
                        BackgroundColor(TIP_BG),
                        shadow(),
                        Node {
                            padding: UiRect::axes(px(10), px(6)),
                            border_radius: BorderRadius::all(px(6)),
                            ..default()
                        },
                    ))
                    .with_children(|b| {
                        b.spawn((TipText, label("", f.regular(12.0), TEXT)));
                    });
                });
            });

            bar.spawn((Total, time_label(mmss(span), Justify::Left, DIM)));
            icon_button(bar, f, Act::Speed, gauge, |b| {
                b.spawn((
                    SpeedLabel,
                    label("", f.regular(13.0), TEXT),
                    Node {
                        display: Display::None,
                        ..default()
                    },
                ));
            });
            icon_button(bar, f, Act::View, icons.chase.clone(), |_| {});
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

/// Distance to a box centred on `c` with half size `half` and corner
/// radius `r`.
fn rbox(p: Vec2, c: Vec2, half: Vec2, r: f32) -> f32 {
    let q = (p - c).abs() - half + Vec2::splat(r);
    q.max(Vec2::ZERO).length() + q.x.max(q.y).min(0.0) - r
}

/// A speedometer: an open dial with a needle.
fn gauge_icon(n: u32) -> Image {
    let c = Vec2::new(0.5, 0.56);
    let (r, gap) = (0.36, 0.8);
    sdf_icon(n, |p| {
        let d = p - c;
        let dial = if d.x.atan2(d.y).abs() < gap {
            let end = |s: f32| c + Vec2::new(s * gap.sin(), gap.cos()) * r;
            p.distance(end(1.0)).min(p.distance(end(-1.0)))
        } else {
            (d.length() - r).abs()
        } - 0.05;
        let needle = segment(p, c, c + Vec2::new(0.6, -0.8) * 0.24) - 0.05;
        dial.min(needle).min(p.distance(c) - 0.08)
    })
}

/// A car seen from behind: the chase view.
fn chase_icon(n: u32) -> Image {
    sdf_icon(n, |p| {
        let body = rbox(p, Vec2::new(0.5, 0.6), Vec2::new(0.38, 0.13), 0.08);
        let cabin = rbox(p, Vec2::new(0.5, 0.38), Vec2::new(0.24, 0.13), 0.08).abs() - 0.045;
        let wheel = |x: f32| rbox(p, Vec2::new(x, 0.77), Vec2::new(0.07, 0.07), 0.03);
        body.min(cabin).min(wheel(0.24)).min(wheel(0.76))
    })
}

/// A tilted ring round a point: the free orbit view.
fn orbit_icon(n: u32) -> Image {
    let (sin, cos) = (-0.35f32).sin_cos();
    sdf_icon(n, |p| {
        let d = p - Vec2::splat(0.5);
        let q = Vec2::new(d.x * cos - d.y * sin, d.x * sin + d.y * cos);
        let rad = Vec2::new(0.42, 0.17);
        let ring = ((q / rad).length() - 1.0).abs() * rad.min_element() * 1.6 - 0.04;
        ring.min(d.length() - 0.11)
    })
}

/// A frame with a car inside, seen from above: the top view.
fn top_icon(n: u32) -> Image {
    sdf_icon(n, |p| {
        let c = Vec2::splat(0.5);
        let frame = rbox(p, c, Vec2::splat(0.38), 0.1).abs() - 0.045;
        let car = rbox(p, c, Vec2::new(0.1, 0.18), 0.07);
        frame.min(car)
    })
}

/// A keyboard: an outline, two rows of keys and a space bar.
fn keyboard_icon(n: u32) -> Image {
    sdf_icon(n, |p| {
        let mut d = rbox(p, Vec2::splat(0.5), Vec2::new(0.44, 0.29), 0.08).abs() - 0.045;
        for row in [0.4, 0.52] {
            for i in 0..5 {
                let k = Vec2::new(0.26 + i as f32 * 0.12, row);
                d = d.min(p.distance(k) - 0.035);
            }
        }
        d.min(segment(p, Vec2::new(0.36, 0.65), Vec2::new(0.64, 0.65)) - 0.035)
    })
}

fn activate(
    ev: On<Activate>,
    acts: Query<&Act>,
    mut replay: ResMut<Replay>,
    mut rig: ResMut<Rig>,
    mut picker_open: ResMut<PickerOpen>,
    time: Res<Time>,
) {
    let Ok(act) = acts.get(ev.entity) else {
        return;
    };
    match act {
        Act::Play => replay.toggle_play(),
        Act::Speed => replay.cycle_speed(),
        Act::View => rig.cycle = true,
        Act::Pick(c) => {
            // The second click of a double click on the video lands on a
            // tile; only a deliberate click picks.
            if time.elapsed_secs_f64() - picker_open.opened_at > 0.5 {
                replay.camera = *c;
                picker_open.picked = true;
            }
        }
    }
}

fn hover(
    mut q: Query<(&Hovered, &Act, &mut BackgroundColor, &Children), Changed<Hovered>>,
    mut tips: Query<&mut Visibility, With<ButtonTip>>,
) {
    for (h, act, mut bg, children) in &mut q {
        if matches!(act, Act::Pick(_)) {
            continue; // lit by `pick`
        }
        bg.0 = if h.get() { BUTTON_HOVER } else { BUTTON };
        for c in children {
            if let Ok(mut v) = tips.get_mut(*c) {
                *v = if h.get() {
                    Visibility::Inherited
                } else {
                    Visibility::Hidden
                };
            }
        }
    }
}

/// The camera picker's state.
#[derive(Resource, Default)]
struct PickerOpen {
    open: bool,
    /// A camera was just picked, which closes the picker.
    picked: bool,
    /// When it last opened, in real seconds.
    opened_at: f64,
    /// Eased open amount, 0 to 1, for the fade.
    shown: f32,
}

/// A camera's tile in the picker, and the ring that marks the one shown.
#[derive(Component)]
struct Tile {
    cam: Cam,
    /// Eased brightness, 0 (dimmed) to 1 (hovered or shown).
    lit: f32,
}
/// A tile's name; holds its full alpha.
#[derive(Component)]
struct TileLabel(f32);
#[derive(Component)]
struct TileRing(Cam);

/// The picker: all cameras playing in a gapless grid over the video, laid
/// out as they sit on the car. Cameras missing from the drive stay dark.
fn picker(p: &mut ChildSpawnerCommands, f: &Fonts, have: &[Cam], thumbs: &Thumbs) {
    use Cam::*;
    let rows = [
        [LeftPillar, Front, RightPillar],
        [LeftRepeater, Back, RightRepeater],
    ];
    let r = RADIUS - PANEL_PAD;
    p.spawn((
        Picker,
        Visibility::Hidden,
        BackgroundColor(Color::BLACK),
        UiTransform::default(),
        Node {
            position_type: PositionType::Absolute,
            left: px(0),
            right: px(0),
            top: px(0),
            bottom: px(0),
            flex_direction: FlexDirection::Column,
            border_radius: BorderRadius::all(px(r)),
            ..default()
        },
    ))
    .with_children(|g| {
        for (ri, row) in rows.into_iter().enumerate() {
            g.spawn(Node {
                width: percent(100),
                height: percent(50),
                ..default()
            })
            .with_children(|rr| {
                for (ci, cam) in row.into_iter().enumerate() {
                    // Only the grid's outer corners are rounded.
                    let corner = |a: bool| if a { r } else { 0.0 };
                    let radius = BorderRadius::px(
                        corner(ri == 0 && ci == 0),
                        corner(ri == 0 && ci == 2),
                        corner(ri == 1 && ci == 2),
                        corner(ri == 1 && ci == 0),
                    );
                    let on = have.contains(&cam);
                    let image = thumbs
                        .images
                        .iter()
                        .find(|(c, _)| *c == cam)
                        .map(|(_, h)| h.clone())
                        .unwrap_or_default();
                    let mut e = rr.spawn((
                        Tile { cam, lit: 0.0 },
                        ImageNode {
                            image,
                            image_mode: NodeImageMode::Stretch,
                            // Under the padding too, edge to edge.
                            visual_box: VisualBox::BorderBox,
                            color: Color::WHITE.with_alpha(if on { 1.0 } else { 0.0 }),
                            ..default()
                        },
                        Node {
                            width: percent(100.0 / 3.0),
                            height: percent(100),
                            padding: UiRect::all(px(7)),
                            align_items: AlignItems::FlexEnd,
                            border_radius: radius,
                            ..default()
                        },
                    ));
                    e.with_children(|t| {
                        t.spawn((
                            TileRing(cam),
                            Visibility::Hidden,
                            BorderColor::all(ASSIST_BLUE),
                            Node {
                                position_type: PositionType::Absolute,
                                left: px(0),
                                right: px(0),
                                top: px(0),
                                bottom: px(0),
                                border: UiRect::all(px(2)),
                                border_radius: radius,
                                ..default()
                            },
                        ));
                        let c = if on { TEXT } else { FAINT };
                        t.spawn((
                            TileLabel(c.alpha()),
                            label(camera_name(cam), f.regular(11.5), c),
                            TextShadow {
                                offset: Vec2::new(0.0, 1.0),
                                color: Color::BLACK.with_alpha(0.8),
                            },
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

/// How far to zoom into a camera's frame, and the height of the zoom's
/// centre (0 top, 1 bottom). The rear fisheye is zoomed so cars behind
/// are easier to see, a little above centre to drop the bumper.
fn zoom_of(c: Cam) -> (f32, f32) {
    match c {
        Cam::Back => (1.35, 0.42),
        _ => (1.0, 0.5),
    }
}

/// The part of a `w` x `h` frame to show in a box of aspect `aspect`:
/// cropped to fill it, then zoomed in on the camera's centre.
fn crop(w: f32, h: f32, aspect: f32, cam: Cam) -> Rect {
    let (zoom, cy) = zoom_of(cam);
    let (cw, ch) = if w / h > aspect {
        (h * aspect, h)
    } else {
        (w, w / aspect)
    };
    let (cw, ch) = (cw / zoom, ch / zoom);
    let x0 = (w - cw) / 2.0;
    let y0 = (h * cy - ch / 2.0).clamp(0.0, h - ch);
    Rect::new(x0, y0, x0 + cw, y0 + ch)
}

/// Click the video to open the picker; its tiles play while it is shown.
/// The picker fades and settles in, each tile fades in on its first frame,
/// and the current camera is ringed blue.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn pick(
    time: Res<Time>,
    mouse: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    replay: Res<Replay>,
    mut open: ResMut<PickerOpen>,
    mut thumbs: ResMut<Thumbs>,
    mut images: ResMut<Assets<Image>>,
    panel: Single<&RelativeCursorPosition, With<Panel>>,
    picker: Single<
        (&mut Visibility, &mut BackgroundColor, &mut UiTransform),
        (With<Picker>, Without<TileRing>),
    >,
    mut tiles: Query<(&mut Tile, &ComputedNode, Option<&Hovered>, &mut ImageNode)>,
    mut rings: Query<(&TileRing, &mut Visibility, &mut BorderColor), Without<Picker>>,
    mut labels: Query<(&TileLabel, &mut TextColor)>,
) {
    // Clicking the video only opens it (a double click must not close it
    // again); a pick, a click elsewhere or Escape closes it.
    // A pick closes the picker, sometimes in the same frame as its press
    // (a quick tap), so that press must not reopen it.
    let now = time.elapsed_secs_f64();
    if std::mem::take(&mut open.picked) {
        open.open = false;
    } else if mouse.just_pressed(MouseButton::Left) {
        if panel.cursor_over() && !open.open {
            open.opened_at = now;
        }
        open.open = panel.cursor_over();
    }
    if keys.just_pressed(KeyCode::Escape) {
        open.open = false;
    }
    let dt = time.delta_secs();
    let ease = |x: &mut f32, to: f32, rate: f32| *x += (to - *x) * (1.0 - (-dt * rate).exp());
    let target = f32::from(u8::from(open.open));
    ease(&mut open.shown, target, 18.0);
    if (open.shown - target).abs() < 0.005 {
        open.shown = target;
    }
    let shown = open.shown;

    let (mut vis, mut bg, mut tf) = picker.into_inner();
    let v = if shown > 0.0 {
        Visibility::Inherited
    } else {
        Visibility::Hidden
    };
    if *vis != v {
        *vis = v;
    }

    // Decoders run only while the picker is shown; dropping a feed stops
    // its ffmpeg.
    let thumbs = &mut *thumbs;
    if shown == 0.0 {
        thumbs.streams.clear();
        return;
    }
    bg.0 = Color::BLACK.with_alpha(shown);
    // Settle in from slightly smaller, quick at first then slow.
    tf.scale = Vec2::splat(0.96 + 0.04 * (1.0 - (1.0 - shown).powi(2)));

    if thumbs.streams.is_empty() {
        for &(cam, ref image) in &thumbs.images {
            if replay.drive.cameras.contains(&cam) {
                let files = replay.video_files(cam);
                let s = Stream::new(THUMB_WIDTH, image.clone(), files);
                thumbs.streams.push((cam, s, 0.0));
            }
        }
    }
    for (_, s, fade) in &mut thumbs.streams {
        s.update(now, &replay, &mut images);
        ease(fade, f32::from(u8::from(s.shown_t.is_some())), 10.0);
    }

    for (ring, mut vis, mut border) in &mut rings {
        let want = if ring.0 == replay.camera {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        };
        if *vis != want {
            *vis = want;
        }
        *border = BorderColor::all(ASSIST_BLUE.with_alpha(shown));
    }
    for (l, mut c) in &mut labels {
        c.0 = c.0.with_alpha(l.0 * shown);
    }
    for (mut tile, node, hovered, mut img) in &mut tiles {
        let Some((_, s, fade)) = thumbs.streams.iter().find(|(c, ..)| *c == tile.cam) else {
            continue;
        };
        let (w, h) = (s.size.0 as f32, s.size.1 as f32);
        let rect = crop(w, h, node.size.x / node.size.y.max(1.0), tile.cam);
        if img.rect != Some(rect) {
            img.rect = Some(rect);
        }
        let lit = hovered.is_some_and(Hovered::get) || tile.cam == replay.camera;
        ease(&mut tile.lit, f32::from(u8::from(lit)), 14.0);
        let b = 0.72 + 0.28 * tile.lit;
        img.color = Color::srgba(b, b, b, shown * fade);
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
/// on release.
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
        replay.playing = s.resume && replay.target() < replay.end;
    }
}

#[allow(clippy::too_many_arguments)]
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
        Single<&mut Text, With<TipText>>,
        Query<(&mut Text, &TipLabel)>,
    )>,
    mut nodes: ParamSet<(
        Single<&mut Node, With<Played>>,
        Single<&mut Node, With<Rail>>,
        Single<(&mut Node, &mut Visibility), With<Tip>>,
        Single<&mut Node, With<SpeedLabel>>,
    )>,
    mut images: ParamSet<(
        Single<&mut ImageNode, With<PlayIcon>>,
        Single<&mut ImageNode, With<ViewIcon>>,
    )>,
) {
    let span = (replay.end - replay.start).max(1e-9);
    let f = ((replay.t - replay.start) / span).clamp(0.0, 1.0) as f32;
    // The rail thickens only while it is being dragged.
    let k = 1.0 - (-time.delta_secs() * 14.0).exp();
    s.grow += (f32::from(u8::from(s.active)) - s.grow) * k;

    nodes.p0().width = percent(f * 100.0);
    {
        let mut rail = nodes.p1();
        let t = RAIL_H + (RAIL_DRAG_H - RAIL_H) * s.grow;
        rail.height = px(t);
        rail.margin = UiRect::top(px(-t / 2.0));
    }

    // Drag tip: the time under the cursor, and the assist state there.
    let x = track.normalized.map(|p| (p.x + 0.5).clamp(0.0, 1.0));
    match x.filter(|_| s.active) {
        Some(x) => {
            let t = replay.start + f64::from(x) * span;
            let on = assisted.0.iter().any(|&(a, b)| t >= a && t <= b);
            let tag = if on { "  ·  assisted" } else { "" };
            texts.p2().0 = format!("{}{tag}", mmss(t - replay.start));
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
    set(&mut texts.p1(), speed.clone());
    let d = if replay.speed == 1.0 {
        Display::None
    } else {
        Display::Flex
    };
    if nodes.p3().display != d {
        nodes.p3().display = d;
    }
    for (mut t, tip) in &mut texts.p3() {
        let v = match tip.0 {
            Act::Speed => format!("Speed {speed}"),
            Act::View => format!("{} view", rig.view.name()),
            _ => continue,
        };
        set(&mut t, v);
    }

    let icon = if replay.playing {
        &icons.pause
    } else {
        &icons.play
    };
    if images.p0().image != *icon {
        images.p0().image = icon.clone();
    }
    let view = match rig.view {
        View::Chase => &icons.chase,
        View::Orbit => &icons.orbit,
        View::Top => &icons.top,
    };
    if images.p1().image != *view {
        images.p1().image = view.clone();
    }
}
