//! The view as a photograph (P): each frame is drawn into an image, the
//! quick picture model (`tdash-live`, docs/decisions/0006) turns it into
//! what a camera would have seen, and that is what the window shows. The
//! model runs beside the drawing and takes the newest frame when it is
//! ready for one. The model file is `<drive>/quick.onnx`.

use crate::glass::Backdrop;
use crate::scene::PathAhead;
use bevy::camera::{ImageRenderTarget, RenderTarget};
use bevy::prelude::*;
use bevy::render::gpu_readback::{Readback, ReadbackComplete};
use bevy::render::render_resource::{TextureFormat, TextureUsages};
use bevy::window::PrimaryWindow;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Instant;
use tdash_live::{HEIGHT, Quick, WIDTH};

/// How much larger than the model's picture the scene is drawn, to be
/// smooth once made smaller.
const FINER: u32 = 2;

pub struct PhotoPlugin {
    model: PathBuf,
    on: bool,
}

impl PhotoPlugin {
    pub fn new(drive_dir: &Path, on: bool) -> PhotoPlugin {
        PhotoPlugin {
            model: drive_dir.join("quick.onnx"),
            on,
        }
    }
}

impl Plugin for PhotoPlugin {
    fn build(&self, app: &mut App) {
        if !self.model.is_file() {
            if self.on {
                error!("no picture model at {}", self.model.display());
            }
            return;
        }
        app.insert_resource(Photo {
            model: self.model.clone(),
            want: self.on,
            on: None,
        })
        .add_systems(Update, (toggle, show, fit).chain())
        .add_systems(
            PostUpdate,
            bare.before(bevy::camera::visibility::VisibilitySystems::VisibilityPropagate),
        );
    }
}

#[derive(Resource)]
struct Photo {
    model: PathBuf,
    want: bool,
    on: Option<Running>,
}

/// What is there while it is on.
struct Running {
    desk: Arc<Desk>,
    shown: Handle<Image>,
    drawn: Handle<Image>,
    pieces: Vec<Entity>,
    count: u32,
    since: Instant,
}

/// Between the viewer and the model: the newest of each kind of picture.
#[derive(Default)]
struct Desk {
    pile: Mutex<Pile>,
    news: Condvar,
}

#[derive(Default)]
struct Pile {
    drawn: Option<Vec<u8>>,
    made: Option<Vec<u8>>,
    done: bool,
}

#[derive(Component)]
struct Picture;

fn work(desk: &Desk, model: &Path) {
    let mut quick = match Quick::load(model) {
        Ok(q) => q,
        Err(e) => return error!("the picture model: {e:#}"),
    };
    loop {
        let Ok(mut pile) = desk.pile.lock() else {
            return;
        };
        let mut picture = loop {
            if pile.done {
                return;
            }
            match pile.drawn.take() {
                Some(p) => break p,
                None => match desk.news.wait(pile) {
                    Ok(p) => pile = p,
                    Err(_) => return,
                },
            }
        };
        drop(pile);
        if let Err(e) = quick.run(&mut picture) {
            return error!("the picture model: {e:#}");
        }
        if let Ok(mut pile) = desk.pile.lock() {
            pile.made = Some(picture);
        }
    }
}

fn target(w: u32, h: u32) -> Image {
    let mut image = Image::new_target_texture(w, h, TextureFormat::Rgba8UnormSrgb, None);
    image.texture_descriptor.usage |= TextureUsages::COPY_SRC;
    image
}

fn toggle(
    mut commands: Commands,
    keys: Res<ButtonInput<KeyCode>>,
    mut photo: ResMut<Photo>,
    mut images: ResMut<Assets<Image>>,
    cam: Single<Entity, (With<Camera3d>, Without<Backdrop>)>,
) {
    if keys.just_pressed(KeyCode::KeyP) {
        photo.want = !photo.want;
    }
    if photo.want == photo.on.is_some() {
        return;
    }
    if let Some(on) = photo.on.take() {
        if let Ok(mut pile) = on.desk.pile.lock() {
            pile.done = true;
        }
        on.desk.news.notify_all();
        for e in on.pieces {
            commands.entity(e).despawn();
        }
        commands
            .entity(*cam)
            .insert((RenderTarget::default(), IsDefaultUiCamera));
        return;
    }
    let (w, h) = (WIDTH as u32, HEIGHT as u32);
    let drawn = images.add(target(w * FINER, h * FINER));
    let small = images.add(target(w, h));
    let shown = images.add(target(w, h));
    commands
        .entity(*cam)
        .insert(RenderTarget::Image(drawn.clone().into()))
        .remove::<IsDefaultUiCamera>();
    // Draws the large picture into the small one.
    let shrink = commands
        .spawn((
            Camera2d,
            Camera {
                order: 1,
                ..default()
            },
            RenderTarget::Image(small.clone().into()),
            Msaa::Off,
        ))
        .id();
    let whole = Node {
        position_type: PositionType::Absolute,
        width: Val::Percent(100.0),
        height: Val::Percent(100.0),
        ..default()
    };
    let large = commands
        .spawn((
            whole,
            ImageNode::new(drawn.clone()),
            UiTargetCamera(shrink),
            Pickable::IGNORE,
        ))
        .id();
    // The window: the photograph, and the overlay over it.
    let window = commands
        .spawn((
            Camera2d,
            Camera {
                order: 2,
                ..default()
            },
            IsDefaultUiCamera,
            Msaa::Off,
        ))
        .id();
    let picture = commands
        .spawn((
            Picture,
            Node {
                position_type: PositionType::Absolute,
                ..default()
            },
            GlobalZIndex(-100),
            ImageNode::new(shown.clone()),
            Pickable::IGNORE,
        ))
        .id();
    let desk = Arc::new(Desk::default());
    let to = desk.clone();
    let read = commands
        .spawn(Readback::texture(small))
        .observe(move |mut got: On<ReadbackComplete>| {
            if let Ok(mut pile) = to.pile.lock() {
                pile.drawn = Some(std::mem::take(&mut got.data));
            }
            to.news.notify_one();
        })
        .id();
    let (to, model) = (desk.clone(), photo.model.clone());
    std::thread::spawn(move || work(&to, &model));
    photo.on = Some(Running {
        desk,
        shown,
        drawn,
        pieces: vec![shrink, large, window, picture, read],
        count: 0,
        since: Instant::now(),
    });
}

/// Puts the newest photograph on the window.
fn show(mut photo: ResMut<Photo>, mut images: ResMut<Assets<Image>>) {
    let Some(on) = &mut photo.bypass_change_detection().on else {
        return;
    };
    let made = on.desk.pile.lock().ok().and_then(|mut p| p.made.take());
    if let (Some(made), Some(mut image)) = (made, images.get_mut(&on.shown)) {
        image.data = Some(made);
        on.count += 1;
    }
    let s = on.since.elapsed().as_secs_f32();
    if s > 10.0 {
        info!("photographs: {:.0} a second", on.count as f32 / s);
        on.count = 0;
        on.since = Instant::now();
    }
}

/// The picture covers the window, whatever its shape.
fn fit(
    photo: Res<Photo>,
    window: Single<&Window, With<PrimaryWindow>>,
    mut picture: Query<&mut Node, With<Picture>>,
    mut cam: Single<&mut RenderTarget, (With<Camera3d>, Without<Backdrop>)>,
) {
    let (Some(on), Ok(mut node)) = (&photo.on, picture.single_mut()) else {
        return;
    };
    let (w, h) = (window.width(), window.height());
    let scale = (w / WIDTH as f32).max(h / HEIGHT as f32);
    let (pw, ph) = (WIDTH as f32 * scale, HEIGHT as f32 * scale);
    if node.width == Val::Px(pw)
        && node.left == Val::Px((w - pw) / 2.0)
        && node.height == Val::Px(ph)
    {
        return;
    }
    (node.width, node.height) = (Val::Px(pw), Val::Px(ph));
    (node.left, node.top) = (Val::Px((w - pw) / 2.0), Val::Px((h - ph) / 2.0));
    // So the mouse's place on the window is its place on the picture.
    **cam = RenderTarget::Image(ImageRenderTarget {
        handle: on.drawn.clone(),
        scale_factor: FINER as f32 / scale,
    });
}

/// The model never learned the path.
fn bare(photo: Res<Photo>, mut path: Query<&mut Visibility, With<PathAhead>>) {
    if photo.on.is_some() {
        for mut v in &mut path {
            *v = Visibility::Hidden;
        }
    } else if photo.is_changed() {
        for mut v in &mut path {
            *v = Visibility::Inherited;
        }
    }
}
