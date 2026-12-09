//! Frosted glass behind the overlay.
//!
//! Bevy's UI has no backdrop blur, so a second camera, a child of the main
//! one, renders the scene at an eighth of the window size into an image.
//! The overlay's cards draw that image through `glass.wgsl`, blurred and
//! tinted, so the road shows through them softly.

use bevy::asset::embedded_asset;
use bevy::camera::RenderTarget;
use bevy::prelude::*;
use bevy::render::render_resource::{AsBindGroup, Extent3d, TextureFormat};
use bevy::render::view::Msaa;
use bevy::shader::ShaderRef;
use bevy::window::{PrimaryWindow, WindowResized};

/// Backdrop resolution as a fraction of the window's physical size.
const DOWNSCALE: u32 = 16;

pub struct GlassPlugin;

impl Plugin for GlassPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "glass.wgsl");
        app.add_plugins(UiMaterialPlugin::<GlassMaterial>::default())
            .add_systems(Update, resize);
    }
}

/// Marks the backdrop camera, so queries for the main camera can skip it.
#[derive(Component)]
pub struct Backdrop;

/// The backdrop image and the materials that draw it.
#[derive(Resource)]
pub struct Glass {
    image: Handle<Image>,
    /// Card background: dark tint over the blurred scene.
    pub card: Handle<GlassMaterial>,
}

#[derive(AsBindGroup, Asset, TypePath, Clone)]
pub struct GlassMaterial {
    /// Linear RGB tint and how much of it covers the blurred scene.
    #[uniform(0)]
    tint: Vec4,
    /// xy: 1 / window physical size; zw: 1 / backdrop size.
    #[uniform(1)]
    scale: Vec4,
    #[texture(2)]
    #[sampler(3)]
    backdrop: Handle<Image>,
}

impl UiMaterial for GlassMaterial {
    fn fragment_shader() -> ShaderRef {
        "embedded://tdash_viewer/glass.wgsl".into()
    }
}

fn backdrop_size(window: &Window) -> UVec2 {
    (window.physical_size() / DOWNSCALE).max(UVec2::ONE)
}

fn scale_of(window: &Window) -> Vec4 {
    let w = window.physical_size().as_vec2().max(Vec2::ONE);
    let b = backdrop_size(window).as_vec2();
    Vec4::new(1.0 / w.x, 1.0 / w.y, 1.0 / b.x, 1.0 / b.y)
}

/// Adds the backdrop camera under the main camera and the glass materials.
/// Returns the backdrop camera, so the caller can give it the scene's look
/// (exposure, sky or fog) without the costly post effects.
pub fn spawn(
    commands: &mut Commands,
    main_camera: Entity,
    window: &Window,
    images: &mut Assets<Image>,
    materials: &mut Assets<GlassMaterial>,
) -> Entity {
    let size = backdrop_size(window);
    let image = images.add(Image::new_target_texture(
        size.x,
        size.y,
        TextureFormat::Rgba8UnormSrgb,
        None,
    ));
    let id = commands
        .spawn((
            Backdrop,
            Camera3d::default(),
            Camera {
                order: -1,
                ..default()
            },
            RenderTarget::Image(image.clone().into()),
            Msaa::Off,
            Transform::IDENTITY,
        ))
        .id();
    commands.entity(main_camera).add_child(id);

    let scale = scale_of(window);
    let card = materials.add(GlassMaterial {
        // Neutral mid-dark grey (about #464649) over most of the blur.
        tint: Vec4::new(0.06, 0.06, 0.066, 0.68),
        scale,
        backdrop: image.clone(),
    });
    commands.insert_resource(Glass { image, card });
    id
}

/// Keeps the backdrop at a fixed fraction of the window.
fn resize(
    mut events: MessageReader<WindowResized>,
    window: Single<&Window, With<PrimaryWindow>>,
    glass: Option<Res<Glass>>,
    mut images: ResMut<Assets<Image>>,
    mut materials: ResMut<Assets<GlassMaterial>>,
) {
    if events.read().count() == 0 {
        return;
    }
    let Some(glass) = glass else {
        return;
    };
    let size = backdrop_size(&window);
    if let Some(mut img) = images.get_mut(&glass.image) {
        img.resize(Extent3d {
            width: size.x,
            height: size.y,
            depth_or_array_layers: 1,
        });
    }
    let scale = scale_of(&window);
    for (_, m) in materials.iter_mut() {
        m.scale = scale;
    }
}
