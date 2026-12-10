//! The picture in layers (`--shot` with `--layer`), so diffusion polishes
//! the street alone and the cars go over it, sharp, afterwards
//! (`tdash over`): everything as usual; the street with the cars' shadows
//! but no cars and no path; and everything with the cars in one loud
//! colour, which tells where they show.

use crate::objects::Pooled;
use crate::scene::{EgoCar, PathAhead};
use bevy::camera::visibility::VisibilitySystems;
use bevy::prelude::*;

#[derive(Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum Layer {
    All,
    Street,
    Cars,
}

/// A shadow under a car: it stays on the street.
#[derive(Component)]
pub struct Shadow;

/// A piece of a car, or the path.
#[derive(Component)]
struct OnTop;

pub struct LayersPlugin(pub Layer);

impl Plugin for LayersPlugin {
    fn build(&self, app: &mut App) {
        if self.0 == Layer::All {
            return;
        }
        app.add_systems(PostStartup, mark);
        if self.0 == Layer::Street {
            app.add_systems(
                PostUpdate,
                hide.before(VisibilitySystems::VisibilityPropagate),
            );
        } else {
            app.add_systems(PostStartup, flat.after(mark));
        }
    }
}

type Roots = Or<(With<EgoCar>, With<Pooled>, With<PathAhead>)>;

fn mark(
    mut commands: Commands,
    roots: Query<Entity, Roots>,
    children: Query<&Children>,
    meshes: Query<(), (With<Mesh3d>, Without<Shadow>)>,
) {
    for root in &roots {
        for e in std::iter::once(root).chain(children.iter_descendants(root)) {
            if meshes.contains(e) {
                commands.entity(e).insert(OnTop);
            }
        }
    }
}

fn hide(mut pieces: Query<&mut Visibility, With<OnTop>>) {
    for mut v in &mut pieces {
        *v = Visibility::Hidden;
    }
}

fn flat(
    mut commands: Commands,
    pieces: Query<Entity, (With<OnTop>, Without<PathAhead>)>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let loud = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.0, 1.0),
        unlit: true,
        double_sided: true,
        cull_mode: None,
        ..default()
    });
    for e in &pieces {
        commands.entity(e).insert(MeshMaterial3d(loud.clone()));
    }
}
