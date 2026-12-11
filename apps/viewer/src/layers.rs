//! The picture in layers (`--shot` with `--layer`), so diffusion polishes
//! the street alone and the cars go over it, sharp, afterwards
//! (`tdash over`): everything as usual; the street with no
//! cars, shadows under them, traffic lights or path; and the cars and
//! traffic lights in one loud colour, which tells where they show.

use crate::lights::Head;
use crate::objects::Pooled;
use crate::scene::{EgoCar, PathAhead};
use bevy::camera::visibility::VisibilitySystems;
use bevy::ecs::query::QueryFilter;
use bevy::prelude::*;

#[derive(Clone, Copy, PartialEq, Eq, clap::ValueEnum)]
pub enum Layer {
    All,
    Street,
    Cars,
    /// Everything but the path: what the picture model is fed.
    Scene,
}

/// A shadow under a car.
#[derive(Component)]
pub struct Shadow;

/// A piece of a car, a traffic light or the path.
#[derive(Component)]
struct OnTop;

pub struct LayersPlugin(pub Layer);

impl Plugin for LayersPlugin {
    fn build(&self, app: &mut App) {
        if self.0 == Layer::All {
            return;
        }
        let before = VisibilitySystems::VisibilityPropagate;
        app.add_systems(PostStartup, mark);
        if self.0 == Layer::Scene {
            app.add_systems(PostUpdate, hide::<With<PathAhead>>.before(before));
        } else if self.0 == Layer::Street {
            app.add_systems(PostUpdate, hide::<With<OnTop>>.before(before));
        } else {
            app.add_systems(PostUpdate, hide::<SeeThrough>.before(before))
                .add_systems(PostStartup, loud)
                .add_systems(PostUpdate, flat);
        }
    }
}

/// What the street shows through.
type SeeThrough = Or<(With<PathAhead>, With<Shadow>)>;
type Roots = Or<(With<EgoCar>, With<Pooled>, With<Head>, With<PathAhead>)>;

fn mark(
    mut commands: Commands,
    roots: Query<Entity, Roots>,
    children: Query<&Children>,
    meshes: Query<(), With<Mesh3d>>,
) {
    for root in &roots {
        for e in std::iter::once(root).chain(children.iter_descendants(root)) {
            if meshes.contains(e) {
                commands.entity(e).insert(OnTop);
            }
        }
    }
}

fn hide<F: QueryFilter>(mut pieces: Query<&mut Visibility, F>) {
    for mut v in &mut pieces {
        *v = Visibility::Hidden;
    }
}

#[derive(Resource)]
struct Loud(Handle<StandardMaterial>);

fn loud(mut commands: Commands, mut materials: ResMut<Assets<StandardMaterial>>) {
    commands.insert_resource(Loud(materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.0, 1.0),
        unlit: true,
        double_sided: true,
        cull_mode: None,
        ..default()
    })));
}

/// Every frame: lamps and paint change their material as they go.
fn flat(
    loud: Res<Loud>,
    mut pieces: Query<
        &mut MeshMaterial3d<StandardMaterial>,
        (With<OnTop>, Without<PathAhead>, Without<Shadow>),
    >,
) {
    for mut m in &mut pieces {
        if m.0 != loud.0 {
            m.0 = loud.0.clone();
        }
    }
}
