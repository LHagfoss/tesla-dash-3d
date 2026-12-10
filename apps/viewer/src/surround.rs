//! The surroundings (`tdash plants` writes them): a 1 m grid of height and
//! colour from depth on all six cameras, drawn as a coloured height
//! surface around the road (tree lines, buildings, verges, embankments).
//! `Y` toggles.

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use std::collections::HashMap;
use std::path::Path;

const STAGE_FILE: &str = "stages/surround/surround.json";
/// Cells per mesh chunk side.
const CHUNK: i64 = 64;
/// Unseen cells next to seen ones are filled this many cells deep, so small
/// holes close.
const FILL_PASSES: usize = 2;
/// Just above the base ground plane (-0.03) and under the road layers.
const BASE_Y: f32 = -0.025;
/// Lower than this is ground (depth noise on flat road and grass is a few
/// tenths of a metre), metres.
const GROUND_M: f32 = 1.0;
/// Cells this close to the driven path are road and stay flat, metres.
const ROAD_CLEAR_M: f32 = 8.0;
/// Heights are averaged over this radius, cells, after the median: lone
/// tall cells melt into the ground, rows of them (tree lines) keep most of
/// their height.
const BLUR: i64 = 2;

#[derive(Clone, Copy)]
struct Cell {
    height: f32,
    colour: [f32; 3],
}

pub struct SurroundPlugin {
    cell_m: f32,
    cells: HashMap<(i64, i64), Cell>,
}

impl SurroundPlugin {
    pub fn new(drive_dir: &Path) -> SurroundPlugin {
        let (cell_m, cells) = load(&drive_dir.join(STAGE_FILE)).unwrap_or((1.0, HashMap::new()));
        SurroundPlugin { cell_m, cells }
    }
}

fn load(path: &Path) -> Option<(f32, HashMap<(i64, i64), Cell>)> {
    let v: serde_json::Value = serde_json::from_slice(&std::fs::read(path).ok()?).ok()?;
    let cell_m = v["cell_m"].as_f64()? as f32;
    let mut cells = HashMap::new();
    for c in v["cells"].as_array()? {
        let a: Vec<i64> = c
            .as_array()?
            .iter()
            .filter_map(serde_json::Value::as_i64)
            .collect();
        if a.len() != 6 {
            continue;
        }
        let colour = [a[3], a[4], a[5]].map(|v| v.clamp(0, 255) as f32 / 255.0);
        cells.insert(
            (a[0], a[1]),
            Cell {
                height: a[2] as f32 / 10.0,
                colour,
            },
        );
    }
    Some((cell_m, cells))
}

#[derive(Resource)]
struct Grid {
    cell_m: f32,
    cells: HashMap<(i64, i64), Cell>,
}

#[derive(Component)]
struct SurroundRoot;

impl Plugin for SurroundPlugin {
    fn build(&self, app: &mut App) {
        if self.cells.is_empty() {
            return;
        }
        info!("surround: {} cells", self.cells.len());
        app.insert_resource(Grid {
            cell_m: self.cell_m,
            cells: self.cells.clone(),
        })
        .add_systems(Startup, spawn)
        .add_systems(Update, toggle);
    }
}

/// Median of a cell's 3x3 neighbourhood heights (seen cells only), so one
/// wild depth does not stand up as a spike.
fn smoothed(cells: &HashMap<(i64, i64), Cell>) -> HashMap<(i64, i64), Cell> {
    cells
        .iter()
        .map(|(&(i, j), c)| {
            let mut hs: Vec<f32> = (-1..=1)
                .flat_map(|di| (-1..=1).map(move |dj| (i + di, j + dj)))
                .filter_map(|k| cells.get(&k).map(|n| n.height))
                .collect();
            hs.sort_by(f32::total_cmp);
            let height = hs[hs.len() / 2];
            ((i, j), Cell { height, ..*c })
        })
        .collect()
}

/// Flattens ground and the road corridor, then blurs heights.
fn shape(
    cells: &HashMap<(i64, i64), Cell>,
    road: &std::collections::HashSet<(i64, i64)>,
) -> HashMap<(i64, i64), Cell> {
    let flat: HashMap<(i64, i64), f32> = cells
        .iter()
        .map(|(k, c)| {
            let h = if c.height < GROUND_M || road.contains(k) {
                0.0
            } else {
                c.height
            };
            (*k, h)
        })
        .collect();
    cells
        .iter()
        .map(|(&(i, j), c)| {
            let (mut sum, mut n) = (0.0, 0.0);
            for di in -BLUR..=BLUR {
                for dj in -BLUR..=BLUR {
                    if let Some(h) = flat.get(&(i + di, j + dj)) {
                        sum += h;
                        n += 1.0;
                    }
                }
            }
            // Flat cells only rise once the blur from tall neighbours is
            // clearly more than noise, so photo road beside a tree line
            // stays uncovered.
            let blurred = sum / n;
            let height = if road.contains(&(i, j)) {
                0.0
            } else if flat[&(i, j)] == 0.0 {
                (blurred - GROUND_M).max(0.0)
            } else {
                blurred
            };
            ((i, j), Cell { height, ..*c })
        })
        .collect()
}

/// Cells within [`ROAD_CLEAR_M`] of the path, sampled every 2 m.
fn road_cells(replay: &crate::Replay, cell_m: f32) -> std::collections::HashSet<(i64, i64)> {
    let mut out = std::collections::HashSet::new();
    let r = (ROAD_CLEAR_M / cell_m).ceil() as i64;
    let mut t = replay.start;
    let mut last: Option<(f64, f64)> = None;
    while t <= replay.end {
        let p = replay.track.at(t);
        t += 0.1;
        if let Some((e, n)) = last
            && (p.east - e).hypot(p.north - n) < 2.0
        {
            continue;
        }
        last = Some((p.east, p.north));
        let (ci, cj) = (
            (p.east / f64::from(cell_m)).floor() as i64,
            (p.north / f64::from(cell_m)).floor() as i64,
        );
        for di in -r..=r {
            for dj in -r..=r {
                if ((di * di + dj * dj) as f32).sqrt() * cell_m <= ROAD_CLEAR_M {
                    out.insert((ci + di, cj + dj));
                }
            }
        }
    }
    out
}

/// Fills unseen cells that touch seen ones with their neighbours' mean.
fn fill(mut cells: HashMap<(i64, i64), Cell>, passes: usize) -> HashMap<(i64, i64), Cell> {
    for _ in 0..passes {
        let mut add = Vec::new();
        for &(i, j) in cells.keys() {
            for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                let k = (i + di, j + dj);
                if cells.contains_key(&k) {
                    continue;
                }
                let around: Vec<&Cell> = [(1, 0), (-1, 0), (0, 1), (0, -1)]
                    .iter()
                    .filter_map(|(a, b)| cells.get(&(k.0 + a, k.1 + b)))
                    .collect();
                let n = around.len() as f32;
                let height = around.iter().map(|c| c.height).sum::<f32>() / n;
                let colour =
                    std::array::from_fn(|ch| around.iter().map(|c| c.colour[ch]).sum::<f32>() / n);
                add.push((k, Cell { height, colour }));
            }
        }
        cells.extend(add);
    }
    cells
}

fn spawn(
    mut commands: Commands,
    grid: Res<Grid>,
    replay: Res<crate::Replay>,
    real: Res<crate::real::Real>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let road = road_cells(&replay, grid.cell_m);
    let mut cells = fill(shape(&smoothed(&grid.cells), &road), FILL_PASSES);
    // Where the splats show the street, only the ground's colour is left.
    for (&(i, j), c) in &mut cells {
        let at = |k: i64| (k as f64 + 0.5) * f64::from(grid.cell_m);
        if real.covers(at(i), at(j)) {
            c.height = 0.0;
        }
    }
    let material = materials.add(StandardMaterial {
        base_color: Color::WHITE,
        perceptual_roughness: 1.0,
        reflectance: 0.1,
        ..default()
    });
    let root = commands
        .spawn((
            SurroundRoot,
            Transform::default(),
            Visibility::default(),
            Name::new("surround"),
        ))
        .id();
    let mut chunks: HashMap<(i64, i64), Vec<(i64, i64)>> = HashMap::new();
    for &(i, j) in cells.keys() {
        chunks
            .entry((i.div_euclid(CHUNK), j.div_euclid(CHUNK)))
            .or_default()
            .push((i, j));
    }
    let mut total = 0;
    for list in chunks.values() {
        let Some(mesh) = chunk_mesh(&cells, list, grid.cell_m) else {
            continue;
        };
        total += 1;
        commands.spawn((
            Mesh3d(meshes.add(mesh)),
            MeshMaterial3d(material.clone()),
            Transform::default(),
            ChildOf(root),
        ));
    }
    info!("surround: {total} chunks");
}

/// One quad (two triangles) per cell whose right, upper and diagonal
/// neighbours are also known; vertices sit at cell centres. East is +x,
/// north is -z.
fn chunk_mesh(cells: &HashMap<(i64, i64), Cell>, list: &[(i64, i64)], cell_m: f32) -> Option<Mesh> {
    let mut index: HashMap<(i64, i64), u32> = HashMap::new();
    let mut pos: Vec<[f32; 3]> = Vec::new();
    let mut col: Vec<[f32; 4]> = Vec::new();
    let mut tris: Vec<u32> = Vec::new();
    let mut vertex = |k: (i64, i64), c: &Cell| -> u32 {
        *index.entry(k).or_insert_with(|| {
            pos.push([
                (k.0 as f32 + 0.5) * cell_m,
                BASE_Y + c.height,
                -(k.1 as f32 + 0.5) * cell_m,
            ]);
            let lin = Color::srgb(c.colour[0], c.colour[1], c.colour[2]).to_linear();
            col.push([lin.red, lin.green, lin.blue, 1.0]);
            (pos.len() - 1) as u32
        })
    };
    for &(i, j) in list {
        let ks = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
        let Some(cs) = ks
            .iter()
            .map(|k| cells.get(k))
            .collect::<Option<Vec<&Cell>>>()
        else {
            continue;
        };
        let v: Vec<u32> = ks.iter().zip(&cs).map(|(k, c)| vertex(*k, c)).collect();
        // Counter-clockwise seen from above (+y), with north at -z.
        tris.extend([v[0], v[1], v[2], v[0], v[2], v[3]]);
    }
    if tris.is_empty() {
        return None;
    }
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::RENDER_WORLD,
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, pos);
    mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, col);
    mesh.insert_indices(Indices::U32(tris));
    mesh.compute_smooth_normals();
    Some(mesh)
}

fn toggle(keys: Res<ButtonInput<KeyCode>>, mut root: Single<&mut Visibility, With<SurroundRoot>>) {
    if keys.just_pressed(KeyCode::KeyY) {
        **root = match **root {
            Visibility::Hidden => Visibility::Inherited,
            _ => Visibility::Hidden,
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cell(h: f32) -> Cell {
        Cell {
            height: h,
            colour: [0.5; 3],
        }
    }

    #[test]
    fn a_lone_spike_is_smoothed_away() {
        let mut cells = HashMap::new();
        for i in 0..3 {
            for j in 0..3 {
                cells.insert((i, j), cell(1.0));
            }
        }
        cells.insert((1, 1), cell(20.0));
        assert_eq!(smoothed(&cells)[&(1, 1)].height, 1.0);
    }

    #[test]
    fn quads_face_up() {
        let mut cells = HashMap::new();
        for k in [(0, 0), (1, 0), (1, 1), (0, 1)] {
            cells.insert(k, cell(0.0));
        }
        let mesh = chunk_mesh(&cells, &[(0, 0)], 1.0).unwrap();
        let Some(bevy::mesh::VertexAttributeValues::Float32x3(n)) =
            mesh.attribute(Mesh::ATTRIBUTE_NORMAL)
        else {
            panic!("normals");
        };
        assert!(n.iter().all(|v| v[1] > 0.9), "{n:?}");
    }
}
