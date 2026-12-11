//! Road surface built once at startup from the `lanes` and `objects` stages:
//! - Our carriageway follows the driving model's left and right road edges,
//!   smoothed along the path and falling back to the default three-lane width
//!   where the model is missing or uncertain.
//! - The opposite carriageway is estimated from oncoming vehicle tracks
//!   (heading within ~25 deg of reversed, speed > 3 m/s), with a darker
//!   median strip/verge between the two carriageways.

use crate::lanes::ModelLanes;
use crate::scene::{LANE_W, Path, PathPoint, Strips};
use bevy::prelude::*;
use std::path::{Path as FsPath, PathBuf};
use tdash_core::objects::{Class, ObjectTrack, STAGE_DIR, TRACKS_FILE, Tracks};

/// Default half-width when model road edges are missing or uncertain, metres.
const DEFAULT_HALF_W: f32 = LANE_W * 1.5;
/// Shoulder band outside the road edges, metres.
const SHOULDER_W: f32 = 0.8;
/// Plausible single-side edge distance from ego centre, metres.
const EDGE_MIN_M: f32 = 1.2;
const EDGE_MAX_M: f32 = 18.0;
/// Spatial smoothing half-width for model road edges, metres.
const EDGE_SMOOTH_M: f32 = 8.0;
/// Final light smoothing half-width for road edges, metres.
const EDGE_FINAL_SMOOTH_M: f32 = 4.0;
/// Uncertain edge gaps shorter than this are interpolated; longer ones ease
/// back to `DEFAULT_HALF_W`.
const EDGE_INTERP_MAX_M: f32 = 40.0;
/// Distance over which an edge eases between model and default, metres.
const EDGE_BLEND_M: f32 = 20.0;

/// Minimum vehicle speed to count as oncoming traffic, m/s.
const ONCOMING_MIN_SPEED_MPS: f64 = 3.0;
/// Maximum heading deviation from exact reversed ego heading, degrees.
const ONCOMING_MAX_ANGLE_DEG: f32 = 25.0;
/// Time window around a track point when matching it to the ego path, seconds.
const MATCH_TIME_WINDOW_S: f64 = 15.0;
/// Maximum lateral distance from the ego path for an oncoming vehicle, metres.
const ONCOMING_MAX_LATERAL_M: f32 = 40.0;
/// Path stretch length for robust median estimation, metres.
const STRETCH_BIN_M: f32 = 35.0;
/// Minimum oncoming observations in a stretch to establish evidence.
const MIN_BIN_OBS: usize = 3;
/// Smoothing half-width across populated stretches, metres.
const FAR_STRETCH_SMOOTH_M: f32 = 80.0;
/// Longest gap between stretches with oncoming evidence to interpolate, metres.
const FAR_MAX_GAP_M: f32 = 250.0;
/// How far past the first/last evidence stretch to extend the far carriageway.
const FAR_END_EXTEND_M: f32 = 50.0;
/// Final spatial smoothing half-width along each far-carriageway run, metres.
const FAR_FINAL_SMOOTH_M: f32 = 15.0;
/// Width of the opposite carriageway (two lanes), metres.
const FAR_CARRIAGEWAY_W: f32 = LANE_W * 2.0;
/// Minimum gap between carriageways before drawing a median strip, metres.
const MEDIAN_MIN_W: f32 = 0.3;

pub struct RoadPlugin {
    drive_dir: PathBuf,
}

impl RoadPlugin {
    pub fn new(drive_dir: PathBuf) -> Self {
        Self { drive_dir }
    }
}

impl Plugin for RoadPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(RoadDriveDir(self.drive_dir.clone()))
            .add_systems(Startup, setup.after(crate::scene::setup));
    }
}

#[derive(Resource)]
pub struct RoadDriveDir(PathBuf);

/// Per-`PathPoint` road geometry in `PathPoint::left` coordinates (positive =
/// left of ego, negative = right of ego).
pub struct RoadProfile {
    pub our_left: Vec<f32>,
    pub our_right: Vec<f32>,
    pub far_center: Vec<Option<f32>>,
    pub stats: RoadStats,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RoadStats {
    pub median_width_m: f32,
    pub edge_coverage_pct: f32,
    pub far_coverage_pct: f32,
    pub median_far_offset_m: Option<f32>,
    pub median_strip_width_m: Option<f32>,
}

fn load_tracks(drive_dir: &FsPath) -> Vec<ObjectTrack> {
    let path = drive_dir.join(STAGE_DIR).join(TRACKS_FILE);
    std::fs::read(&path)
        .ok()
        .and_then(|b| serde_json::from_slice::<Tracks>(&b).ok())
        .map(|t| t.tracks)
        .unwrap_or_default()
}

fn setup(
    mut commands: Commands,
    drive_dir: Res<RoadDriveDir>,
    path: Res<Path>,
    lanes: Res<ModelLanes>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let tracks = load_tracks(&drive_dir.0);
    let mut profile = build_profile(&path.points, &lanes, &tracks);
    // The one `tdash across` found takes its place.
    if drive_dir.0.join(crate::across::FILE).is_file() {
        profile.far_center.fill(None);
    }
    let s = &profile.stats;
    if let Some(far_off) = s.median_far_offset_m {
        let med_str = s
            .median_strip_width_m
            .map(|w| format!(", median strip {w:.1} m"))
            .unwrap_or_default();
        eprintln!(
            "road: median width {:.2} m ({:.0}% model edges), far carriageway {:.0}% of drive at {:.1} m offset{med_str}",
            s.median_width_m, s.edge_coverage_pct, s.far_coverage_pct, far_off
        );
    } else {
        eprintln!(
            "road: median width {:.2} m ({:.0}% model edges), no far carriageway",
            s.median_width_m, s.edge_coverage_pct
        );
    }

    let (shoulder_mesh, median_mesh, asphalt_mesh) = build_meshes(&path.points, &profile);
    let surface = |m: &mut Assets<StandardMaterial>, c: Color, roughness: f32, reflectance: f32| {
        m.add(StandardMaterial {
            base_color: c,
            perceptual_roughness: roughness,
            reflectance,
            ..default()
        })
    };

    // Under a photographed road, ground no camera saw takes its colour.
    let photo = photo_asphalt(&drive_dir.0);
    commands.spawn((
        Mesh3d(meshes.add(shoulder_mesh)),
        MeshMaterial3d(surface(
            &mut materials,
            Color::srgb(0.42, 0.42, 0.41),
            0.92,
            0.3,
        )),
    ));
    if median_mesh.count_vertices() > 0 {
        commands.spawn((
            Mesh3d(meshes.add(median_mesh)),
            MeshMaterial3d(match photo {
                // Nearer the road's colour than the dark: what a camera
                // missed should not stand out.
                Some([r, g, b]) => materials.add(StandardMaterial {
                    base_color: Color::srgb_u8(r, g, b).darker(0.04),
                    unlit: true,
                    ..default()
                }),
                None => surface(&mut materials, Color::srgb(0.19, 0.20, 0.19), 0.98, 0.2),
            }),
        ));
    }
    let asphalt = match photo {
        Some([r, g, b]) => materials.add(StandardMaterial {
            base_color: Color::srgb_u8(r, g, b),
            unlit: true,
            ..default()
        }),
        None => surface(&mut materials, Color::srgb(0.27, 0.275, 0.28), 0.92, 0.3),
    };
    commands.spawn((Mesh3d(meshes.add(asphalt_mesh)), MeshMaterial3d(asphalt)));
}

/// The usual colour of the land around the road, by the coarse ground.
pub fn photo_land(drive_dir: &RoadDriveDir) -> Option<[u8; 3]> {
    usual(&drive_dir.0.join("stages/ground/wide"), |_| true)
}

/// The usual colour of the road in the photographic atlas: the middle of
/// its fully seen, near-grey pixels.
fn photo_asphalt(drive_dir: &std::path::Path) -> Option<[u8; 3]> {
    usual(&drive_dir.join("stages/ground/tiles"), |p| {
        let (lo, hi) = (p[0].min(p[1]).min(p[2]), p[0].max(p[1]).max(p[2]));
        hi - lo < 14
    })
}

/// The middle of the fully seen pixels `counts` picks from a folder of
/// ground tiles.
fn usual(tiles: &std::path::Path, counts: impl Fn(&[u8]) -> bool) -> Option<[u8; 3]> {
    let mut paths: Vec<_> = std::fs::read_dir(tiles)
        .ok()?
        .flatten()
        .map(|f| f.path())
        .collect();
    paths.sort();
    let step = (paths.len() / 40).max(1);
    let mut seen: [Vec<u8>; 3] = Default::default();
    for path in paths.iter().step_by(step) {
        let Ok((_, rgba)) = crate::atlas::read_tile(path) else {
            continue;
        };
        for p in rgba.chunks_exact(4).step_by(97) {
            if p[3] == 255 && counts(p) {
                for k in 0..3 {
                    seen[k].push(p[k]);
                }
            }
        }
    }
    if seen[0].is_empty() {
        return None;
    }
    Some(seen.map(|mut v| {
        let mid = v.len() / 2;
        *v.select_nth_unstable(mid).1
    }))
}

pub fn build_profile(
    points: &[PathPoint],
    lanes: &ModelLanes,
    tracks: &[ObjectTrack],
) -> RoadProfile {
    let n = points.len();
    if n == 0 {
        return RoadProfile {
            our_left: Vec::new(),
            our_right: Vec::new(),
            far_center: Vec::new(),
            stats: RoadStats::default(),
        };
    }

    let (our_left, left_cov) = build_edge(points, lanes, 0, DEFAULT_HALF_W);
    let (our_right, right_cov) = build_edge(points, lanes, 1, -DEFAULT_HALF_W);
    let far_center = build_far_carriageway(points, &our_left, &our_right, tracks);

    let widths: Vec<f32> = our_left
        .iter()
        .zip(&our_right)
        .map(|(l, r)| l - r)
        .collect();
    let median_width_m = median(&widths).unwrap_or(DEFAULT_HALF_W * 2.0);
    let edge_coverage_pct = 0.5 * (left_cov + right_cov);

    let far_vals: Vec<f32> = far_center.iter().flatten().copied().collect();
    let far_coverage_pct = 100.0 * far_vals.len() as f32 / n as f32;
    let median_far_offset_m = median(&far_vals);

    let mut median_widths = Vec::new();
    for i in 0..n {
        if let Some(fc) = far_center[i] {
            let gap = median_gap(our_left[i], our_right[i], fc);
            if gap > MEDIAN_MIN_W {
                median_widths.push(gap);
            }
        }
    }
    let median_strip_width_m = median(&median_widths);

    RoadProfile {
        our_left,
        our_right,
        far_center,
        stats: RoadStats {
            median_width_m,
            edge_coverage_pct,
            far_coverage_pct,
            median_far_offset_m,
            median_strip_width_m,
        },
    }
}

/// Build one side (`edge_idx`: 0 = left, 1 = right) of our carriageway in
/// `PathPoint::left` coordinates, returning the smoothed offsets and the
/// percentage of points backed by confident model edges.
fn build_edge(
    points: &[PathPoint],
    lanes: &ModelLanes,
    edge_idx: usize,
    default_offset: f32,
) -> (Vec<f32>, f32) {
    let n = points.len();
    if !lanes.available() {
        return (vec![default_offset; n], 0.0);
    }

    let mut raw: Vec<(f32, f32)> = Vec::with_capacity(n);
    for p in points {
        if let Some((edges, stds)) = lanes.road_edges_at(p.t_s) {
            // Model y is positive to the right; `PathPoint::left` is positive to the left.
            let offset = -edges[edge_idx];
            let clamped = if edge_idx == 0 {
                offset.clamp(EDGE_MIN_M, EDGE_MAX_M)
            } else {
                offset.clamp(-EDGE_MAX_M, -EDGE_MIN_M)
            };
            let conf = (1.5 - stds[edge_idx]).clamp(0.0, 1.0);
            raw.push((clamped, conf));
        } else {
            raw.push((default_offset, 0.0));
        }
    }

    // Confidence-weighted spatial smooth over ±EDGE_SMOOTH_M.
    let mut est: Vec<Option<f32>> = vec![None; n];
    let mut covered = 0usize;
    let mut lo = 0usize;
    let mut hi = 0usize;
    for i in 0..n {
        let d = points[i].dist;
        while lo < n && points[lo].dist < d - EDGE_SMOOTH_M {
            lo += 1;
        }
        while hi < n && points[hi].dist <= d + EDGE_SMOOTH_M {
            hi += 1;
        }
        let mut wsum = 0.0f32;
        let mut vsum = 0.0f32;
        for j in lo..hi {
            let (val, conf) = raw[j];
            if conf <= 0.0 {
                continue;
            }
            let spatial = (1.0 - (points[j].dist - d).abs() / EDGE_SMOOTH_M).max(0.0);
            let w = spatial * conf;
            wsum += w;
            vsum += w * val;
        }
        if wsum >= 0.5 {
            est[i] = Some(vsum / wsum);
            covered += 1;
        }
    }

    // Fill uncertain/missing gaps: interpolate short ones, ease to default over long ones.
    let mut filled = vec![default_offset; n];
    let mut prev_known: Vec<Option<usize>> = vec![None; n];
    let mut next_known: Vec<Option<usize>> = vec![None; n];
    let mut last = None;
    for i in 0..n {
        if est[i].is_some() {
            last = Some(i);
        }
        prev_known[i] = last;
    }
    let mut next = None;
    for i in (0..n).rev() {
        if est[i].is_some() {
            next = Some(i);
        }
        next_known[i] = next;
    }

    for i in 0..n {
        if let Some(v) = est[i] {
            filled[i] = v;
            continue;
        }
        let d = points[i].dist;
        filled[i] = match (prev_known[i], next_known[i]) {
            (Some(a), Some(b)) => {
                let da = points[a].dist;
                let db = points[b].dist;
                let va = est[a].unwrap();
                let vb = est[b].unwrap();
                let gap = db - da;
                if gap <= EDGE_INTERP_MAX_M {
                    let f = ((d - da) / gap.max(1e-6)).clamp(0.0, 1.0);
                    va + (vb - va) * f
                } else {
                    let from_a = ((d - da) / EDGE_BLEND_M).clamp(0.0, 1.0);
                    let from_b = ((db - d) / EDGE_BLEND_M).clamp(0.0, 1.0);
                    if from_a < 1.0 {
                        va + (default_offset - va) * from_a
                    } else if from_b < 1.0 {
                        vb + (default_offset - vb) * from_b
                    } else {
                        default_offset
                    }
                }
            }
            (Some(a), None) => {
                let va = est[a].unwrap();
                let f = ((d - points[a].dist) / EDGE_BLEND_M).clamp(0.0, 1.0);
                va + (default_offset - va) * f
            }
            (None, Some(b)) => {
                let vb = est[b].unwrap();
                let f = ((points[b].dist - d) / EDGE_BLEND_M).clamp(0.0, 1.0);
                vb + (default_offset - vb) * f
            }
            (None, None) => default_offset,
        };
    }

    let smoothed = smooth_series(points, &filled, EDGE_FINAL_SMOOTH_M);
    (smoothed, 100.0 * covered as f32 / n as f32)
}

/// Estimate the opposite carriageway's signed centre offset along `PathPoint::left`
/// from oncoming vehicle tracks.
fn build_far_carriageway(
    points: &[PathPoint],
    our_left: &[f32],
    our_right: &[f32],
    tracks: &[ObjectTrack],
) -> Vec<Option<f32>> {
    let n = points.len();
    if n == 0 || tracks.is_empty() {
        return vec![None; n];
    }

    let max_dot = -(ONCOMING_MAX_ANGLE_DEG.to_radians().cos());
    let mut raw_obs: Vec<(f32, f32)> = Vec::new(); // (dist_m, lateral_left_m)

    for tr in tracks {
        if !matches!(
            tr.class,
            Class::Car | Class::Truck | Class::Bus | Class::Motorcycle
        ) {
            continue;
        }
        let pts = &tr.points;
        if pts.len() < 2 {
            continue;
        }
        for (k, pt) in pts.iter().enumerate() {
            let a = &pts[k.saturating_sub(1)];
            let b = &pts[(k + 1).min(pts.len() - 1)];
            let dt = b.t_s - a.t_s;
            if dt <= 1e-3 {
                continue;
            }
            let speed = (b.east - a.east).hypot(b.north - a.north) / dt;
            if speed < ONCOMING_MIN_SPEED_MPS {
                continue;
            }

            // Find the nearest path point within ±MATCH_TIME_WINDOW_S.
            let lo = points.partition_point(|p| p.t_s < pt.t_s - MATCH_TIME_WINDOW_S);
            let hi = points.partition_point(|p| p.t_s <= pt.t_s + MATCH_TIME_WINDOW_S);
            let obj_pos = Vec3::new(pt.east as f32, 0.0, -(pt.north as f32));
            let mut best: Option<(f32, usize)> = None;
            for (i, p) in points[lo..hi].iter().enumerate() {
                let d2 = (obj_pos - p.pos).length_squared();
                if best.is_none_or(|(bd2, _)| d2 < bd2) {
                    best = Some((d2, lo + i));
                }
            }
            let Some((d2, idx)) = best else {
                continue;
            };
            if d2 > ONCOMING_MAX_LATERAL_M * ONCOMING_MAX_LATERAL_M {
                continue;
            }

            let pp = &points[idx];
            // Ego forward in Bevy XZ: `left = (-cos h, -sin h)`, so `fwd = (-left.z, left.x)`.
            let ego_fwd = Vec2::new(-pp.left.z, pp.left.x);
            let obj_fwd = Vec2::new(pt.heading.sin() as f32, -(pt.heading.cos() as f32));
            if obj_fwd.dot(ego_fwd) > max_dot {
                continue;
            }

            let lateral = (obj_pos - pp.pos).dot(pp.left);
            if lateral.abs() > ONCOMING_MAX_LATERAL_M {
                continue;
            }
            // Ignore detections inside our own carriageway.
            if lateral < our_left[idx] - 1.0 && lateral > our_right[idx] + 1.0 {
                continue;
            }
            raw_obs.push((pp.dist, lateral));
        }
    }

    if raw_obs.is_empty() {
        return vec![None; n];
    }

    // Keep observations on the drive's dominant oncoming side (left in RHT, right in LHT).
    let pos_count = raw_obs.iter().filter(|(_, l)| *l > 0.0).count();
    let neg_count = raw_obs.len() - pos_count;
    let side = if pos_count >= neg_count { 1.0f32 } else { -1.0 };
    raw_obs.retain(|(_, l)| *l * side > 0.0);

    let total_dist = points.last().map(|p| p.dist).unwrap_or(0.0);
    let num_bins = ((total_dist / STRETCH_BIN_M).floor() as usize) + 1;
    let mut bins: Vec<Vec<f32>> = vec![Vec::new(); num_bins];
    for (d, lat) in raw_obs {
        let b = ((d / STRETCH_BIN_M).floor() as usize).min(num_bins - 1);
        bins[b].push(lat);
    }

    // Robust median per stretch.
    let mut anchors: Vec<(f32, f32)> = Vec::new();
    for (b, vals) in bins.iter().enumerate() {
        if vals.len() >= MIN_BIN_OBS
            && let Some(med) = median(vals)
        {
            anchors.push(((b as f32 + 0.5) * STRETCH_BIN_M, med));
        }
    }
    if anchors.is_empty() {
        return vec![None; n];
    }

    // Smooth populated stretch medians along the path.
    let smoothed_anchors: Vec<(f32, f32)> = anchors
        .iter()
        .map(|&(d, _)| {
            let mut wsum = 0.0f32;
            let mut vsum = 0.0f32;
            for &(dj, vj) in &anchors {
                let dist = (dj - d).abs();
                if dist < FAR_STRETCH_SMOOTH_M {
                    let w = 1.0 - dist / FAR_STRETCH_SMOOTH_M;
                    wsum += w;
                    vsum += w * vj;
                }
            }
            (d, vsum / wsum.max(1e-6))
        })
        .collect();

    // Interpolate across short gaps; leave long gaps empty.
    let mut raw_far: Vec<Option<f32>> = vec![None; n];
    for (i, p) in points.iter().enumerate() {
        let d = p.dist;
        let k = smoothed_anchors.partition_point(|(ad, _)| *ad <= d);
        raw_far[i] = match (k.checked_sub(1), smoothed_anchors.get(k)) {
            (Some(a), Some(&(db, vb))) => {
                let (da, va) = smoothed_anchors[a];
                if db - da <= FAR_MAX_GAP_M {
                    let f = ((d - da) / (db - da).max(1e-6)).clamp(0.0, 1.0);
                    Some(va + (vb - va) * f)
                } else if d - da <= FAR_END_EXTEND_M {
                    Some(va)
                } else if db - d <= FAR_END_EXTEND_M {
                    Some(vb)
                } else {
                    None
                }
            }
            (Some(a), None) => {
                let (da, va) = smoothed_anchors[a];
                (d - da <= FAR_END_EXTEND_M).then_some(va)
            }
            (None, Some(&(db, vb))) => (db - d <= FAR_END_EXTEND_M).then_some(vb),
            (None, None) => None,
        };
    }

    // Smooth each contiguous far-carriageway run.
    let mut out = vec![None; n];
    let mut run_start = 0usize;
    while run_start < n {
        if raw_far[run_start].is_none() {
            run_start += 1;
            continue;
        }
        let mut run_end = run_start + 1;
        while run_end < n && raw_far[run_end].is_some() {
            run_end += 1;
        }
        let vals: Vec<f32> = raw_far[run_start..run_end]
            .iter()
            .map(|v| v.unwrap())
            .collect();
        let smoothed = smooth_series(&points[run_start..run_end], &vals, FAR_FINAL_SMOOTH_M);
        for (k, v) in smoothed.into_iter().enumerate() {
            out[run_start + k] = Some(v);
        }
        run_start = run_end;
    }

    out
}

fn far_spans(our_left: f32, our_right: f32, far_center: f32) -> ((f32, f32), Option<(f32, f32)>) {
    let half = FAR_CARRIAGEWAY_W * 0.5;
    if far_center >= 0.0 {
        let inner = (far_center - half).max(our_left);
        let outer = (far_center + half).max(inner + 1.0);
        let median = (inner - our_left > MEDIAN_MIN_W).then_some((inner, our_left));
        ((outer, inner), median)
    } else {
        let inner = (far_center + half).min(our_right);
        let outer = (far_center - half).min(inner - 1.0);
        let median = (our_right - inner > MEDIAN_MIN_W).then_some((our_right, inner));
        ((inner, outer), median)
    }
}

fn median_gap(our_left: f32, our_right: f32, far_center: f32) -> f32 {
    let half = FAR_CARRIAGEWAY_W * 0.5;
    if far_center >= 0.0 {
        (far_center - half) - our_left
    } else {
        our_right - (far_center + half)
    }
}

pub fn build_meshes(points: &[PathPoint], profile: &RoadProfile) -> (Mesh, Mesh, Mesh) {
    let mut shoulders = Strips::default();
    let mut median_strip = Strips::default();
    let mut asphalt = Strips::default();

    // Our carriageway: shoulder band and asphalt.
    add_ribbon(&mut shoulders, points, -0.012, |i| {
        Some((
            profile.our_left[i] + SHOULDER_W,
            profile.our_right[i] - SHOULDER_W,
        ))
    });
    add_ribbon(&mut asphalt, points, -0.008, |i| {
        Some((profile.our_left[i], profile.our_right[i]))
    });

    // Far carriageway asphalt, outer shoulder, and median strip between carriageways.
    add_ribbon(&mut shoulders, points, -0.012, |i| {
        let fc = profile.far_center[i]?;
        let ((hi, lo), _) = far_spans(profile.our_left[i], profile.our_right[i], fc);
        if fc >= 0.0 {
            Some((hi + SHOULDER_W, lo))
        } else {
            Some((hi, lo - SHOULDER_W))
        }
    });
    add_ribbon(&mut median_strip, points, -0.010, |i| {
        let fc = profile.far_center[i]?;
        let (_, med) = far_spans(profile.our_left[i], profile.our_right[i], fc);
        med
    });
    add_ribbon(&mut asphalt, points, -0.008, |i| {
        let fc = profile.far_center[i]?;
        let (far, _) = far_spans(profile.our_left[i], profile.our_right[i], fc);
        Some(far)
    });

    (shoulders.mesh(), median_strip.mesh(), asphalt.mesh())
}

fn add_ribbon(
    strips: &mut Strips,
    points: &[PathPoint],
    y: f32,
    span: impl Fn(usize) -> Option<(f32, f32)>,
) {
    let mut prev: Option<u32> = None;
    for (i, p) in points.iter().enumerate() {
        let Some((hi, lo)) = span(i) else {
            prev = None;
            continue;
        };
        let width = hi - lo;
        if width <= 0.05 {
            prev = None;
            continue;
        }
        let center_offset = 0.5 * (hi + lo);
        let c = p.pos + p.left * center_offset + Vec3::Y * y;
        let idx = strips.push(c, p.left, width, [1.0; 4]);
        if let Some(j) = prev {
            strips.quad(j, idx);
        }
        prev = Some(idx);
    }
}

fn smooth_series(points: &[PathPoint], values: &[f32], half_w_m: f32) -> Vec<f32> {
    let n = points.len();
    let mut out = vec![0.0; n];
    let mut lo = 0usize;
    let mut hi = 0usize;
    for i in 0..n {
        let d = points[i].dist;
        while lo < n && points[lo].dist < d - half_w_m {
            lo += 1;
        }
        while hi < n && points[hi].dist <= d + half_w_m {
            hi += 1;
        }
        let mut wsum = 0.0f32;
        let mut vsum = 0.0f32;
        for j in lo..hi {
            let w = (1.0 - (points[j].dist - d).abs() / half_w_m).max(0.0);
            wsum += w;
            vsum += w * values[j];
        }
        out[i] = if wsum > 0.0 { vsum / wsum } else { values[i] };
    }
    out
}

fn median(vals: &[f32]) -> Option<f32> {
    if vals.is_empty() {
        return None;
    }
    let mut sorted = vals.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let m = sorted.len() / 2;
    if sorted.len() % 2 == 1 {
        Some(sorted[m])
    } else {
        Some(0.5 * (sorted[m - 1] + sorted[m]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;
    use tdash_core::lanes::LaneFrame;
    use tdash_core::objects::TrackPoint;

    /// Straight path heading due north (+north = -Z) at 10 m/s, 1 m spacing.
    fn straight_path(len_m: usize) -> Vec<PathPoint> {
        (0..len_m)
            .map(|i| {
                let d = i as f32;
                PathPoint {
                    t_s: i as f64 * 0.1,
                    pos: Vec3::new(0.0, 0.0, -d),
                    left: Vec3::new(-1.0, 0.0, 0.0),
                    dist: d,
                }
            })
            .collect()
    }

    fn lane_frame(t_s: f64, left_y: f32, right_y: f32, std: f32) -> LaneFrame {
        LaneFrame {
            t_s,
            lines: Vec::new(),
            line_probs: Vec::new(),
            line_stds: Vec::new(),
            edges: vec![vec![left_y], vec![right_y]],
            edge_stds: vec![std, std],
            lead: None,
            path: Vec::new(),
        }
    }

    fn oncoming_track(
        id: u32,
        class: Class,
        east: f64,
        north_start: f64,
        t_start: f64,
        speed: f64,
        steps: usize,
        heading: f64,
    ) -> ObjectTrack {
        let points = (0..steps)
            .map(|k| {
                let dt = k as f64 * 0.2;
                TrackPoint {
                    t_s: t_start + dt,
                    east: east + speed * dt * heading.sin(),
                    north: north_start + speed * dt * heading.cos(),
                    heading,
                }
            })
            .collect();
        ObjectTrack {
            id,
            class,
            score: 0.9,
            size: None,
            elev: None,
            paint: None,
            points,
        }
    }

    #[test]
    fn fallback_matches_default_width_without_stages() {
        let pts = straight_path(100);
        let lanes = ModelLanes::from_frames(Vec::new());
        let profile = build_profile(&pts, &lanes, &[]);
        assert!((profile.stats.median_width_m - DEFAULT_HALF_W * 2.0).abs() < 1e-4);
        assert_eq!(profile.stats.edge_coverage_pct, 0.0);
        assert_eq!(profile.stats.far_coverage_pct, 0.0);
        assert!(profile.far_center.iter().all(Option::is_none));
    }

    #[test]
    fn our_carriageway_follows_confident_edges_and_falls_back_on_long_uncertain_gap() {
        let pts = straight_path(200);
        let frames: Vec<LaneFrame> = pts
            .iter()
            .map(|p| {
                // Uncertain gap in the middle (50..150 m), confident elsewhere.
                let std = if p.dist >= 50.0 && p.dist <= 150.0 {
                    3.0
                } else {
                    0.3
                };
                // Left edge at y=-4.0 (4 m left), right edge at y=+3.0 (3 m right).
                lane_frame(p.t_s, -4.0, 3.0, std)
            })
            .collect();
        let lanes = ModelLanes::from_frames(frames);
        let profile = build_profile(&pts, &lanes, &[]);
        assert!((profile.our_left[20] - 4.0).abs() < 0.05);
        assert!((profile.our_right[20] + 3.0).abs() < 0.05);
        // Middle of long uncertain gap eases back to DEFAULT_HALF_W.
        assert!((profile.our_left[100] - DEFAULT_HALF_W).abs() < 0.1);
        assert!((profile.our_right[100] + DEFAULT_HALF_W).abs() < 0.1);
    }

    #[test]
    fn far_carriageway_detects_oncoming_and_leaves_long_gaps_empty() {
        let pts = straight_path(600);
        let lanes = ModelLanes::from_frames(Vec::new());
        // Heading due north -> left is -east. Put oncoming cars at east = -15.0 (15 m left),
        // heading due south (PI), around north = 50..120 m and north = 480..550 m (gap > 250 m).
        let tracks = vec![
            oncoming_track(1, Class::Car, -15.0, 120.0, 6.0, 15.0, 20, PI),
            oncoming_track(2, Class::Car, -15.5, 110.0, 7.0, 15.0, 20, PI),
            oncoming_track(3, Class::Car, -14.5, 550.0, 50.0, 15.0, 20, PI),
            // Same-direction car on the left: must be ignored.
            oncoming_track(4, Class::Car, -12.0, 280.0, 28.0, 15.0, 20, 0.0),
            // Slow oncoming pedestrian: must be ignored.
            oncoming_track(5, Class::Person, -12.0, 300.0, 30.0, 1.5, 20, PI),
        ];
        let profile = build_profile(&pts, &lanes, &tracks);
        // Evidence near 80 m and 520 m.
        assert!((profile.far_center[80].unwrap() - 15.0).abs() < 1.0);
        assert!((profile.far_center[520].unwrap() - 14.5).abs() < 1.0);
        // Long gap around 300 m must stay empty.
        assert!(profile.far_center[300].is_none());
    }

    #[test]
    fn cfahlgren1_drive_profile_smoke() {
        let drive_dir =
            FsPath::new(env!("CARGO_MANIFEST_DIR")).join("../../data/drives/cfahlgren1");
        if !drive_dir.join("drive.json").exists() {
            return;
        }
        let samples = tdash_ingest::read_telemetry(&drive_dir).unwrap();
        let track = tdash_core::track::Track::from_samples(&samples);
        let mut points = Vec::new();
        let mut dist = 0.0f64;
        let mut last: Option<&tdash_core::track::Pose> = None;
        for p in &track.poses {
            if let Some(l) = last {
                let d = (p.east - l.east).hypot(p.north - l.north);
                if d < 1.0 {
                    continue;
                }
                dist += d;
            }
            last = Some(p);
            let h = p.heading as f32;
            points.push(PathPoint {
                t_s: p.t_s,
                pos: crate::scene::world(p),
                left: Vec3::new(-h.cos(), 0.0, -h.sin()),
                dist: dist as f32,
            });
        }
        let lanes = ModelLanes::load(&drive_dir);
        let tracks = load_tracks(&drive_dir);
        let profile = build_profile(&points, &lanes, &tracks);
        eprintln!("cfahlgren1 road stats: {:?}", profile.stats);
        assert!(profile.stats.median_width_m > 8.0 && profile.stats.median_width_m < 14.0);
        assert!(profile.stats.edge_coverage_pct > 75.0 && profile.stats.edge_coverage_pct <= 100.0);
        assert!(profile.stats.far_coverage_pct > 70.0 && profile.stats.far_coverage_pct <= 100.0);
        let far_off = profile.stats.median_far_offset_m.unwrap();
        assert!(far_off > 10.0 && far_off < 20.0);
    }
}
