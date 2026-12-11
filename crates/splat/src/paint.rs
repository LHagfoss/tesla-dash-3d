//! The other vehicles' colours, from the footage: for each track, the
//! colour of the lower middle of its boxes (bodywork: below the windows,
//! above the wheels' shadow), with the camera's tint taken out.

use crate::ground::{Cam, Feed};
use anyhow::{Context, Result};
use std::collections::HashMap;
use std::fs;
use std::path::Path;
use tdash_core::objects::{
    Class, DETECTIONS_FILE, ObjectTrack, Placed, STAGE_DIR as OBJECTS_DIR, TRACKS_FILE, Tracks,
};
use tdash_core::{Drive, save};
use tdash_perceive::objects::RIG_FILE;
use tdash_perceive::rig::Fitted;

/// Boxes shorter than this say little, pixels of the working image.
const MIN_BOX_PX: f32 = 28.0;
/// A box belongs to the track this close to where it was placed, metres.
const NEAR_M: f64 = 3.0;
/// A detection belongs to a frame this close in time, seconds.
const SAME_S: f64 = 0.06;
/// How near the picture's edge a box counts as cut off, pixels, and what it
/// is worth next to a whole one.
const EDGE_PX: f32 = 4.0;
const CUT_WORTH: f32 = 0.02;
/// Vehicles seen in fewer boxes than this keep the plain colour.
const MIN_BOXES: usize = 3;

/// How bright grey paint looks in the footage.
const GREY: f32 = 110.0;

/// Writes each vehicle's colour into `tracks.json`; returns how many.
pub fn run(drive_dir: &Path, drive: &Drive) -> Result<usize> {
    let dir = drive_dir.join(OBJECTS_DIR);
    let path = dir.join(TRACKS_FILE);
    let mut tracks: Tracks = serde_json::from_slice(&fs::read(&path)?)?;
    let rig: Vec<Fitted> = serde_json::from_slice(
        &fs::read(dir.join(RIG_FILE)).context("run `tdash objects` first")?,
    )?;
    let mut dets: Vec<Placed> = crate::read_detections(&dir.join(DETECTIONS_FILE))?;
    dets.retain(|d| vehicle(d.class) && !d.unplaced);
    dets.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));

    let mut seen: HashMap<u32, Vec<([f32; 3], f32)>> = HashMap::new();
    let mut rgb = Vec::new();
    for fitted in rig {
        let mut cam = Cam::new(fitted);
        for set in &drive.clips {
            let Some(mut feed) = Feed::open(set, &cam, 0.0)? else {
                continue;
            };
            while let Some(t) = feed.next(&mut rgb, &cam)? {
                cam.untint(&mut rgb);
                let lo = dets.partition_point(|d| d.t_s < t - SAME_S);
                for d in dets[lo..].iter().take_while(|d| d.t_s <= t + SAME_S) {
                    if d.camera != cam.fitted.camera {
                        continue;
                    }
                    let b = d.bbox.map(|c| c * cam.k);
                    if b[3] - b[1] < MIN_BOX_PX {
                        continue;
                    }
                    let Some(id) = owner(&tracks.tracks, d) else {
                        continue;
                    };
                    if let Some(c) = body(&rgb, (cam.w, cam.h), b) {
                        // A car cut off by the picture's edge shows mostly
                        // wheels and door sills.
                        let cut = b[0] < EDGE_PX
                            || b[1] < EDGE_PX
                            || b[2] > cam.w as f32 - EDGE_PX
                            || b[3] > cam.h as f32 - EDGE_PX;
                        let worth = if cut { CUT_WORTH } else { 1.0 };
                        seen.entry(id)
                            .or_default()
                            .push((c, (b[3] - b[1]).min(200.0) * worth));
                    }
                }
            }
            feed.close();
        }
        eprintln!("paint: {} done", crate::cam_name(cam.fitted.camera));
    }
    let mut n = 0;
    for t in &mut tracks.tracks {
        t.paint = seen
            .get(&t.id)
            .filter(|s| s.len() >= MIN_BOXES)
            .map(|s| vivid(middle(s)));
        n += usize::from(t.paint.is_some());
    }
    save::write(&path, serde_json::to_vec(&tracks)?)?;
    Ok(n)
}

pub(crate) fn vehicle(c: Class) -> bool {
    matches!(c, Class::Car | Class::Truck | Class::Bus)
}

/// The track a detection belongs to: the closest one at its time.
pub(crate) fn owner(tracks: &[ObjectTrack], d: &Placed) -> Option<u32> {
    tracks
        .iter()
        .filter(|t| vehicle(t.class))
        .filter_map(|t| {
            let i = t.points.partition_point(|p| p.t_s < d.t_s);
            let p = t.points[i.saturating_sub(1)..t.points.len().min(i + 1)]
                .iter()
                .min_by(|a, b| (a.t_s - d.t_s).abs().total_cmp(&(b.t_s - d.t_s).abs()))?;
            let off = (p.east - d.east).hypot(p.north - d.north);
            ((p.t_s - d.t_s).abs() < 0.3 && off < NEAR_M).then_some((off, t.id))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, id)| id)
}

/// The bodywork's colour in a box: its brighter pixels, as glass, wheels
/// and shadow are dark, short of the very brightest (lamps, glints).
fn body(rgb: &[u8], (w, h): (u32, u32), [x0, y0, x1, y1]: [f32; 4]) -> Option<[f32; 3]> {
    let (bw, bh) = (x1 - x0, y1 - y0);
    let u0 = (x0 + 0.2 * bw).max(0.0) as u32;
    let u1 = (x1 - 0.2 * bw).min(w as f32 - 1.0) as u32;
    let v0 = (y0 + 0.42 * bh).max(0.0) as u32;
    let v1 = (y0 + 0.72 * bh).min(h as f32 - 1.0) as u32;
    let mut px: Vec<[f32; 3]> = Vec::new();
    for v in v0..v1 {
        for u in u0..u1 {
            let i = ((v * w + u) * 3) as usize;
            px.push([rgb[i], rgb[i + 1], rgb[i + 2]].map(f32::from));
        }
    }
    if px.len() < 100 {
        return None;
    }
    px.sort_by(|a, b| a.iter().sum::<f32>().total_cmp(&b.iter().sum::<f32>()));
    let mid = &px[px.len() * 3 / 5..px.len() * 19 / 20];
    Some(std::array::from_fn(|k| {
        mid.iter().map(|p| p[k]).sum::<f32>() / mid.len() as f32
    }))
}

/// Stretches a colour away from mid grey: boxes also hold road, glass and
/// haze, which pull every car towards it. A faint tint is the sky in grey
/// or white paint, or the camera's own, and goes; so does any violet,
/// which cars are not.
fn vivid(c: [u8; 3]) -> [u8; 3] {
    let c = c.map(f32::from);
    let tint = c[0].max(c[1]).max(c[2]) - c[0].min(c[1]).min(c[2]);
    let violet = c[2] > c[0] && c[0] > c[1];
    let luma = (c[0] + 2.0 * c[1] + c[2]) / 4.0;
    // Bluish is what grey and white paint turn under the sky, and white
    // shows any tint the most.
    let faint = if c[2] > c[0] { 14.0 } else { 9.0 } + 0.4 * (luma - GREY).max(0.0);
    let keep = if violet {
        0.0
    } else {
        ((tint - faint) / 15.0).clamp(0.0, 1.0)
    };
    // Measured under a grey sky: black paint reads 40 to 60, grey about 100
    // and white only 135 to 165, so the bright half of the greys is
    // stretched harder. A colour that bright is not white.
    let slope = if luma > GREY { 4.0 - 3.0 * keep } else { 1.9 };
    let to = ((luma - GREY) * slope + GREY).clamp(24.0, 232.0);
    c.map(|v| ((v - luma) * 1.6 * keep + to).clamp(0.0, 255.0) as u8)
}

/// Weighted middle value of each channel.
fn middle(seen: &[([f32; 3], f32)]) -> [u8; 3] {
    let half = seen.iter().map(|s| s.1).sum::<f32>() / 2.0;
    std::array::from_fn(|k| {
        let mut v: Vec<(f32, f32)> = seen.iter().map(|s| (s.0[k], s.1)).collect();
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut sum = 0.0;
        for (c, w) in &v {
            sum += w;
            if sum >= half {
                return *c as u8;
            }
        }
        0
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn faint_tints_and_violet_come_out_grey_and_colours_stay() {
        for c in [
            [120, 122, 132],
            [100, 96, 130],
            [150, 150, 160],
            [162, 148, 141],
        ] {
            let v = vivid(c);
            assert_eq!(v[0], v[1], "{c:?} gave {v:?}");
            assert_eq!(v[1], v[2], "{c:?} gave {v:?}");
        }
        // A pink van is pink, and not the white its brightness suggests.
        let [r, g, b] = vivid([161, 116, 131]);
        assert!(r > 170 && g < 110 && (g..r).contains(&b), "{r} {g} {b}");
        let [r, g, b] = vivid([50, 70, 120]);
        assert!(b > 100 && r < g && g < b);
    }
}
