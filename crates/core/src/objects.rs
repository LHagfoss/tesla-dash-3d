//! The `objects` stage: road users around the car, detected on every camera,
//! placed on the ground and tracked.
//!
//! Positions are world metres on the drive's plane (east, north from the
//! drive start, as `track::Pose`), so the viewer needs no camera geometry.

use serde::{Deserialize, Serialize};

pub const STAGE_DIR: &str = "stages/objects";
/// All tracks, one JSON document.
pub const TRACKS_FILE: &str = "tracks.json";
/// Every placed detection, one JSON object per line, for checking.
pub const DETECTIONS_FILE: &str = "detections.jsonl";
/// The traffic lights (`tdash lights`), in the stage folder.
pub const LIGHTS_FILE: &str = "lights.json";

/// A parked vehicle is off our path at this distance, metres, looking this
/// long before and after it was seen, seconds.
const ASIDE_M: f64 = 8.0;
const AROUND_S: f64 = 10.0;

/// Road users, and the street furniture next to them, we keep from the
/// detector.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Class {
    Person,
    Bicycle,
    Car,
    Motorcycle,
    Bus,
    Truck,
    TrafficLight,
    StopSign,
    FireHydrant,
}

impl Class {
    /// Typical footprint (length, width) and height, metres.
    pub fn size(self) -> (f32, f32, f32) {
        match self {
            Class::Person => (0.5, 0.5, 1.7),
            Class::Bicycle | Class::Motorcycle => (1.8, 0.7, 1.5),
            Class::Car => (4.7, 1.85, 1.45),
            Class::Truck => (7.0, 2.4, 3.0),
            Class::Bus => (12.0, 2.55, 3.2),
            Class::TrafficLight => (0.35, 0.35, 1.0),
            Class::StopSign => (0.05, 0.8, 0.8),
            Class::FireHydrant => (0.4, 0.4, 0.75),
        }
    }

    /// Street furniture: it never moves.
    pub fn is_prop(self) -> bool {
        matches!(
            self,
            Class::TrafficLight | Class::StopSign | Class::FireHydrant
        )
    }

    /// Whether the box's bottom stands on the road (not a light or a sign
    /// up on a pole).
    pub fn on_ground(self) -> bool {
        !matches!(self, Class::TrafficLight | Class::StopSign)
    }

    /// Classes a single object may flicker between, merged when tracking.
    pub fn family(self) -> u8 {
        match self {
            Class::Person => 0,
            Class::Bicycle | Class::Motorcycle => 1,
            Class::Car | Class::Truck | Class::Bus => 2,
            Class::TrafficLight => 3,
            Class::StopSign => 4,
            Class::FireHydrant => 5,
        }
    }
}

/// One placed detection, before tracking.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Placed {
    pub t_s: f64,
    pub camera: crate::Camera,
    pub class: Class,
    pub score: f32,
    /// Box in source pixels: x0, y0, x1, y1.
    pub bbox: [f32; 4],
    /// Estimated centre, world metres.
    pub east: f64,
    pub north: f64,
    /// Distance from the ego car's centre, metres.
    pub range: f32,
    /// Seen, but not where it stands (its wheels are out of the picture, or
    /// it is too far off): a box to mask out, at no position.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub unplaced: bool,
}

/// Two boxes of one kind that cover each other at least this much, of all
/// they cover, are one object.
const SAME_BOX: f32 = 0.8;

/// One box for each object in a picture. The detector reports a vehicle it
/// cannot make up its mind about twice, as a car and as a truck, in the
/// same place: the surer one stays.
pub fn one_each(mut boxes: Vec<Placed>) -> Vec<Placed> {
    let frame = |p: &Placed| (p.camera, (p.t_s * 1000.0).round() as i64);
    boxes.sort_by(|a, b| {
        frame(a)
            .1
            .cmp(&frame(b).1)
            .then(a.camera.cmp(&b.camera))
            .then(b.score.total_cmp(&a.score))
    });
    let mut keep: Vec<Placed> = Vec::with_capacity(boxes.len());
    for p in boxes {
        let again = keep
            .iter()
            .rev()
            .take_while(|k| frame(k) == frame(&p))
            .any(|k| k.class.family() == p.class.family() && overlap(k.bbox, p.bbox) >= SAME_BOX);
        if !again {
            keep.push(p);
        }
    }
    keep
}

/// The share of what two boxes cover that both cover.
fn overlap(a: [f32; 4], b: [f32; 4]) -> f32 {
    let area = |r: [f32; 4]| (r[2] - r[0]).max(0.0) * (r[3] - r[1]).max(0.0);
    let both = area([
        a[0].max(b[0]),
        a[1].max(b[1]),
        a[2].min(b[2]),
        a[3].min(b[3]),
    ]);
    both / (area(a) + area(b) - both).max(1e-6)
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct TrackPoint {
    pub t_s: f64,
    pub east: f64,
    pub north: f64,
    /// Radians clockwise from north, like `Pose::heading`.
    pub heading: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ObjectTrack {
    pub id: u32,
    pub class: Class,
    /// Mean detector score over the track.
    pub score: f32,
    /// Estimated `(length, width, height)` in metres, when measured.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub size: Option<[f32; 3]>,
    /// Height of the middle of the object above the road, metres, for
    /// lights and signs up on poles.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub elev: Option<f32>,
    /// Colour of a vehicle's bodywork (sRGB), when it was seen well.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub paint: Option<[u8; 3]>,
    /// Time ordered, at the detection rate.
    pub points: Vec<TrackPoint>,
}

impl ObjectTrack {
    /// A vehicle that stands in one place all along, off our own path: the
    /// splats can show it as it is.
    pub fn parked_aside(&self, path: &crate::track::Track) -> bool {
        let (Some(a), Some(b)) = (self.points.first(), self.points.last()) else {
            return false;
        };
        if !matches!(self.class, Class::Car | Class::Truck | Class::Bus)
            || b.t_s - a.t_s < 1.0
            || self
                .points
                .iter()
                .any(|p| (p.east - a.east).hypot(p.north - a.north) > 0.5)
        {
            return false;
        }
        // Our path while it was in view, and a while either side.
        let steps = ((b.t_s - a.t_s + 2.0 * AROUND_S) * 5.0) as usize;
        (0..=steps).all(|k| {
            let p = path.at(a.t_s - AROUND_S + k as f64 / 5.0);
            (p.east - a.east).hypot(p.north - a.north) > ASIDE_M
        })
    }

    /// Footprint `(length, width)` and `height` in metres, falling back to
    /// the class default when per-track size is absent.
    pub fn size_or_default(&self) -> (f32, f32, f32) {
        self.size
            .map_or_else(|| self.class.size(), |[l, w, h]| (l, w, h))
    }
}

/// The lit lamp of a traffic light.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Lamp {
    Red,
    Yellow,
    Green,
}

/// A traffic light that faced us.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Light {
    /// Middle of its head, world metres, and height above the road.
    pub east: f64,
    pub north: f64,
    pub up: f64,
    /// Which way we drove when we saw it, radians: it faces back at us.
    pub heading: f64,
    /// When it was seen, drive seconds.
    pub from: f64,
    pub to: f64,
    /// What it showed, from each time on.
    pub states: Vec<(f64, Lamp)>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Tracks {
    pub model: String,
    pub rate_hz: f32,
    pub tracks: Vec<ObjectTrack>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_vehicle_reported_twice_is_one() {
        let p = |t_s, class, score, x: f32| Placed {
            t_s,
            camera: crate::Camera::Front,
            class,
            score,
            bbox: [x, 0.0, x + 100.0, 60.0],
            east: 0.0,
            north: 0.0,
            range: 0.0,
            unplaced: false,
        };
        let left = one_each(vec![
            p(1.0, Class::Truck, 0.5, 0.0),
            p(1.0, Class::Car, 0.6, 1.0),
            p(1.0, Class::Car, 0.9, 60.0),
            p(1.0, Class::Person, 0.5, 0.0),
            p(1.2, Class::Truck, 0.5, 0.0),
        ]);
        let left: Vec<_> = left.iter().map(|p| (p.t_s, p.score)).collect();
        assert_eq!(left, [(1.0, 0.9), (1.0, 0.6), (1.0, 0.5), (1.2, 0.5)]);
    }
}
