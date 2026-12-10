//! Types shared by every stage and the viewer, and the drive folder format.
//!
//! A drive folder (`data/drives/<id>/`) holds:
//! - `drive.json`: [`Drive`], the manifest.
//! - `telemetry.jsonl`: one [`Sample`] per front-camera frame, in time order.
//! - `stages/<name>/`: one folder per later processing stage.

use serde::{Deserialize, Serialize};

pub mod camera;
pub mod lanes;
pub mod objects;
pub mod save;
pub mod track;
pub mod video;

pub const DRIVE_FILE: &str = "drive.json";
pub const TELEMETRY_FILE: &str = "telemetry.jsonl";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Camera {
    Front,
    Back,
    LeftPillar,
    RightPillar,
    LeftRepeater,
    RightRepeater,
}

impl Camera {
    pub const ALL: [Camera; 6] = [
        Camera::Front,
        Camera::Back,
        Camera::LeftPillar,
        Camera::RightPillar,
        Camera::LeftRepeater,
        Camera::RightRepeater,
    ];

    /// The suffix Tesla uses in clip file names, e.g. `left_repeater`.
    pub fn file_suffix(self) -> &'static str {
        match self {
            Camera::Front => "front",
            Camera::Back => "back",
            Camera::LeftPillar => "left_pillar",
            Camera::RightPillar => "right_pillar",
            Camera::LeftRepeater => "left_repeater",
            Camera::RightRepeater => "right_repeater",
        }
    }

    pub fn from_file_suffix(s: &str) -> Option<Camera> {
        Camera::ALL.into_iter().find(|c| c.file_suffix() == s)
    }
}

/// A drive: consecutive one-minute clip sets with no gap between them.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Drive {
    /// The first clip's timestamp as Tesla writes it, e.g. `2026-11-24_10-15-30`.
    pub id: String,
    pub cameras: Vec<Camera>,
    pub clips: Vec<ClipSet>,
    /// Summary of `telemetry.jsonl`, filled by ingest.
    pub telemetry: Option<TelemetrySummary>,
}

/// One minute of footage: the same timestamp across all cameras.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClipSet {
    /// Tesla's file name timestamp, car local time, e.g. `2026-11-24_10-15-30`.
    pub stamp: String,
    /// Seconds from the drive start, from the file name timestamps.
    pub offset_s: f64,
    pub files: Vec<ClipFile>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClipFile {
    pub camera: Camera,
    /// Absolute path to the source MP4. Footage is never copied.
    pub path: String,
    /// Drive time of the file's first frame, when it differs from the clip
    /// set's `offset_s` (cameras in a set may start a few frames apart).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_s: Option<f64>,
}

impl ClipSet {
    /// Drive time of `file`'s first frame.
    pub fn file_start_s(&self, file: &ClipFile) -> f64 {
        file.start_s.unwrap_or(self.offset_s)
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TelemetrySummary {
    pub samples: usize,
    /// Front-camera frames that carried no SEI message.
    pub frames_without_sei: usize,
    pub duration_s: f64,
    pub distance_m: f64,
    pub max_speed_mps: f32,
    /// Share of samples with any Autopilot state other than none.
    pub autopilot_share: f64,
    /// `[min_lat, min_lon, max_lat, max_lon]` over samples with a GPS fix.
    pub bounds: Option<[f64; 4]>,
    /// `heading_deg` is relative to the first sample, not to north (sources
    /// that strip location).
    #[serde(default)]
    pub heading_relative: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Gear {
    #[default]
    Park,
    Drive,
    Reverse,
    Neutral,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Autopilot {
    #[default]
    None,
    SelfDriving,
    Autosteer,
    Tacc,
}

/// Telemetry for one front-camera frame, from the SEI message in front of it.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Sample {
    /// Seconds from the drive start: clip offset plus the frame's time in its clip.
    pub t_s: f64,
    pub clip: usize,
    /// Frame index within its clip.
    pub frame: usize,
    /// The car's own frame counter.
    pub seq: u64,
    pub gear: Gear,
    pub autopilot: Autopilot,
    pub speed_mps: f32,
    pub accelerator: f32,
    pub steering_deg: f32,
    pub brake: bool,
    pub blinker_left: bool,
    pub blinker_right: bool,
    pub lat: f64,
    pub lon: f64,
    /// Degrees clockwise from north (or from the first sample, see
    /// [`TelemetrySummary::heading_relative`]).
    pub heading_deg: f64,
    pub accel_mps2: [f64; 3],
}

impl Sample {
    /// The car reports 0,0 before it has a GPS fix.
    pub fn has_fix(&self) -> bool {
        self.lat != 0.0 || self.lon != 0.0
    }
}

/// Great-circle distance in metres.
pub fn haversine_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    const R: f64 = 6_371_008.8;
    let (p1, p2) = (lat1.to_radians(), lat2.to_radians());
    let dp = p2 - p1;
    let dl = (lon2 - lon1).to_radians();
    let a = (dp / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    2.0 * R * a.sqrt().asin()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_suffix_round_trips() {
        for c in Camera::ALL {
            assert_eq!(Camera::from_file_suffix(c.file_suffix()), Some(c));
        }
    }

    #[test]
    fn haversine_one_degree_latitude() {
        let d = haversine_m(0.0, 0.0, 1.0, 0.0);
        assert!((d - 111_195.0).abs() < 50.0, "{d}");
    }
}
