//! The `lanes` stage: lane lines, road edges, lead cars and the predicted
//! path seen by the front camera, one record per model step (20 Hz).
//!
//! Positions are in metres in a frame level with the road, origin at the
//! front camera: x forward, y to the right.

use serde::{Deserialize, Serialize};

/// Stage folder inside a drive folder.
pub const STAGE_DIR: &str = "stages/lanes";
/// Per-step records, one JSON object per line.
pub const FRAMES_FILE: &str = "lanes.jsonl";
/// Small manifest: model, camera model and settings used.
pub const MANIFEST_FILE: &str = "stage.json";

/// Points along each line.
pub const POINTS: usize = 33;

/// Distance ahead of point `i` of a line, metres (0 to 192, denser near).
pub fn x_of(i: usize) -> f32 {
    192.0 * (i as f32 / 32.0).powi(2)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LaneFrame {
    /// Drive time of the camera frame, seconds.
    pub t_s: f64,
    /// Four lane lines, left to right (far left, left, right, far right):
    /// lateral offset at `x_of(i)`.
    pub lines: Vec<Vec<f32>>,
    /// Probability that each line exists.
    pub line_probs: Vec<f32>,
    /// Lateral uncertainty of each line near the car, metres.
    pub line_stds: Vec<f32>,
    /// Two road edges, left then right: lateral offset at `x_of(i)`.
    pub edges: Vec<Vec<f32>>,
    pub edge_stds: Vec<f32>,
    /// The car ahead, if the model sees one with probability above 0.
    pub lead: Option<Lead>,
    /// Predicted path, positions (x, y) at 0 to 10 s ahead.
    pub path: Vec<[f32; 2]>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Lead {
    /// Distance ahead and to the right, metres.
    pub x: f32,
    pub y: f32,
    /// Its speed, m/s.
    pub v: f32,
    pub prob: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Manifest {
    pub model: String,
    pub model_sha256: String,
    pub camera: String,
    /// Focal length, as a share of the image width.
    pub f_over_w: f32,
    pub fisheye: bool,
    /// Downward tilt, degrees.
    pub pitch_deg: f32,
    pub rate_hz: f32,
    pub frames: usize,
}
