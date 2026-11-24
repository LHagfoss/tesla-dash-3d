//! Types shared by every stage and the viewer, and the drive folder format.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Camera {
    Front,
    Back,
    LeftPillar,
    RightPillar,
    LeftRepeater,
    RightRepeater,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Drive {
    pub id: String,
    pub clips: Vec<Clip>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Clip {
    pub camera: Camera,
    pub path: String,
    pub start_unix_ms: i64,
}
