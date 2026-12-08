//! Tesla's per-frame telemetry, carried in H.264 SEI messages.
//!
//! Format as published in `teslamotors/dashcam` (`dashcam.proto`): each video
//! frame is preceded by an SEI NAL (type 6) with payload type 5 (user data
//! unregistered). After the payload size come 0x42 padding bytes, a 0x69
//! marker, then a protobuf `SeiMetadata` with emulation prevention bytes, and
//! a trailing RBSP stop byte.

use crate::mp4;
use anyhow::{Result, bail};
use std::ops::Range;
use tdash_core::{Autopilot, Gear};

/// Field numbers follow `dashcam.proto` exactly.
#[derive(Clone, PartialEq, prost::Message)]
pub struct SeiMetadata {
    #[prost(uint32, tag = "1")]
    pub version: u32,
    #[prost(int32, tag = "2")]
    pub gear_state: i32,
    #[prost(uint64, tag = "3")]
    pub frame_seq_no: u64,
    #[prost(float, tag = "4")]
    pub vehicle_speed_mps: f32,
    #[prost(float, tag = "5")]
    pub accelerator_pedal_position: f32,
    #[prost(float, tag = "6")]
    pub steering_wheel_angle: f32,
    #[prost(bool, tag = "7")]
    pub blinker_on_left: bool,
    #[prost(bool, tag = "8")]
    pub blinker_on_right: bool,
    #[prost(bool, tag = "9")]
    pub brake_applied: bool,
    #[prost(int32, tag = "10")]
    pub autopilot_state: i32,
    #[prost(double, tag = "11")]
    pub latitude_deg: f64,
    #[prost(double, tag = "12")]
    pub longitude_deg: f64,
    #[prost(double, tag = "13")]
    pub heading_deg: f64,
    #[prost(double, tag = "14")]
    pub linear_acceleration_mps2_x: f64,
    #[prost(double, tag = "15")]
    pub linear_acceleration_mps2_y: f64,
    #[prost(double, tag = "16")]
    pub linear_acceleration_mps2_z: f64,
}

impl SeiMetadata {
    pub fn gear(&self) -> Gear {
        match self.gear_state {
            1 => Gear::Drive,
            2 => Gear::Reverse,
            3 => Gear::Neutral,
            _ => Gear::Park,
        }
    }

    pub fn autopilot(&self) -> Autopilot {
        match self.autopilot_state {
            1 => Autopilot::SelfDriving,
            2 => Autopilot::Autosteer,
            3 => Autopilot::Tacc,
            _ => Autopilot::None,
        }
    }
}

/// What one clip holds: one entry per video frame, with its SEI if present.
#[derive(Debug, Default)]
pub struct ClipTelemetry {
    pub frames: Vec<Frame>,
}

#[derive(Debug)]
pub struct Frame {
    /// Seconds from the clip start.
    pub t_s: f64,
    pub sei: Option<SeiMetadata>,
}

impl ClipTelemetry {
    pub fn with_sei(&self) -> usize {
        self.frames.iter().filter(|f| f.sei.is_some()).count()
    }
}

/// The length-prefixed NAL units in `range`, stopping at the first bad length.
fn nal_units(data: &[u8], range: Range<usize>, len_size: usize) -> impl Iterator<Item = &[u8]> {
    let mut pos = range.start;
    std::iter::from_fn(move || {
        if pos + len_size > range.end {
            return None;
        }
        let len = data[pos..pos + len_size]
            .iter()
            .fold(0usize, |n, &b| (n << 8) | usize::from(b));
        pos += len_size;
        if len == 0 || pos + len > range.end {
            pos = range.end;
            return None;
        }
        let nal = &data[pos..pos + len];
        pos += len;
        Some(nal)
    })
}

/// Parse a dashcam MP4 already read into memory.
pub fn parse_clip(data: &[u8]) -> Result<ClipTelemetry> {
    if data.get(4..8) != Some(b"ftyp") {
        bail!(
            "not an MP4 (no ftyp box); encrypted clips (firmware 2026.20+) must be \
             decrypted first or recorded with dashcam encryption off"
        );
    }
    let track = mp4::video_track(data)?;
    let starts = track.sample_starts_s();
    let mean_s = if starts.len() > 1 {
        starts[starts.len() - 1] / (starts.len() - 1) as f64
    } else {
        1.0 / 36.0
    };
    let len_size = track.nal_length_size;
    let time_of = |i: usize| starts.get(i).copied().unwrap_or(i as f64 * mean_s);

    let mut frames = Vec::new();
    if let Some(samples) = &track.samples {
        // One sample is one frame; its SEI travels in the same sample.
        for (i, range) in samples.iter().enumerate() {
            let mut sei = None;
            for nal in nal_units(data, range.clone(), len_size) {
                if nal[0] & 0x1f == 6 {
                    sei = decode_sei(nal).or(sei);
                }
            }
            frames.push(Frame {
                t_s: time_of(i),
                sei,
            });
        }
    } else {
        // No sample table: walk mdat as one run of video NAL units.
        let mut pending: Option<SeiMetadata> = None;
        for nal in nal_units(data, mp4::mdat(data)?, len_size) {
            match nal[0] & 0x1f {
                6 => {
                    if let Some(meta) = decode_sei(nal) {
                        pending = Some(meta);
                    }
                }
                // Tesla clips carry one slice per frame.
                1 | 5 => frames.push(Frame {
                    t_s: time_of(frames.len()),
                    sei: pending.take(),
                }),
                _ => {}
            }
        }
    }
    Ok(ClipTelemetry { frames })
}

/// Decode an SEI NAL into `SeiMetadata`, or `None` if it is not Tesla's.
pub fn decode_sei(nal: &[u8]) -> Option<SeiMetadata> {
    use prost::Message;
    if nal.len() < 5 || nal[0] & 0x1f != 6 || nal[1] != 5 {
        return None;
    }
    let mut i = 3;
    while i < nal.len() && nal[i] == 0x42 {
        i += 1;
    }
    if i == 3 || i + 1 >= nal.len() || nal[i] != 0x69 {
        return None;
    }
    let payload = strip_emulation_prevention(&nal[i + 1..nal.len() - 1]);
    SeiMetadata::decode(payload.as_slice()).ok()
}

/// Remove the 0x03 that H.264 inserts after every two zero bytes.
pub fn strip_emulation_prevention(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len());
    let mut zeros = 0;
    for &b in data {
        if zeros >= 2 && b == 0x03 {
            zeros = 0;
            continue;
        }
        out.push(b);
        zeros = if b == 0 { zeros + 1 } else { 0 };
    }
    out
}
