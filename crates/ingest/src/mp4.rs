//! Just enough MP4 box reading to find the video samples and their timing.

use anyhow::{Context, Result, bail};
use std::ops::Range;

/// One box: its four-character type and the byte range of its body.
#[derive(Debug, Clone)]
pub struct Mp4Box {
    pub kind: [u8; 4],
    pub body: Range<usize>,
}

/// The boxes directly inside `range`.
pub fn children(data: &[u8], range: Range<usize>) -> Result<Vec<Mp4Box>> {
    let mut out = Vec::new();
    let mut pos = range.start;
    while pos + 8 <= range.end {
        let size32 = be_u32(data, pos)? as usize;
        let kind: [u8; 4] = data[pos + 4..pos + 8].try_into().unwrap();
        let (size, header) = match size32 {
            0 => (range.end - pos, 8),
            1 => (be_u64(data, pos + 8)? as usize, 16),
            n => (n, 8),
        };
        if size < header || pos + size > range.end {
            bail!(
                "bad MP4 box {:?} at byte {pos} (size {size})",
                String::from_utf8_lossy(&kind)
            );
        }
        out.push(Mp4Box {
            kind,
            body: pos + header..pos + size,
        });
        pos += size;
    }
    Ok(out)
}

pub fn find(data: &[u8], range: Range<usize>, kind: &[u8; 4]) -> Result<Mp4Box> {
    children(data, range)?
        .into_iter()
        .find(|b| &b.kind == kind)
        .with_context(|| format!("MP4 box {:?} not found", String::from_utf8_lossy(kind)))
}

/// Timing of the first video track.
#[derive(Debug, Clone)]
pub struct VideoTrack {
    /// Ticks per second.
    pub timescale: u32,
    /// Duration of each sample (frame) in ticks, in decode order.
    pub sample_ticks: Vec<u32>,
    /// Bytes in each NAL length prefix (from avcC; 4 for Tesla clips).
    pub nal_length_size: usize,
}

impl VideoTrack {
    /// Start time in seconds of each sample.
    pub fn sample_starts_s(&self) -> Vec<f64> {
        let mut t = 0u64;
        let scale = f64::from(self.timescale.max(1));
        self.sample_ticks
            .iter()
            .map(|&d| {
                let s = t as f64 / scale;
                t += u64::from(d);
                s
            })
            .collect()
    }
}

pub fn video_track(data: &[u8]) -> Result<VideoTrack> {
    let moov = find(data, 0..data.len(), b"moov")?;
    for trak in children(data, moov.body.clone())?
        .into_iter()
        .filter(|b| &b.kind == b"trak")
    {
        let mdia = find(data, trak.body.clone(), b"mdia")?;
        let hdlr = find(data, mdia.body.clone(), b"hdlr")?;
        // version/flags (4), pre_defined (4), handler_type (4)
        if data.get(hdlr.body.start + 8..hdlr.body.start + 12) != Some(b"vide") {
            continue;
        }
        let mdhd = find(data, mdia.body.clone(), b"mdhd")?;
        let version = data[mdhd.body.start];
        let timescale = if version == 1 {
            be_u32(data, mdhd.body.start + 20)?
        } else {
            be_u32(data, mdhd.body.start + 12)?
        };
        let minf = find(data, mdia.body.clone(), b"minf")?;
        let stbl = find(data, minf.body, b"stbl")?;
        let stts = find(data, stbl.body.clone(), b"stts")?;
        let entries = be_u32(data, stts.body.start + 4)? as usize;
        let mut sample_ticks = Vec::new();
        for i in 0..entries {
            let at = stts.body.start + 8 + i * 8;
            let count = be_u32(data, at)?;
            let delta = be_u32(data, at + 4)?;
            sample_ticks.extend(std::iter::repeat_n(delta, count as usize));
        }
        let nal_length_size = avcc_nal_length_size(data, stbl.body).unwrap_or(4);
        return Ok(VideoTrack {
            timescale,
            sample_ticks,
            nal_length_size,
        });
    }
    bail!("no video track in MP4")
}

fn avcc_nal_length_size(data: &[u8], stbl: Range<usize>) -> Option<usize> {
    let stsd = find(data, stbl, b"stsd").ok()?;
    // stsd: version/flags (4), entry count (4), then sample entries.
    let avc1 = find(data, stsd.body.start + 8..stsd.body.end, b"avc1").ok()?;
    // avc1 has 78 bytes of fixed fields before its child boxes.
    let avcc = find(data, avc1.body.start + 78..avc1.body.end, b"avcC").ok()?;
    Some(usize::from(data.get(avcc.body.start + 4)? & 0x03) + 1)
}

pub fn mdat(data: &[u8]) -> Result<Range<usize>> {
    Ok(find(data, 0..data.len(), b"mdat")?.body)
}

fn be_u32(data: &[u8], at: usize) -> Result<u32> {
    let b = data.get(at..at + 4).context("truncated MP4")?;
    Ok(u32::from_be_bytes(b.try_into().unwrap()))
}

fn be_u64(data: &[u8], at: usize) -> Result<u64> {
    let b = data.get(at..at + 8).context("truncated MP4")?;
    Ok(u64::from_be_bytes(b.try_into().unwrap()))
}
