//! Unit tests on synthetic clips built in memory, so they run without footage.

use super::*;
use prost::Message;
use sei::SeiMetadata;

fn mp4_box(kind: &[u8; 4], body: &[u8]) -> Vec<u8> {
    let mut v = ((body.len() + 8) as u32).to_be_bytes().to_vec();
    v.extend_from_slice(kind);
    v.extend_from_slice(body);
    v
}

fn add_emulation_prevention(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut zeros = 0;
    for &b in data {
        if zeros >= 2 && b <= 3 {
            out.push(3);
            zeros = 0;
        }
        out.push(b);
        zeros = if b == 0 { zeros + 1 } else { 0 };
    }
    out
}

fn sei_nal(meta: &SeiMetadata) -> Vec<u8> {
    let payload = add_emulation_prevention(&meta.encode_to_vec());
    let mut nal = vec![
        0x06,
        0x05,
        (payload.len() + 4) as u8,
        0x42,
        0x42,
        0x42,
        0x69,
    ];
    nal.extend(payload);
    nal.push(0x80);
    nal
}

/// How `synthetic_clip_with` lays out the file.
#[derive(Clone, Copy, PartialEq)]
enum Layout {
    /// No stsz/stsc/stco: readers must walk mdat linearly.
    NoSampleTable,
    /// One chunk per frame, frames back to back (Tesla's layout).
    SampleTable,
    /// Like `SampleTable`, with non-video bytes between frames (a remuxed
    /// file with audio).
    Interleaved,
}

/// A minimal MP4: one video track at 36 fps, a SEI before each frame except
/// those in `skip_sei`.
fn synthetic_clip(metas: &[SeiMetadata], skip_sei: &[usize]) -> Vec<u8> {
    synthetic_clip_with(metas, skip_sei, Layout::SampleTable)
}

fn synthetic_clip_with(metas: &[SeiMetadata], skip_sei: &[usize], layout: Layout) -> Vec<u8> {
    let timescale = 36_000u32;
    let delta = 1_000u32;
    let ftyp = mp4_box(b"ftyp", b"isom\0\0\0\0isom");

    let mut mdat = Vec::new();
    let mut offsets = Vec::new();
    let mut sizes = Vec::new();
    for (i, m) in metas.iter().enumerate() {
        if layout == Layout::Interleaved {
            // Audio-like bytes whose first word reads as a huge NAL length.
            mdat.extend_from_slice(&[0xff; 37]);
        }
        offsets.push((ftyp.len() + 8 + mdat.len()) as u32);
        let start = mdat.len();
        let mut nals = Vec::new();
        if !skip_sei.contains(&i) {
            nals.push(sei_nal(m));
        }
        nals.push(vec![if i == 0 { 0x65 } else { 0x41 }, 0x88, 0x84, 0x00]);
        for nal in nals {
            mdat.extend_from_slice(&(nal.len() as u32).to_be_bytes());
            mdat.extend(nal);
        }
        sizes.push((mdat.len() - start) as u32);
    }

    let mut hdlr = vec![0u8; 8];
    hdlr.extend_from_slice(b"vide");
    hdlr.extend_from_slice(&[0u8; 13]);
    let mut mdhd = vec![0u8; 12];
    mdhd.extend_from_slice(&timescale.to_be_bytes());
    mdhd.extend_from_slice(&[0u8; 8]);
    let mut stts = vec![0u8; 4];
    stts.extend_from_slice(&1u32.to_be_bytes());
    stts.extend_from_slice(&(metas.len() as u32).to_be_bytes());
    stts.extend_from_slice(&delta.to_be_bytes());
    let mut stbl = mp4_box(b"stts", &stts);
    if layout != Layout::NoSampleTable {
        let mut stsz = vec![0u8; 8];
        stsz.extend_from_slice(&(sizes.len() as u32).to_be_bytes());
        sizes
            .iter()
            .for_each(|n| stsz.extend_from_slice(&n.to_be_bytes()));
        let mut stsc = vec![0u8; 4];
        stsc.extend_from_slice(&1u32.to_be_bytes());
        for v in [1u32, 1, 1] {
            stsc.extend_from_slice(&v.to_be_bytes());
        }
        let mut stco = vec![0u8; 4];
        stco.extend_from_slice(&(offsets.len() as u32).to_be_bytes());
        offsets
            .iter()
            .for_each(|o| stco.extend_from_slice(&o.to_be_bytes()));
        stbl.extend(mp4_box(b"stsz", &stsz));
        stbl.extend(mp4_box(b"stsc", &stsc));
        stbl.extend(mp4_box(b"stco", &stco));
    }
    let minf = mp4_box(b"minf", &mp4_box(b"stbl", &stbl));
    let mdia = mp4_box(
        b"mdia",
        &[mp4_box(b"hdlr", &hdlr), mp4_box(b"mdhd", &mdhd), minf].concat(),
    );
    let moov = mp4_box(b"moov", &mp4_box(b"trak", &mdia));
    [ftyp, mp4_box(b"mdat", &mdat), moov].concat()
}

fn meta(i: u64) -> SeiMetadata {
    SeiMetadata {
        version: 1,
        gear_state: 1,
        frame_seq_no: 1000 + i,
        vehicle_speed_mps: 10.0,
        steering_wheel_angle: -3.5,
        autopilot_state: if i.is_multiple_of(2) { 2 } else { 0 },
        latitude_deg: 59.9,
        // 10 m/s east at 59.9 N, one degree of longitude is about 55.8 km.
        longitude_deg: 10.7 + i as f64 * (10.0 / 36.0) / 55_800.0,
        // Encodes as zero-heavy bytes, so emulation prevention is exercised.
        heading_deg: 1.0,
        ..SeiMetadata::default()
    }
}

#[test]
fn emulation_prevention_round_trips() {
    let raw = [0u8, 0, 1, 0, 0, 0, 0, 3, 7];
    let escaped = add_emulation_prevention(&raw);
    assert_ne!(escaped, raw);
    assert_eq!(sei::strip_emulation_prevention(&escaped), raw);
}

#[test]
fn parses_sei_per_frame() {
    let metas: Vec<_> = (0..72).map(meta).collect();
    let clip = sei::parse_clip(&synthetic_clip(&metas, &[5])).unwrap();
    assert_eq!(clip.frames.len(), 72);
    assert_eq!(clip.with_sei(), 71);
    assert!(clip.frames[5].sei.is_none());
    assert_eq!(clip.frames[3].sei.as_ref(), Some(&metas[3]));
    assert!((clip.frames[36].t_s - 1.0).abs() < 1e-9);
}

#[test]
fn parses_every_layout_alike() {
    let metas: Vec<_> = (0..72).map(meta).collect();
    for layout in [
        Layout::NoSampleTable,
        Layout::SampleTable,
        Layout::Interleaved,
    ] {
        let clip = sei::parse_clip(&synthetic_clip_with(&metas, &[5], layout)).unwrap();
        assert_eq!(clip.frames.len(), 72);
        assert_eq!(clip.with_sei(), 71);
        assert!(clip.frames[5].sei.is_none());
        assert_eq!(clip.frames[40].sei.as_ref(), Some(&metas[40]));
    }
}

#[test]
fn rejects_non_mp4() {
    let err = sei::parse_clip(&[0x13; 64]).unwrap_err().to_string();
    assert!(err.contains("encrypted"), "{err}");
}

#[test]
fn clip_names() {
    use tdash_core::Camera;
    assert_eq!(
        scan::parse_clip_name("2026-11-24_10-15-30-left_repeater.mp4"),
        Some(("2026-11-24_10-15-30".into(), Camera::LeftRepeater))
    );
    assert_eq!(scan::parse_clip_name("2026-11-24_10-15-30-event.mp4"), None);
    assert_eq!(scan::parse_clip_name("2026-13-24_10-15-30-front.mp4"), None);
    assert_eq!(scan::parse_clip_name("thumb.png"), None);
    assert_eq!(scan::stamp_seconds("1970-01-02_00-00-01"), Some(86_401));
}

#[test]
fn groups_drives_by_gap_and_dedupes() {
    use std::path::PathBuf;
    use tdash_core::Camera::*;
    let c = |s: &str, cam, dir: &str| (s.to_string(), cam, PathBuf::from(format!("/{dir}/{s}")));
    let drives = scan::group_drives(vec![
        c("2026-11-24_23-59-30", Front, "RecentClips"),
        c("2026-11-24_23-59-30", Front, "SavedClips"),
        c("2026-11-24_23-59-30", Back, "RecentClips"),
        c("2026-11-25_00-00-30", Front, "RecentClips"),
        c("2026-11-25_00-10-00", Front, "RecentClips"),
    ]);
    assert_eq!(drives.len(), 2);
    assert_eq!(drives[0].clips.len(), 2);
    assert_eq!(drives[0].clips[0].files.len(), 2);
    assert!(drives[0].clips[0].files[0].path.contains("RecentClips"));
    assert_eq!(drives[0].clips[1].offset_s, 60.0);
    assert_eq!(drives[0].cameras, vec![Front, Back]);
    assert_eq!(drives[1].id, "2026-11-25_00-10-00");
}

#[test]
fn ingests_a_folder_end_to_end() {
    let root = std::env::temp_dir().join(format!("tdash-ingest-test-{}", std::process::id()));
    let raw = root.join("TeslaCam/RecentClips");
    std::fs::create_dir_all(&raw).unwrap();
    let metas: Vec<_> = (0..360).map(meta).collect();
    for (stamp, part) in [
        ("2026-11-24_10-00-00", 0..180),
        ("2026-11-24_10-01-00", 180..360),
    ] {
        std::fs::write(
            raw.join(format!("{stamp}-front.mp4")),
            synthetic_clip(&metas[part], &[]),
        )
        .unwrap();
    }

    let mut drives = scan(&root).unwrap();
    assert_eq!(drives.len(), 1);
    let (samples, warnings) = parse_telemetry(&mut drives[0]);
    assert!(warnings.is_empty(), "{warnings:?}");
    assert_eq!(samples.len(), 360);
    assert_eq!(samples[180].t_s, 60.0);
    let summary = drives[0].telemetry.as_ref().unwrap();
    assert_eq!(summary.max_speed_mps, 10.0);
    assert!((summary.autopilot_share - 0.5).abs() < 1e-9);
    // Distance uses fixes at least 1 s apart: 0-4 s in each clip (40 m each)
    // plus the 1 s hop from 4 s into the second clip (10 m).
    assert!(
        (summary.distance_m - 90.0).abs() < 1.0,
        "{}",
        summary.distance_m
    );

    let out = root.join("drive");
    write_drive(&out, &drives[0], &samples).unwrap();
    assert_eq!(read_telemetry(&out).unwrap(), samples);
    assert_eq!(read_drive(&out).unwrap().id, "2026-11-24_10-00-00");
    std::fs::remove_dir_all(&root).unwrap();
}

/// Runs on real footage when `data/raw/` exists; skips otherwise.
#[test]
fn real_footage_has_sei() {
    let raw = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/raw");
    if !raw.exists() {
        eprintln!("skipping: no {}", raw.display());
        return;
    }
    let mut drives = scan(&raw).unwrap();
    let Some(drive) = drives.first_mut() else {
        eprintln!("skipping: no clips in {}", raw.display());
        return;
    };
    let (samples, warnings) = parse_telemetry(drive);
    eprintln!("{} samples, {} warnings", samples.len(), warnings.len());
    assert!(!samples.is_empty(), "{warnings:?}");
}

#[test]
fn dataset_metadata_groups_clips() {
    use tdash_core::Camera::*;
    let jsonl = r#"{"file_name": "clip_00/front.mp4", "clip_id": "clip_00", "camera": "front", "start_s": 0.333}
{"file_name": "clip_00/back.mp4", "clip_id": "clip_00", "camera": "back", "start_s": 0.861}
{"file_name": "clip_00/left_pillar.mp4", "clip_id": "clip_00", "camera": "left_pillar", "start_s": 0.0}
{"file_name": "clip_01/front.mp4", "clip_id": "clip_01", "camera": "front", "start_s": 60.333}
"#;
    let d = dataset::drive_from_metadata(jsonl, Path::new("/v")).unwrap();
    assert_eq!(d.cameras, vec![Front, Back, LeftPillar]);
    assert_eq!(d.clips.len(), 2);
    assert_eq!(d.clips[0].offset_s, 0.0);
    assert_eq!(d.clips[0].files[0].camera, Front);
    assert_eq!(d.clips[0].file_start_s(&d.clips[0].files[0]), 0.333);
    assert_eq!(d.clips[1].files[0].path, "/v/clip_01/front.mp4");
    assert!(dataset::drive_from_metadata("", Path::new("/v")).is_err());
}

/// Runs on the public dataset drive when it is in `data/samples/public/`.
#[test]
fn dataset_drive_loads() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/samples/public/cfahlgren1");
    if !dataset::is_dataset(&dir) {
        eprintln!("skipping: no {}", dir.display());
        return;
    }
    let (drive, samples) = dataset::load(&dir).unwrap();
    assert_eq!(drive.clips.len(), 5);
    assert_eq!(drive.cameras.len(), 6);
    assert_eq!(samples.len(), 10_757);
    assert!(samples.windows(2).all(|w| w[0].t_s <= w[1].t_s));
    let t = drive.telemetry.unwrap();
    assert!(t.heading_relative && t.bounds.is_none());
    assert!((t.autopilot_share - 1.0).abs() < 1e-9);
    // Speed integrated over the drive, as measured with pyarrow: 5.72 km.
    assert!((t.distance_m - 5_719.0).abs() < 60.0, "{}", t.distance_m);
}
