//! Prints saved detections in the ego frame (forward, left) as CSV, for
//! checking placement: `cargo run -p tdash --example objects_ego -- <drive>`.
use std::path::PathBuf;
use tdash_core::objects::{DETECTIONS_FILE, Placed, STAGE_DIR};

fn main() -> anyhow::Result<()> {
    let drive = PathBuf::from(std::env::args().nth(1).expect("drive dir"));
    let samples = tdash_ingest::read_telemetry(&drive)?;
    let track = tdash_core::track::Track::from_samples(&samples);
    let text = std::fs::read_to_string(drive.join(STAGE_DIR).join(DETECTIONS_FILE))?;
    println!("t,camera,class,score,x0,y0,x1,y1,fwd,left,speed");
    for l in text.lines() {
        let p: Placed = serde_json::from_str(l)?;
        if p.unplaced {
            continue;
        }
        let pose = track.at(p.t_s);
        let (de, dn) = (p.east - pose.east, p.north - pose.north);
        let (sh, ch) = pose.heading.sin_cos();
        let fwd = de * sh + dn * ch;
        let left = -de * ch + dn * sh;
        let i = samples
            .partition_point(|s| s.t_s <= p.t_s)
            .min(samples.len() - 1);
        println!(
            "{:.3},{:?},{:?},{:.2},{:.0},{:.0},{:.0},{:.0},{fwd:.2},{left:.2},{:.1}",
            p.t_s,
            p.camera,
            p.class,
            p.score,
            p.bbox[0],
            p.bbox[1],
            p.bbox[2],
            p.bbox[3],
            samples[i].speed_mps
        );
    }
    Ok(())
}
