//! Prints the ego path at 10 Hz as CSV (t, east, north, heading):
//! `cargo run -p tdash --example ego_poses -- <drive>`.
fn main() -> anyhow::Result<()> {
    let drive = std::path::PathBuf::from(std::env::args().nth(1).expect("drive dir"));
    let samples = tdash_ingest::read_telemetry(&drive)?;
    let track = tdash_core::track::Track::from_samples(&samples);
    let end = track.poses.last().map_or(0.0, |p| p.t_s);
    println!("t,east,north,heading");
    for k in 0..=(end * 10.0) as usize {
        let p = track.at(k as f64 / 10.0);
        println!("{:.1},{:.3},{:.3},{:.5}", p.t_s, p.east, p.north, p.heading);
    }
    Ok(())
}
