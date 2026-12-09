//! Runs RF-DETR on one frame of each camera at a drive time and prints the
//! boxes; compares input normalisation on and off. For checking the model.
use std::process::Command;
use std::time::Instant;
use tdash_perceive::detect::{Detector, side_of};

fn frame(path: &str, t: f64, side: usize) -> Vec<u8> {
    let out = Command::new("ffmpeg")
        .args([
            "-v",
            "error",
            "-ss",
            &format!("{t}"),
            "-i",
            path,
            "-frames:v",
            "1",
        ])
        .args(["-vf", &format!("scale={side}:{side}:flags=area")])
        .args(["-pix_fmt", "rgb24", "-f", "rawvideo", "-"])
        .output()
        .expect("ffmpeg");
    out.stdout
}

fn main() -> anyhow::Result<()> {
    let mut a = std::env::args().skip(1);
    let model = a.next().expect("model");
    let dir = a.next().expect("clip dir");
    let t: f64 = a.next().map_or(30.0, |s| s.parse().unwrap());
    let mut det = Detector::load(model.as_ref())?;
    let cams = [
        "front",
        "back",
        "left_pillar",
        "right_pillar",
        "left_repeater",
        "right_repeater",
    ];
    let imgs: Vec<Vec<u8>> = cams
        .iter()
        .map(|c| frame(&format!("{dir}/{c}.mp4"), t, side_of(model.as_ref())))
        .collect();
    for norm in [true] {
        det.normalize = norm;
        for (c, img) in cams.iter().zip(&imgs) {
            let t0 = Instant::now();
            let d = det.detect(&[img], &[(1448.0, 938.0)], 0.4)?;
            let ms = t0.elapsed().as_secs_f64() * 1e3;
            let s: Vec<String> = d[0]
                .iter()
                .map(|d| format!("{:?} {:.2} y1 {:.0}", d.class, d.score, d.y1))
                .collect();
            println!(
                "norm {norm} {c:15} {ms:5.0} ms  {} boxes: {}",
                d[0].len(),
                s.join(", ")
            );
        }
    }
    for _ in 0..2 {
        det.detect(&[&imgs[0]], &[(1448.0, 938.0)], 0.4)?;
    }
    let t0 = Instant::now();
    for _ in 0..10 {
        det.detect(&[&imgs[0]], &[(1448.0, 938.0)], 0.4)?;
    }
    println!(
        "steady: {:.0} ms per image",
        t0.elapsed().as_secs_f64() * 1e2
    );
    let refs: Vec<&[u8]> = imgs.iter().map(|v| &v[..]).collect();
    let t0 = Instant::now();
    det.detect(&refs, &[(1448.0, 938.0); 6], 0.4)?;
    println!("batch of 6: {:.0} ms", t0.elapsed().as_secs_f64() * 1e3);
    Ok(())
}
