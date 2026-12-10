//! How the stages sample frames from the clips with ffmpeg, in one place
//! so every stage labels a frame with the time it was really taken.

/// The video decoding hardware ffmpeg is asked to use.
pub const HWACCEL: &str = if cfg!(target_os = "macos") {
    "videotoolbox"
} else {
    "auto"
};

/// The ffmpeg filter that resamples a stream to `rate_hz` frames a second
/// so that output frame `k` is the source frame at, or just before,
/// `k / rate_hz` seconds after the stream's start (after `-ss`, the seek
/// point). The stages take the car's pose at exactly that time.
///
/// Plain `fps=<rate>` does not do this: it rounds each source timestamp to
/// the nearest output slot and keeps the last frame of every slot, so
/// frame `k` is the last one before `(k + 0.5) / rate`. On 36 fps footage
/// that is 0.08 s late at 5 Hz, 0.14 s at 3 Hz and 0.47 s at 1 Hz: at
/// 28 m/s the scene was placed 2.3, 3.9 and 13 m behind where it is.
/// Rounding up puts a source frame in the first slot at or after it;
/// `start_time=0` keeps slot 0 for the first frame when the seek point
/// falls between two frames.
pub fn fps_filter(rate_hz: f64) -> String {
    format!("fps={rate_hz}:round=up:start_time=0")
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::process::{Command, Stdio};

    /// Source frames (by index) that come out of `filter` after seeking
    /// `ss` seconds into `clip`. Each frame of the clip holds its own
    /// index as its grey level.
    fn sampled(clip: &std::path::Path, ss: f64, filter: &str) -> Vec<u8> {
        let out = Command::new("ffmpeg")
            .args(["-nostdin", "-v", "error", "-ss", &format!("{ss:.3}"), "-i"])
            .arg(clip)
            .args(["-vf", filter, "-pix_fmt", "gray", "-f", "rawvideo", "-"])
            .stderr(Stdio::null())
            .output()
            .expect("ffmpeg");
        out.stdout.chunks_exact(16 * 16).map(|f| f[0]).collect()
    }

    #[test]
    fn frames_are_taken_at_their_labelled_times() {
        // 4 s at 36 fps, uncompressed, frame n filled with grey level n.
        let clip = std::env::temp_dir().join(format!("tdash-fps-{}.nut", std::process::id()));
        let made = Command::new("ffmpeg")
            .args(["-nostdin", "-v", "error", "-y", "-f", "lavfi", "-i"])
            .arg("nullsrc=s=16x16:r=36:d=4,format=gray,geq=lum=N")
            .args(["-c:v", "rawvideo", "-f", "nut"])
            .arg(&clip)
            .status();
        if !made.is_ok_and(|s| s.success()) {
            eprintln!("skipped: no ffmpeg");
            return;
        }
        const SRC_HZ: f64 = 36.0;
        for rate in [1.0, 3.0, 5.0, 20.0] {
            for ss in [0.0, 0.5, 0.52, 1.003] {
                let frames = sampled(&clip, ss, &fps_filter(rate));
                assert!(frames.len() >= 2, "{rate} Hz from {ss} s: {frames:?}");
                for (k, &n) in frames.iter().enumerate() {
                    let late = f64::from(n) / SRC_HZ - (ss + k as f64 / rate);
                    // At or before its time, by under two source frames
                    // (the seek itself may land a frame early or late).
                    assert!(
                        late < 1.0 / SRC_HZ + 1e-6 && late > -2.0 / SRC_HZ - 1e-6,
                        "{rate} Hz from {ss} s: frame {k} is source frame {n}, {late:+.3} s"
                    );
                }
            }
        }
        // What the plain filter does, for the record: half a slot late.
        let plain = sampled(&clip, 0.0, "fps=1");
        assert!(plain[0] >= 16, "{plain:?}");
        let _ = std::fs::remove_file(&clip);
    }
}
