//! A camera's video as a strip of small JPEGs, for scrubbing. The car's
//! own files have a whole picture only every few seconds, so a jump in
//! them takes most of a second; any frame of the strip is milliseconds
//! away. A strip is made once per clip in the background, by one low
//! priority `ffmpeg`, and kept in `stages/preview/`.

use crate::video::{DECODE_WIDTH, VideoFile, decode_size};
use std::fs::{self, File};
use std::io::{self, Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, channel};
use std::sync::{Arc, Mutex};
use std::thread;
use zune_core::bytestream::ZCursor;
use zune_core::colorspace::ColorSpace;
use zune_core::options::DecoderOptions;
use zune_jpeg::JpegDecoder;

/// Pictures per second in a strip.
const FPS: f64 = 12.0;
/// Where strips are kept, in the drive's folder.
const DIR: &str = "stages/preview";

/// One strip is made at a time, whichever camera asks.
static MAKING: Mutex<()> = Mutex::new(());

/// One clip's strip.
struct Strip {
    start_s: f64,
    file: File,
    /// Where each JPEG starts, and the end of the last.
    at: Vec<u64>,
}

/// One camera's strips, as they become ready.
pub struct Preview {
    strips: Vec<Strip>,
    ready: Mutex<Receiver<Strip>>,
    stop: Arc<AtomicBool>,
}

/// A decoded picture.
pub struct Picture {
    /// Which one it is, so it is not decoded twice.
    pub id: (usize, usize),
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}

impl Preview {
    /// Strips of `files`, the clip playing at `t` first.
    pub fn new(drive_dir: &Path, mut files: Vec<VideoFile>, t: f64) -> Preview {
        let (tx, ready) = channel();
        let stop = Arc::new(AtomicBool::new(false));
        let (dir, quit) = (drive_dir.join(DIR), stop.clone());
        files.retain(|f| f.path.is_file());
        // Middle of a one-minute clip.
        files.sort_by(|a, b| {
            let d = |f: &VideoFile| (f.start_s + 30.0 - t).abs();
            d(a).total_cmp(&d(b))
        });
        thread::spawn(move || {
            for f in files {
                if quit.load(Ordering::Relaxed) {
                    return;
                }
                match strip(&dir, &f) {
                    Ok(s) => {
                        if tx.send(s).is_err() {
                            return;
                        }
                    }
                    Err(e) => eprintln!("preview: {}: {e}", f.path.display()),
                }
            }
        });
        Preview {
            strips: Vec::new(),
            ready: Mutex::new(ready),
            stop,
        }
    }

    /// Which picture is the one for drive time `t`, if it is there.
    pub fn find(&mut self, t: f64) -> Option<(usize, usize)> {
        if let Ok(rx) = self.ready.get_mut() {
            // Only ever added at the end, so an id stays good.
            self.strips.extend(rx.try_iter());
        }
        let (i, s) = self
            .strips
            .iter()
            .enumerate()
            .filter(|(_, s)| s.start_s <= t + 0.5 / FPS)
            .max_by(|a, b| a.1.start_s.total_cmp(&b.1.start_s))?;
        let n = s.at.len().saturating_sub(1);
        let k = ((t - s.start_s) * FPS).round().max(0.0) as usize;
        // Past its end by more than a second: that clip is not ready.
        (n > 0 && k < n + FPS as usize).then_some((i, k.min(n - 1)))
    }

    pub fn decode(&mut self, id: (usize, usize)) -> Option<Picture> {
        let s = self.strips.get_mut(id.0)?;
        let (a, b) = (*s.at.get(id.1)?, *s.at.get(id.1 + 1)?);
        let mut jpeg = vec![0; (b - a) as usize];
        s.file.seek(SeekFrom::Start(a)).ok()?;
        s.file.read_exact(&mut jpeg).ok()?;
        let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGBA);
        let mut d = JpegDecoder::new_with_options(ZCursor::new(&jpeg[..]), options);
        let rgba = d.decode().ok()?;
        let (w, h) = d.dimensions()?;
        (rgba.len() == w * h * 4).then_some(Picture {
            id,
            width: w as u32,
            height: h as u32,
            rgba,
        })
    }
}

impl Drop for Preview {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// The strip of one clip, made if it is not there yet.
fn strip(dir: &Path, f: &VideoFile) -> io::Result<Strip> {
    // With its folder's name: some recordings keep a folder per minute.
    let stem = f.path.file_stem().unwrap_or_default().to_string_lossy();
    let folder = f.path.parent().and_then(Path::file_name);
    let folder = folder.unwrap_or_default().to_string_lossy();
    let path = dir.join(format!("{folder}-{stem}.mjpg"));
    if !path.is_file() {
        let _one = MAKING.lock();
        if !path.is_file() {
            fs::create_dir_all(dir)?;
            make(&f.path, &path)?;
        }
    }
    let data = fs::read(&path)?;
    Ok(Strip {
        start_s: f.start_s,
        at: starts(&data),
        file: File::open(&path)?,
    })
}

/// Where each JPEG in `data` starts, and the end of the last: one ends
/// with FFD9 and the next begins with FFD8, which picture data never has.
fn starts(data: &[u8]) -> Vec<u64> {
    let mut at = vec![0];
    at.extend(
        data.windows(4)
            .enumerate()
            .filter(|(_, w)| w == &[0xff, 0xd9, 0xff, 0xd8])
            .map(|(i, _)| i as u64 + 2),
    );
    at.push(data.len() as u64);
    at
}

fn make(clip: &Path, to: &Path) -> io::Result<()> {
    let part: PathBuf = to.with_extension("part");
    let (w, h) = decode_size(clip, DECODE_WIDTH);
    let ok = Command::new("nice")
        .args(["-n", "15", "ffmpeg", "-v", "error", "-nostdin", "-y"])
        .args(["-hwaccel", tdash_core::video::HWACCEL, "-i"])
        .arg(clip)
        .args(["-an", "-vf", &format!("fps={FPS},scale={w}:{h}")])
        .args(["-pix_fmt", "yuvj420p", "-c:v", "mjpeg", "-q:v", "6"])
        .args(["-f", "mjpeg"])
        .arg(&part)
        .stdin(Stdio::null())
        .status()?
        .success();
    if !ok {
        return Err(io::Error::other("ffmpeg failed"));
    }
    fs::rename(&part, to)
}

#[cfg(test)]
mod tests {
    use super::starts;

    #[test]
    fn finds_each_jpeg() {
        let one = [0xff, 0xd8, 1, 0xff, 0, 2, 0xff, 0xd9];
        let data = [one, one, one].concat();
        assert_eq!(starts(&data), [0, 8, 16, 24]);
    }
}
