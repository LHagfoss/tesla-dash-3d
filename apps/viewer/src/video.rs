//! One camera's video, decoded by an `ffmpeg` child process on a worker
//! thread and handed to the viewer as RGBA frames stamped with drive time.
//!
//! The viewer asks for a start time; the worker seeks the right clip file,
//! streams frames in order into a small bounded queue (so it never runs far
//! ahead), and moves on to the next file when one ends. A new request bumps
//! the generation number; frames from older generations are dropped.

use std::collections::HashMap;
use std::io::{BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Mutex;
use std::sync::mpsc::{self, Receiver, Sender, SyncSender, TryRecvError};
use std::thread;
use std::time::{Duration, Instant};

/// Decoded width for the video card and the road; height follows the
/// source aspect ratio.
pub const DECODE_WIDTH: u32 = 960;
/// Decoded width for the camera picker's tiles.
pub const THUMB_WIDTH: u32 = 384;
/// Frames the worker may decode ahead of playback.
const QUEUE: usize = 6;
/// A seek waits for the previous one's first frame, up to this long, so
/// scrubbing does not restart ffmpeg faster than it can produce a frame.
const SEEK_WAIT: Duration = Duration::from_millis(400);

/// One video file and the drive time of its first frame.
#[derive(Debug, Clone)]
pub struct VideoFile {
    pub start_s: f64,
    pub path: PathBuf,
}

pub struct Frame {
    pub generation: u64,
    pub t_s: f64,
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}

struct Request {
    generation: u64,
    t_s: f64,
    files: Vec<VideoFile>,
}

/// The viewer's handle on the worker thread.
pub struct VideoFeed {
    requests: Sender<Request>,
    /// In a mutex only so the feed is `Sync` (a Bevy resource); accessed
    /// through `&mut self`, so it is never locked.
    frames: Mutex<Receiver<Frame>>,
    generation: u64,
    /// The next frame, received but not yet due.
    next: Option<Frame>,
    /// When the current seek was sent, until its first frame arrives.
    in_flight: Option<Instant>,
    /// The latest seek asked for while one was in flight.
    deferred: Option<(f64, Vec<VideoFile>)>,
}

impl VideoFeed {
    /// A feed decoding at `width` pixels wide; height follows the source.
    pub fn spawn(width: u32) -> VideoFeed {
        let (req_tx, req_rx) = mpsc::channel();
        let (frame_tx, frame_rx) = mpsc::sync_channel(QUEUE);
        thread::Builder::new()
            .name("video-decode".into())
            .spawn(move || worker(req_rx, frame_tx, width))
            .expect("spawning the video thread");
        VideoFeed {
            requests: req_tx,
            frames: Mutex::new(frame_rx),
            generation: 0,
            next: None,
            in_flight: None,
            deferred: None,
        }
    }

    /// Restart decoding at drive time `t_s` from `files`. While an earlier
    /// seek has not produced a frame yet, only the latest request is kept
    /// and sent once it does.
    pub fn seek(&mut self, t_s: f64, files: &[VideoFile]) {
        if self.in_flight.is_some_and(|at| at.elapsed() < SEEK_WAIT) {
            self.deferred = Some((t_s, files.to_vec()));
            return;
        }
        self.send(t_s, files.to_vec());
    }

    fn send(&mut self, t_s: f64, files: Vec<VideoFile>) {
        self.generation += 1;
        self.in_flight = Some(Instant::now());
        self.deferred = None;
        self.next = None;
        // Unblock the worker if it is waiting on a full queue.
        let frames = self.frames.get_mut().expect("video queue poisoned");
        while frames.try_recv().is_ok() {}
        let _ = self.requests.send(Request {
            generation: self.generation,
            t_s,
            files,
        });
    }

    /// The newest decoded frame due at `t_s`, if a newer one arrived. The
    /// first frame after a seek is shown at once, so scrubbing shows where
    /// the decoder got to even if the playhead has moved on.
    pub fn poll(&mut self, t_s: f64) -> Option<Frame> {
        if self.in_flight.is_some_and(|at| at.elapsed() >= SEEK_WAIT)
            && let Some((t, files)) = self.deferred.take()
        {
            self.send(t, files);
        }
        let mut due = None;
        loop {
            let frames = self.frames.get_mut().expect("video queue poisoned");
            if self.next.is_none() {
                match frames.try_recv() {
                    Ok(f) if f.generation == self.generation => self.next = Some(f),
                    Ok(_) => continue,
                    Err(TryRecvError::Empty | TryRecvError::Disconnected) => break,
                }
            }
            if self.in_flight.take().is_some() {
                due = self.next.take();
                if let Some((t, files)) = self.deferred.take() {
                    self.send(t, files);
                    break;
                }
                continue;
            }
            match &self.next {
                Some(f) if f.t_s <= t_s => due = self.next.take(),
                _ => break,
            }
        }
        due
    }
}

fn worker(requests: Receiver<Request>, frames: SyncSender<Frame>, width: u32) {
    let mut times: HashMap<PathBuf, Vec<f64>> = HashMap::new();
    let mut sizes: HashMap<PathBuf, (u32, u32)> = HashMap::new();
    let Ok(mut req) = requests.recv() else { return };
    'requests: loop {
        let files: Vec<&VideoFile> = req.files.iter().filter(|f| f.path.is_file()).collect();
        // The file playing at req.t_s, or the next one after a gap.
        let mut i = files
            .iter()
            .rposition(|f| f.start_s <= req.t_s)
            .unwrap_or(0);
        let mut local = (req.t_s - files.get(i).map_or(0.0, |f| f.start_s)).max(0.0);
        while let Some(file) = files.get(i) {
            let ft = times
                .entry(file.path.clone())
                .or_insert_with(|| frame_times(&file.path));
            if ft.last().is_some_and(|&end| local > end) {
                i += 1;
                local = 0.0;
                continue;
            }
            let (w, h) = *sizes
                .entry(file.path.clone())
                .or_insert_with(|| decode_size(&file.path, width));
            let Ok(mut child) = spawn_ffmpeg(&file.path, local, w, h) else {
                eprintln!("video: could not run ffmpeg for {}", file.path.display());
                break;
            };
            let mut out = BufReader::with_capacity(
                (w * h * 4) as usize,
                child.stdout.take().expect("piped stdout"),
            );
            // ffmpeg's accurate seek emits the first frame at or after `local`.
            let mut k = ft.partition_point(|&x| x < local - 1e-3);
            loop {
                if let Ok(newer) = requests.try_recv() {
                    stop(&mut child);
                    req = newer;
                    continue 'requests;
                }
                let mut rgba = vec![0; (w * h * 4) as usize];
                if out.read_exact(&mut rgba).is_err() {
                    break;
                }
                let t_s = file.start_s + ft.get(k).copied().unwrap_or(k as f64 / 36.0);
                k += 1;
                let frame = Frame {
                    generation: req.generation,
                    t_s,
                    width: w,
                    height: h,
                    rgba,
                };
                if frames.send(frame).is_err() {
                    stop(&mut child);
                    return;
                }
            }
            stop(&mut child);
            i += 1;
            local = 0.0;
        }
        // Out of footage: wait for the next request.
        match requests.recv() {
            Ok(newer) => req = newer,
            Err(_) => return,
        }
    }
}

/// Presentation times of every frame, from the MP4 sample table, sorted.
fn frame_times(path: &Path) -> Vec<f64> {
    let parsed = std::fs::read(path)
        .map_err(anyhow::Error::from)
        .and_then(|d| tdash_ingest::mp4::video_track(&d));
    match parsed {
        Ok(track) => {
            let mut t = track.sample_starts_s();
            t.sort_by(f64::total_cmp);
            t
        }
        Err(e) => {
            eprintln!("video: {}: {e:#}", path.display());
            Vec::new()
        }
    }
}

/// Decoded size: `width` wide, source aspect, even height.
pub fn decode_size(path: &Path, width: u32) -> (u32, u32) {
    let out = Command::new("ffprobe")
        .args(["-v", "error", "-select_streams", "v:0"])
        .args(["-show_entries", "stream=width,height", "-of", "csv=p=0"])
        .arg(path)
        .output();
    let dims = out.ok().and_then(|o| {
        let s = String::from_utf8_lossy(&o.stdout).into_owned();
        let mut it = s.trim().split(',').map(|v| v.parse::<u32>().ok());
        Some((it.next()??, it.next()??))
    });
    let (w, h) = dims.unwrap_or((1448, 938));
    let height = (width as f64 * h as f64 / w as f64 / 2.0).round() as u32 * 2;
    (width, height)
}

fn spawn_ffmpeg(path: &Path, local_s: f64, w: u32, h: u32) -> std::io::Result<Child> {
    Command::new("ffmpeg")
        .args([
            "-v",
            "error",
            "-nostdin",
            "-hwaccel",
            tdash_core::video::HWACCEL,
        ])
        .args(["-ss", &format!("{local_s:.3}")])
        .arg("-i")
        .arg(path)
        .args(["-an", "-vf", &format!("scale={w}:{h}")])
        .args(["-f", "rawvideo", "-pix_fmt", "rgba", "pipe:1"])
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
}

fn stop(child: &mut Child) {
    let _ = child.kill();
    let _ = child.wait();
}
