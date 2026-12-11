use anyhow::{Context, Result, bail};
use clap::{Parser, Subcommand};
use std::path::{Path, PathBuf};
use tdash_core::Camera;
use tdash_ingest as ingest;

mod check;
mod make;

#[derive(Parser)]
#[command(
    version,
    about = "Process Tesla dashcam drives into replayable 3D scenes"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Group a folder of dashcam clips into drives and parse their telemetry
    Ingest {
        /// A TeslaCam folder or any folder holding its clips, or a dataset
        /// folder (`videos/metadata.jsonl` + `data/telemetry.parquet`)
        folder: PathBuf,
        /// Where drive folders are written
        #[arg(long, default_value = "data/drives")]
        out: PathBuf,
    },
    /// Print a summary of an ingested drive
    Info {
        drive: PathBuf,
        /// Also print the GPS track as CSV, one point per second
        #[arg(long)]
        track: bool,
    },
    /// Check one MP4: frame count and whether it carries SEI telemetry
    Probe { clip: PathBuf },
    /// Find lane lines, road edges and the car ahead in the front camera
    /// (openpilot's driving model), into `stages/lanes/`
    Lanes {
        drive: PathBuf,
        #[arg(long, default_value = "data/models/openpilot/driving_supercombo.onnx")]
        model: PathBuf,
        /// Drive time to start at, seconds
        #[arg(long, default_value_t = 0.0)]
        from: f64,
        /// How many seconds to process (default: to the end)
        #[arg(long)]
        secs: Option<f64>,
    },
    /// Give the tracked vehicles their own colours, from the footage
    /// (again after `tdash objects`, with or without `--retrack`)
    Paint { drive: PathBuf },
    /// Find the traffic lights and what they showed, into
    /// `stages/objects/lights.json` (run after `calibrate` and `objects`)
    Lights { drive: PathBuf },
    /// Detect cars, trucks, cyclists and people on every camera (RF-DETR),
    /// place them on the road and track them, into `stages/objects/`
    Objects {
        drive: PathBuf,
        #[arg(long, default_value = "data/models/rfdetr/rfdetr_nano.onnx")]
        model: PathBuf,
        /// Drive time to start at, seconds
        #[arg(long, default_value_t = 0.0)]
        from: f64,
        /// How many seconds to process (default: to the end)
        #[arg(long)]
        secs: Option<f64>,
        /// Detection steps per second on each camera
        #[arg(long, default_value_t = 5.0)]
        rate: f32,
        /// Keep boxes scoring at least this
        #[arg(long, default_value_t = 0.45)]
        min_score: f32,
        /// Only redo tracking from the saved detections
        #[arg(long)]
        retrack: bool,
    },
    /// Compare the tracked cars with what the cameras saw: ghosts, misses,
    /// cars driven through us
    Cars {
        drive: PathBuf,
        /// Another tracks file than the drive's
        #[arg(long)]
        tracks: Option<PathBuf>,
        /// How many of the worst ghosts to list
        #[arg(long, default_value_t = 12)]
        worst: usize,
    },
    /// Save real photographs to polish a clip's frames by (`enhance --refs`)
    Refs {
        drive: PathBuf,
        /// Drive time of the first frame, seconds
        #[arg(long)]
        start: f64,
        #[arg(long)]
        step: f64,
        /// How many frames the clip has
        #[arg(long)]
        count: usize,
        #[arg(long)]
        out: PathBuf,
    },
    /// Lay the cars over the polished street, from three renders of the
    /// same frames (`tdash-viewer --shot .. --layer all|street|cars`)
    Over {
        all: PathBuf,
        street: PathBuf,
        cars: PathBuf,
        /// The street's frames after `tdash enhance`
        polished: PathBuf,
        #[arg(long)]
        out: PathBuf,
    },
    /// Polish rendered frames (PNG) with one step of Difix, into `--out`,
    /// with timings and flicker
    Enhance {
        /// PNG frames, processed in name order
        #[arg(required = true)]
        frames: Vec<PathBuf>,
        #[arg(long)]
        out: PathBuf,
        #[arg(long, default_value = "data/models/difix")]
        model: PathBuf,
        #[arg(long, default_value_t = 1024)]
        width: u32,
        #[arg(long, default_value_t = 576)]
        height: u32,
        /// Run the UNet in f16
        #[arg(long)]
        half: bool,
        /// How much of the last polished frame, moved along with the
        /// scene, is mixed into the next, 0 (off) to 1: steadier
        #[arg(long, default_value_t = 0.7)]
        carry: f32,
        /// Photographs to polish by (`tdash refs`), named like the frames;
        /// needs the `difix_ref` model
        #[arg(long)]
        refs: Option<PathBuf>,
        /// Reuse the model's outputs from this folder instead of running it
        #[arg(long)]
        fixed: Option<PathBuf>,
    },
    /// Find trees and bushes along the road (Depth Anything V2 Small on the
    /// front and pillar cameras), into `stages/plants/`
    Plants {
        drive: PathBuf,
        #[arg(long, default_value = "data/models/depth/depth_anything_v2_small.onnx")]
        model: PathBuf,
        /// Drive time to start at, seconds
        #[arg(long, default_value_t = 0.0)]
        from: f64,
        /// How many seconds to process (default: to the end)
        #[arg(long)]
        secs: Option<f64>,
        /// Only take plants and terrain off the road in an earlier run
        #[arg(long)]
        tidy: bool,
    },
    /// Write a short window of every camera as a Brush training set
    /// (nerfstudio format: frames, poses, masks, starting points), into
    /// `stages/splat/w<from>-<secs>/`
    SplatPrep {
        drive: PathBuf,
        /// Drive time to start at, seconds
        #[arg(long)]
        from: f64,
        /// Window length, seconds
        #[arg(long, default_value_t = 30.0)]
        secs: f64,
        /// Frames per second per camera
        #[arg(long, default_value_t = 3.0)]
        rate: f64,
        /// Image width written, pixels
        #[arg(long, default_value_t = 960)]
        width: u32,
        /// Strips per side-camera frame, against rolling shutter
        #[arg(long, default_value_t = 1)]
        strips: u32,
        /// Ignore what `tdash calibrate` found (to compare)
        #[arg(long)]
        uncalibrated: bool,
        /// Only these cameras, e.g. `front,back`
        #[arg(long, value_delimiter = ',')]
        cameras: Vec<String>,
        /// Folder name, if not the window's own
        #[arg(long)]
        name: Option<String>,
        /// Train on the road and the sky too; mask only what moves
        #[arg(long)]
        whole: bool,
    },
    /// Find what stands beside the road (walls, hedges) and how high, into
    /// `stages/relief/`, so that `ground` does not paint it flat
    Relief {
        drive: PathBuf,
        #[arg(long, default_value = "data/models/depth/depth_anything_v2_small.onnx")]
        model: PathBuf,
        /// Drive time to start at, seconds
        #[arg(long, default_value_t = 0.0)]
        from: f64,
        /// How many seconds to process (default: to the end)
        #[arg(long)]
        secs: Option<f64>,
        /// Only count what the last run saw again, by other limits
        #[arg(long)]
        again: bool,
    },
    /// Lay every camera's view of the road onto one photographic ground
    /// atlas (5 cm tiles), into `stages/ground/`
    Ground {
        drive: PathBuf,
        /// Drive time to start at, seconds
        #[arg(long, default_value_t = 0.0)]
        from: f64,
        /// How many seconds to process (default: to the end)
        #[arg(long)]
        secs: Option<f64>,
    },
    /// Picture what lies far off all round (trees, clouds), from all the
    /// cameras, into `stages/horizon/` (run after `calibrate`)
    Horizon { drive: PathBuf },
    /// Find the road across the median from the oncoming cars on it, into
    /// `stages/across/` (run after `ground`)
    Across { drive: PathBuf },
    /// Run the stages that are out of date, and only those
    Make {
        drive: PathBuf,
        /// Only say what would run
        #[arg(long)]
        dry: bool,
        /// Run those too that take many minutes
        #[arg(long)]
        long: bool,
        /// Take what is there as good, however old it looks
        #[arg(long)]
        keep: bool,
    },
    /// Whether every stage of a drive is there, whole and good enough
    Check { drive: PathBuf },
    /// How far the road as solved lies from the road as drawn
    Road { drive: PathBuf },
    /// Clean a trained splat (faint and huge splats, floaters over our own
    /// road, anything far off the path) into the window's `splat.ply`
    SplatClean {
        drive: PathBuf,
        /// The window folder, e.g. data/drives/<id>/stages/splat/w150-30
        window: PathBuf,
        /// Brush's export, e.g. <window>/export_20000.ply
        input: PathBuf,
    },
    /// Training pairs for the picture model: what the cameras saw, and where
    /// the viewer must stand to draw the same (`tdash-viewer --eyes`)
    Pairs {
        drive: PathBuf,
        /// Drive time to start at, seconds
        #[arg(long)]
        from: f64,
        #[arg(long, default_value_t = 30.0)]
        secs: f64,
        /// Frames per second per camera
        #[arg(long, default_value_t = 2.5)]
        rate: f64,
        /// Folder to write
        #[arg(long)]
        out: PathBuf,
    },
    /// How closely a trained splat matches the views kept back from training
    SplatScore {
        /// The window folder
        window: PathBuf,
        /// Brush's eval folder, e.g. <window>/eval_20000
        eval: PathBuf,
    },
    /// Find the cameras' places and lenses, and the car's true motion, from
    /// the footage
    Calibrate {
        drive: PathBuf,
        /// Stretches to use, seconds: `3-16,82-92` (turns and close
        /// streets work best)
        #[arg(long)]
        windows: String,
        /// Keep the cameras found before; only refine the car's motion
        #[arg(long)]
        poses_only: bool,
        /// Most points used per camera and stretch
        #[arg(long, default_value_t = 1500)]
        points: usize,
    },
}

fn main() -> Result<()> {
    match Cli::parse().command {
        Command::Ingest { folder, out } => run_ingest(&folder, &out),
        Command::Info { drive, track } => run_info(&drive, track),
        Command::Probe { clip } => run_probe(&clip),
        Command::Lanes {
            drive,
            model,
            from,
            secs,
        } => {
            let d = ingest::read_drive(&drive)?;
            let opts = tdash_perceive::lanes::Options { model, from, secs };
            tdash_perceive::lanes::run(&drive, &d, &opts)?;
            Ok(())
        }
        Command::Paint { drive } => {
            let d = ingest::read_drive(&drive)?;
            let n = tdash_splat::paint::run(&drive, &d)?;
            println!("{n} vehicles have their colour");
            Ok(())
        }
        Command::Lights { drive } => {
            let d = ingest::read_drive(&drive)?;
            let track = tdash_core::track::Track::from_samples(&ingest::read_telemetry(&drive)?);
            let n = tdash_splat::lights::run(&drive, &d, &track)?;
            println!("{n} traffic lights");
            Ok(())
        }
        Command::Objects {
            drive,
            model,
            from,
            secs,
            rate,
            min_score,
            retrack,
        } => {
            let d = ingest::read_drive(&drive)?;
            let samples = ingest::read_telemetry(&drive)?;
            let track = tdash_core::track::Track::from_samples(&samples);
            let opts = tdash_perceive::objects::Options {
                model,
                from,
                secs,
                rate_hz: rate,
                min_score,
            };
            let measured = tdash_calib::sight::Measured::load(&drive, &track);
            let sight = measured
                .as_ref()
                .map(|m| m as &dyn tdash_perceive::objects::Sight);
            if retrack {
                tdash_perceive::objects::retrack(&drive, &d, &track, sight, &opts)?;
            } else {
                tdash_perceive::objects::run(&drive, &d, &track, sight, &opts)?;
            }
            Ok(())
        }
        Command::Cars {
            drive,
            tracks,
            worst,
        } => run_cars(&drive, tracks, worst),
        Command::Refs {
            drive,
            start,
            step,
            count,
            out,
        } => {
            let d = ingest::read_drive(&drive)?;
            let track = tdash_core::track::Track::from_samples(&ingest::read_telemetry(&drive)?);
            let n = tdash_splat::refs::run(&drive, &d, &track, (start, step, count), &out)?;
            println!("{n} photographs");
            Ok(())
        }
        Command::Over {
            all,
            street,
            cars,
            polished,
            out,
        } => {
            let n = tdash_enhance::over::run(&all, &street, &cars, &polished, &out)?;
            println!("{n} frames");
            Ok(())
        }
        Command::Enhance {
            frames,
            out,
            model,
            width,
            height,
            half,
            carry,
            refs,
            fixed,
        } => tdash_enhance::polish_files(
            &frames,
            &tdash_enhance::Options {
                model,
                out,
                width,
                height,
                half,
                carry,
                refs,
                fixed,
            },
        ),
        Command::Plants {
            drive,
            model,
            from,
            secs,
            tidy,
        } => {
            let d = ingest::read_drive(&drive)?;
            let samples = ingest::read_telemetry(&drive)?;
            let track = tdash_core::track::Track::from_samples(&samples);
            if tidy {
                return tdash_perceive::plants::tidy(&drive, &track);
            }
            let opts = tdash_perceive::plants::Options { model, from, secs };
            tdash_perceive::plants::run(&drive, &d, &track, &opts)?;
            Ok(())
        }
        Command::SplatPrep {
            drive,
            from,
            secs,
            rate,
            width,
            strips,
            uncalibrated,
            cameras,
            name,
            whole,
        } => {
            let d = ingest::read_drive(&drive)?;
            let samples = ingest::read_telemetry(&drive)?;
            let track = tdash_core::track::Track::from_samples(&samples);
            let opts = tdash_splat::Options {
                from,
                secs,
                rate,
                width,
                strips,
                uncalibrated,
                cameras: cameras
                    .iter()
                    .map(|c| Camera::from_file_suffix(c).with_context(|| format!("no camera {c}")))
                    .collect::<Result<_>>()?,
                name,
                whole,
            };
            tdash_splat::prep(&drive, &d, &track, &opts)?;
            Ok(())
        }
        Command::Pairs {
            drive,
            from,
            secs,
            rate,
            out,
        } => {
            let d = ingest::read_drive(&drive)?;
            let samples = ingest::read_telemetry(&drive)?;
            let track = tdash_core::track::Track::from_samples(&samples);
            let opts = tdash_splat::pairs::Options { from, secs, rate };
            let n = tdash_splat::pairs::run(&drive, &d, &track, &opts, &out)?;
            eprintln!("pairs: {n} pictures into {}", out.display());
            Ok(())
        }
        Command::SplatScore { window, eval } => {
            let per = tdash_splat::score(&window, &eval)?;
            let n: usize = per.iter().map(|p| p.2).sum();
            let mean = per.iter().map(|p| p.1 * p.2 as f64).sum::<f64>() / n.max(1) as f64;
            for (cam, psnr, n) in &per {
                print!("{cam} {psnr:.2} ({n})  ");
            }
            println!("all {mean:.2} dB");
            Ok(())
        }
        Command::Calibrate {
            drive,
            windows,
            poses_only,
            points,
        } => {
            let d = ingest::read_drive(&drive)?;
            let samples = ingest::read_telemetry(&drive)?;
            let track = tdash_core::track::Track::from_samples(&samples);
            let windows = windows
                .split(',')
                .map(|w| {
                    let (a, b) = w.split_once('-')?;
                    let (a, b): (f64, f64) = (a.trim().parse().ok()?, b.trim().parse().ok()?);
                    (b > a).then_some((a, b - a))
                })
                .collect::<Option<Vec<_>>>()
                .context("--windows takes stretches like 3-16,82-92")?;
            let opts = tdash_calib::Options {
                windows,
                poses_only,
                points,
            };
            tdash_calib::run(&drive, &d, &track, &opts)
        }
        Command::Relief {
            drive,
            model,
            from,
            secs,
            again,
        } => {
            let d = ingest::read_drive(&drive)?;
            let samples = ingest::read_telemetry(&drive)?;
            let track = tdash_core::track::Track::from_samples(&samples);
            if again {
                return tdash_splat::relief::again(&drive, &track);
            }
            let opts = tdash_splat::relief::Options { model, from, secs };
            tdash_splat::relief::run(&drive, &d, &track, &opts)
        }
        Command::Ground { drive, from, secs } => {
            let d = ingest::read_drive(&drive)?;
            let samples = ingest::read_telemetry(&drive)?;
            let track = tdash_core::track::Track::from_samples(&samples);
            let opts = tdash_splat::ground::Options { from, secs };
            tdash_splat::ground::build(&drive, &d, &track, &opts)?;
            Ok(())
        }
        Command::Horizon { drive } => {
            let d = ingest::read_drive(&drive)?;
            let track = tdash_core::track::Track::from_samples(&ingest::read_telemetry(&drive)?);
            let n = tdash_splat::horizon::build(&drive, &d, &track)?;
            println!("{n} pictures of the horizon");
            Ok(())
        }
        Command::Across { drive } => {
            let track = tdash_core::track::Track::from_samples(&ingest::read_telemetry(&drive)?);
            let (all, needed) = tdash_splat::across::build(&drive, &track)?;
            println!("{all:.0} m of road across the median, {needed:.0} m of it not in the ground");
            Ok(())
        }
        Command::Make {
            drive,
            dry,
            long,
            keep,
        } => {
            let left = make::run(&drive, &make::Options { dry, long, keep })?;
            if left > 0 {
                println!("{left} of the stages are out of date");
            }
            Ok(())
        }
        Command::Check { drive } => match check::run(&drive)? {
            0 => Ok(()),
            n => bail!("{n} of the stages are not right"),
        },
        Command::Road { drive } => {
            let samples = ingest::read_telemetry(&drive)?;
            let track = tdash_core::track::Track::from_samples(&samples);
            let (_, poses) =
                tdash_calib::load(&drive).context("not calibrated (`tdash calibrate`)")?;
            println!(
                "window   own lane: points, over flat, over road, within 15 cm  | left 3-8 m | right 3-8 m"
            );
            for c in tdash_calib::road::check(&track, &poses) {
                let [own, left, right] = c.bands;
                println!(
                    "{:6.1} s {:6} {:+6.2} m {:+6.2} m {:3.0} -> {:3.0} % | {:+.2} -> {:+.2} m | {:+.2} -> {:+.2} m",
                    c.from,
                    own.0,
                    own.1,
                    own.2,
                    100.0 * c.close[0],
                    100.0 * c.close[1],
                    left.1,
                    left.2,
                    right.1,
                    right.2,
                );
            }
            Ok(())
        }
        Command::SplatClean {
            drive,
            window,
            input,
        } => {
            let samples = ingest::read_telemetry(&drive)?;
            let track = tdash_core::track::Track::from_samples(&samples);
            let opts = tdash_splat::CleanOptions::default();
            let found = tdash_calib::load(&drive);
            let poses = found.as_ref().map(|(_, p)| p);
            // Not there before the first `tdash ground`.
            use tdash_splat::ground;
            let ground = drive.join(ground::STAGE_DIR).join(ground::MANIFEST_FILE);
            let walls = std::fs::read(&ground)
                .ok()
                .and_then(|b| serde_json::from_slice::<ground::Manifest>(&b).ok())
                .map_or(Vec::new(), |m| m.walls);
            let across = tdash_splat::across::Across::load(&drive);
            let (kept, total) =
                tdash_splat::clean(&window, &input, &track, poses, &walls, &across, &opts)?;
            eprintln!(
                "splat: kept {kept} of {total} splats ({:.0} %)",
                100.0 * kept as f64 / total.max(1) as f64
            );
            Ok(())
        }
    }
}

fn run_cars(drive: &Path, tracks: Option<PathBuf>, worst: usize) -> Result<()> {
    use tdash_core::objects::{DETECTIONS_FILE, STAGE_DIR, TRACKS_FILE, Tracks};
    let dir = drive.join(STAGE_DIR);
    let track = tdash_core::track::Track::from_samples(&ingest::read_telemetry(drive)?);
    let rig: Vec<tdash_perceive::rig::Fitted> =
        serde_json::from_slice(&std::fs::read(dir.join("rig.json"))?)?;
    let boxes: Vec<tdash_core::objects::Placed> =
        std::fs::read_to_string(dir.join(DETECTIONS_FILE))?
            .lines()
            .filter_map(|l| serde_json::from_str(l).ok())
            .collect();
    let boxes = tdash_core::objects::one_each(boxes);
    let file = tracks.unwrap_or_else(|| dir.join(TRACKS_FILE));
    let cars: Tracks = serde_json::from_slice(&std::fs::read(file)?)?;
    let a = tdash_perceive::audit::run(&track, &rig, &boxes, &cars.tracks);
    // TDASH_BACKING=<csv>: how well each moment of each car is backed up.
    if let Some(csv) = std::env::var_os("TDASH_BACKING") {
        let mut text = String::from("id,t,ahead,left,fit,tall\n");
        for (id, v) in tdash_perceive::audit::backing(&track, &rig, &boxes, &cars.tracks) {
            for b in v {
                text += &format!(
                    "{id},{:.3},{:.1},{:.1},{:.3},{:.2}\n",
                    b.t_s, b.ahead, b.left, b.fit, b.tall
                );
            }
        }
        std::fs::write(csv, text)?;
    }
    let pct = |a: usize, b: usize| 100.0 * a as f64 / b.max(1) as f64;
    for (i, bin) in ["6-15 m", "15-30 m", "30-45 m"].iter().enumerate() {
        println!(
            "ghosts {bin:8} {:5.1} % of {} car moments",
            pct(a.ghost[i], a.drawn[i]),
            a.drawn[i]
        );
    }
    println!(
        "missed          {:5.1} % of {} boxes",
        pct(a.missed, a.boxes),
        a.boxes
    );
    println!("jumps           {}", a.jumps);
    println!("through us      {:?}", a.through_us);
    println!(
        "through view    {} {:.1?}",
        a.through_view.len(),
        a.through_view
    );
    for g in a.ghosts.iter().take(worst) {
        println!(
            "ghost {:5} {:6.1}-{:5.1} s, {:4.0} m ahead, {:4.0} m left",
            g.id, g.from, g.to, g.ahead, g.left
        );
    }
    let mut m: Vec<_> = a.missed_at.into_iter().collect();
    m.sort_by_key(|x| std::cmp::Reverse(x.1));
    println!("missed most at  {:?}", &m[..m.len().min(12)]);
    Ok(())
}

fn run_ingest(folder: &Path, out: &Path) -> Result<()> {
    if ingest::dataset::is_dataset(folder) {
        let (drive, samples) = ingest::dataset::load(folder)?;
        let dir = out.join(&drive.id);
        ingest::write_drive(&dir, &drive, &samples)?;
        report(&drive, &dir);
        return Ok(());
    }
    let drives = ingest::scan(folder)?;
    if drives.is_empty() {
        bail!(
            "no dashcam clips (YYYY-MM-DD_HH-MM-SS-<camera>.mp4) under {}",
            folder.display()
        );
    }
    for mut drive in drives {
        let (samples, warnings) = ingest::parse_telemetry(&mut drive);
        for w in &warnings {
            eprintln!("warning: {}: {}", w.clip, w.message);
        }
        let dir = out.join(&drive.id);
        ingest::write_drive(&dir, &drive, &samples)?;
        report(&drive, &dir);
    }
    Ok(())
}

fn report(drive: &tdash_core::Drive, dir: &Path) {
    let t = drive.telemetry.clone().unwrap_or_default();
    println!(
        "{}  {} clips  {} cameras  {} samples  {:.1} km  -> {}",
        drive.id,
        drive.clips.len(),
        drive.cameras.len(),
        t.samples,
        t.distance_m / 1000.0,
        dir.display()
    );
}

fn run_info(dir: &Path, track: bool) -> Result<()> {
    let drive = ingest::read_drive(dir)?;
    let t = drive
        .telemetry
        .clone()
        .context("drive.json has no telemetry summary; run tdash ingest again")?;
    let cams: Vec<_> = drive.cameras.iter().map(|c| c.file_suffix()).collect();
    let hw = match drive.cameras.len() {
        6 => " (six cameras: HW4)",
        4 => " (four cameras: HW3)",
        _ => "",
    };
    println!("drive      {}", drive.id);
    println!("clips      {}", drive.clips.len());
    println!("cameras    {}{hw}", cams.join(", "));
    println!("duration   {}", hms(t.duration_s));
    println!(
        "samples    {} ({} frames without SEI)",
        t.samples, t.frames_without_sei
    );
    println!("distance   {:.2} km", t.distance_m / 1000.0);
    println!("max speed  {:.0} km/h", f64::from(t.max_speed_mps) * 3.6);
    println!("autopilot  {:.0}% of samples", t.autopilot_share * 100.0);
    match t.bounds {
        Some([a, b, c, d]) => println!("gps box    {a:.5},{b:.5} .. {c:.5},{d:.5}"),
        None => println!("gps box    no fix"),
    }
    if t.heading_relative {
        println!("heading    relative to the first sample (no GPS in source)");
    }
    let missing_front = drive
        .clips
        .iter()
        .filter(|c| !c.files.iter().any(|f| f.camera == Camera::Front))
        .count();
    if missing_front > 0 {
        println!("note       {missing_front} clip sets have no front camera");
    }

    if track {
        println!("\nt_s,lat,lon,speed_kmh,heading_deg");
        let mut next = f64::MIN;
        for s in ingest::read_telemetry(dir)?.iter().filter(|s| s.has_fix()) {
            if s.t_s >= next {
                println!(
                    "{:.1},{:.7},{:.7},{:.1},{:.1}",
                    s.t_s,
                    s.lat,
                    s.lon,
                    f64::from(s.speed_mps) * 3.6,
                    s.heading_deg
                );
                next = s.t_s + 1.0;
            }
        }
    }
    Ok(())
}

fn run_probe(path: &Path) -> Result<()> {
    let data = std::fs::read(path).with_context(|| format!("reading {}", path.display()))?;
    let clip = ingest::sei::parse_clip(&data)?;
    let n = clip.frames.len();
    let with = clip.with_sei();
    println!("frames     {n}");
    println!("with SEI   {with}");
    if let Some(last) = clip.frames.last() {
        println!("length     {:.2} s", last.t_s);
    }
    match clip.frames.iter().find_map(|f| f.sei.as_ref()) {
        Some(m) => println!("first SEI  {m:?}"),
        None => println!(
            "no SEI: needs firmware 2025.44.25+, a file straight off the USB drive \
             (not a phone-app export), and the car not parked"
        ),
    }
    Ok(())
}

fn hms(s: f64) -> String {
    let s = s.max(0.0).round() as u64;
    format!("{}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60)
}
