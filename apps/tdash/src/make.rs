//! `tdash make`: runs the stages of a drive that are out of date, and only
//! those.
//!
//! Each step of the recipe names the files it is made from. After it ran,
//! what they held is noted in `stages/made.json`; a step is out of date
//! when one of them holds something else since (a file written anew with the
//! same content changes nothing), or when its recipe number was raised. A
//! result made before there were notes is taken as good if it is newer than
//! what it is made from.

use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{Instant, UNIX_EPOCH};
use tdash_calib::Poses;
use tdash_core::{Drive, save};
use tdash_ingest as ingest;

const MADE_FILE: &str = "stages/made.json";
/// Made by `tdash ground`.
const GROUND: &str = "stages/ground/ground.json";
/// Made by `tdash across`.
const ACROSS: &str = "stages/across/across.json";
const DETECTOR: &str = "data/models/rfdetr/rfdetr_medium.onnx";
const DRIVER: &str = "data/models/openpilot/driving_supercombo.onnx";
const DEPTH: &str = "data/models/depth/depth_anything_v2_small.onnx";
/// A splat window's length, seconds.
const WINDOW_S: f64 = 30.0;
/// A tail of the drive shorter than this gets no window, seconds.
const TAIL_S: f64 = 3.0;

pub struct Options {
    /// Only say what would run.
    pub dry: bool,
    /// Run the long ones too: those that take minutes per minute of drive.
    pub long: bool,
    /// Take what there is as good, however old it looks: files fetched from
    /// elsewhere carry the time they came.
    pub keep: bool,
}

/// What a step is made from.
#[derive(Clone)]
enum From {
    /// A file in the drive's folder.
    File(String),
    /// One elsewhere (a model).
    Model(&'static str),
    /// The footage.
    Footage,
    /// The solved motion of one stretch, seconds.
    Motion(f64, f64),
}

struct Step {
    name: String,
    /// Raise it when the step's code makes something else of the same files.
    recipe: u32,
    from: Vec<From>,
    makes: String,
    /// Commands of `tdash`, one after the other.
    run: Vec<Vec<String>>,
    /// Not run by itself, and how it is.
    by_hand: Option<String>,
    long: bool,
}

fn recipe(drive_dir: &Path, end: f64) -> Vec<Step> {
    let dir = drive_dir.display().to_string();
    let file = |f: &str| From::File(f.into());
    let step = |name: &str, recipe, from, makes: &str, run: &[&[&str]], long| Step {
        name: name.into(),
        recipe,
        from,
        makes: makes.into(),
        run: run
            .iter()
            .map(|c| {
                c.iter()
                    .map(|a| {
                        if *a == "DRIVE" {
                            dir.clone()
                        } else {
                            (*a).into()
                        }
                    })
                    .collect()
            })
            .collect(),
        by_hand: None,
        long,
    };
    const BOXES: &str = "stages/objects/detections.jsonl";
    const CAMS: &str = "stages/calib/cams.json";
    const POSES: &str = "stages/calib/poses.json";
    const RELIEF: &str = "stages/relief/relief.json";
    let mut steps = vec![
        step(
            "lanes",
            1,
            vec![From::Footage, From::Model(DRIVER)],
            "stages/lanes/lanes.jsonl",
            &[&["lanes", "DRIVE"]],
            true,
        ),
        step(
            "boxes",
            1,
            vec![From::Footage, From::Model(DETECTOR)],
            BOXES,
            &[&["objects", "DRIVE", "--model", DETECTOR]],
            true,
        ),
        Step {
            by_hand: Some(format!(
                "tdash calibrate {dir} --windows <turns and close streets, like 5-13,82-90>"
            )),
            ..step("cameras", 1, vec![From::Footage], CAMS, &[], true)
        },
        Step {
            by_hand: Some(format!("scripts/splat-drive.sh {dir}")),
            ..step("motion", 1, vec![file(CAMS)], POSES, &[], true)
        },
        step(
            "cars",
            6,
            vec![file(BOXES), file(CAMS), file(POSES)],
            "stages/objects/tracks.json",
            &[
                &["objects", "DRIVE", "--model", DETECTOR, "--retrack"],
                &["paint", "DRIVE"],
                &["lights", "DRIVE"],
            ],
            false,
        ),
        step(
            "relief",
            1,
            vec![
                From::Footage,
                From::Model(DEPTH),
                file(BOXES),
                file(CAMS),
                file(POSES),
            ],
            RELIEF,
            &[&["relief", "DRIVE", "--model", DEPTH]],
            true,
        ),
        step(
            "road",
            3,
            vec![
                From::Footage,
                file(BOXES),
                file(CAMS),
                file(POSES),
                file(RELIEF),
            ],
            GROUND,
            &[&["ground", "DRIVE"]],
            false,
        ),
        step(
            "horizon",
            1,
            vec![From::Footage, file(BOXES), file(CAMS), file(POSES)],
            "stages/horizon/horizon.json",
            &[&["horizon", "DRIVE"]],
            false,
        ),
        step(
            "across",
            1,
            vec![file("stages/objects/tracks.json"), file(GROUND)],
            ACROSS,
            &[&["across", "DRIVE"]],
            false,
        ),
    ];
    let mut t = 0.0;
    while t + TAIL_S < end {
        let win = format!("stages/splat/{}", tdash_splat::window_name(t, WINDOW_S));
        let raw = format!("{win}/raw.ply");
        let motion = From::Motion(t, t + WINDOW_S);
        steps.push(Step {
            by_hand: Some(format!("scripts/splat-drive.sh {dir}")),
            ..step(
                &format!("street {t:.0} s"),
                1,
                vec![From::Footage, file(CAMS), motion.clone()],
                &raw,
                &[],
                true,
            )
        });
        let (w, r) = (
            drive_dir.join(&win).display().to_string(),
            drive_dir.join(&raw).display().to_string(),
        );
        steps.push(step(
            &format!("splats {t:.0} s"),
            2,
            vec![file(&raw), motion, file(GROUND), file(ACROSS)],
            &format!("{win}/splat.ply"),
            &[&["splat-clean", "DRIVE", &w, &r]],
            false,
        ));
        t += WINDOW_S;
    }
    steps
}

/// What a file held.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
struct Print {
    size: u64,
    /// When it was written; the same time and size need no reading.
    time: u64,
    hash: u64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
struct Made {
    recipe: u32,
    from: BTreeMap<String, Print>,
}

type Notes = BTreeMap<String, Made>;

/// Runs (or only lists) what is out of date; returns how many steps are
/// left that way.
pub fn run(dir: &Path, opts: &Options) -> Result<usize> {
    let drive = ingest::read_drive(dir)?;
    let end = ingest::read_telemetry(dir)?.last().map_or(0.0, |s| s.t_s);
    let path = dir.join(MADE_FILE);
    let mut notes: Notes = fs::read(&path)
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok())
        .unwrap_or_default();
    let mut left = 0;
    // Made anew in this run, or (listing only) to be.
    let mut anew: Vec<String> = Vec::new();
    for step in recipe(dir, end) {
        let mut now = Made {
            recipe: step.recipe,
            from: BTreeMap::new(),
        };
        let old = notes.get(&step.name);
        let mut missing = Vec::new();
        for f in &step.from {
            let name = f.name();
            match f.print(dir, &drive, old.and_then(|o| o.from.get(&name))) {
                Some(p) => {
                    now.from.insert(name, p);
                }
                None => missing.push(name),
            }
        }
        let kept = opts.keep && missing.is_empty() && dir.join(&step.makes).exists();
        let Some(why) = out_of_date(dir, &step, old, &now, &anew).filter(|_| !kept) else {
            notes.insert(step.name.clone(), now);
            println!("ok    {}", step.name);
            continue;
        };
        if !missing.is_empty() {
            left += 1;
            anew.push(step.makes.clone());
            println!("WAITS {}: no {}", step.name, missing.join(", no "));
            continue;
        }
        // One it is made from was left out of date above: making this one
        // now would only make the old thing again.
        let first = step.from.iter().map(From::name).find(|f| anew.contains(f));
        if let (Some(f), false) = (first, opts.dry) {
            left += 1;
            anew.push(step.makes.clone());
            println!("WAITS {}: {f} first", step.name);
            continue;
        }
        if opts.dry || step.by_hand.is_some() || (step.long && !opts.long) {
            left += 1;
            anew.push(step.makes.clone());
            let how = match &step.by_hand {
                Some(c) => format!(" (by hand: {c})"),
                None if step.long => " (long: run with --long)".into(),
                None => String::new(),
            };
            println!("STALE {}: {why}{how}", step.name);
            continue;
        }
        println!("RUN   {}: {why}", step.name);
        let started = Instant::now();
        for args in &step.run {
            let status = Command::new(std::env::current_exe()?)
                .args(args)
                .status()
                .with_context(|| format!("running tdash {}", args.join(" ")))?;
            if !status.success() {
                bail!("tdash {} failed ({status})", args.join(" "));
            }
        }
        println!(
            "      {} done in {:.0} s",
            step.name,
            started.elapsed().as_secs_f64()
        );
        notes.insert(step.name.clone(), now);
        write(&path, &notes)?;
    }
    if !opts.dry {
        write(&path, &notes)?;
    }
    Ok(left)
}

fn write(path: &Path, notes: &Notes) -> Result<()> {
    Ok(save::write(path, serde_json::to_vec_pretty(notes)?)?)
}

/// Why a step must run, if it must.
fn out_of_date(
    dir: &Path,
    step: &Step,
    old: Option<&Made>,
    now: &Made,
    anew: &[String],
) -> Option<String> {
    let Some(made) = time(&dir.join(&step.makes)) else {
        return Some("not made yet".into());
    };
    if let Some(f) = step
        .from
        .iter()
        .find(|f| matches!(f, From::File(f) if anew.contains(f)))
    {
        return Some(format!("{} will be", f.name()));
    }
    let Some(old) = old else {
        let newer = now.from.iter().find(|(_, p)| p.time > made)?;
        return Some(format!("{} is newer", newer.0));
    };
    if old.recipe != now.recipe {
        return Some("its recipe changed".into());
    }
    now.from
        .iter()
        .find(|(k, p)| old.from.get(*k).is_none_or(|o| o.hash != p.hash))
        .map(|(k, _)| format!("{k} changed"))
}

impl From {
    fn name(&self) -> String {
        match self {
            From::File(f) => f.clone(),
            From::Model(f) => (*f).into(),
            From::Footage => "footage".into(),
            From::Motion(a, b) => format!("motion {a:.0}-{b:.0} s"),
        }
    }

    /// What it holds now; `old` spares reading a file nothing touched.
    fn print(&self, dir: &Path, drive: &Drive, old: Option<&Print>) -> Option<Print> {
        match self {
            From::File(f) => of_file(&dir.join(f), old),
            From::Model(f) => of_file(Path::new(f), old),
            From::Footage => {
                // Gigabytes: the names and sizes will do.
                let mut hash = Hash::new();
                let mut p = Print::default();
                for f in drive.clips.iter().flat_map(|c| &c.files) {
                    let path = PathBuf::from(&f.path);
                    let size = fs::metadata(&path).ok()?.len();
                    hash.take(f.path.as_bytes());
                    hash.take(&size.to_le_bytes());
                    p.size += size;
                }
                p.hash = hash.0;
                Some(p)
            }
            From::Motion(a, b) => {
                let (_, Poses { windows }) = tdash_calib::load(dir)?;
                let mut hash = Hash::new();
                let mut any = false;
                // Windows are solved a little past either end.
                let of = windows.iter().filter(|w| {
                    let mid = w.from + w.secs / 2.0;
                    mid >= *a && mid < *b
                });
                for w in of {
                    any = true;
                    hash.take(serde_json::to_string(&w.knots).ok()?.as_bytes());
                }
                any.then_some(Print {
                    hash: hash.0,
                    ..Print::default()
                })
            }
        }
    }
}

fn time(path: &Path) -> Option<u64> {
    let t = fs::metadata(path).ok()?.modified().ok()?;
    Some(t.duration_since(UNIX_EPOCH).ok()?.as_millis() as u64)
}

fn of_file(path: &Path, old: Option<&Print>) -> Option<Print> {
    let size = fs::metadata(path).ok()?.len();
    let time = time(path)?;
    if let Some(o) = old
        && (o.size, o.time) == (size, time)
    {
        return Some(o.clone());
    }
    let mut hash = Hash::new();
    hash.take(&fs::read(path).ok()?);
    Some(Print {
        size,
        time,
        hash: hash.0,
    })
}

/// FNV-1a, eight bytes at a time.
struct Hash(u64);

impl Hash {
    fn new() -> Hash {
        Hash(0xcbf2_9ce4_8422_2325)
    }

    fn take(&mut self, bytes: &[u8]) {
        let (words, rest) = bytes.as_chunks::<8>();
        let words = words.iter().map(|w| u64::from_le_bytes(*w));
        for w in words.chain(rest.iter().map(|b| u64::from(*b))) {
            self.0 = (self.0 ^ w).wrapping_mul(0x0000_0100_0000_01b3);
            // Multiplying alone never moves a high bit down.
            self.0 ^= self.0 >> 32;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn step(makes: &str) -> Step {
        Step {
            name: "road".into(),
            recipe: 1,
            from: vec![From::File("in".into())],
            makes: makes.into(),
            run: Vec::new(),
            by_hand: None,
            long: false,
        }
    }

    fn now(dir: &Path, old: Option<&Made>) -> Made {
        let p = of_file(&dir.join("in"), old.and_then(|o| o.from.get("in"))).expect("there");
        Made {
            recipe: 1,
            from: BTreeMap::from([("in".into(), p)]),
        }
    }

    #[test]
    fn only_what_changed_is_made_again() {
        let dir = std::env::temp_dir().join(format!("tdash-make-{}", std::process::id()));
        fs::create_dir_all(&dir).expect("a folder");
        fs::write(dir.join("in"), "one").expect("written");
        let s = step("out");
        let first = now(&dir, None);
        let why = out_of_date(&dir, &s, None, &first, &[]);
        assert_eq!(why.as_deref(), Some("not made yet"));
        fs::write(dir.join("out"), "made").expect("written");
        assert_eq!(out_of_date(&dir, &s, None, &first, &[]), None);

        // Written again, the same: nothing to do.
        fs::write(dir.join("in"), "one").expect("written");
        let same = now(&dir, Some(&first));
        assert_eq!(out_of_date(&dir, &s, Some(&first), &same, &[]), None);

        fs::write(dir.join("in"), "two, longer").expect("written");
        let other = now(&dir, Some(&first));
        let why = out_of_date(&dir, &s, Some(&first), &other, &[]);
        assert_eq!(why.as_deref(), Some("in changed"));

        let raised = Made { recipe: 2, ..same };
        let why = out_of_date(&dir, &s, Some(&first), &raised, &[]);
        assert_eq!(why.as_deref(), Some("its recipe changed"));
        let _ = fs::remove_dir_all(&dir);
    }
}
