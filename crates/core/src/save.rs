//! Writing results so that a run that breaks off, or goes wrong, never
//! costs a good one: the new file is written beside the old one and takes
//! its place whole; the old one stays as `<name>.prev`.

use std::fs::{self, File};
use std::io::{self, BufWriter, Error, Write};
use std::path::{Path, PathBuf};

/// A result with less than this share of what it replaces is refused.
const LEAST: f64 = 0.5;

fn beside(path: &Path, end: &str) -> PathBuf {
    let mut name = path.file_name().unwrap_or_default().to_os_string();
    name.push(end);
    path.with_file_name(name)
}

/// A file being written; nothing is replaced until `keep`.
pub struct Part {
    path: PathBuf,
    file: BufWriter<File>,
}

impl Part {
    pub fn new(path: &Path) -> io::Result<Part> {
        Ok(Part {
            path: path.to_path_buf(),
            file: BufWriter::new(File::create(beside(path, ".part"))?),
        })
    }

    pub fn keep(mut self) -> io::Result<()> {
        self.file.flush()?;
        let prev = beside(&self.path, ".prev");
        if self.path.exists() {
            let _ = fs::remove_file(&prev);
            // Without links (some disks) the old one is lost, not the new.
            let _ = fs::hard_link(&self.path, &prev);
        }
        fs::rename(beside(&self.path, ".part"), &self.path)
    }
}

impl Write for Part {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.file.write(buf)
    }
    fn flush(&mut self) -> io::Result<()> {
        self.file.flush()
    }
}

/// Writes a whole file safely.
pub fn write(path: &Path, bytes: impl AsRef<[u8]>) -> io::Result<()> {
    let mut part = Part::new(path)?;
    part.write_all(bytes.as_ref())?;
    part.keep()
}

/// Refuses a result far smaller than the one it would replace (`old`, if
/// there is one): nearly always a run over part of a drive, or a broken
/// one. `TDASH_FORCE=1` takes it anyway.
pub fn shrunk(what: &str, new: usize, old: Option<usize>) -> io::Result<()> {
    let old = old.unwrap_or(0);
    let force = std::env::var_os("TDASH_FORCE").is_some_and(|v| v != "0");
    if force || new as f64 >= old as f64 * LEAST {
        return Ok(());
    }
    Err(Error::other(format!(
        "only {new} {what}, where there are {old} now: the old result is kept \
         (TDASH_FORCE=1 replaces it anyway)"
    )))
}

/// How many lines a file has, if it is there.
pub fn lines(path: &Path) -> Option<usize> {
    let bytes = fs::read(path).ok()?;
    Some(bytes.iter().filter(|&&b| b == b'\n').count())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_old_one_stays_until_the_new_one_is_whole() {
        let dir = std::env::temp_dir().join(format!("tdash-save-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("a.json");
        write(&path, "one").unwrap();
        let mut broken = Part::new(&path).unwrap();
        broken.write_all(b"tw").unwrap();
        drop(broken);
        assert_eq!(fs::read(&path).unwrap(), b"one");
        write(&path, "two").unwrap();
        assert_eq!(fs::read(&path).unwrap(), b"two");
        assert_eq!(fs::read(dir.join("a.json.prev")).unwrap(), b"one");
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn far_smaller_results_are_refused() {
        assert!(shrunk("boxes", 0, None).is_ok());
        assert!(shrunk("boxes", 60, Some(100)).is_ok());
        assert!(shrunk("boxes", 10, Some(100)).is_err());
    }
}
