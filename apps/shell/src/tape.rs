//! What a run's log is written to.

use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard};

use crate::library::RECORDING;

/// Takes a log into memory from its first byte, and from
/// [`keep`](Self::keep) on into a file as well.
///
/// A log has to begin before the first step, and a person often knows only
/// later that a run is worth keeping. So every run has one of these, and a
/// recording always has all of its run. Copies are of the same tape: the run
/// writes to one, and whoever shows it asks another.
#[derive(Clone, Debug, Default)]
pub struct Tape(Arc<Mutex<Inner>>);

#[derive(Debug, Default)]
struct Inner {
    bytes: Vec<u8>,
    kept_in: Option<PathBuf>,
    /// The same file, until the log is whole or cannot be written.
    file: Option<File>,
    is_whole: bool,
    problem: Option<String>,
}

impl Tape {
    /// Writes what there is to a new file in this folder, and then all that
    /// is still to come. Gives the file's path. Asked once more, it gives the
    /// same one.
    ///
    /// The file has this name and the first number that is free, such as
    /// `route-1.tjlog`, so it is never written over another.
    pub fn keep(&self, folder: &Path, name: &str) -> io::Result<PathBuf> {
        let mut inner = self.lock();
        if let Some(path) = &inner.kept_in {
            return Ok(path.clone());
        }
        let (path, file) = new_file(folder, name, |file| file.write_all(&inner.bytes))?;
        inner.file = (!inner.is_whole).then_some(file);
        inner.kept_in = Some(path.clone());
        Ok(path)
    }

    /// The log is whole, so its file can be closed.
    pub fn close(&self) {
        let mut inner = self.lock();
        inner.is_whole = true;
        inner.file = None;
    }

    /// The log so far.
    pub fn bytes(&self) -> Vec<u8> {
        self.lock().bytes.clone()
    }

    /// The file that it is kept in, if it is.
    pub fn kept_in(&self) -> Option<PathBuf> {
        self.lock().kept_in.clone()
    }

    /// Why the file does not have all of the log. Memory still does.
    pub fn problem(&self) -> Option<String> {
        self.lock().problem.clone()
    }

    fn lock(&self) -> MutexGuard<'_, Inner> {
        self.0.lock().expect("nothing in here panics")
    }
}

/// Makes the file of this name with the first number that is free, and begins
/// it. If that fails, nothing of it stays. What goes wrong is told with the
/// path.
fn new_file(
    folder: &Path,
    name: &str,
    begin: impl FnOnce(&mut File) -> io::Result<()>,
) -> io::Result<(PathBuf, File)> {
    let about = |error: io::Error, path: &Path| {
        io::Error::new(error.kind(), format!("{}: {error}", path.display()))
    };
    fs::create_dir_all(folder).map_err(|error| about(error, folder))?;
    let mut number = 1;
    let (path, mut file) = loop {
        let path = folder.join(format!("{name}-{number}.{RECORDING}"));
        match File::create_new(&path) {
            Ok(file) => break (path, file),
            Err(error) if error.kind() == io::ErrorKind::AlreadyExists => number += 1,
            Err(error) => return Err(about(error, &path)),
        }
    };
    if let Err(error) = begin(&mut file) {
        // Windows removes no file that is open. If it cannot be removed, the
        // first error is still the one to tell.
        drop(file);
        _ = fs::remove_file(&path);
        return Err(about(error, &path));
    }
    Ok((path, file))
}

/// A file that cannot be written is no reason to stop the run, so this never
/// fails. [`Tape::problem`] says what happened.
impl Write for Tape {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        let mut inner = self.lock();
        inner.bytes.extend_from_slice(bytes);
        if let Some(file) = &mut inner.file
            && let Err(error) = file.write_all(bytes)
        {
            inner.file = None;
            inner.problem = Some(format!("the recording was cut off: {error}"));
        }
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn folder(name: &str) -> PathBuf {
        // Cargo gives a folder only to the tests outside `src`.
        let folder = std::env::temp_dir().join(format!("thunderjaw-{name}-{}", std::process::id()));
        _ = fs::remove_dir_all(&folder);
        folder
    }

    #[test]
    fn a_recording_that_cannot_be_begun_leaves_no_file() {
        let folder = folder("begun");
        let full = |file: &mut File| {
            file.write_all(b"the first half")?;
            Err(io::Error::other("the disk is full"))
        };
        for _ in 0..2 {
            let error = new_file(&folder, "route", full).unwrap_err().to_string();
            let path = folder.join("route-1.tjlog").display().to_string();
            assert_eq!(error, format!("{path}: the disk is full"));
            assert_eq!(fs::read_dir(&folder).unwrap().count(), 0);
        }
        fs::remove_dir_all(folder).unwrap();
    }

    #[test]
    fn a_file_that_takes_no_more_is_told_of_and_memory_has_it_all() {
        let folder = folder("no-more");
        let mut tape = Tape::default();
        tape.write_all(b"one ").unwrap();
        let path = tape.keep(&folder, "route").unwrap();
        assert_eq!(tape.problem(), None);
        // One that is open only to be read refuses what is written to it.
        tape.lock().file = Some(File::open(&path).unwrap());
        for part in [b"two ", b"four"] {
            tape.write_all(part).unwrap();
            let problem = tape.problem().unwrap();
            assert!(
                problem.starts_with("the recording was cut off: "),
                "{problem}"
            );
        }
        assert_eq!(tape.bytes(), b"one two four");
        assert_eq!(fs::read(&path).unwrap(), b"one ");
        fs::remove_dir_all(folder).unwrap();
    }
}
