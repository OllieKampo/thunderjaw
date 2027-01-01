//! What a run's log is written to.

use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard};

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
        let about = |error: io::Error, path: &Path| {
            io::Error::new(error.kind(), format!("{}: {error}", path.display()))
        };
        fs::create_dir_all(folder).map_err(|error| about(error, folder))?;
        let mut number = 1;
        let (path, mut file) = loop {
            let path = folder.join(format!("{name}-{number}.tjlog"));
            match File::create_new(&path) {
                Ok(file) => break (path, file),
                Err(error) if error.kind() == io::ErrorKind::AlreadyExists => number += 1,
                Err(error) => return Err(about(error, &path)),
            }
        };
        file.write_all(&inner.bytes)
            .map_err(|error| about(error, &path))?;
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
