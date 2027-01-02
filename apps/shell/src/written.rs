//! Where the log of a run is.

use std::fs::File;
use std::io::{Cursor, Read, Seek};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use crate::library::stem;
use thunderjaw_sim::{Error, Replay, Result};

/// What a log is read from.
pub(crate) trait Bytes: Read + Seek + Send {}

impl<B: Read + Seek + Send> Bytes for B {}

pub(crate) type Log = Replay<Box<dyn Bytes>>;

/// Where a log is, to open it as often as it is needed.
#[derive(Clone, Debug)]
pub(crate) enum Origin {
    File(PathBuf),
    Memory(Arc<[u8]>),
}

impl Origin {
    pub(crate) fn open(&self) -> Result<Log> {
        Replay::open(match self {
            Self::File(path) => Box::new(File::open(path).map_err(Error::outside)?),
            Self::Memory(bytes) => Box::new(Cursor::new(bytes.clone())),
        })
    }

    pub(crate) fn file(&self) -> Option<&Path> {
        match self {
            Self::File(path) => Some(path),
            Self::Memory(_) => None,
        }
    }
}

/// A run that was written down and can be [played back](crate::Past). It comes
/// from a [file](crate::Library::written), or from a run that somebody
/// [watches](crate::Live::written).
#[derive(Clone, Debug)]
pub struct Written {
    pub(crate) name: String,
    pub(crate) origin: Origin,
    /// Whether the log is still written, so that its end is not missing.
    pub(crate) goes_on: bool,
    /// Whether it is the run that somebody is watching, who then stays at the
    /// moment where it is.
    pub(crate) is_watched: bool,
}

impl Written {
    /// The run in this file. `open` is the recording that is still written, if
    /// there is one.
    pub fn in_file(path: &Path, open: Option<&Path>) -> Self {
        Self {
            name: stem(path),
            origin: Origin::File(path.to_owned()),
            goes_on: open == Some(path),
            is_watched: false,
        }
    }
}
