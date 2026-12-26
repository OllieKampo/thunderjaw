use crate::FrameId;
use core::fmt;

pub type Result<T, E = Error> = core::result::Result<T, E>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// Two transforms were chained that do not meet at a shared frame.
    FramesDoNotChain { expected: FrameId, found: FrameId },
    UnknownFrame(FrameId),
    /// The frame already has a parent, or adding it would close a loop.
    FrameAlreadyPlaced(FrameId),
    /// Two different names hash to the same id.
    FrameNameClash(FrameId),
    NotPositiveDefinite,
    /// Arrays that must match in length do not, such as points and normals.
    LengthMismatch { expected: usize, found: usize },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::FramesDoNotChain { expected, found } => {
                write!(f, "expected a transform from frame {expected:?}, got one from {found:?}")
            }
            // ...one plain sentence per variant
            other => write!(f, "{other:?}"),
        }
    }
}

impl core::error::Error for Error {}
