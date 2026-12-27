//! What can go wrong in this crate, in one type.

use crate::transform::OFF_LENGTH;
use crate::{Float, FrameId};
use core::fmt;

/// What a function of this crate gives when it can fail.
pub type Result<T, E = Error> = core::result::Result<T, E>;

/// Why something was refused. As text, each says what was received and what
/// is valid.
///
/// ```
/// use thunderjaw_core::Error;
///
/// let error = Error::NotARotation { length: 1.5 };
/// assert_eq!(
///     error.to_string(),
///     "a rotation is a quaternion (x, y, z, w) whose length is within 0.02 of 1, \
///      and this one's is 1.5"
/// );
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum Error {
    /// A number is NaN or infinite where only a finite one makes sense.
    NotFinite {
        /// What it is part of, such as `translation`.
        part: &'static str,
        /// Which number of that part it is, from 1 on.
        place: usize,
        /// What it is.
        value: f64,
    },
    /// Four numbers are too far from a length of 1 to be a rotation.
    NotARotation {
        /// How long they are.
        length: f64,
    },
    /// A matrix is not symmetric, or gives some direction a negative variance.
    NotACovariance {
        /// The row of a number that shows it, from 1 on.
        row: usize,
        /// The column of that number, from 1 on.
        column: usize,
        /// What that number is.
        value: f64,
    },
    /// A number of seconds is not finite, or more than 292 years either way.
    NotATime {
        /// What it is.
        seconds: f64,
    },
    /// Two transforms were chained that do not meet at one frame.
    FramesDoNotChain {
        /// Where the first one ends.
        child: FrameId,
        /// Where the next one starts.
        parent: FrameId,
    },
    /// A frame is not in the tree.
    UnknownFrame {
        /// The one that was asked for.
        frame: FrameId,
    },
    /// A frame was added that is in the tree already.
    FrameAlreadyPlaced {
        /// The one that was added.
        frame: FrameId,
    },
    /// A frame was added whose name has the same number as another name.
    FrameNameClash {
        /// The number that both have.
        frame: FrameId,
    },
    /// The world was moved, which every other frame is placed in.
    WorldIsFixed,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotFinite { part, place, value } => {
                write!(
                    f,
                    "number {place} of `{part}` is {value}, and must be finite"
                )
            }
            Self::NotARotation { length } => write!(
                f,
                "a rotation is a quaternion (x, y, z, w) whose length is within {OFF_LENGTH} \
                 of 1, and this one's is {length}"
            ),
            Self::NotACovariance { row, column, value } => write!(
                f,
                "a covariance is symmetric and has no negative variance in any direction, which \
                 {value} at row {row}, column {column} breaks"
            ),
            Self::NotATime { seconds } => write!(
                f,
                "a time is a finite number of seconds, at most 9223372036.854776 either way, \
                 and this one is {seconds}"
            ),
            Self::FramesDoNotChain { child, parent } => write!(
                f,
                "two transforms chain where the child of the first is the parent of the next, \
                 and these are frames {} and {}",
                child.as_u32(),
                parent.as_u32()
            ),
            Self::UnknownFrame { frame } => write!(
                f,
                "a frame is added to the tree before it is used, and none there has the number \
                 {}, which `FrameId::named` gives for its name",
                frame.as_u32()
            ),
            Self::FrameAlreadyPlaced { frame } => write!(
                f,
                "a frame is added to the tree once and then moved with `set`, and frame {} is \
                 there already",
                frame.as_u32()
            ),
            Self::FrameNameClash { frame } => write!(
                f,
                "every frame's name needs a number of its own, and this one and another in the \
                 tree both have {}, so one needs another name",
                frame.as_u32()
            ),
            Self::WorldIsFixed => write!(
                f,
                "the world is what every other frame is placed in, so only the others can move"
            ),
        }
    }
}

impl core::error::Error for Error {}

/// Refuses NaN and infinity, and says where it was.
pub(crate) fn finite<T: Float>(part: &'static str, numbers: &[T]) -> Result<()> {
    match numbers.iter().position(|value| !value.is_finite()) {
        None => Ok(()),
        Some(place) => Err(Error::NotFinite {
            part,
            place: place + 1,
            value: numbers[place].to_f64(),
        }),
    }
}
