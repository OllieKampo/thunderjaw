//! A reading of any sensor, for whoever has to hold those of several.

#[cfg(feature = "serde")]
use super::stored;
use super::{ImuSample, LaserScan, Odometry, PositionFix, cast_all};
use crate::error::finite;
use crate::{Float, Result};
use alloc::vec::Vec;

/// What a sensor can give: each kind of [`Reading`] by its own type, and a
/// [`Reading`] itself for a sensor that gives several kinds.
///
/// A sensor of your own gives one of these types too. What fits none of them
/// is a list of numbers, a `Vec<T>`.
// Closed to other crates, for a reading has nothing to lend that it does not
// hold. Such a type could only ever say that no reading is one of it.
pub trait Measurement<T: Float = f64>: Into<Reading<T>> + private::Sealed + 'static {
    /// This reading as the type that it was. None if it is of another kind.
    fn from_reading(reading: &Reading<T>) -> Option<&Self>;
}

mod private {
    pub trait Sealed {}
}

/// Gives each kind its place in [`Reading`], and the way there and back.
macro_rules! readings {
    ($(
        $(#[$about:meta])*
        $kind:ident($(#[$stored:meta])? $what:ty),
    )*) => {
        /// One reading of any sensor.
        ///
        /// A log, a message and a robot with several sensors hold readings of
        /// different types in one list. This is the type of such a list.
        ///
        /// ```
        /// use thunderjaw_core::{ImuSample, Measurement, Odometry, Reading, Vector3};
        ///
        /// let sample = ImuSample {
        ///     angular_velocity: Vector3::new(0.0, 0.0, 0.5),
        ///     acceleration: Vector3::new(0.0, 0.0, 9.81),
        /// };
        /// let heard: Vec<Reading> = vec![sample.into(), vec![3.5, 0.2].into()];
        ///
        /// // Each comes back as the type that it was, and as no other.
        /// assert_eq!(ImuSample::from_reading(&heard[0]), Some(&sample));
        /// assert_eq!(Odometry::from_reading(&heard[0]), None);
        /// assert_eq!(heard[1], Reading::Numbers(vec![3.5, 0.2]));
        /// ```
        ///
        /// Later releases add kinds. A `match` therefore needs an arm for the
        /// rest, which passes over a reading that it does not know.
        // A log and a message hold the place of a kind in this list and not
        // its name, so a new one goes at the end. `tests/data.rs` checks the
        // places.
        #[derive(Clone, Debug, PartialEq)]
        #[cfg_attr(
            feature = "serde",
            derive(serde::Serialize, serde::Deserialize),
            serde(bound = "", rename_all = "snake_case")
        )]
        #[non_exhaustive]
        pub enum Reading<T: Float = f64> {
            $($(#[$about])* $kind($(#[$stored])? $what),)*
        }

        $(
            impl<T: Float> From<$what> for Reading<T> {
                fn from(reading: $what) -> Self {
                    Self::$kind(reading)
                }
            }

            impl<T: Float> private::Sealed for $what {}

            impl<T: Float> Measurement<T> for $what {
                fn from_reading(reading: &Reading<T>) -> Option<&Self> {
                    match reading {
                        Reading::$kind(reading) => Some(reading),
                        _ => None,
                    }
                }
            }
        )*
    };
}

readings! {
    /// Of wheels or legs: how the robot moved.
    Odometry(Odometry<T>),
    /// Of an inertial measurement unit: how it turns and what pushes it.
    Imu(ImuSample<T>),
    /// Of a GPS receiver: where it is.
    Position(PositionFix<T>),
    /// Of a flat lidar: how far away things are all around.
    Scan(LaserScan<T>),
    /// Of a sensor that Thunderjaw does not know. What they mean is between
    /// the sensor and whoever reads it.
    Numbers(
        #[cfg_attr(feature = "serde", serde(deserialize_with = "stored::read_numbers"))] Vec<T>
    ),
}

impl<T: Float> private::Sealed for Reading<T> {}

impl<T: Float> Measurement<T> for Reading<T> {
    fn from_reading(reading: &Self) -> Option<&Self> {
        Some(reading)
    }
}

impl<T: Float> Reading<T> {
    /// The same reading in another number type.
    pub fn cast<U: Float>(&self) -> Reading<U> {
        match self {
            Self::Odometry(reading) => Reading::Odometry(reading.cast()),
            Self::Imu(reading) => Reading::Imu(reading.cast()),
            Self::Position(reading) => Reading::Position(reading.cast()),
            Self::Scan(reading) => Reading::Scan(reading.cast()),
            Self::Numbers(numbers) => Reading::Numbers(cast_all(numbers)),
        }
    }

    /// Refuses what the type inside refuses, and a list with a number that is
    /// not finite.
    pub fn validate(&self) -> Result<()> {
        match self {
            Self::Odometry(reading) => reading.validate(),
            Self::Imu(reading) => reading.validate(),
            Self::Position(reading) => reading.validate(),
            Self::Scan(reading) => reading.validate(),
            Self::Numbers(numbers) => finite("numbers", numbers),
        }
    }
}
