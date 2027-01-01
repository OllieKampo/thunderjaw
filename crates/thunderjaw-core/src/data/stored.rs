//! The shared data as it is read from a file or a message, before anything
//! can use it.

#[cfg(feature = "alloc")]
use super::CameraIntrinsics as Camera;
#[cfg(feature = "alloc")]
use crate::error::finite;
use crate::{Duration, Error, Float, Matrix, Point3, Result, TrackId, Transform3, Twist3, Vector3};
#[cfg(feature = "alloc")]
use alloc::vec::Vec;
#[cfg(feature = "alloc")]
use core::{fmt, marker::PhantomData};
use serde::Deserialize;
#[cfg(feature = "alloc")]
use serde::{Deserializer, Serialize, Serializer, de, de::Unexpected, de::Visitor};

/// Gives each type a twin that is read in its place. What was read becomes
/// the type only if `validate` finds nothing wrong with it. The compiler
/// refuses a twin whose fields are not those of the type.
macro_rules! checked_when_read {
    ($(
        $(#[$rule:meta])*
        $name:ident { $($(#[$field_rule:meta])* $field:ident: $kind:ty,)* }
    )*) => {$(
        #[derive(Deserialize)]
        #[serde(bound = "")]
        $(#[$rule])*
        pub struct $name<T: Float> { $($(#[$field_rule])* $field: $kind,)* }

        impl<T: Float> TryFrom<$name<T>> for super::$name<T> {
            type Error = Error;

            fn try_from(stored: $name<T>) -> Result<Self> {
                let read = Self { $($field: stored.$field,)* };
                read.validate()?;
                Ok(read)
            }
        }
    )*};
}

// Where something may be left out, a name that is not known is refused. A
// misspelt one would otherwise count as left out.
checked_when_read! {
    Odometry {
        pose: Transform3<T>,
        twist: Twist3<T>,
        twist_covariance: Matrix<T, 6, 6>,
    }

    #[serde(deny_unknown_fields)]
    VelocityCommand {
        #[serde(default)]
        forward: T,
        #[serde(default)]
        sideways: T,
        #[serde(default)]
        up: T,
        #[serde(default)]
        turn: T,
    }

    ImuSample {
        angular_velocity: Vector3<T>,
        acceleration: Vector3<T>,
    }

    ImuNoise {
        density: T,
        bias_walk: T,
        start_bias: T,
    }

    PositionFix {
        position: Point3<T>,
        covariance: Matrix<T, 3, 3>,
    }

    Detection {
        position: Point3<T>,
        covariance: Matrix<T, 3, 3>,
    }

    CameraIntrinsics {
        width: u32,
        height: u32,
        focal: [T; 2],
        centre: [T; 2],
    }

    TrackedObject {
        id: TrackId,
        position: Point3<T>,
        velocity: Vector3<T>,
        covariance: Matrix<T, 6, 6>,
    }
}

#[cfg(feature = "alloc")]
checked_when_read! {
    #[serde(deny_unknown_fields)]
    Path {
        poses: Vec<Transform3<T>>,
        speeds: Option<Vec<T>>,
    }

    #[serde(deny_unknown_fields)]
    LaserScan {
        start_angle: T,
        angle_step: T,
        min_range: T,
        max_range: T,
        #[serde(deserialize_with = "read_ranges")]
        ranges: Vec<T>,
        // Taken all at once, unless it says otherwise.
        #[serde(default = "no_time")]
        sweep: Duration,
    }

    DepthImage {
        camera: Camera<T>,
        #[serde(deserialize_with = "read_ranges")]
        depths: Vec<T>,
    }

    #[serde(deny_unknown_fields)]
    PointCloud {
        points: Vec<Point3<T>>,
        normals: Option<Vec<Vector3<T>>>,
        intensity: Option<Vec<T>>,
        ages: Option<Vec<T>>,
        #[serde(default)]
        seen_from: Point3<T>,
    }

    #[serde(deny_unknown_fields)]
    JointState {
        positions: Vec<T>,
        #[serde(default)]
        velocities: Vec<T>,
        #[serde(default)]
        efforts: Vec<T>,
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ClockCommand {
    Pause,
    Resume,
    Advance(Duration),
    Speed(f64),
}

impl TryFrom<ClockCommand> for super::ClockCommand {
    type Error = Error;

    fn try_from(stored: ClockCommand) -> Result<Self> {
        let read = match stored {
            ClockCommand::Pause => Self::Pause,
            ClockCommand::Resume => Self::Resume,
            ClockCommand::Advance(by) => Self::Advance(by),
            ClockCommand::Speed(speed) => Self::Speed(speed),
        };
        read.validate()?;
        Ok(read)
    }
}

#[cfg(feature = "alloc")]
#[derive(Deserialize)]
#[serde(bound = "", rename_all = "snake_case", deny_unknown_fields)]
pub enum JointCommand<T: Float> {
    Torques(Vec<T>),
    Targets {
        positions: Vec<T>,
        feed_forward: Option<Vec<T>>,
    },
}

#[cfg(feature = "alloc")]
impl<T: Float> TryFrom<JointCommand<T>> for super::JointCommand<T> {
    type Error = Error;

    fn try_from(stored: JointCommand<T>) -> Result<Self> {
        let read = match stored {
            JointCommand::Torques(torques) => Self::Torques(torques),
            JointCommand::Targets {
                positions,
                feed_forward,
            } => Self::Targets {
                positions,
                feed_forward,
            },
        };
        read.validate()?;
        Ok(read)
    }
}

/// Reads the numbers of a sensor that is not known, which are finite.
#[cfg(feature = "alloc")]
pub fn read_numbers<'de, T: Float, D: Deserializer<'de>>(
    deserializer: D,
) -> Result<Vec<T>, D::Error> {
    let numbers = Vec::deserialize(deserializer)?;
    finite("numbers", &numbers).map_err(de::Error::custom)?;
    Ok(numbers)
}

#[cfg(feature = "alloc")]
fn no_time() -> Duration {
    Duration::ZERO
}

/// The three values of a range that are no distance, as Protocol Buffers
/// spell them in JSON, which has no number for them. Python's `float` and
/// JavaScript's `Number` take these spellings as well.
#[cfg(feature = "alloc")]
const NOTHING_HIT: &str = "Infinity";
#[cfg(feature = "alloc")]
const TOO_NEAR: &str = "-Infinity";
#[cfg(feature = "alloc")]
const LOST: &str = "NaN";

/// Writes ranges. In a format that people can read, a range that is no
/// distance is a text. `serde_json` would make all three `null`, without an
/// error, and could not read them back.
#[cfg(feature = "alloc")]
pub fn write_ranges<T: Float, S: Serializer>(
    ranges: &[T],
    serializer: S,
) -> Result<S::Ok, S::Error> {
    struct Range<T>(T);

    impl<T: Float> Serialize for Range<T> {
        fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
            if self.0.is_finite() {
                self.0.serialize(serializer)
            } else if self.0 > T::zero() {
                serializer.serialize_str(NOTHING_HIT)
            } else if self.0 < T::zero() {
                serializer.serialize_str(TOO_NEAR)
            } else {
                serializer.serialize_str(LOST)
            }
        }
    }

    if serializer.is_human_readable() {
        serializer.collect_seq(ranges.iter().copied().map(Range))
    } else {
        ranges.serialize(serializer)
    }
}

/// Reads what [`write_ranges`] writes, and also a format's own infinity and
/// NaN, which TOML has.
#[cfg(feature = "alloc")]
fn read_ranges<'de, T: Float, D: Deserializer<'de>>(deserializer: D) -> Result<Vec<T>, D::Error> {
    struct Range<T>(T);
    struct Reader<T>(PhantomData<T>);

    impl<T: Float> Visitor<'_> for Reader<T> {
        type Value = Range<T>;

        fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            write!(
                f,
                "a number, \"{NOTHING_HIT}\", \"{TOO_NEAR}\" or \"{LOST}\""
            )
        }

        fn visit_f64<E>(self, range: f64) -> Result<Range<T>, E> {
            Ok(Range(T::lit(range)))
        }

        fn visit_i64<E>(self, range: i64) -> Result<Range<T>, E> {
            Ok(Range(T::lit(range as f64)))
        }

        fn visit_u64<E>(self, range: u64) -> Result<Range<T>, E> {
            Ok(Range(T::lit(range as f64)))
        }

        fn visit_str<E: de::Error>(self, text: &str) -> Result<Range<T>, E> {
            match text {
                NOTHING_HIT => Ok(Range(T::INFINITY)),
                TOO_NEAR => Ok(Range(-T::INFINITY)),
                LOST => Ok(Range(T::lit(f64::NAN))),
                other => Err(E::invalid_value(Unexpected::Str(other), &self)),
            }
        }
    }

    impl<'de, T: Float> Deserialize<'de> for Range<T> {
        fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
            deserializer.deserialize_any(Reader(PhantomData))
        }
    }

    if deserializer.is_human_readable() {
        let ranges = Vec::<Range<T>>::deserialize(deserializer)?;
        Ok(ranges.into_iter().map(|Range(range)| range).collect())
    } else {
        Vec::deserialize(deserializer)
    }
}
