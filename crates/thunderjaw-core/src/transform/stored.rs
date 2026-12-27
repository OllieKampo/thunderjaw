//! Transforms and twists as they are read from a file or a message, and the
//! check that each goes through before anything can use it.

use crate::{Float, Rotation, Vector, Vector2, Vector3};
use core::fmt;
use nalgebra::Quaternion;
use serde::Deserialize;

/// How far from 1 the length of a stored rotation may be. Numbers written by
/// hand to two digits are within it, and those of another thing are not.
const OFF_LENGTH: f64 = 0.02;

#[derive(Deserialize)]
#[serde(bound = "")]
pub struct Transform2<T: Float> {
    angle: T,
    translation: Vector2<T>,
}

#[derive(Deserialize)]
#[serde(bound = "")]
pub struct Transform3<T: Float> {
    /// The quaternion as x, y, z and w.
    rotation: Vector<T, 4>,
    translation: Vector3<T>,
}

#[derive(Deserialize)]
#[serde(bound = "")]
pub struct Twist2<T: Float> {
    linear: Vector2<T>,
    angular: T,
}

#[derive(Deserialize)]
#[serde(bound = "")]
pub struct Twist3<T: Float> {
    linear: Vector3<T>,
    angular: Vector3<T>,
}

/// Why a stored transform or twist was refused.
pub enum Refused {
    NotFinite {
        part: &'static str,
        place: usize,
        value: f64,
    },
    NoRotation {
        length: f64,
    },
}

impl fmt::Display for Refused {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotFinite { part, place, value } => {
                write!(
                    f,
                    "number {place} of `{part}` is {value}, and must be finite"
                )
            }
            Self::NoRotation { length } => write!(
                f,
                "`rotation` is a quaternion (x, y, z, w) of length {length}, \
                 and the length must be within {OFF_LENGTH} of 1"
            ),
        }
    }
}

/// Refuses NaN and infinity, and says where it was.
fn finite<T: Float, const N: usize>(
    part: &'static str,
    numbers: Vector<T, N>,
) -> Result<Vector<T, N>, Refused> {
    match numbers.iter().position(|value| !value.is_finite()) {
        None => Ok(numbers),
        Some(place) => Err(Refused::NotFinite {
            part,
            place: place + 1,
            value: numbers[place].to_f64(),
        }),
    }
}

impl<T: Float> TryFrom<Transform2<T>> for super::Transform2<T> {
    type Error = Refused;

    fn try_from(stored: Transform2<T>) -> Result<Self, Refused> {
        let angle = finite("angle", Vector::<T, 1>::new(stored.angle))?.x;
        let translation = finite("translation", stored.translation)?;
        Ok(Self::new(angle, translation.x, translation.y))
    }
}

impl<T: Float> TryFrom<Transform3<T>> for super::Transform3<T> {
    type Error = Refused;

    fn try_from(stored: Transform3<T>) -> Result<Self, Refused> {
        let numbers = finite("rotation", stored.rotation)?;
        let translation = finite("translation", stored.translation)?;
        let length = numbers.norm();
        let off = (length - T::one()).abs();
        if off > T::lit(OFF_LENGTH) {
            let length = length.to_f64();
            return Err(Refused::NoRotation { length });
        }
        // What `Transform3` made is this close, and comes back to the last
        // bit. Bringing it to a length of 1 once more could change that bit.
        let rotation = if off <= T::lit(4.0) * T::default_epsilon() {
            Rotation::new_unchecked(Quaternion::from(numbers))
        } else {
            Rotation::new_normalize(Quaternion::from(numbers))
        };
        Ok(Self::new(rotation, translation))
    }
}

impl<T: Float> TryFrom<Twist2<T>> for super::Twist2<T> {
    type Error = Refused;

    fn try_from(stored: Twist2<T>) -> Result<Self, Refused> {
        Ok(Self {
            linear: finite("linear", stored.linear)?,
            angular: finite("angular", Vector::<T, 1>::new(stored.angular))?.x,
        })
    }
}

impl<T: Float> TryFrom<Twist3<T>> for super::Twist3<T> {
    type Error = Refused;

    fn try_from(stored: Twist3<T>) -> Result<Self, Refused> {
        Ok(Self {
            linear: finite("linear", stored.linear)?,
            angular: finite("angular", stored.angular)?,
        })
    }
}
