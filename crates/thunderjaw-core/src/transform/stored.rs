//! Transforms and twists as they are read from a file or a message, and the
//! check that each goes through before anything can use it.

use super::OFF_LENGTH;
use crate::{Error, Float, Result, Rotation, Vector, Vector2, Vector3};
use nalgebra::Quaternion;
use serde::Deserialize;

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

/// Refuses NaN and infinity, and says where it was.
fn finite<T: Float, const N: usize>(
    part: &'static str,
    numbers: Vector<T, N>,
) -> Result<Vector<T, N>> {
    match numbers.iter().position(|value| !value.is_finite()) {
        None => Ok(numbers),
        Some(place) => Err(Error::NotFinite {
            part,
            place: place + 1,
            value: numbers[place].to_f64(),
        }),
    }
}

impl<T: Float> TryFrom<Transform2<T>> for super::Transform2<T> {
    type Error = Error;

    fn try_from(stored: Transform2<T>) -> Result<Self> {
        let angle = finite("angle", Vector::<T, 1>::new(stored.angle))?.x;
        let translation = finite("translation", stored.translation)?;
        Ok(Self::new(angle, translation.x, translation.y))
    }
}

impl<T: Float> TryFrom<Transform3<T>> for super::Transform3<T> {
    type Error = Error;

    fn try_from(stored: Transform3<T>) -> Result<Self> {
        let numbers = finite("rotation", stored.rotation)?;
        let translation = finite("translation", stored.translation)?;
        let length = numbers.norm();
        let off = (length - T::one()).abs();
        if off > T::lit(OFF_LENGTH) {
            let length = length.to_f64();
            return Err(Error::NotARotation { length });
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
    type Error = Error;

    fn try_from(stored: Twist2<T>) -> Result<Self> {
        Ok(Self {
            linear: finite("linear", stored.linear)?,
            angular: finite("angular", Vector::<T, 1>::new(stored.angular))?.x,
        })
    }
}

impl<T: Float> TryFrom<Twist3<T>> for super::Twist3<T> {
    type Error = Error;

    fn try_from(stored: Twist3<T>) -> Result<Self> {
        Ok(Self {
            linear: finite("linear", stored.linear)?,
            angular: finite("angular", stored.angular)?,
        })
    }
}
