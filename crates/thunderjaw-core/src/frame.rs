//! Frames by name: which frame a value is given in, which two a transform
//! joins, and where every frame of a robot is.
//!
//! Plain transforms chain without a check, which suits the inside of an
//! algorithm. Where frames come together from different places, [`Framed`]
//! and `FrameTree` check that they fit.

#[cfg(all(feature = "alloc", feature = "serde"))]
mod stored;
#[cfg(feature = "alloc")]
mod tree;

#[cfg(feature = "alloc")]
pub use tree::FrameTree;

use crate::{Error, Float, Result, Time, Transform2, Transform3};
use core::ops::Mul;

/// A frame's name as a small number.
///
/// The number is a hash of the name. The same name therefore gives the same
/// frame in every program, log and message, with no list of names to share.
/// By the [conventions], a robot's own frame has its name, and a sensor's
/// both, as in `rover/lidar`.
///
/// ```
/// use thunderjaw_core::FrameId;
///
/// const LIDAR: FrameId = FrameId::named("rover/lidar");
/// assert_eq!(LIDAR, FrameId::named("rover/lidar"));
/// assert_eq!(FrameId::WORLD, FrameId::named("world"));
/// ```
///
/// Two names can have the same number. Among a hundred names that happens
/// once in about a million times, and a `FrameTree` refuses the second.
///
/// [conventions]: https://github.com/OllieKampo/thunderjaw/blob/main/docs/conventions.md
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct FrameId(u32);

impl FrameId {
    /// The fixed frame that everything is placed in, named `world`.
    pub const WORLD: Self = Self::named("world");

    /// The frame with this name.
    ///
    /// FNV-1a in 32 bits, by section 2 of RFC 9923, over the name in UTF-8.
    pub const fn named(name: &str) -> Self {
        // Table 2 of section 5, and then table 1.
        let mut hash: u32 = 0x811c_9dc5;
        let prime = 0x0100_0193;
        // A `const fn` cannot use a `for` loop.
        let (bytes, mut i) = (name.as_bytes(), 0);
        while i < bytes.len() {
            hash = (hash ^ bytes[i] as u32).wrapping_mul(prime);
            i += 1;
        }
        Self(hash)
    }

    /// The number itself, for a message or a random stream of its own.
    pub const fn as_u32(self) -> u32 {
        self.0
    }
}

/// A value with the instant it was measured and the frame it is given in.
///
/// ```
/// use thunderjaw_core::{Duration, FrameId, Point3, Stamped, Time};
///
/// let seen = Stamped {
///     time: Time::ZERO + Duration::from_millis(250),
///     frame: FrameId::named("rover/lidar"),
///     value: Point3::new(4.0, 0.0, 0.0),
/// };
/// // The same reading in f32, from the same frame and instant.
/// let single = seen.map(|point| point.cast::<f32>());
/// assert_eq!(single.time, seen.time);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Stamped<V> {
    /// When it was measured, which can be well before it arrives.
    pub time: Time,
    /// The frame that its numbers are given in.
    pub frame: FrameId,
    /// What was measured.
    pub value: V,
}

impl<V> Stamped<V> {
    /// The same stamp on what this makes of the value.
    pub fn map<U>(self, change: impl FnOnce(V) -> U) -> Stamped<U> {
        Stamped {
            time: self.time,
            frame: self.frame,
            value: change(self.value),
        }
    }
}

/// A [`Transform3`] or [`Transform2`] that knows which two frames it joins:
/// the pose of the child in the parent.
///
/// ```
/// use thunderjaw_core::{FrameId, Framed, Transform3};
///
/// let rover = FrameId::named("rover");
/// let world_to_rover = Framed {
///     parent: FrameId::WORLD,
///     child: rover,
///     transform: Transform3::from_translation(2.0, 0.0, 0.0),
/// };
/// let rover_to_lidar = Framed {
///     parent: rover,
///     child: FrameId::named("rover/lidar"),
///     transform: Transform3::from_translation(0.5, 0.0, 0.3),
/// };
/// let world_to_lidar = world_to_rover.then(rover_to_lidar)?;
/// assert_eq!(world_to_lidar.transform.translation.x, 2.5);
///
/// // The other way round they do not meet.
/// assert!(rover_to_lidar.then(world_to_rover).is_err());
/// # Ok::<(), thunderjaw_core::Error>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Framed<X> {
    /// The frame that the pose is given in.
    pub parent: FrameId,
    /// The frame whose pose it is.
    pub child: FrameId,
    /// The step from the parent to the child.
    pub transform: X,
}

impl<X> Framed<X> {
    /// Chains two transforms: `a_to_c = a_to_b.then(b_to_c)`.
    ///
    /// Refuses two that do not meet, where the child of this one is not the
    /// parent of the next.
    pub fn then(self, next: Self) -> Result<Self>
    where
        X: Mul<Output = X>,
    {
        if self.child != next.parent {
            return Err(Error::FramesDoNotChain {
                child: self.child,
                parent: next.parent,
            });
        }
        Ok(Self {
            parent: self.parent,
            child: next.child,
            transform: self.transform * next.transform,
        })
    }

    /// The same two frames on what this makes of the transform, such as the
    /// same one in `f32`.
    pub fn map<U>(self, change: impl FnOnce(X) -> U) -> Framed<U> {
        Framed {
            parent: self.parent,
            child: self.child,
            transform: change(self.transform),
        }
    }

    fn inverse_by(&self, inverse: impl FnOnce(&X) -> X) -> Self {
        Self {
            parent: self.child,
            child: self.parent,
            transform: inverse(&self.transform),
        }
    }
}

impl<T: Float> Framed<Transform3<T>> {
    /// The same step the other way: the pose of the parent in the child.
    pub fn inverse(&self) -> Self {
        self.inverse_by(Transform3::inverse)
    }
}

impl<T: Float> Framed<Transform2<T>> {
    /// The same step the other way: the pose of the parent in the child.
    pub fn inverse(&self) -> Self {
        self.inverse_by(Transform2::inverse)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Duration;

    #[test]
    fn a_name_has_the_same_number_everywhere() {
        // Worked out by a few lines of Python from the text of RFC 9923.
        for (name, number) in [
            ("", 0x811c_9dc5),
            ("a", 0xe40c_292c),
            ("foobar", 0xbf9c_f968),
            ("world", 0x37a3_e893),
            ("rover/lidar", 0xa65a_0a4e),
            ("Größe", 0x48b3_427a),
        ] {
            assert_eq!(FrameId::named(name).as_u32(), number, "of {name}");
        }
        const WORLD: FrameId = FrameId::named("world");
        assert_eq!(WORLD, FrameId::WORLD);
    }

    #[test]
    fn two_transforms_chain_where_they_meet() {
        fn check<X>(first: X, next: X, inverse: fn(&Framed<X>) -> Framed<X>)
        where
            X: Copy + PartialEq + core::fmt::Debug + Mul<Output = X>,
        {
            let [a, b, c] = ["a", "b", "c"].map(FrameId::named);
            let framed = |parent, child, transform| Framed {
                parent,
                child,
                transform,
            };
            let (a_to_b, b_to_c) = (framed(a, b, first), framed(b, c, next));
            assert_eq!(a_to_b.then(b_to_c), Ok(framed(a, c, first * next)));

            // The wrong way round, and with a step missing.
            let refused = |child, parent| Err(Error::FramesDoNotChain { child, parent });
            assert_eq!(b_to_c.then(a_to_b), refused(c, a));
            assert_eq!(a_to_b.then(a_to_b), refused(b, a));

            // The inverse goes back, so it meets where the step ended.
            let b_to_a = inverse(&a_to_b);
            assert_eq!((b_to_a.parent, b_to_a.child), (b, a));
            let around = a_to_b.then(b_to_a).unwrap();
            assert_eq!((around.parent, around.child), (a, a));
            assert_eq!(b_to_a.then(a_to_b).unwrap().child, b);
            assert_eq!(a_to_b.then(inverse(&b_to_c)), refused(b, c));
        }
        fn both<T: Float>() {
            let l = T::lit;
            let (first, next) = (
                Transform3::from_translation(l(1.0), l(2.0), l(3.0)),
                Transform3::from_translation(l(0.5), l(0.0), l(-1.0)),
            );
            check(first, next, Framed::<Transform3<T>>::inverse);
            let (first, next) = (
                Transform2::new(l(0.3), l(1.0), l(2.0)),
                Transform2::new(l(-1.0), l(0.5), l(0.0)),
            );
            check(first, next, Framed::<Transform2<T>>::inverse);
        }
        both::<f32>();
        both::<f64>();
    }

    #[test]
    fn an_inverse_undoes_the_step() {
        let there = Framed {
            parent: FrameId::WORLD,
            child: FrameId::named("rover"),
            transform: Transform2::new(0.7_f64, 3.0, -2.0),
        };
        let around = there.then(there.inverse()).unwrap().transform;
        assert!(around.angle.abs() < 1e-15 && around.translation.norm() < 1e-15);
        // It is the one of the transform, whichever kind that is.
        let there = there.map(|planar| planar.to_spatial(1.0));
        assert_eq!(there.inverse().transform, there.transform.inverse());
    }

    #[test]
    fn a_change_keeps_the_stamp_and_the_frames() {
        let (time, frame) = (Time::ZERO + Duration::from_millis(5), FrameId::named("a"));
        let stamped = Stamped {
            time,
            frame,
            value: 2.5_f64,
        };
        let value = 2.5_f32;
        let wanted = Stamped { time, frame, value };
        assert_eq!(stamped.map(|value| value as f32), wanted);

        let framed = Framed {
            parent: FrameId::WORLD,
            child: frame,
            transform: Transform3::from_translation(1.0, 2.0, 3.0),
        };
        let single = framed.map(|transform| transform.cast::<f32>());
        assert_eq!((single.parent, single.child), (FrameId::WORLD, frame));
        assert_eq!(single.transform.translation.y, 2.0_f32);
    }
}
