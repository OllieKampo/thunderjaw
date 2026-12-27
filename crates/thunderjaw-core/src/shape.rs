//! Simple shapes, for the walls and boxes of a world and the parts of a
//! robot.

use crate::data::cast;
use crate::error::{finite, possible};
use crate::{Float, Result, Rotation, Transform3, Vector3};

/// A simple shape. Its own origin is its middle, and it stands upright along
/// z.
///
/// Sizes are from side to side, in metres. MuJoCo's model files hold half of
/// that for a box and for the height of a cylinder. For a capsule they hold
/// half of its straight part, without the round ends. A radius is the same.
///
/// It can be matched without a last arm for the rest, so that code which
/// does not know a new shape does not compile, and cannot pass over it.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", rename_all = "snake_case", try_from = "stored::Shape<T>")
)]
pub enum Shape<T: Float = f64> {
    /// A box, with its sides along the axes.
    Box {
        /// How long it is along x, y and z.
        size: Vector3<T>,
    },
    /// A ball.
    Sphere {
        /// From the middle to the surface.
        radius: T,
    },
    /// A round post with flat ends.
    Cylinder {
        /// From the axis to the side.
        radius: T,
        /// From end to end.
        height: T,
    },
    /// A round post whose ends are half balls.
    Capsule {
        /// Of the post, and of its ends.
        radius: T,
        /// From tip to tip, both round ends included. It is twice the radius
        /// or more.
        height: T,
    },
}

/// A shape and where it is: in the world for a wall, and in the robot's body
/// frame for a part of a robot.
///
/// ```
/// use thunderjaw_core::{Shape, Solid, Transform3, Vector3};
///
/// // A wall 4 m long, 20 cm thick and 1 m high, which stands on the floor.
/// let wall = Solid::block([4.0, 0.2, 1.0], 2.0, 1.5, 0.0);
/// assert_eq!(wall.at.translation, Vector3::new(2.0, 1.5, 0.5));
///
/// // A robot's round body, 10 cm above the floor.
/// let shape = Shape::Cylinder { radius: 0.25, height: 0.3 };
/// let body = Solid { shape, at: Transform3::from_translation(0.0, 0.0, 0.25) };
/// let lowest = body.at.translation.z - body.extent(&Vector3::z());
/// assert!((lowest - 0.1_f64).abs() < 1e-12);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", deny_unknown_fields)
)]
pub struct Solid<T: Float = f64> {
    /// What it is.
    pub shape: Shape<T>,
    /// Where its middle is and which way it is turned, in the frame that it
    /// belongs to.
    pub at: Transform3<T>,
}

impl<T: Float> Shape<T> {
    /// The same shape in another number type.
    pub fn cast<U: Float>(&self) -> Shape<U> {
        match *self {
            Self::Box { size } => Shape::Box {
                size: size.map(cast),
            },
            Self::Sphere { radius } => Shape::Sphere {
                radius: cast(radius),
            },
            Self::Cylinder { radius, height } => Shape::Cylinder {
                radius: cast(radius),
                height: cast(height),
            },
            Self::Capsule { radius, height } => Shape::Capsule {
                radius: cast(radius),
                height: cast(height),
            },
        }
    }

    /// Refuses a size that is not finite or not above zero, and a capsule
    /// that is lower than its two round ends.
    pub fn validate(&self) -> Result<()> {
        let above_zero = |part, sizes: &[T]| {
            finite(part, sizes)?;
            possible(part, sizes, |size| size > T::zero(), "above zero")
        };
        match *self {
            Self::Box { size } => above_zero("size", size.as_slice()),
            Self::Sphere { radius } => above_zero("radius", &[radius]),
            Self::Cylinder { radius, height } => {
                above_zero("radius", &[radius])?;
                above_zero("height", &[height])
            }
            Self::Capsule { radius, height } => {
                above_zero("radius", &[radius])?;
                finite("height", &[height])?;
                let fits = |height| height >= radius + radius;
                possible("height", &[height], fits, "twice the radius or more")
            }
        }
    }
}

impl<T: Float> Solid<T> {
    /// A wall or a crate that stands on the floor, at z = 0. Its middle is
    /// over this place, and it is turned about z by the yaw, in radians.
    pub fn block(size: [T; 3], x: T, y: T, yaw: T) -> Self {
        let turn = Rotation::from_euler_angles(T::zero(), T::zero(), yaw);
        let middle = Vector3::new(x, y, size[2] * T::lit(0.5));
        Self {
            shape: Shape::Box { size: size.into() },
            at: Transform3::new(turn, middle),
        }
    }

    /// How far it reaches from its middle along a direction of length 1.
    ///
    /// All the shapes are as long one way as the other, so it reaches as far
    /// the opposite way.
    pub fn extent(&self, along: &Vector3<T>) -> T {
        let own = self.at.rotation.inverse_transform_vector(along);
        let half = T::lit(0.5);
        match self.shape {
            Shape::Box { size } => own.abs().dot(&size) * half,
            Shape::Sphere { radius } => radius,
            Shape::Cylinder { radius, height } => {
                own.z.abs() * height * half + own.xy().norm() * radius
            }
            Shape::Capsule { radius, height } => own.z.abs() * (height * half - radius) + radius,
        }
    }

    /// A solid given in the child frame, as the parent frame has it: a part
    /// of a robot in the world, say.
    pub fn to_parent(&self, parent_to_child: &Transform3<T>) -> Self {
        Self {
            shape: self.shape,
            at: *parent_to_child * self.at,
        }
    }

    /// The same solid in another number type.
    pub fn cast<U: Float>(&self) -> Solid<U> {
        Solid {
            shape: self.shape.cast(),
            at: self.at.cast(),
        }
    }

    /// Refuses a shape that makes no sense, and a place that is not finite.
    pub fn validate(&self) -> Result<()> {
        self.shape.validate()?;
        self.at.check_finite()
    }
}

/// A shape as it is read, before anything can use it.
#[cfg(feature = "serde")]
mod stored {
    use crate::{Error, Float, Result, Vector3};

    #[derive(serde::Deserialize)]
    #[serde(bound = "", rename_all = "snake_case", deny_unknown_fields)]
    pub enum Shape<T: Float> {
        Box { size: Vector3<T> },
        Sphere { radius: T },
        Cylinder { radius: T, height: T },
        Capsule { radius: T, height: T },
    }

    impl<T: Float> TryFrom<Shape<T>> for super::Shape<T> {
        type Error = Error;

        fn try_from(stored: Shape<T>) -> Result<Self> {
            let read = match stored {
                Shape::Box { size } => Self::Box { size },
                Shape::Sphere { radius } => Self::Sphere { radius },
                Shape::Cylinder { radius, height } => Self::Cylinder { radius, height },
                Shape::Capsule { radius, height } => Self::Capsule { radius, height },
            };
            read.validate()?;
            Ok(read)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Error, Point3, Rng, Vector2};
    use core::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_4, TAU};

    /// One shape of each kind.
    fn shapes<T: Float>() -> [Shape<T>; 4] {
        let l = T::lit;
        let (radius, height) = (l(0.3), l(1.7));
        [
            Shape::Box {
                size: Vector3::new(l(0.4), l(1.0), l(2.5)),
            },
            Shape::Sphere { radius },
            Shape::Cylinder { radius, height },
            Shape::Capsule { radius, height },
        ]
    }

    /// Points on the surface of a shape, those furthest out among them,
    /// written down without the code under test.
    fn surface<T: Float>(shape: Shape<T>) -> impl Iterator<Item = Point3<T>> {
        let l = T::lit;
        // Around z, and from the top down to the middle and on to the bottom.
        // Each half has the ring in the middle, for a capsule has it twice.
        let ways = (0..40).flat_map(|i| (0..12).map(move |k| (i, k)));
        ways.map(move |(i, k)| {
            let (sin, cos) = l(TAU * f64::from(i) / 40.0).sin_cos();
            let upper = k < 6;
            let down = if upper { k } else { k - 1 };
            let (out, up) = l(TAU * f64::from(down) / 20.0).sin_cos();
            let way = Vector3::new(out * cos, out * sin, up);
            let end = l(if upper { 0.5 } else { -0.5 });
            let point = match shape {
                Shape::Box { size } => {
                    let side = |axis: usize| l(if i >> axis & 1 == 0 { 0.5 } else { -0.5 });
                    size.map_with_location(|axis, _, size| size * side(axis))
                }
                Shape::Sphere { radius } => way * radius,
                Shape::Cylinder { radius, height } => {
                    Vector3::new(radius * cos, radius * sin, height * end)
                }
                Shape::Capsule { radius, height } => {
                    way * radius + Vector3::z() * ((height - radius - radius) * end)
                }
            };
            point.into()
        })
    }

    #[test]
    fn a_solid_reaches_as_far_as_its_furthest_point() {
        fn check<T: Float>() {
            let l = T::lit;
            let mut rng = Rng::new(1);
            let mut any =
                |deviation: f64| Vector3::from_fn(|_, _| rng.gaussian(T::zero(), l(deviation)));
            for shape in shapes::<T>() {
                for _ in 0..100 {
                    let turn = Rotation::from_scaled_axis(any(2.0));
                    let at = Transform3::new(turn, any(5.0));
                    let solid = Solid { shape, at };
                    let along = any(1.0).normalize();
                    let reach =
                        |point| (at.to_parent(point) - Point3::from(at.translation)).dot(&along);
                    let furthest = surface(shape).map(reach).fold(T::zero(), T::larger);
                    let off = (solid.extent(&along) - furthest).to_f64();
                    // The points on a round part are a twentieth of a turn
                    // apart, so the furthest may be short of the true one by
                    // 2 in 100 of the radius.
                    assert!(off > -1e-5 && off < 0.3 / 50.0, "{off} m for {shape:?}");
                    // As far one way as the other.
                    assert_eq!(solid.extent(&-along), solid.extent(&along));
                }
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_solid_that_leans_reaches_as_far_as_worked_out_by_hand() {
        fn check<T: Float>() {
            let l = T::lit;
            let near = |found: T, wanted: f64| {
                assert!(
                    (found - l(wanted)).abs() <= l(4.0) * T::default_epsilon(),
                    "{found}"
                );
            };
            let [plank, ball, post, pill] = shapes::<T>();
            let eighth = |roll: f64, yaw: f64| {
                let turn = Rotation::from_euler_angles(l(roll), T::zero(), l(yaw));
                Transform3::new(turn, Vector3::repeat(l(3.0)))
            };
            let reach = |shape, at, along: Vector3<T>| Solid { shape, at }.extent(&along);
            // Its corner is as far along x as half of both sides together,
            // each at an angle of 45°.
            let turned = eighth(0.0, FRAC_PI_4);
            near(reach(plank, turned, Vector3::x()), 0.7 * FRAC_1_SQRT_2);
            near(reach(plank, turned, Vector3::z()), 1.25);
            // The round ones do not mind being turned about their own axis.
            near(reach(post, turned, Vector3::x()), 0.3);
            near(reach(pill, turned, Vector3::z()), 0.85);
            // Leaning over, a post reaches highest with the edge of its end,
            // and a pill with its round end.
            let leaning = eighth(FRAC_PI_4, 0.0);
            near(reach(ball, leaning, Vector3::z()), 0.3);
            near(reach(post, leaning, Vector3::z()), 1.15 * FRAC_1_SQRT_2);
            near(
                reach(pill, leaning, Vector3::z()),
                0.55 * FRAC_1_SQRT_2 + 0.3,
            );
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_block_stands_on_the_floor_and_goes_where_its_frame_goes() {
        fn check<T: Float>() {
            let l = T::lit;
            let block = Solid::block([l(4.0), l(0.5), l(1.0)], l(2.0), l(-1.5), l(FRAC_PI_4));
            assert_eq!(block.validate(), Ok(()));
            assert_eq!(block.at.translation.z, block.extent(&Vector3::z()));
            assert_eq!(block.at.translation.xy(), Vector2::new(l(2.0), l(-1.5)));
            // It is long the way it faces.
            let (ahead, up) = (
                Vector3::new(T::one(), T::one(), T::zero()).normalize(),
                l(0.75),
            );
            assert!((block.extent(&ahead) - l(2.0)).abs() < l(1e-6));

            let left = Rotation::from_euler_angles(T::zero(), T::zero(), l(TAU / 4.0));
            let world_to_robot = Transform3::new(left, Vector3::new(l(10.0), T::zero(), up));
            let moved = block.to_parent(&world_to_robot);
            assert_eq!(moved.shape, block.shape);
            let corner = Point3::new(l(2.0), l(0.25), l(0.5));
            let there = world_to_robot.to_parent(block.at.to_parent(corner));
            assert!((moved.at.to_parent(corner) - there).norm() < l(1e-5));
            assert!(
                (moved.at.translation - Vector3::new(l(11.5), l(2.0), l(1.25))).norm() < l(1e-5)
            );
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_shape_without_a_size_is_refused() {
        fn check<T: Float>() {
            let [zero, one, three, nan] = [0.0, 1.0, 3.0, f64::NAN].map(T::lit);
            let wrong = |part, place, value, valid| {
                Err(Error::OutOfRange {
                    part,
                    place,
                    value,
                    valid,
                })
            };
            for shape in shapes::<T>() {
                assert_eq!(shape.validate(), Ok(()));
            }
            let size = Vector3::new(one, zero, one);
            let found = Shape::Box { size }.validate();
            assert_eq!(found, wrong("size", 2, 0.0, "above zero"));
            let found = Shape::Sphere { radius: -one }.validate();
            assert_eq!(found, wrong("radius", 1, -1.0, "above zero"));
            for (radius, height, part) in [(zero, one, "radius"), (one, zero, "height")] {
                let found = Shape::Cylinder { radius, height }.validate();
                assert_eq!(found, wrong(part, 1, 0.0, "above zero"));
            }
            let found = Shape::Capsule {
                radius: zero,
                height: one,
            };
            assert_eq!(found.validate(), wrong("radius", 1, 0.0, "above zero"));
            // One whose ends meet is a ball. A lower one is none.
            let pill = |height| Shape::Capsule {
                radius: one,
                height,
            };
            assert_eq!(pill(one + one).validate(), Ok(()));
            let found = pill(one).validate();
            assert_eq!(found, wrong("height", 1, 1.0, "twice the radius or more"));

            for bad in [nan, T::INFINITY] {
                for shape in [
                    Shape::Box {
                        size: Vector3::new(bad, one, one),
                    },
                    Shape::Sphere { radius: bad },
                    Shape::Cylinder {
                        radius: bad,
                        height: one,
                    },
                    Shape::Cylinder {
                        radius: one,
                        height: bad,
                    },
                    Shape::Capsule {
                        radius: bad,
                        height: three,
                    },
                    pill(bad),
                ] {
                    let found = shape.validate();
                    assert!(
                        matches!(found, Err(Error::NotFinite { place: 1, .. })),
                        "{found:?}"
                    );
                }
            }
            let mut block = Solid::block([one; 3], zero, zero, zero);
            block.at.translation.y = nan;
            let found = block.validate();
            assert!(
                matches!(
                    found,
                    Err(Error::NotFinite {
                        part: "translation",
                        place: 2,
                        ..
                    })
                ),
                "{found:?}"
            );
            let bad = Solid::block([one, one, zero], zero, zero, zero);
            assert_eq!(bad.validate(), wrong("size", 3, 0.0, "above zero"));
        }
        check::<f32>();
        check::<f64>();
    }
}
