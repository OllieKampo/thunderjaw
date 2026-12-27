//! Rigid transforms and small motions, in the plane and in space.
//!
//! The steps between the two follow Solà, Deray and Atchuthan, "A micro Lie
//! theory for state estimation in robotics" (2018, arXiv:1812.01537v9),
//! appendices B to D. A small motion is given in the frame that moves: the
//! right-plus and right-minus of that paper, its equations (25) and (26).
//!
//! Written as in the paper, `1 - cos(angle)` loses every digit of a small
//! turn. Here the formulas use the sine and cosine of *half* the angle, by
//! `1 - cos(angle) = 2 sin²(angle/2)` and `sin(angle) = 2 sin(angle/2)
//! cos(angle/2)`. Nothing then cancels but in a term that is itself small,
//! so no turn needs a series, and only a turn of zero is a case of its own.

mod planar;
mod spatial;
#[cfg(feature = "serde")]
pub(crate) mod stored;
mod twist;

pub use planar::Transform2;
pub use spatial::Transform3;
pub use twist::{Twist2, Twist3};

/// How far from 1 the length of a stored rotation may be. Numbers written by
/// hand to two digits are within it, and those of another thing are not.
pub(crate) const OFF_LENGTH: f64 = 0.02;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Float, Point2, Point3, Rotation, Vector2, Vector3};

    /// How large an error is, in roundings of the type: 6e-8 for `f32` and
    /// 1.1e-16 for `f64`.
    pub fn units<T: Float>(off: T) -> f64 {
        2.0 * off.to_f64() / T::default_epsilon().to_f64()
    }

    /// Poses on the floor that cover every heading, both ways round to half
    /// a turn, and no further than 7 m from the middle.
    fn on_the_floor<T: Float>() -> impl Iterator<Item = Transform2<T>> {
        (-8..=8).map(|i| {
            let i = f64::from(i);
            let angle = T::pi() * T::lit(i / 8.0);
            Transform2::new(angle, T::lit(0.7 * i), T::lit(4.0 - 0.1 * i * i))
        })
    }

    /// A pose in the plane and one in space are the same place on the floor.
    fn assert_same<T: Float>(planar: &Transform2<T>, spatial: &Transform3<T>) {
        let off = planar.to_spatial(T::zero()).inverse() * *spatial;
        assert!(
            units(off.translation.norm()) < 64.0 && units(off.rotation.imag().norm()) < 16.0,
            "{planar:?} and {spatial:?} are {off:?} apart"
        );
    }

    #[test]
    fn the_plane_is_a_slice_of_space() {
        fn check<T: Float>() {
            let zero = T::zero();
            for a in on_the_floor::<T>() {
                let above_a = a.to_spatial(zero);
                assert_same(&a, &above_a);
                assert_same(&a.inverse(), &above_a.inverse());
                for b in on_the_floor() {
                    let above_b = b.to_spatial(zero);
                    assert_same(&(a * b), &(above_a * above_b));

                    // The other pose's place, as a point and as a direction.
                    let (flat, solid) = (b.translation, above_b.translation);
                    let near = |a: Vector2<T>, b: Vector3<T>| {
                        assert!(units((a - b.xy()).norm()) < 64.0 && b.z == zero);
                    };
                    let (p, q) = (Point2::from(flat), Point3::from(solid));
                    near(a.to_parent(p).coords, above_a.to_parent(q).coords);
                    near(a.to_child(p).coords, above_a.to_child(q).coords);
                    near(
                        a.direction_to_parent(flat),
                        above_a.direction_to_parent(solid),
                    );
                    near(
                        a.direction_to_child(flat),
                        above_a.direction_to_child(solid),
                    );
                }
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_pose_on_the_floor_comes_back_from_space() {
        fn check<T: Float>() {
            for pose in on_the_floor::<T>() {
                let spatial = pose.to_spatial(T::lit(1.5));
                assert_eq!(spatial.translation.z, T::lit(1.5));
                let back = spatial.to_planar();
                assert_eq!(back.translation, pose.translation);
                let off = crate::angle_between(pose.angle, back.angle).abs();
                assert!(
                    units(off) < 16.0,
                    "{} came back as {}",
                    pose.angle,
                    back.angle
                );
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_heading_is_that_of_the_x_axis_seen_from_above() {
        fn check<T: Float>() {
            for (yaw, pitch, roll) in every_attitude() {
                let [yaw, pitch, roll] = [yaw, pitch, roll].map(T::lit);
                let rotation = Rotation::from_euler_angles(roll, pitch, yaw);
                let pose = Transform3::new(rotation, Vector3::zeros());
                let heading = pose.to_planar().angle;
                assert!(
                    heading > -T::pi() && heading <= T::pi(),
                    "{heading} is outside (-π, π]"
                );
                let off = crate::angle_between(yaw, heading).abs();
                // The steeper the nose points, the less of it is left to see.
                let allowed = 16.0 / pitch.cos().to_f64();
                assert!(units(off) < allowed, "{yaw} became {heading}");
            }
        }
        check::<f32>();
        check::<f64>();
    }

    /// Yaw, pitch and roll, with pitches up to 80 degrees.
    fn every_attitude() -> impl Iterator<Item = (f64, f64, f64)> {
        let step = core::f64::consts::PI / 9.0;
        let of = move |count: i32| (-count..=count).map(move |i| f64::from(i) * step);
        of(9).flat_map(move |yaw| {
            of(4).flat_map(move |pitch| of(9).map(move |roll| (yaw, pitch, roll)))
        })
    }
}
