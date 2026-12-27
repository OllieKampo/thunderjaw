//! The steps between a pose and a small motion, held to a table that was
//! made without them, and to each other where the table has no row.
//!
//! Errors are counted in roundings of the type, 6e-8 for `f32` and 1.1e-16
//! for `f64`, relative to the size of what they are errors in.

mod exp_table;

use exp_table::TABLE;
use std::f64::consts::PI;
use thunderjaw_core::{Float, Rotation, Transform2, Transform3, Twist2, Twist3, Vector, Vector3};

/// The most roundings that a formula may be off by.
const ALLOWED: f64 = 16.0;

/// How far one vector is from another, in roundings of the type, relative
/// to this size.
fn apart<T: Float, const N: usize>(a: Vector<T, N>, b: Vector<T, N>, size: f64) -> f64 {
    let off = (a.map(T::to_f64) - b.map(T::to_f64)).norm();
    2.0 * off / (size * T::default_epsilon().to_f64())
}

/// How far two rotations are apart, in roundings of a radian.
fn turned<T: Float>(a: &Rotation<T>, b: &Rotation<T>) -> f64 {
    // The imaginary part is the sine of half the angle, whatever the sign.
    let between = (a.inverse() * b).imag();
    2.0 * apart(between, Vector3::zeros(), 1.0)
}

/// The motion with this straight part and this turn.
fn motion<T: Float>(straight: Vector3<f64>, turn: Vector3<f64>) -> Twist3<T> {
    Twist3 {
        linear: straight.map(T::lit),
        angular: turn.map(T::lit),
    }
}

/// The part of a motion that is in the plane of the floor.
fn flat<T: Float>(motion: &Twist3<T>) -> Twist2<T> {
    Twist2 {
        linear: motion.linear.xy(),
        angular: motion.angular.z,
    }
}

/// Motions with turns from almost none to just under half a turn, about axes
/// all around, each with a straight part of its own.
fn motions<T: Float>() -> impl Iterator<Item = Twist3<T>> {
    let tiny = [
        1e-30, 1e-22, 1e-19, 1e-15, 1e-10, 1e-7, 3e-7, 1e-5, 3e-4, 2e-3,
    ];
    let even = (1..63).map(|i| 0.05 * f64::from(i));
    let last = [PI - 1e-2, PI - 1e-3, PI - 1e-4, PI - 1e-5];
    tiny.into_iter().chain(even).chain(last).flat_map(|angle| {
        around().map(move |axis| motion(axis.yzx() * 3.0 + axis, axis.normalize() * angle))
    })
}

/// The ways from the middle of a cube of 5 by 5 by 5 points to each other.
fn around() -> impl Iterator<Item = Vector3<f64>> {
    (0..125)
        .filter(|&i| i != 62)
        .map(|i| [i % 5 - 2, i / 5 % 5 - 2, i / 25 - 2])
        .map(|place| Vector3::from(place.map(f64::from)))
}

#[test]
fn a_motion_ends_where_the_matrix_exponential_does() {
    fn check<T: Float>() {
        let mut planar = 0;
        for &(straight, turn, place, quaternion) in TABLE {
            let motion = motion::<T>(straight.into(), turn.into());
            let size = motion.linear.map(T::to_f64).norm();
            let place = Vector3::from(place.map(T::lit));

            let end = Transform3::exp(&motion);
            let off = apart(end.translation, place, size);
            assert!(off < ALLOWED, "{motion:?} ends {off} roundings off");
            let off = apart(end.rotation.coords, quaternion.map(T::lit).into(), 1.0);
            assert!(off < ALLOWED, "{motion:?} turns {off} roundings off");

            if straight[2] == 0.0 {
                planar += 1;
                let end = Transform2::exp(&flat(&motion));
                let off = apart(end.translation, place.xy(), size);
                assert!(off < ALLOWED, "{motion:?} ends {off} roundings off");
                assert_eq!(end.angle, motion.angular.z);
            }
        }
        assert_eq!((TABLE.len(), planar), (48, 16));
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_motion_comes_back_from_where_it_ends() {
    fn check<T: Float>() {
        for motion in motions::<T>() {
            let back = Transform3::exp(&motion).log();
            let (line, turn) = (motion.linear, motion.angular);
            let size = |part: Vector3<T>| part.map(T::to_f64).norm();
            let off = apart(back.linear, line, size(line));
            assert!(off < ALLOWED, "{motion:?} came back {off} roundings off");
            let off = apart(back.angular, turn, size(turn));
            assert!(off < ALLOWED, "{motion:?} came back {off} roundings off");

            let motion = flat(&motion);
            let back = Transform2::exp(&motion).log();
            let size = motion.linear.map(T::to_f64).norm();
            if size > 0.0 {
                let off = apart(back.linear, motion.linear, size);
                assert!(off < ALLOWED, "{motion:?} came back {off} roundings off");
            } else {
                assert_eq!(back.linear, motion.linear);
            }
            assert_eq!(back.angular, motion.angular);
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_turn_past_half_way_comes_back_the_shorter_way() {
    fn check<T: Float>() {
        for axis in around() {
            let axis = axis.normalize();
            for past in [1e-5, 1e-3, 1.0, 3.0] {
                // The same rotation, and the same place reached another way.
                let long = Transform3::exp(&motion::<T>(axis * 2.0, axis * (PI + past)));
                let short = long.log();
                assert!(apart(short.angular, (axis * (past - PI)).map(T::lit), PI) < ALLOWED);
                assert!(apart(short.linear, (axis * 2.0).map(T::lit), 2.0) < ALLOWED);
            }
            // At exactly half a turn it may be either way round.
            let turn = Rotation::new_unchecked(axis.push(0.0).map(T::lit).into());
            let half = Transform3::new(turn, Vector3::zeros()).log().angular;
            let size = half.map(T::to_f64).norm();
            assert!((size - PI).abs() < 1e-6, "half a turn became {size}");
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_share_of_the_way_is_that_share_of_the_turn() {
    fn check<T: Float>() {
        let start = Transform3::exp(&motion::<T>(
            Vector3::new(1.0, -2.0, 0.5),
            Vector3::new(-1.1, 0.4, 2.0),
        ));
        for motion in motions::<T>() {
            let end = start.plus(&motion);
            // The same turn on its own, for the line is a straight one.
            for share in [0.0, 1.0 / 3.0, 0.5, 1.0].map(T::lit) {
                let part = Twist3 {
                    linear: Vector3::zeros(),
                    angular: motion.angular * share,
                };
                let found = start.interpolate(&end, share);
                let off = turned(&found.rotation, &start.plus(&part).rotation);
                assert!(
                    off < ALLOWED,
                    "{share} of {motion:?} is {off} roundings off"
                );
                let line = start.translation.lerp(&end.translation, share);
                assert_eq!(found.translation, line);
            }
            assert_eq!(start.interpolate(&end, T::zero()), start);
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_difference_of_two_poses_takes_one_to_the_other() {
    fn check<T: Float>() {
        let poses: Vec<_> = motions::<T>()
            .step_by(301)
            .map(|m| Transform3::exp(&m))
            .collect();
        for from in &poses {
            for to in &poses {
                // Every place is within 14 m of the origin.
                let size = 14.0;
                let there = from.plus(&to.minus(from));
                let off = apart(there.translation, to.translation, size);
                assert!(off < ALLOWED, "{from:?} to {to:?} ends {off} roundings off");
                assert!(turned(&there.rotation, &to.rotation) < 2.0 * ALLOWED);

                let (from, to) = (from.to_planar(), to.to_planar());
                let there = from.plus(&to.minus(&from));
                let off = apart(there.translation, to.translation, size);
                assert!(off < ALLOWED, "{from:?} to {to:?} ends {off} roundings off");
                let turn = thunderjaw_core::angle_between(there.angle, to.angle);
                assert!(turn.abs() <= T::lit(ALLOWED) * T::default_epsilon());
            }
        }
        assert!(poses.len() > 30);
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_small_difference_far_away_keeps_its_digits() {
    fn check<T: Float>() {
        let l = T::lit;
        // A kilometre away, where an f32 moves in steps of 0.06 mm. The two
        // places are numbers that it holds, and so is their difference.
        let turn = Rotation::from_scaled_axis(Vector3::new(l(0.3), l(-1.0), l(2.0)));
        let from = Transform3::new(turn, Vector3::new(l(1000.0), l(-1000.0), l(1000.0)));
        let step = Vector3::new(l(0.125), l(0.0625), l(-0.25));
        let to = Transform3::new(turn, from.translation + step);
        let found = to.minus(&from).linear;
        assert!(apart(found, turn.inverse() * step, 0.25) < ALLOWED);

        let from = Transform2::new(l(2.0), l(1000.0), l(-1000.0));
        let to = Transform2::new(l(2.0), l(1000.125), l(-1000.25));
        let found = to.minus(&from).linear;
        let wanted = from.direction_to_child(to.translation - from.translation);
        assert!(apart(found, wanted, 0.25) < ALLOWED);
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_adjoint_moves_a_motion_to_the_other_frame() {
    fn check<T: Float>() {
        let poses: Vec<_> = motions::<T>()
            .step_by(301)
            .map(|m| Transform3::exp(&m))
            .collect();
        for pose in &poses {
            for motion in motions::<T>().step_by(997) {
                // The motion made in the child frame, or in the parent frame.
                let inside = *pose * Transform3::exp(&motion);
                let moved = Twist3::from_vector(&(pose.adjoint() * motion.to_vector()));
                let outside = Transform3::exp(&moved) * *pose;
                assert!(apart(inside.translation, outside.translation, 30.0) < ALLOWED);
                assert!(turned(&inside.rotation, &outside.rotation) < 2.0 * ALLOWED);

                let (pose, motion) = (pose.to_planar(), flat(&motion));
                let inside = pose * Transform2::exp(&motion);
                let moved = Twist2::from_vector(&(pose.adjoint() * motion.to_vector()));
                let outside = Transform2::exp(&moved) * pose;
                assert!(apart(inside.translation, outside.translation, 30.0) < ALLOWED);
                assert_eq!(moved.angular, motion.angular);
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_plane_is_a_slice_of_space() {
    fn check<T: Float>() {
        let zero = T::zero();
        let floor = || motions::<T>().step_by(301).map(|motion| flat(&motion));
        for (a, b) in floor().flat_map(|a| floor().map(move |b| (a, b))) {
            let spatial = |t: Twist2<T>| Twist3::planar(t.linear.x, t.linear.y, t.angular);
            let same = |planar: Transform2<T>, space: Transform3<T>| {
                let planar = planar.to_spatial(zero);
                assert!(apart(planar.translation, space.translation, 10.0) < ALLOWED);
                assert!(turned(&planar.rotation, &space.rotation) < 2.0 * ALLOWED);
            };
            let (p, q) = (Transform2::exp(&a), Transform2::exp(&b));
            let (above_p, above_q) = (Transform3::exp(&spatial(a)), Transform3::exp(&spatial(b)));
            same(p, above_p);
            same(p.plus(&b), above_p.plus(&spatial(b)));
            same(
                p.interpolate(&q, T::lit(0.3)),
                above_p.interpolate(&above_q, T::lit(0.3)),
            );

            let (short, tall) = (q.minus(&p), above_q.minus(&above_p));
            let off = apart(spatial(short).to_vector(), tall.to_vector(), 10.0);
            assert!(
                off < ALLOWED,
                "{short:?} and {tall:?} are {off} roundings apart"
            );

            let tall = above_p.adjoint();
            let slice = tall.select_rows(&[0, 1, 5]).select_columns(&[0, 1, 5]);
            for (short, tall) in p.adjoint().iter().zip(slice.iter()) {
                assert!((*short - *tall).abs() < T::lit(10.0 * ALLOWED) * T::default_epsilon());
            }
        }
    }
    check::<f32>();
    check::<f64>();
}
