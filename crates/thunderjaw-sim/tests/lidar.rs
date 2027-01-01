//! The flat lidar against rooms and shapes in closed form, its beams, its
//! limits and its noise.

mod common;

use common::{alone, listen, nimble, spread};
use std::f64::consts::{PI, TAU};
use thunderjaw_core::nalgebra::ComplexField;
use thunderjaw_core::{
    Duration, Float, LaserScan, Rotation, Shape, Solid, Transform2, Transform3, Vector3,
};
use thunderjaw_sim::{Lidar2, World};

const STEP: Duration = Duration::from_millis(10);
const NOTHING: f64 = f64::INFINITY;
const TOO_NEAR: f64 = f64::NEG_INFINITY;

/// So many scans of a robot that stands at the origin, whose lidar is at this
/// pose.
fn scans<T: Float>(
    world: World,
    at: Transform3<f64>,
    lidar: Lidar2<T>,
    count: usize,
) -> Vec<LaserScan<T>> {
    let start = nimble(Transform2::identity());
    let (mut simulation, rover) = alone::<T>(world, STEP, 3, start);
    let lidar = simulation.mount(rover, "lidar", at.cast(), 100.0, lidar);
    let scans = listen(&mut simulation, lidar.expect("it can be mounted"), count);
    assert_eq!(scans.len(), count);
    scans
}

fn one_scan<T: Float>(world: World, at: Transform3<f64>, lidar: Lidar2<T>) -> LaserScan<T> {
    scans(world, at, lidar, 1).remove(0)
}

/// A world of these solids.
fn world(solids: &[Solid<f64>]) -> World {
    let mut world = World::new();
    for solid in solids {
        world.add(*solid).expect("it makes sense");
    }
    world
}

/// A lidar at this height that looks this way.
fn at(yaw: f64, x: f64, y: f64, z: f64) -> Transform3<f64> {
    Transform2::new(yaw, x, y).to_spatial(z)
}

/// Each beam's angle and what it read, in `f64`.
fn beams<T: Float>(scan: &LaserScan<T>) -> impl Iterator<Item = (f64, f64)> {
    let ranges = scan.ranges.iter().enumerate();
    ranges.map(|(beam, range)| (scan.angle(beam).to_f64(), range.to_f64()))
}

/// How near a range has to be to the closed form: 1e-9 m, or 2e-5 m in `f32`.
fn close<T: Float>() -> f64 {
    if T::BITS > 24 { 1e-9 } else { 2e-5 }
}

#[test]
fn each_beam_ends_at_the_wall_of_a_room() {
    fn check<T: Float>() {
        // From -3 to 5 along x, and from -2 to 4 along y.
        let walls = [
            Solid::block([0.2, 9.0, 1.0], 5.1, 1.0, 0.0),
            Solid::block([0.2, 9.0, 1.0], -3.1, 1.0, 0.0),
            Solid::block([9.0, 0.2, 1.0], 1.0, 4.1, 0.0),
            Solid::block([9.0, 0.2, 1.0], 1.0, -2.1, 0.0),
        ];
        for (yaw, x, y) in [(0.0, 0.0, 0.0), (0.7, 1.0, -0.5), (-2.5, -2.0, 3.0)] {
            let lidar = Lidar2::<T> {
                beams: 720,
                ..Lidar2::perfect()
            };
            let scan = one_scan(world(&walls), at(yaw, x, y, 0.4), lidar);
            assert_eq!(scan.ranges.len(), 720);
            for (angle, range) in beams(&scan) {
                let (sin, cos) = ComplexField::sin_cos(angle + yaw);
                let side_x = if cos > 0.0 { 5.0 - x } else { 3.0 + x };
                let side_y = if sin > 0.0 { 4.0 - y } else { 2.0 + y };
                let wanted = (side_x / cos.abs()).smaller(side_y / sin.abs());
                let off = range - wanted;
                assert!(off.abs() < close::<T>(), "{off} m at {angle}");
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

/// How far a beam goes until it meets a circle of this radius around a place,
/// both seen from the lidar.
fn to_circle(angle: f64, x: f64, y: f64, radius: f64) -> f64 {
    let (sin, cos) = ComplexField::sin_cos(angle);
    let (along, across) = (x * cos + y * sin, y * cos - x * sin);
    let inside = radius * radius - across * across;
    if along < 0.0 || inside < 0.0 {
        return NOTHING;
    }
    along - inside.sqrt()
}

#[test]
fn each_shape_is_seen_where_its_side_is() {
    fn check<T: Float>() {
        // At 0.5 m, a ball with its middle at 0.2 m is a circle of 0.4 m.
        let (x, y, height) = (2.0, 1.0, 0.5);
        let ball = Shape::Sphere { radius: 0.5 };
        let round = [
            (ball, 0.2, 0.4),
            (
                Shape::Cylinder {
                    radius: 0.3,
                    height: 1.2,
                },
                0.6,
                0.3,
            ),
            (
                Shape::Capsule {
                    radius: 0.25,
                    height: 1.4,
                },
                0.7,
                0.25,
            ),
        ];
        for (shape, z, radius) in round {
            let solid = Solid {
                shape,
                at: Transform3::from_translation(x, y, z),
            };
            let scan = one_scan::<T>(
                world(&[solid]),
                at(0.0, 0.0, 0.0, height),
                Lidar2::perfect(),
            );
            let mut hits = 0;
            for (angle, range) in beams(&scan) {
                let wanted = to_circle(angle, x, y, radius);
                hits += usize::from(wanted < NOTHING);
                // At a grazing beam a hair to the side is much along it.
                let off = if wanted == range { 0.0 } else { range - wanted };
                assert!(
                    off.abs() < 20.0 * close::<T>(),
                    "{shape:?}: {off} m at {angle}"
                );
            }
            assert!(hits > 10, "{hits}");
        }
        // A box that stands askew: the distance to the nearer of two sides.
        let (half_x, half_y, turned) = (0.4, 0.25, 0.3);
        let crate_ = Solid {
            shape: Shape::Box {
                size: Vector3::new(2.0 * half_x, 2.0 * half_y, 1.0),
            },
            at: at(turned, x, y, 0.5),
        };
        let scan = one_scan::<T>(
            world(&[crate_]),
            at(0.0, 0.0, 0.0, height),
            Lidar2::perfect(),
        );
        let mut hits = 0;
        for (angle, range) in beams(&scan) {
            // Along the box's own axes, a beam is between its two sides on
            // each axis for a part of its way. It is inside for what both
            // parts share.
            let (sin, cos) = ComplexField::sin_cos(angle - turned);
            let (s, c) = ComplexField::sin_cos(turned);
            let from = [-(x * c + y * s), -(y * c - x * s)];
            let part = |from: f64, along: f64, half: f64| {
                let ends = [(-half - from) / along, (half - from) / along];
                (ends[0].smaller(ends[1]), ends[0].larger(ends[1]))
            };
            let (one, two) = (part(from[0], cos, half_x), part(from[1], sin, half_y));
            let (enters, leaves) = (one.0.larger(two.0), one.1.smaller(two.1));
            let wanted = if enters <= leaves && enters > 0.0 {
                enters
            } else {
                NOTHING
            };
            hits += usize::from(wanted < NOTHING);
            let off = if wanted == range { 0.0 } else { range - wanted };
            assert!(off.abs() < close::<T>(), "a box: {off} m at {angle}");
        }
        assert!(hits > 10, "{hits}");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn one_that_tilts_sees_the_floor() {
    fn check<T: Float>() {
        // Its nose down by 0.2 rad, half a metre up.
        let down = Rotation::from_euler_angles(0.0, 0.2, 0.0);
        let at = Transform3::new(down, Vector3::new(0.0, 0.0, 0.5));
        let scan = one_scan::<T>(World::new(), at, Lidar2::perfect());
        let mut hits = 0;
        for (angle, range) in beams(&scan) {
            let sinks = ComplexField::sin(0.2) * ComplexField::cos(angle);
            let wanted = if sinks > 0.0 { 0.5 / sinks } else { NOTHING };
            // Near the limit of 12 m it may be on either side of it.
            if (wanted - 12.0).abs() < 1e-3 {
                continue;
            }
            if wanted > 12.0 {
                assert_eq!(range, NOTHING);
                continue;
            }
            hits += 1;
            let off = range - wanted;
            assert!(off.abs() < 20.0 * close::<T>(), "{off} m at {angle}");
        }
        assert!(hits > 100, "{hits}");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn what_is_too_near_and_what_is_too_far_are_no_distances() {
    fn check<T: Float>() {
        let lidar = Lidar2::<T> {
            beams: 1,
            min_range: T::lit(0.5),
            max_range: T::lit(3.0),
            ..Lidar2::perfect()
        };
        for (distance, wanted) in [
            (0.0, TOO_NEAR),
            (0.3, TOO_NEAR),
            (0.499, TOO_NEAR),
            (0.501, 0.501),
            (2.999, 2.999),
            (3.001, NOTHING),
            (9.0, NOTHING),
        ] {
            // Well in front of the robot, which has to fit itself.
            let wall = Solid::block([0.2, 1.0, 1.0], 3.1 + distance, 0.0, 0.0);
            let scan = one_scan(world(&[wall]), at(0.0, 3.0, 0.0, 0.2), lidar);
            let found = scan.ranges[0].to_f64();
            let off = if found == wanted { 0.0 } else { found - wanted };
            assert!(off.abs() < 1e-6, "{found} at {distance} m");
        }
        // In the middle of something solid, it is too near all around.
        let around = Solid::block([1.0, 1.0, 1.0], 3.0, 0.0, 0.0);
        let inside = Lidar2 { beams: 7, ..lidar };
        let scan = one_scan(world(&[around]), at(0.0, 3.0, 0.0, 0.2), inside);
        assert!(scan.ranges.iter().all(|range| range.to_f64() == TOO_NEAR));
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_beams_are_spread_evenly_from_right_to_left() {
    fn check<T: Float>() {
        for (beams, field_of_view, first, last) in [
            (4, TAU, -PI, PI / 2.0),
            (360, TAU, -PI, PI - TAU / 360.0),
            // As 6.283 and as 6.2832, which somebody may write for it.
            (4, TAU - 1.9e-4, -PI, PI / 2.0),
            (4, TAU + 1.5e-5, -PI, PI / 2.0),
            (5, PI, -PI / 2.0, PI / 2.0),
            (1081, 1.5 * PI, -0.75 * PI, 0.75 * PI),
            (2, 0.5, -0.25, 0.25),
            // Nearly all round still has a gap behind it.
            (100, 6.2, -3.1, 3.1),
            (1, TAU, 0.0, 0.0),
            (1, 0.5, 0.0, 0.0),
        ] {
            let lidar = Lidar2::<T> {
                beams,
                field_of_view: T::lit(field_of_view),
                ..Lidar2::default()
            };
            let scan = one_scan(World::new(), Transform3::identity(), lidar);
            assert_eq!(scan.ranges.len(), beams as usize);
            let found = [0, beams as usize - 1].map(|beam| scan.angle(beam).to_f64());
            assert!((found[0] - first).abs() < 2e-4, "{found:?}");
            assert!((found[1] - last).abs() < 2e-4, "{found:?}");
            let limits = (scan.min_range, scan.max_range);
            assert_eq!(limits, (lidar.min_range, lidar.max_range));
            assert_eq!(scan.sweep, Duration::ZERO);
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_noise_has_the_spread_that_was_set_in_each_beam() {
    fn check<T: Float>() {
        let walls = [
            Solid::block([0.2, 9.0, 1.0], 4.1, 0.0, 0.0),
            Solid::block([0.2, 9.0, 1.0], -2.1, 0.0, 0.0),
        ];
        let lidar = Lidar2::<T> {
            beams: 2,
            range_noise: T::lit(0.05),
            ..Lidar2::default()
        };
        // Back and ahead.
        let found = scans(world(&walls), at(0.0, 0.0, 0.0, 0.3), lidar, 10_000);
        let errors: Vec<[f64; 2]> = found
            .iter()
            .map(|scan| [scan.ranges[0].to_f64() - 2.0, scan.ranges[1].to_f64() - 4.0])
            .collect();
        for beam in 0..2 {
            let (mean, deviation) = spread(errors.iter().map(|error| error[beam]));
            assert!(mean.abs() < 0.03 * 0.05, "{mean} in beam {beam}");
            assert!(
                (deviation / 0.05 - 1.0).abs() < 0.03,
                "{deviation} in beam {beam}"
            );
        }
        // No two beams go together, nor do two scans in a row.
        for (a, b, later) in [(0, 1, 0), (0, 0, 1), (1, 1, 1), (1, 0, 1)] {
            let pairs = errors.iter().zip(&errors[later..]);
            let sum = pairs.map(|(one, other)| one[a] * other[b]).sum::<f64>();
            let share = sum / 10_000.0 / (0.05 * 0.05);
            assert!(share.abs() < 0.05, "{share} of {a} and {b}");
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn noise_near_a_limit_gives_a_distance_or_says_that_there_is_none() {
    fn check<T: Float>() {
        // A wall right at the shortest and right at the longest distance.
        for (limit, outside) in [(0.5, TOO_NEAR), (3.0, NOTHING)] {
            let wall = Solid::block([0.2, 1.0, 1.0], limit + 0.1 - 1e-4, 0.0, 0.0);
            let lidar = Lidar2::<T> {
                beams: 1,
                min_range: T::lit(0.5),
                max_range: T::lit(3.0),
                range_noise: T::lit(0.05),
                ..Lidar2::default()
            };
            let found = scans(world(&[wall]), at(0.0, 0.0, 0.0, 0.3), lidar, 2000);
            let ranges = found.iter().map(|scan| scan.ranges[0].to_f64());
            let outsides = ranges.clone().filter(|range| *range == outside).count();
            assert!((900..1100).contains(&outsides), "{outsides} at {limit} m");
            let mut others = ranges.filter(|range| *range != outside);
            assert!(others.all(|range| (range - limit).abs() < 0.25));
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn what_one_beam_meets_changes_no_other() {
    fn check<T: Float>() {
        // Behind the post there is nothing, and after it comes a wall.
        let wall = Solid::block([9.0, 0.2, 1.0], 0.0, 3.0, 0.0);
        let post = Solid::block([0.2, 0.2, 1.0], 2.0, 0.5, 0.0);
        let scans = |solids: &[Solid]| {
            let here = at(0.0, 0.0, 0.0, 0.3);
            scans::<T>(world(solids), here, Lidar2::default(), 20)
        };
        let (without, with) = (scans(&[wall]), scans(&[wall, post]));
        for (without, with) in without.iter().zip(&with) {
            let pairs = without.ranges.iter().zip(&with.ranges).enumerate();
            let changed: Vec<usize> = pairs
                .filter(|(_, (without, with))| without != with)
                .map(|(beam, _)| beam)
                .collect();
            // From the post's right corner at 11° to its left one at 17.5°.
            let (first, last) = (changed[0], changed[changed.len() - 1]);
            assert!(first >= 190 && last <= 198, "{changed:?}");
            assert!(changed.len() == last - first + 1 && changed.len() > 4);
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_lidar_that_makes_no_sense_is_refused() {
    let start = nimble(Transform2::identity());
    let (mut simulation, rover) = alone::<f64>(World::new(), STEP, 1, start);
    let good = Lidar2::<f64>::default();
    for (lidar, wanted) in [
        (
            Lidar2 { beams: 0, ..good },
            "number 1 of `beams` is 0, and must be above zero",
        ),
        (
            Lidar2 {
                field_of_view: 0.0,
                ..good
            },
            "number 1 of `field_of_view` is 0, and must be above zero",
        ),
        (
            Lidar2 {
                field_of_view: 7.0,
                ..good
            },
            "number 1 of `field_of_view` is 7, and must be at most a whole turn",
        ),
        (
            Lidar2 {
                min_range: -0.1,
                ..good
            },
            "number 1 of `min_range` is -0.1, and must be zero or more",
        ),
        (
            Lidar2 {
                max_range: 0.1,
                ..good
            },
            "number 1 of `max_range` is 0.1, and must be more than `min_range`",
        ),
        (
            Lidar2 {
                max_range: f64::INFINITY,
                ..good
            },
            "number 1 of `max_range` is inf, and must be finite",
        ),
        (
            Lidar2 {
                range_noise: f64::NAN,
                ..good
            },
            "number 1 of `range_noise` is NaN, and must be finite",
        ),
    ] {
        let refused = simulation.mount(rover, "lidar", Transform3::identity(), 10.0, lidar);
        let refused = refused.expect_err("it makes no sense");
        assert_eq!(refused.to_string(), wanted);
    }
}
