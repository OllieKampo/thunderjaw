//! The wheel odometry against closed forms, and its errors against what was
//! set: how they spread, how they grow with the way, and that they do not go
//! by how often it reads.

mod common;

use common::{alone, between, listen, nimble, some_world, spread, velocity};
use thunderjaw_core::{
    Duration, Float, Odometry, Rng, RobotId, Solid, Time, Transform2, Transform3, Twist3,
};
use thunderjaw_sim::{Error, OdometryNoise, Simulation, WheelOdometry, World};

const STEP: Duration = Duration::from_millis(10);

/// Four deviations in the order of the fields, and no fixed error.
fn noisy<T: Float>(deviations: [f64; 4]) -> WheelOdometry<T> {
    let [
        distance_per_metre,
        distance_per_radian,
        turn_per_metre,
        turn_per_radian,
    ] = deviations.map(T::lit);
    let noise = OdometryNoise {
        distance_per_metre,
        distance_per_radian,
        turn_per_metre,
        turn_per_radian,
    };
    WheelOdometry {
        noise,
        ..WheelOdometry::perfect()
    }
}

/// A nimble robot with this odometry, which reads so many times a second.
fn with<T: Float>(
    wheels: WheelOdometry<T>,
    hz: f64,
) -> (
    Simulation<T>,
    RobotId,
    thunderjaw_sim::SensorId<Odometry<T>>,
) {
    let start = nimble(Transform2::new(0.7, 3.0, -2.0));
    let (mut simulation, rover) = alone::<T>(World::new(), STEP, 1, start);
    let wheels = simulation.mount(rover, "wheels", Transform3::identity(), hz, wheels);
    (simulation, rover, wheels.expect("it can be mounted"))
}

#[test]
fn perfect_wheels_know_the_way_from_where_they_were_mounted() {
    fn check<T: Float>(close: f64) {
        // Ten minutes among solids and four walls around them, with an order
        // at random twice a second.
        let mut world = some_world::<T>(2, 60, 12.0);
        for (along, across, x, y) in [
            (0.2, 16.0, -2.0, 6.0),
            (0.2, 16.0, 14.0, 6.0),
            (16.0, 0.2, 6.0, -2.0),
            (16.0, 0.2, 6.0, 14.0),
        ] {
            let wall = Solid::block([along, across, 1.0], x, y, 0.0).cast::<T>();
            world.add(wall).expect("it makes sense");
        }
        let (step, start) = (STEP * 2, nimble(Transform2::new(0.0, -1.0, -1.0)));
        let (mut simulation, rover) = alone::<T>(world, step, 1, start);
        let mut rng = Rng::new(2).named("orders");
        let (mut bumps, mut read, mut worst, mut far) = (0, 0, 0.0_f64, 0.0_f64);
        let mut mounted = None;
        for i in 0..30_000 {
            if i % 25 == 0 {
                let mut some = |low, high| between(&mut rng, low, high);
                let order = velocity(some(-0.6, 1.0), some(-0.3, 0.3), some(-1.0, 1.0));
                simulation.send(rover, order).expect("it can");
            }
            // Mounted on the way, in some place that is not the origin.
            let pose = simulation.robot(rover).expect("it is there").state().pose;
            if i == 65 {
                assert!(pose.translation.norm() > T::lit(0.5));
                let (here, perfect) = (Transform3::identity(), WheelOdometry::perfect());
                let wheels = simulation.mount(rover, "wheels", here, 10.0, perfect);
                mounted = Some((wheels.expect("it can be mounted"), pose.cast::<f64>()));
            }
            let report = simulation.step().expect("nothing is wrong");
            bumps += report.collisions.len();
            let Some((wheels, start)) = mounted else {
                continue;
            };
            let Some(reading) = report.readings_of(wheels).next() else {
                continue;
            };
            let found: Transform3<f64> = reading.value.pose.cast();
            let truth = simulation.robot(rover).expect("it is there").state().pose;
            let wanted = start.inverse() * truth.cast();
            let off = (found.translation - wanted.translation).norm();
            worst = worst
                .larger(off)
                .larger(found.rotation.angle_to(&wanted.rotation));
            far = far.larger(wanted.translation.norm());
            read += 1;
        }
        assert!(worst < close, "{worst}");
        assert!(
            read == 5987 && bumps > 50 && far > 10.0,
            "{read}, {bumps} and {far}"
        );
    }
    check::<f32>(5e-3);
    check::<f64>(1e-9);
}

#[test]
fn a_velocity_is_the_mean_along_the_robots_own_axes() {
    fn check<T: Float>() {
        let (mut simulation, rover, wheels) = with(WheelOdometry::<T>::perfect(), 10.0);
        let parts = [
            (1.0, 0.5, 0.3, 4.0),
            (-0.2, 0.0, 0.0, 1.0),
            (0.3, -0.4, -2.0, 5.0),
        ];
        let mut found = Vec::new();
        for (ahead, sideways, turn, share) in parts {
            let order = velocity(ahead, sideways, turn);
            simulation.send(rover, order).expect("it can");
            found.extend(listen(&mut simulation, wheels, share as usize));
        }
        // A robot that only turns on the spot is not said to go sideways.
        let order = velocity(0.0, 0.0, 9.0);
        simulation.send(rover, order).expect("it can");
        found.extend(listen(&mut simulation, wheels, 10));

        let mean = |part: fn((f64, f64, f64, f64)) -> f64| {
            parts.iter().map(|all| part(*all) * all.3).sum::<f64>() / 10.0
        };
        let first = [mean(|all| all.0), mean(|all| all.1), mean(|all| all.2)];
        assert_eq!(found.len(), 2);
        for (found, [ahead, sideways, turn]) in found.iter().zip([first, [0.0, 0.0, 9.0]]) {
            let wanted = Twist3::<f64>::planar(ahead, sideways, turn).to_vector();
            let off = (found.twist.cast::<f64>().to_vector() - wanted).amax();
            // In `f32` a place 3 m out is known to 0.2 µm, ten times in 0.1 s.
            assert!(off < T::default_epsilon().to_f64() * 256.0, "{off}");
            assert!(
                found
                    .twist_covariance
                    .iter()
                    .all(|number| *number == T::zero())
            );
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn wheels_of_another_size_bend_the_way() {
    fn check<T: Float>() {
        // How far it counts for each metre and for each radian.
        for (radius_error, base_error, metre, radian) in [
            (0.02, 0.0, 1.0 / 1.02, 1.0 / 1.02),
            (0.0, 0.05, 1.0, 1.05),
            (-0.1, 0.05, 1.0 / 0.9, 1.05 / 0.9),
        ] {
            let wheels = WheelOdometry {
                radius_error: T::lit(radius_error),
                base_error: T::lit(base_error),
                ..WheelOdometry::perfect()
            };
            let (mut simulation, rover, wheels) = with(wheels, 1.0);
            // A circle, for a little less than one round.
            let order = velocity(0.8, 0.1, 0.5);
            simulation.send(rover, order).expect("it can");
            let found = listen(&mut simulation, wheels, 1200);
            assert_eq!(found.len(), 12);
            for (seconds, found) in (1..).zip(&found) {
                let twist = Twist3::planar(0.8 * metre, 0.1 * metre, 0.5 * radian);
                let wanted = Transform3::exp(&(twist * f64::from(seconds)));
                let pose: Transform3<f64> = found.pose.cast();
                let close = T::default_epsilon().to_f64() * 2000.0;
                let off = (pose.translation - wanted.translation).norm();
                assert!(off < close, "{off} m after {seconds} s");
                assert!(pose.rotation.angle_to(&wanted.rotation) < close);
                let off = found.twist.cast::<f64>().to_vector() - twist.to_vector();
                assert!(off.amax() < close, "{off}");
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

/// What is wrong in each reading: ahead, sideways and the turn, in the unit
/// of the velocity, and the variances that it gives.
fn errors<T: Float>(found: &[Odometry<T>], truth: &[[f64; 3]]) -> Vec<([f64; 3], [f64; 3])> {
    assert_eq!(found.len(), truth.len());
    let pairs = found.iter().zip(truth);
    pairs
        .map(|(found, truth)| {
            let (twist, covariance) = (found.twist, found.twist_covariance);
            let twist = [twist.linear.x, twist.linear.y, twist.angular.z];
            let variances = [0, 1, 5].map(|i| covariance[(i, i)].to_f64());
            // All the rest is zero.
            assert_eq!(found.twist.linear.z, T::zero());
            let others = covariance.iter().filter(|number| **number != T::zero());
            assert!(others.count() <= 3, "{covariance}");
            assert_eq!(covariance[(2, 2)] + covariance[(3, 3)], T::zero());
            let error = [0, 1, 2].map(|i| twist[i].to_f64() - truth[i]);
            (error, variances)
        })
        .collect()
}

#[test]
fn each_setting_gives_the_spread_that_it_says() {
    fn check<T: Float>() {
        // 0.6 m ahead and 0.8 m to the right each second, with a turn of half
        // a radian. That is 1 m and 0.5 rad.
        let motion = [0.6, -0.8, 0.5];
        let settings: [([f64; 4], [f64; 3]); 5] = [
            ([0.02, 0.0, 0.0, 0.0], [0.6 * 4e-4, 0.8 * 4e-4, 0.0]),
            ([0.0, 0.005, 0.0, 0.0], [0.5 * 25e-6, 0.0, 0.0]),
            ([0.0, 0.0, 0.01, 0.0], [0.0, 0.0, 1e-4]),
            ([0.0, 0.0, 0.0, 0.03], [0.0, 0.0, 0.5 * 9e-4]),
            (
                [0.02, 0.005, 0.01, 0.03],
                [0.6 * 4e-4 + 0.5 * 25e-6, 0.8 * 4e-4, 1e-4 + 0.5 * 9e-4],
            ),
        ];
        for (deviations, variances) in settings {
            let (mut simulation, rover, wheels) = with(noisy::<T>(deviations), 100.0);
            let order = velocity(motion[0], motion[1], motion[2]);
            simulation.send(rover, order).expect("it can");
            let found = listen(&mut simulation, wheels, 10_000);
            let errors = errors(&found, &[motion; 10_000]);
            for axis in 0..3 {
                // The variance of a sum over 0.01 s, as one of a velocity.
                let wanted = (variances[axis] * 100.0).sqrt();
                let (mean, deviation) = spread(errors.iter().map(|(error, _)| error[axis]));
                // An `f32` knows a place 50 m out to 2 µm.
                let close = 0.03 * wanted + T::default_epsilon().to_f64() * 5e3;
                assert!(mean.abs() < close, "{mean} along {axis}, set {wanted}");
                let off = (deviation - wanted).abs();
                assert!(off < close, "{deviation} along {axis}, set {wanted}");
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_reading_knows_how_far_off_it_is() {
    fn check<T: Float>() {
        // Ten steps from one reading to the next, and another order at random
        // for each of them, or for some of them none.
        let (mut simulation, rover, wheels) = with(noisy::<T>([0.02, 0.005, 0.01, 0.03]), 10.0);
        let mut rng = Rng::new(3).named("orders");
        let (mut found, mut truth) = (Vec::new(), Vec::new());
        let mut motion = [0.0; 3];
        for _ in 0..5000 {
            let mut sum = [0.0; 3];
            for _ in 0..10 {
                if rng.happens(0.7) {
                    motion = [1.0, 0.5, 2.0].map(|most| between(&mut rng, -most, most));
                    let order = velocity(motion[0], motion[1], motion[2]);
                    simulation.send(rover, order).expect("it can");
                }
                found.extend(listen(&mut simulation, wheels, 1));
                sum = [0, 1, 2].map(|i| sum[i] + motion[i] / 10.0);
            }
            truth.push(sum);
        }
        let errors = errors(&found, &truth);
        for axis in 0..3 {
            let squares = errors.iter().map(|(error, variances)| {
                assert!(variances[axis] > 0.0);
                error[axis] * error[axis] / variances[axis]
            });
            let mean = squares.sum::<f64>() / 5000.0;
            assert!((mean - 1.0).abs() < 0.05, "{mean} along {axis}");
        }
        // No two errors go together, nor do those of two readings in a row. By
        // chance such a mean is off by 0.014, and here this is five times that.
        let scaled: Vec<[f64; 3]> = errors
            .iter()
            .map(|(error, variances)| [0, 1, 2].map(|i| error[i] / variances[i].sqrt()))
            .collect();
        for a in 0..3 {
            for b in 0..3 {
                let next = |later: usize| {
                    let pairs = scaled.iter().zip(&scaled[later..]);
                    pairs.map(|(one, other)| one[a] * other[b]).sum::<f64>() / 5000.0
                };
                assert!(next(1).abs() < 0.07, "{a} and then {b}: {}", next(1));
                assert!(a == b || next(0).abs() < 0.07, "{a} and {b}: {}", next(0));
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

/// Sends the robot to and fro, one second each way, so that after each two
/// seconds it stands where it began.
fn to_and_fro<T: Float>(simulation: &mut Simulation<T>, rover: RobotId, step: i64, a_second: i64) {
    if step % a_second == 0 {
        let ahead = if step / a_second % 2 == 0 { 1.0 } else { -1.0 };
        let order = velocity(ahead, 0.0, 0.0);
        simulation.send(rover, order).expect("it can");
    }
}

#[test]
fn the_error_does_not_go_by_how_often_it_reads() {
    fn check<T: Float>() {
        // The same wheels with the same noise, asked at three rates.
        let run = |hz| {
            let step = Duration::from_millis(2);
            let start = nimble(Transform2::identity());
            let (mut simulation, rover) = alone::<T>(World::new(), step, 1, start);
            let (here, wheels) = (Transform3::identity(), WheelOdometry::default());
            let wheels = simulation.mount(rover, "wheels", here, hz, wheels);
            let wheels = wheels.expect("it can be mounted");
            let mut found = Vec::new();
            for i in 0..10_000 {
                to_and_fro(&mut simulation, rover, i, 500);
                let report = simulation.step().expect("nothing is wrong");
                let readings = report.readings_of(wheels);
                found.extend(readings.map(|reading| (reading.time, *reading.value)));
            }
            found
        };
        let (slow, usual, fast) = (run(1.0), run(10.0), run(500.0));
        assert_eq!([slow.len(), usual.len(), fast.len()], [20, 200, 10_000]);
        let at = |found: &[(Time, Odometry<T>)], time| {
            let found = found.iter().find(|(read, _)| *read == time);
            found.expect("it read then").1
        };
        let mut variance = T::zero();
        for (time, slow) in &slow {
            // The pose is the same one to the last bit.
            assert_eq!(slow.pose, at(&usual, *time).pose);
            assert_eq!(slow.pose, at(&fast, *time).pose);
            variance += slow.twist_covariance[(0, 0)];
        }
        // It says so too. In each second it drove a metre, there and back or
        // not, so 20 of 2 cm each.
        assert!((variance.to_f64() / 20.0 - 4e-4).abs() < 1e-7, "{variance}");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_error_grows_with_the_root_of_the_way() {
    fn check<T: Float>() {
        // A thousand of them on one robot, which drives to and fro.
        let (d, t) = (0.02, 0.01);
        let step = Duration::from_millis(100);
        let start = nimble(Transform2::identity());
        let (mut simulation, rover) = alone::<T>(World::new(), step, 1, start);
        let here = Transform3::identity();
        let many: Vec<_> = (0..1000)
            .map(|i| {
                let wheels = noisy([[d, 0.0, 0.0, 0.0], [0.0, 0.0, t, 0.0]][i % 2]);
                let wheels = simulation.mount(rover, &i.to_string(), here, 1.0, wheels);
                wheels.expect("it can be mounted")
            })
            .collect();
        for i in 0..32 * 10 {
            to_and_fro(&mut simulation, rover, i, 10);
            simulation.step().expect("nothing is wrong");
            let metres = (i + 1) as f64 / 10.0;
            if ![2.0, 8.0, 32.0].contains(&metres) {
                continue;
            }
            let report = simulation.report();
            let poses: Vec<Transform3<f64>> = many
                .iter()
                .flat_map(|wheels| report.readings_of(*wheels))
                .map(|reading| reading.value.pose.cast())
                .collect();
            assert_eq!(poses.len(), 1000);
            // Every other one errs only in the distance, and those between
            // them only in the turn. The robot is back where it began.
            let straight = poses.iter().step_by(2).map(|pose| pose.translation.x);
            let turned = poses.iter().skip(1).step_by(2);
            let turned = turned.map(|pose| pose.to_planar().angle);
            for (found, each) in [(spread(straight), d), (spread(turned), t)] {
                let wanted = each * metres.sqrt();
                let (mean, deviation) = found;
                assert!(mean.abs() < 0.1 * wanted, "{mean} after {metres} m");
                let off = (deviation / wanted - 1.0).abs();
                assert!(off < 0.08, "{deviation} after {metres} m, and not {wanted}");
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_robot_that_stands_has_no_error() {
    fn check<T: Float>() {
        let (mut simulation, rover, wheels) = with(WheelOdometry::<T>::default(), 10.0);
        let order = velocity(1.0, 0.0, 0.5);
        simulation.send(rover, order).expect("it can");
        let before = listen(&mut simulation, wheels, 100);
        let stop = velocity(0.0, 0.0, 0.0);
        simulation.send(rover, stop).expect("it can");
        let stands = listen(&mut simulation, wheels, 100);
        for reading in stands {
            assert_eq!(reading.pose, before[9].pose);
            assert_eq!(reading.twist, Twist3::zero());
            assert!(
                reading
                    .twist_covariance
                    .iter()
                    .all(|number| *number == T::zero())
            );
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn wheels_that_make_no_sense_are_refused() {
    let (mut simulation, rover, _) = with(WheelOdometry::<f64>::perfect(), 10.0);
    let here = Transform3::identity();
    let mut refused = |wheels| {
        let refused = simulation.mount(rover, "late", here, 10.0, wheels);
        refused.expect_err("it makes no sense").to_string()
    };
    let names = [
        "distance_per_metre",
        "distance_per_radian",
        "turn_per_metre",
        "turn_per_radian",
    ];
    for (i, name) in names.into_iter().enumerate() {
        let mut deviations = [0.1; 4];
        deviations[i] = -0.1;
        let wanted = format!("number 1 of `{name}` is -0.1, and must be zero or more");
        assert_eq!(refused(noisy(deviations)), wanted);
        deviations[i] = f64::INFINITY;
        let wanted = format!("number 1 of `{name}` is inf, and must be finite");
        assert_eq!(refused(noisy(deviations)), wanted);
    }
    for (number, rest) in [
        (-1.0, "-1, and must be above -1"),
        (f64::NAN, "NaN, and must be finite"),
    ] {
        let radius = WheelOdometry {
            radius_error: number,
            ..WheelOdometry::perfect()
        };
        assert_eq!(
            refused(radius),
            format!("number 1 of `radius_error` is {rest}")
        );
        let base = WheelOdometry {
            base_error: number,
            ..WheelOdometry::perfect()
        };
        assert_eq!(refused(base), format!("number 1 of `base_error` is {rest}"));
    }
    let at = Transform3::from_translation(0.1, 0.0, 0.0);
    let placed = simulation.mount(rover, "late", at, 10.0, WheelOdometry::default());
    assert_eq!(placed, Err(Error::HasNoPlace));
}
