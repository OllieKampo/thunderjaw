//! The IMU against motions in closed form, and its noise against what was set.

mod common;

use common::{Puppet, alone, between, listen, nimble, spread, velocity};
use thunderjaw_core::{
    Duration, Float, GRAVITY, ImuNoise, ImuSample, Measurement, Rng, Rotation, Solid, Transform2,
    Transform3, Twist3, Vector3,
};
use thunderjaw_sim::{Imu, World};

const STEP: Duration = Duration::from_millis(2);

/// The turn and the push of a reading, in `f64`.
fn parts<T: Float>(reading: &ImuSample<T>) -> (Vector3<f64>, Vector3<f64>) {
    let reading: ImuSample<f64> = reading.cast();
    (reading.angular_velocity, reading.acceleration)
}

/// Some ways to mount it, in the middle and off it.
fn places() -> [Transform3<f64>; 4] {
    let at = |roll, pitch, yaw, [x, y, z]: [f64; 3]| {
        let turn = Rotation::from_euler_angles(roll, pitch, yaw);
        Transform3::new(turn, Vector3::new(x, y, z))
    };
    [
        Transform3::identity(),
        at(3.1, 0.0, 0.0, [0.0, 0.0, 0.3]),
        at(0.0, 1.5, -2.0, [0.2, 0.1, 0.1]),
        at(-1.0, 0.4, 2.5, [-0.3, 0.15, 0.2]),
    ]
}

#[test]
fn at_rest_it_reads_gravity_along_its_own_axes() {
    fn check<T: Float>() {
        for at in places() {
            let start = Transform2::new(0.8, 5.0, -3.0);
            let (mut simulation, rover) = alone::<T>(World::new(), STEP, 1, nimble(start));
            let imu = simulation.mount(rover, "imu", at.cast(), 100.0, Imu::perfect());
            let heard = listen(&mut simulation, imu.expect("it can be mounted"), 50);
            assert_eq!(heard.len(), 10);
            // Up, as the sensor sees it: the last row of its rotation.
            let up = at.rotation.to_rotation_matrix().matrix().row(2).transpose();
            let close = T::default_epsilon().to_f64() * 64.0;
            for reading in &heard {
                let (turn, push) = parts(reading);
                // Two equal rotations are apart by a rounding of an `f64`.
                assert!(turn.norm() < 1e-12, "{turn}");
                assert!((push - up * GRAVITY).norm() < close, "{push}");
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn what_falls_feels_nothing() {
    fn check<T: Float>() {
        // Thrown, and tumbling about its own middle, where the sensor is.
        let twist = Vector3::new(2.0, -1.0, 0.5);
        let motion = move |seconds: f64| {
            let turn = Rotation::from_scaled_axis(twist * seconds);
            let place = Vector3::new(3.0 * seconds, 0.0, 9.0 - GRAVITY * seconds * seconds / 2.0);
            let speed = Vector3::new(3.0, 0.0, -GRAVITY * seconds);
            let twist = Twist3 {
                linear: turn.inverse() * speed,
                angular: twist,
            };
            (Transform3::new(turn, place), twist)
        };
        let puppet = Puppet::new(motion);
        let (mut simulation, ball) = alone::<T>(World::new(), STEP, 1, puppet);
        let here = Transform3::identity();
        let imu = simulation.mount(ball, "imu", here, 50.0, Imu::perfect());
        let heard = listen(&mut simulation, imu.expect("it can be mounted"), 500);
        assert_eq!(heard.len(), 50);
        // A speed of 10 m/s is known to some roundings, and two of them are
        // 20 ms apart.
        let close = T::default_epsilon().to_f64() * 10.0 * 4.0 / 0.02;
        for reading in &heard {
            let (turn, push) = parts(reading);
            assert!((turn - twist).norm() < close, "{turn}");
            assert!(push.norm() < close, "{push}");
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn on_a_circle_it_reads_the_turn_and_the_pull() {
    fn check<T: Float>() {
        let (ahead, sideways, turn) = (1.5, 0.3, 2.0);
        for at in places() {
            for hz in [500.0, 50.0, 2.0] {
                let start = Transform2::new(0.8, 5.0, -3.0);
                let (mut simulation, rover) = alone::<T>(World::new(), STEP, 1, nimble(start));
                let order = velocity(ahead, sideways, turn);
                simulation.send(rover, order).expect("it can");
                simulation.step().expect("nothing is wrong");
                let imu = simulation.mount(rover, "imu", at.cast(), hz, Imu::perfect());
                let heard = listen(&mut simulation, imu.expect("it can be mounted"), 1000);
                assert_eq!(heard.len() as f64, 2.0 * hz);

                // How fast the sensor goes, along the robot's axes: the robot,
                // and the circle around its middle.
                let (x, y) = (at.translation.x, at.translation.y);
                let speed = Vector3::new(ahead - turn * y, sideways + turn * x, 0.0);
                // The pull of a circle is the speed times the turn, across the
                // way it goes. The mean over a part of it is a chord in place
                // of an arc.
                let half = turn / hz / 2.0;
                let chord = thunderjaw_core::nalgebra::ComplexField::sin(half) / half;
                let pull = Vector3::new(-speed.y, speed.x, 0.0) * (turn * chord);
                let to_sensor = at.rotation.inverse();
                let wanted_push = to_sensor * (pull + Vector3::z() * GRAVITY);
                let wanted_turn = to_sensor * (Vector3::z() * turn);
                let close = T::default_epsilon().to_f64() * 16.0 * hz.larger(10.0);
                for reading in &heard {
                    let (turn, push) = parts(reading);
                    assert!((turn - wanted_turn).norm() < close, "{turn} at {hz} Hz");
                    assert!((push - wanted_push).norm() < close, "{push} at {hz} Hz");
                }
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

/// Adds the readings up as a filter does: the turns to a heading, and the
/// pushes along it, without gravity, to a speed. Gives the largest error of
/// the speed on the way, in m/s, and that of the heading.
fn adds_up<T: Float>(hz: f64) -> (f64, f64) {
    // In a room of 4 m by 4 m, with an order at random each second, so that it
    // runs into the walls again and again.
    let mut world = World::new();
    for side in [2.1, -2.1] {
        for wall in [([0.2, 4.4, 1.0], side, 0.0), ([4.4, 0.2, 1.0], 0.0, side)] {
            let (size, x, y) = wall;
            let wall = world.add(Solid::block(size, x, y, 0.0));
            wall.expect("it makes sense");
        }
    }
    let start = nimble(Transform2::identity());
    let (mut simulation, rover) = alone::<T>(world, STEP, 1, start);
    let at = places()[3];
    let imu = simulation.mount(rover, "imu", at.cast(), hz, Imu::perfect());
    let imu = imu.expect("it can be mounted");

    let truth = |simulation: &thunderjaw_sim::Simulation<T>| {
        let state = simulation.robot(rover).expect("it is there").state();
        let (pose, twist): (Transform3<f64>, Twist3<f64>) = (state.pose.cast(), state.twist.cast());
        let along = twist.linear + twist.angular.cross(&at.translation);
        ((pose * at).rotation, pose.rotation * along)
    };
    let (mut heading, mut speed) = truth(&simulation);
    let mut rng = Rng::new(4).named("orders");
    let (mut bumps, mut off, mut tilt) = (0, 0.0_f64, 0.0_f64);
    for i in 0..30_000 {
        if i % 500 == 0 {
            let order = velocity(
                between(&mut rng, -1.5, 2.0),
                0.0,
                between(&mut rng, -1.0, 1.0),
            );
            simulation.send(rover, order).expect("it can");
        }
        let report = simulation.step().expect("nothing is wrong");
        bumps += report.collisions.len();
        let Some(reading) = report.readings_of(imu).next() else {
            continue;
        };
        let (turn, push) = parts(reading.value);
        let half_way = heading * Rotation::from_scaled_axis(turn / hz / 2.0);
        heading *= Rotation::from_scaled_axis(turn / hz);
        speed += (half_way * push - Vector3::z() * GRAVITY) / hz;
        let (true_heading, true_speed) = truth(&simulation);
        off = off.larger((speed - true_speed).norm());
        tilt = tilt.larger(heading.angle_to(&true_heading));
    }
    assert!(bumps > 10, "{bumps}");
    (off, tilt)
}

#[test]
fn readings_add_up_to_the_true_speed_over_every_crash() {
    for hz in [100.0, 10.0] {
        let (off, tilt) = adds_up::<f64>(hz);
        assert!(off < 1e-7 && tilt < 1e-9, "{off} and {tilt} at {hz} Hz");
        let (off, tilt) = adds_up::<f32>(hz);
        assert!(
            off < 1e-4 && tilt < 1e-6,
            "{off} and {tilt} at {hz} Hz in f32"
        );
    }
}

#[test]
fn a_turn_is_the_mean_since_the_last_reading() {
    fn check<T: Float>() {
        let start = nimble(Transform2::identity());
        let (mut simulation, rover) = alone::<T>(World::new(), STEP, 1, start);
        let here = Transform3::identity();
        let imu = simulation.mount(rover, "imu", here, 10.0, Imu::perfect());
        let imu = imu.expect("it can be mounted");
        let mut heard = Vec::new();
        // A tenth of a second of this, in parts: 20, 20 and 10 steps.
        for (turn, steps) in [(3.0, 20), (-1.0, 20), (0.5, 10)] {
            let order = velocity(0.0, 0.0, turn);
            simulation.send(rover, order).expect("it can");
            heard.extend(listen(&mut simulation, imu, steps));
        }
        let wanted = 3.0 * 0.4 - 0.4 + 0.5 * 0.2;
        let (turn, _) = parts(&heard[0]);
        assert!((turn - Vector3::z() * wanted).norm() < 1e-5, "{turn}");
    }
    check::<f32>();
    check::<f64>();
}

fn noise<T: Float>([density, bias_walk, start_bias]: [f64; 3]) -> ImuNoise<T> {
    ImuNoise {
        density: T::lit(density),
        bias_walk: T::lit(bias_walk),
        start_bias: T::lit(start_bias),
    }
}

/// An IMU with this noise in one of the two, and none in the other.
fn one_noisy<T: Float>(gyroscope: bool, settings: [f64; 3]) -> Imu<T> {
    let mut imu = Imu::perfect();
    match gyroscope {
        true => imu.gyroscope = noise(settings),
        false => imu.accelerometer = noise(settings),
    }
    imu
}

/// What so many readings of a robot at rest are off by: the six axes, those of
/// the gyroscope first.
fn errors<T: Float>(imu: Imu<T>, hz: f64, count: usize) -> Vec<[f64; 6]> {
    // Two steps from one reading to the next.
    let (step, start) = (
        Duration::from_secs(0.5 / hz),
        nimble(Transform2::identity()),
    );
    let (mut simulation, rover) = alone::<T>(World::new(), step, 6, start);
    let imu = simulation.mount(rover, "imu", Transform3::identity(), hz, imu);
    let heard = listen(&mut simulation, imu.expect("it can be mounted"), 2 * count);
    assert_eq!(heard.len(), count);
    let off = heard.iter().map(|reading| {
        let (turn, push) = parts(reading);
        let push = push - Vector3::z() * GRAVITY;
        [turn.x, turn.y, turn.z, push.x, push.y, push.z]
    });
    off.collect()
}

#[test]
fn the_white_noise_is_the_density_times_the_root_of_the_rate() {
    fn check<T: Float>() {
        for gyroscope in [true, false] {
            for (hz, density) in [(100.0, 0.02), (400.0, 0.02), (1.0, 0.3)] {
                let imu = one_noisy::<T>(gyroscope, [density, 0.0, 0.0]);
                let errors = errors(imu, hz, 10_000);
                let wanted = density * f64::sqrt(hz);
                for axis in 0..6 {
                    let numbers = errors.iter().map(|error| error[axis]);
                    let (mean, deviation) = spread(numbers);
                    if gyroscope != (axis < 3) {
                        // The other one keeps out of it, but for the rounding.
                        assert!(mean.abs() < 1e-6 && deviation < 1e-6);
                        continue;
                    }
                    assert!(mean.abs() < 0.03 * wanted, "{mean} along {axis}");
                    let off = (deviation / wanted - 1.0).abs();
                    assert!(off < 0.03, "{deviation} along {axis}, and not {wanted}");
                }
            }
        }
        // All six at once, and no two go together, nor two in a row. By chance
        // such a mean is off by 0.01, and here this is five times that.
        let both = Imu {
            gyroscope: noise([0.1, 0.0, 0.0]),
            accelerometer: noise([0.1, 0.0, 0.0]),
        };
        let errors = errors::<T>(both, 100.0, 10_000);
        for a in 0..6 {
            for b in 0..6 {
                let together = |later: usize| {
                    let pairs = errors.iter().zip(&errors[later..]);
                    pairs.map(|(one, other)| one[a] * other[b]).sum::<f64>() / 10_000.0
                };
                assert!(together(1).abs() < 0.05, "{a} and then {b}");
                assert!(a == b || together(0).abs() < 0.05, "{a} and {b}");
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_bias_wanders_as_it_was_set() {
    fn check<T: Float>() {
        for gyroscope in [true, false] {
            for hz in [100.0, 4.0] {
                let walk = 0.3;
                let imu = one_noisy::<T>(gyroscope, [0.0, walk, 0.0]);
                let errors = errors(imu, hz, 10_001);
                // By so much from one reading to the next, each time anew.
                let wanted = walk / f64::sqrt(hz);
                let axes = if gyroscope { 0..3 } else { 3..6 };
                for axis in axes.clone() {
                    let steps = errors.iter().zip(&errors[1..]);
                    let steps = steps.map(|(one, next)| next[axis] - one[axis]);
                    let (mean, deviation) = spread(steps.clone());
                    assert!(mean.abs() < 0.03 * wanted, "{mean} along {axis}");
                    let off = (deviation / wanted - 1.0).abs();
                    assert!(off < 0.03, "{deviation} along {axis}, and not {wanted}");
                    let pairs = steps.clone().zip(steps.skip(1));
                    let row = pairs.map(|(one, next)| one * next).sum::<f64>() / 10_000.0;
                    assert!(row.abs() < 0.05 * wanted * wanted, "{row} along {axis}");
                }
                // The first reading has wandered for one interval already.
                let first = errors[0];
                assert!(axes.clone().all(|axis| first[axis].abs() > 1e-4));
                assert!(axes.clone().all(|axis| first[axis].abs() < 5.0 * wanted));
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn each_one_has_a_bias_of_its_own_from_the_start() {
    fn check<T: Float>() {
        let (gyroscope, accelerometer) = (0.02, 0.5);
        let imu = Imu {
            gyroscope: noise([0.0, 0.0, gyroscope]),
            accelerometer: noise([0.0, 0.0, accelerometer]),
        };
        // Ten robots with a thousand each.
        let mut biases: Vec<[f64; 6]> = Vec::new();
        for seed in 0..10 {
            let start = nimble(Transform2::identity());
            let (mut simulation, rover) = alone::<T>(World::new(), STEP, seed, start);
            for i in 0..1000 {
                let here = Transform3::identity();
                let imu = simulation.mount(rover, &i.to_string(), here, 500.0, imu);
                imu.expect("it can be mounted");
            }
            let mut read = || -> Vec<[f64; 6]> {
                let report = simulation.step().expect("nothing is wrong");
                let readings = report.readings.iter().map(|(_, reading)| {
                    let sample = ImuSample::from_reading(&reading.value);
                    let (turn, push) = parts(sample.expect("all are IMUs"));
                    let push = push - Vector3::z() * GRAVITY;
                    [turn.x, turn.y, turn.z, push.x, push.y, push.z]
                });
                readings.collect()
            };
            let first = read();
            // The same in every reading.
            assert_eq!(first, read());
            biases.extend(first);
        }
        assert_eq!(biases.len(), 10_000);
        for axis in 0..6 {
            let wanted = if axis < 3 { gyroscope } else { accelerometer };
            let (mean, deviation) = spread(biases.iter().map(|bias| bias[axis]));
            assert!(mean.abs() < 0.03 * wanted, "{mean} along {axis}");
            let off = (deviation / wanted - 1.0).abs();
            assert!(off < 0.03, "{deviation} along {axis}, and not {wanted}");
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn noise_that_makes_no_sense_is_refused() {
    let start = nimble(Transform2::identity());
    let (mut simulation, rover) = alone::<f64>(World::new(), STEP, 1, start);
    let here = Transform3::identity();
    for (i, name) in ["density", "bias_walk", "start_bias"]
        .into_iter()
        .enumerate()
    {
        for gyroscope in [true, false] {
            let mut settings = [0.1; 3];
            settings[i] = -0.1;
            let imu = one_noisy(gyroscope, settings);
            let refused = simulation.mount(rover, "imu", here, 100.0, imu);
            assert_eq!(
                refused.expect_err("it makes no sense").to_string(),
                format!("number 1 of `{name}` is -0.1, and must be zero or more")
            );
        }
    }
}
