//! Particles, low-pass, complementary and attitude.
use thunderjaw_core::*;
use thunderjaw_filters::{Error, *};
use thunderjaw_sim::{DiffDrive, Flying, Imu, Kinematic, Quadrotor, Simulation, World};

fn ms(ms: i64) -> Duration { Duration::from_millis(ms) }
fn origin() -> Transform2 { Transform2::identity() }
fn landmark(place: [f64; 2]) -> Landmark { Landmark { place: place.into(), body_to_sensor: origin(), range_deviation: 0.1, bearing_deviation: 0.03 } }

/// On a problem a Kalman filter solves exactly, the particles agree with it.
#[test]
fn particles_agree_with_the_kalman_filter() {
    let model = ConstantVelocity::<1, f64> { wander: 0.5 };
    let guess = Gaussian { mean: [0.0, 1.0].into(), covariance: Matrix::identity() };
    let filter = ParticleFilter { count: 100_000, ..Default::default() };
    let mut crowd = filter.start(&guess, Angles::NONE).unwrap();
    let mut exact = KalmanFilter.start(&guess, Angles::NONE).unwrap();
    let mut rng = Rng::new(2);
    let mut logs = [0.0; 2];
    for step in 0..50 {
        filter.predict(&mut crowd, &model, &(), ms(100)).unwrap();
        KalmanFilter.predict(&mut exact, &model, &(), ms(100)).unwrap();
        if step % 5 == 0 {
            let sensor = Position { covariance: Matrix::<f64, 1, 1>::identity() * 0.25 };
            let reading = [step as f64 * 0.1 + rng.gaussian(0.0, 0.5)].into();
            logs[0] += filter.update(&mut crowd, &sensor, &reading).unwrap().log_likelihood;
            logs[1] += KalmanFilter.update(&mut exact, &sensor, &reading).unwrap().log_likelihood;
        }
    }
    let found = filter.summary(&crowd);
    println!("particles {:.4} ± {:.4}, exact {:.4} ± {:.4}, log-likelihood {:.3} and {:.3}", found.mean[0], found.covariance[(0, 0)].sqrt(), exact.mean[0], exact.covariance[(0, 0)].sqrt(), logs[0], logs[1]);
    assert!((found.mean - exact.mean).abs().max() < 0.01 && (found.covariance - exact.covariance).abs().max() < 0.01 && (logs[0] - logs[1]).abs() < 0.05);
}

/// The scene both Kalman filters were too sure in: near two landmarks, the heading 0.6 rad unsure.
fn dropped<F: Filter<3>>(make: impl Fn(u64) -> F, tries: u64) -> [f64; 3] {
    let deviations = [0.5, 0.5, 0.6_f64];
    let guess = Gaussian { mean: Vector::zeros(), covariance: Matrix::from_diagonal(&deviations.map(|d| d * d).into()) };
    let mut rng = Rng::new(4);
    let (mut place, mut heading, mut outside) = (0.0, 0.0, 0.0);
    for n in 0..tries {
        let truth = guess.sample(&mut rng).unwrap();
        let filter = make(n);
        let mut belief = filter.start(&guess, Angles::at(&[2])).unwrap();
        for place in [[2.0, 0.0], [0.0, 2.0]] {
            let sensor = landmark(place);
            let reading = sensor.predict(&truth) + Vector2::new(rng.gaussian(0.0, 0.1), rng.gaussian(0.0, 0.03));
            filter.update(&mut belief, &sensor, &reading).unwrap();
        }
        let found = filter.summary(&belief);
        let mut off = truth - found.mean;
        off[2] = wrap_angle(off[2]);
        place += off.xy().norm_squared(); heading += off[2] * off[2];
        // An honest belief holds the truth within this distance 95 times in 100.
        let held = found.covariance.cholesky().is_some_and(|root| off.dot(&root.solve(&off)) < 7.815);
        if !held { outside += 100.0; }
    }
    let n = tries as f64;
    [(place / n).sqrt(), (heading / n).sqrt(), outside / n]
}

fn say(name: &str, [p, h, s]: [f64; 3]) { println!("dropped, {name:<18} {p:.4} m {h:.4} rad, truth outside the 95% bound {s:.1}% of the time"); }
fn crowd(count: usize, tries: u64) -> [f64; 3] {
    let found = dropped(|seed| ParticleFilter { count, seed, ..Default::default() }, tries);
    say(&format!("{count} particles"), found);
    found
}
#[test] fn dropped_kalman() { say("Ekf", dropped(|_| Ekf, 4000)); say("Ukf", dropped(|_| Ukf::default(), 4000)); }
#[test] fn dropped_few() { crowd(300, 2000); crowd(1000, 2000); crowd(3000, 1000); }
#[test] fn dropped_many() { assert!(crowd(10_000, 1000)[0] < 0.145); }
#[test] fn dropped_very_many() { assert!(crowd(50_000, 400)[2] < 14.0); }

/// How many of the particles still count after those two readings. This is how to tell that there
/// were too few.
#[test]
fn survivors() {
    let guess = Gaussian { mean: Vector::zeros(), covariance: Matrix::from_diagonal(&[0.25, 0.25, 0.36].into()) };
    for count in [1000, 10_000, 50_000] {
        let mut rng = Rng::new(4);
        let mut left: Vec<f64> = (0..200).map(|seed| {
            let filter = ParticleFilter { count, seed, ..Default::default() };
            let truth = guess.sample(&mut rng).unwrap();
            let mut belief = filter.start(&guess, Angles::at(&[2])).unwrap();
            for place in [[2.0, 0.0], [0.0, 2.0]] { filter.update(&mut belief, &landmark(place), &landmark(place).predict(&truth)).unwrap(); }
            belief.effective()
        }).collect();
        left.sort_by(f64::total_cmp);
        println!("dropped, of {count} particles {:.0} still count, and {:.0} in the worst tenth", left[100], left[20]);
    }
}

/// Ranges to two landmarks on a line leave two places, one on each side. The particles hold both
/// until a third landmark settles it, and a Kalman filter picks one and never looks back.
struct Range { place: Point2<f64> }
impl MeasurementModel<3, 1> for Range {
    fn predict(&self, state: &Vector<f64, 3>) -> Vector<f64, 1> { [(state.xy() - self.place.coords).norm()].into() }
    fn noise(&self) -> Matrix<f64, 1, 1> { [0.01].into() }
}
#[test]
fn two_answers_at_once() {
    let truth = Vector::<f64, 3>::new(1.0, -2.0, 0.0);
    let guess = Gaussian { mean: Vector::<f64, 3>::new(0.0, 0.3, 0.0), covariance: Matrix::from_diagonal(&[4.0, 4.0, 0.01].into()) };
    let still = Odometry { pose: Transform3::identity(), twist: Twist3::planar(0.0, 0.0, 0.0), twist_covariance: Matrix::identity() * 1e-4 };
    let model = DeadReckoning::default();
    let filter = ParticleFilter { count: 5000, ..Default::default() };
    let mut crowd = filter.start(&guess, model.angles()).unwrap();
    let (mut a, mut b) = (guess, guess);
    let mut read = |crowd: &mut Particles<_>, x: f64, y: f64| {
        let sensor = Range { place: Point2::new(x, y) };
        let reading = sensor.predict(&truth);
        filter.predict(crowd, &model, &still, ms(100)).unwrap();
        filter.update(crowd, &sensor, &reading).unwrap();
        Ekf.predict(&mut a, &model, &still, ms(100)).unwrap(); Ekf.update(&mut a, &sensor, &reading).unwrap();
        Ukf::default().predict(&mut b, &model, &still, ms(100)).unwrap(); Ukf::default().update(&mut b, &sensor, &reading).unwrap();
        (a.mean.xy(), b.mean.xy())
    };
    for _ in 0..10 { read(&mut crowd, -3.0, 0.0); read(&mut crowd, 3.0, 0.0); }
    let above = |crowd: &Particles<Vector<f64, 3>>| crowd.states.iter().zip(&crowd.weights).filter(|(s, _)| s.y > 0.0).map(|(_, w)| w).sum::<f64>();
    println!("two ranges: {:.2} of the weight above the line, best {:.2?}", above(&crowd), crowd.best().xy());
    assert!((0.1..0.9).contains(&above(&crowd)));
    let (ekf, ukf) = read(&mut crowd, 0.0, 5.0);
    let found = filter.summary(&crowd).mean.xy();
    println!("a third: particles {found:.2?}, Ekf {ekf:.2?}, Ukf {ukf:.2?}, truth (1, -2)");
    assert!((found - truth.xy()).norm() < 0.1);
}

#[test]
fn resampling_is_fair() {
    let weights = [0.05, 0.4, 0.0, 0.25, 0.3];
    for how in [Resampling::Systematic, Resampling::Stratified, Resampling::Multinomial] {
        let mut counts = [0.0; 5];
        let mut spread = 0.0;
        let tries = 20_000;
        for seed in 0..tries {
            let mut crowd = Particles::<usize, f64>::new((0..5).collect(), Angles::NONE, seed).unwrap();
            crowd.weights = weights.to_vec();
            crowd.resample(how);
            let mut own = [0.0; 5];
            for state in crowd.states { own[state] += 1.0; }
            for i in 0..5 { counts[i] += own[i] / 5.0 / tries as f64; spread += (own[i] / 5.0 - weights[i]).powi(2) / tries as f64; }
        }
        println!("{how:?} gives {counts:.3?}, off by {:.3} in one go", spread.sqrt());
        for i in 0..5 { assert!((counts[i] - weights[i]).abs() < 0.01); }
        assert_eq!(counts[2], 0.0);
    }
}

#[test]
fn lost_particles_say_so() {
    let filter = ParticleFilter { count: 100, ..Default::default() };
    let guess = Gaussian { mean: Vector::<f64, 3>::zeros(), covariance: Matrix::identity() };
    let mut crowd = filter.start(&guess, Angles::at(&[2])).unwrap();
    let before = crowd.weights.clone();
    assert!(matches!(crowd.weigh(|_| f64::NEG_INFINITY), Err(Error::Lost)) && crowd.weights == before);
    assert!(matches!(crowd.weigh(|_| f64::NAN), Err(Error::NotFinite)) && crowd.weights == before);
    crowd.weigh(|_| -1e9).unwrap(); // unlikely, but all alike
    assert!((crowd.effective() - 100.0).abs() < 1e-6);
    // Far from every particle: weights still add up, and the reading is reported as a surprise.
    let told = filter.update(&mut crowd, &Position { covariance: Matrix::<f64, 2, 2>::identity() * 1e-4 }, &[500.0, 0.0].into()).unwrap();
    assert!((crowd.weights.iter().sum::<f64>() - 1.0).abs() < 1e-12 && told.distance_squared > 1e4);
    assert!(ParticleFilter { count: 0, ..filter }.start(&guess, Angles::at(&[2])).is_err());
}

#[test]
fn low_pass() {
    // A wave at the cutoff comes out 0.707 as tall, whatever the rate
    for hz in [200, 1000, 5000] {
        let (filter, mut smooth, mut tallest) = (LowPass { cutoff: 5.0 }, None, 0.0_f64);
        for i in 0..hz * 4 {
            let t = i as f64 / hz as f64;
            let y = filter.step(&mut smooth, (std::f64::consts::TAU * 5.0 * t).sin(), Duration::from_hz(hz)).unwrap();
            if t > 2.0 { tallest = tallest.max(y); }
        }
        println!("low-pass at {hz} Hz: {tallest:.4}");
        assert!((tallest - std::f64::consts::FRAC_1_SQRT_2).abs() < 0.02);
    }
    // Two half steps are one whole step
    let filter = LowPass { cutoff: 2.0_f32 };
    let (mut a, mut b) = (Some(Vector3::<f32>::zeros()), Some(Vector3::<f32>::zeros()));
    let one = Vector3::new(1.0, 2.0, 3.0);
    filter.step(&mut a, one, ms(20)).unwrap();
    filter.step(&mut b, one, ms(10)).unwrap(); filter.step(&mut b, one, ms(10)).unwrap();
    assert!((a.unwrap() - b.unwrap()).norm() < 1e-6);
    assert!(filter.step(&mut a, one * f32::NAN, ms(20)).is_err() && filter.step(&mut a, one, ms(-1)).is_err() && a.unwrap().norm() > 0.0);
}

#[test]
fn complementary() {
    // A heading that turns past half a turn, with a gyro 0.02 rad/s off and a rough compass
    let mut rng = Rng::new(1);
    let filter = Complementary { crossover: 5.0_f64 };
    let (mut heading, mut truth, mut gyro, mut worst) = (None, 0.0_f64, 0.0, [0.0_f64; 3]);
    for i in 0..60_000 {
        let rate = 0.5;
        truth = wrap_angle(truth + rate * 0.01);
        let compass = wrap_angle(truth + rng.gaussian(0.0, 0.2));
        gyro += (rate + 0.02) * 0.01;
        let found = filter.step_angle(&mut heading, rate + 0.02, compass, ms(10)).unwrap();
        if i > 5000 { for (w, x) in worst.iter_mut().zip([found, compass, gyro]) { *w = w.max(wrap_angle(x - truth).abs()); } }
    }
    println!("complementary: blend {:.3} rad at worst, compass {:.3}, gyro {:.3}", worst[0], worst[1], worst[2]);
    assert!(worst[0] < 0.15 && worst[2] > 1.0); // 0.02 · 5 s from the bias, and some noise
}

// --- attitude

fn fly(seed: u64, seconds: usize, quad: bool, gentle: f64) -> (Vec<ImuSample>, Vec<Rotation<f64>>) {
    let mut s = Simulation::new(World::new(), ms(2), seed);
    let start = Transform3::from_translation(0.0, 0.0, if quad { 20.0 } else { 0.0 });
    let robot = if quad { s.add_robot("quad", Flying::new(Quadrotor::default(), start)) } else { s.add_robot("rover", Kinematic::new(DiffDrive::default(), start)) }.unwrap();
    let imu = s.mount(robot, "imu", Transform3::identity(), 250.0, Imu::default()).unwrap();
    let mut rng = Rng::new(seed ^ 0x31);
    let (mut readings, mut truth) = (vec![], vec![]);
    for step in 0..seconds * 500 {
        if step % 1000 == 0 && step >= 1000 {
            let mut u = |size: f64| size * (2.0 * rng.uniform::<f64>() - 1.0);
            let order = if quad { VelocityCommand { forward: u(4.0) * gentle, sideways: u(4.0) * gentle, up: u(1.0), turn: u(1.0) } } else { VelocityCommand { forward: 0.5 + u(0.5), turn: u(1.0), ..Default::default() } };
            s.send(robot, Action::Velocity(order)).unwrap();
        }
        let report = s.step().unwrap().clone();
        if let Some(r) = report.readings_of(imu).next() { readings.push(*r.value); truth.push(s.robot(robot).unwrap().state().pose.rotation); }
    }
    (readings, truth)
}

fn tilt_of(filter: ComplementaryAttitude, runs: &[(Vec<ImuSample>, Vec<Rotation<f64>>)], compass: bool) -> [f64; 3] {
    let (mut tilt, mut heading, mut bias, mut count) = (0.0, 0.0, 0.0, 0.0);
    let mut rng = Rng::new(8);
    for (readings, truth) in runs {
        let mut attitude = Attitude { rotation: level(&readings[0].acceleration, 0.0), ..Default::default() };
        for (i, reading) in readings.iter().enumerate() {
            let yaw = |r: &Rotation<f64>| r.euler_angles().2;
            let heading_reading = (compass && i % 50 == 0).then(|| yaw(&truth[i]) + rng.gaussian(0.0, 0.05));
            filter.step(&mut attitude, reading, heading_reading, ms(4)).unwrap();
            if i > 5000 {
                let up = |r: &Rotation<f64>| r.inverse() * Vector3::z();
                tilt += up(&attitude.rotation).angle(&up(&truth[i])).powi(2);
                heading += wrap_angle(yaw(&attitude.rotation) - yaw(&truth[i])).powi(2);
                bias += attitude.gyro_bias.norm_squared(); count += 1.0;
            }
        }
    }
    [tilt, heading, bias].map(|x| (x / count).sqrt())
}

#[test]
fn attitude_in_the_simulator() {
    let rovers: Vec<_> = (0..8).map(|seed| fly(seed, 60, false, 1.0)).collect();
    let quads: Vec<_> = (0..8).map(|seed| fly(seed, 60, true, 1.0)).collect();
    let calm: Vec<_> = (0..8).map(|seed| fly(seed, 60, true, 0.0)).collect();
    let real: f64 = quads.iter().flat_map(|(_, t)| t.iter().map(|r| (r.inverse() * Vector3::z()).angle(&Vector3::z()).powi(2))).sum::<f64>() / quads.iter().map(|q| q.1.len() as f64).sum::<f64>();
    println!("quadrotor's own tilt {:.4} rad", real.sqrt());
    for settle in [0.5, 2.0, 5.0, 10.0] {
        for (name, runs) in [("rover", &rovers), ("quadrotor", &quads), ("quadrotor hovering", &calm)] {
            let [t, h, b] = tilt_of(ComplementaryAttitude { settle, tolerance: 1.0 }, runs, false);
            let [t2, h2, _] = tilt_of(ComplementaryAttitude { settle, tolerance: 1.0 }, runs, true);
            println!("settle {settle:>4} {name:<20} tilt {t:.4} rad, heading {h:.3}, bias {b:.4} | with a compass tilt {t2:.4} heading {h2:.4}");
        }
    }
}

/// Starts 60° wrong with a biased gyro and finds its way, standing still.
#[test]
fn attitude_settles() {
    let filter = ComplementaryAttitude::<f64> { settle: 1.0, tolerance: 1.0 };
    let (truth, bias) = (Rotation::from_euler_angles(0.4, -0.3, 1.0), Vector3::new(0.02, -0.01, 0.03));
    let reading = ImuSample { angular_velocity: bias, acceleration: truth.inverse() * Vector3::z() * GRAVITY };
    let mut attitude = Attitude { rotation: Rotation::from_euler_angles(-0.5, 0.3, 0.0), ..Default::default() };
    for _ in 0..30_000 { filter.step(&mut attitude, &reading, Some(1.0), ms(1)).unwrap(); }
    let off = attitude.rotation.angle_to(&truth);
    println!("settled within {off:.1e} rad, bias {:.1e} off", (attitude.gyro_bias - bias).norm());
    assert!(off < 1e-6 && (attitude.gyro_bias - bias).norm() < 1e-6);
    assert!(level(&reading.acceleration, 1.0).angle_to(&truth) < 1e-12);
    let kept = attitude;
    let nan = ImuSample { angular_velocity: Vector3::zeros() * f64::NAN, ..reading };
    assert!(filter.step(&mut attitude, &nan, None, ms(1)).is_err() && filter.step(&mut attitude, &reading, None, ms(-1)).is_err() && attitude == kept);
    let falling = ImuSample { acceleration: Vector3::zeros(), ..reading };
    filter.step(&mut attitude, &falling, None, ms(1)).unwrap();
    assert!(attitude.rotation.angle_to(&truth) < 1e-3);
}

/// Sized at run time, the particles draw the same numbers and land in the same places.
#[test]
fn both_sizes_agree() {
    use thunderjaw_filters::dynamic::{self, FixedMotion, FixedSensor};
    let filter = ParticleFilter { count: 200, ..Default::default() };
    let model = DeadReckoning::default();
    let guess = Gaussian { mean: [1.0, 2.0, 3.0].into(), covariance: Matrix::<f64, 3, 3>::from_diagonal(&[0.3, 0.2, 0.3].into()) };
    let loose = dynamic::Gaussian::new(nalgebra::DVector::from_column_slice(guess.mean.as_slice()), nalgebra::DMatrix::from_column_slice(3, 3, guess.covariance.as_slice())).unwrap();
    let mut a = Filter::start(&filter, &guess, model.angles()).unwrap();
    let mut b = dynamic::Filter::start(&filter, &loose, Angles::at(&[2])).unwrap();
    let wheels = Odometry { pose: Transform3::identity(), twist: Twist3::planar(0.5, 0.0, 0.3), twist_covariance: Matrix::identity() * 1e-3 };
    for step in 0..100 {
        Filter::predict(&filter, &mut a, &model, &wheels, ms(20)).unwrap();
        dynamic::Filter::predict(&filter, &mut b, &FixedMotion(model), &wheels, ms(20)).unwrap();
        if step % 10 == 0 {
            let reading = [2.0, 0.1];
            let one = Filter::update(&filter, &mut a, &landmark([2.0, 4.0]), &reading.into()).unwrap();
            let two = dynamic::Filter::update(&filter, &mut b, &FixedSensor::<_, 3, 2>(landmark([2.0, 4.0])), &nalgebra::DVector::from_column_slice(&reading)).unwrap();
            assert!((one.log_likelihood - two.log_likelihood).abs() < 1e-9 * one.log_likelihood.abs().max(1.0));
        }
    }
    let worst = a.states.iter().zip(&b.states).map(|(a, b)| a.as_slice().iter().zip(b.as_slice()).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max)).fold(0.0, f64::max);
    println!("both sizes agree within {worst:.1e}");
    assert!(worst < 1e-9);
}
