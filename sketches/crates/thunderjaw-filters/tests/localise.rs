//! The 0.3.0 gate in small: localise the simulator's rover from noisy sensors, and check that
//! the filter is as sure as it should be.
use thunderjaw_core::*;
use thunderjaw_filters::*;
use thunderjaw_sim::{BeaconReceiver, DiffDrive, Gps, Imu, Kinematic, Simulation, WheelOdometry, World};

fn ms(ms: i64) -> Duration { Duration::from_millis(ms) }

/// What one run gave, wheel reading by wheel reading at 50 Hz.
struct Tick {
    truth: Vector<f64, 3>,
    wheels: Odometry,
    gyro: f64, // the mean of the two samples since the last tick
    gps: Option<PositionFix>,
    heard: Vec<RangeBearing>,
}

const LANDMARKS: [[f64; 2]; 4] = [[6.0, 0.0], [0.0, 6.0], [-6.0, 0.0], [0.0, -6.0]];

fn drive(seed: u64, seconds: usize) -> Vec<Tick> {
    let mut s = Simulation::new(World::new(), ms(2), seed);
    let rover = s.add_robot("rover", Kinematic::new(DiffDrive::default(), Transform3::identity())).unwrap();
    for [x, y] in LANDMARKS { s.add_landmark(Point3::new(x, y, 0.0)); }
    let o = Transform3::identity();
    let wheels = s.mount(rover, "wheels", o, 50.0, WheelOdometry::default()).unwrap();
    let imu = s.mount(rover, "imu", o, 100.0, Imu::default()).unwrap();
    let gps = s.mount(rover, "gps", o, 5.0, Gps::default()).unwrap();
    let ears = s.mount(rover, "ears", o, 5.0, BeaconReceiver::default()).unwrap();
    let mut rng = Rng::new(seed ^ 0xabc);
    let mut ticks = vec![];
    let (mut fix, mut heard, mut gyro) = (None, vec![], vec![]);
    for step in 0..seconds * 500 {
        if step % 1000 == 0 {
            let order = VelocityCommand { forward: rng.uniform::<f64>(), turn: 2.0 * rng.uniform::<f64>() - 1.0, ..Default::default() };
            s.send(rover, Action::Velocity(order)).unwrap();
        }
        let report = s.step().unwrap().clone();
        for r in report.readings_of(imu) { gyro.push(r.value.angular_velocity.z); }
        for r in report.readings_of(gps) { fix = Some(*r.value); }
        for r in report.readings_of(ears) { heard = r.value.clone(); }
        if let Some(r) = report.readings_of(wheels).next() {
            let pose = s.robot(rover).unwrap().state().pose.to_planar();
            let truth = [pose.translation.x, pose.translation.y, pose.angle].into();
            let mean = gyro.iter().sum::<f64>() / gyro.len() as f64;
            gyro.clear();
            ticks.push(Tick { truth, wheels: *r.value, gyro: mean, gps: fix.take(), heard: std::mem::take(&mut heard) });
        }
    }
    ticks
}

/// Errors of one filter over many runs, after its first ten seconds.
#[derive(Default)]
struct Score { place: f64, heading: f64, surprise: f64, count: f64 }
impl Score {
    fn add<const N: usize>(&mut self, tick: usize, truth: &Vector<f64, 3>, belief: &Gaussian<N>) {
        if tick < 500 { return; }
        let mut off = belief.mean.fixed_rows::<3>(0) - truth;
        off[2] = wrap_angle(off[2]);
        let spread = belief.covariance.fixed_view::<3, 3>(0, 0).into_owned();
        self.place += off.xy().norm_squared();
        self.heading += off[2] * off[2];
        self.surprise += off.dot(&spread.cholesky().unwrap().solve(&off));
        self.count += 1.0;
    }
    fn say(&self, name: &str) -> [f64; 3] {
        let [p, h, s] = [(self.place / self.count).sqrt(), (self.heading / self.count).sqrt(), self.surprise / self.count];
        println!("{name:<44} {p:.3} m  {h:.4} rad  surprise {s:.2} of 3");
        [p, h, s]
    }
}

fn guess<const N: usize>() -> Gaussian<N> {
    let deviations = [1.0, 1.0, 0.3, 0.5, 0.5];
    Gaussian { mean: Vector::zeros(), covariance: Matrix::from_diagonal(&Vector::from_fn(|i, _| deviations[i] * deviations[i])) }
}

/// The wheels drive the filter.
fn driven<F: Filter<3>>(runs: &[Vec<Tick>], filter: F, gps: bool, gyro: Option<f64>, ears: bool) -> Score {
    let mut score = Score::default();
    for run in runs {
        let mut belief = filter.start(&guess(), Angles::at(&[2])).unwrap();
        for (i, tick) in run.iter().enumerate() {
            let mut wheels = tick.wheels;
            if let Some(deviation) = gyro {
                wheels.twist.angular.z = tick.gyro;
                wheels.twist_covariance[(5, 5)] = deviation * deviation;
            }
            filter.predict(&mut belief, &DeadReckoning::default(), &wheels, ms(20)).unwrap();
            if let (true, Some(fix)) = (gps, &tick.gps) {
                let (sensor, place) = Position::<2>::of(fix);
                filter.update(&mut belief, &sensor, &place).unwrap();
            }
            if ears { for heard in &tick.heard {
                let place = LANDMARKS[heard.landmark as usize].into();
                let (sensor, reading) = Landmark::of(heard, place, Transform2::identity());
                filter.update(&mut belief, &sensor, &reading).unwrap();
            } }
            score.add(i, &tick.truth, &filter.summary(&belief));
        }
    }
    score
}

/// The wheels are one more reading.
fn read<F: Filter<5, Belief = Gaussian<5>>>(runs: &[Vec<Tick>], filter: F, model: Unicycle, gyro: Option<f64>, ears: bool) -> Score {
    let mut score = Score::default();
    for run in runs {
        let mut belief = guess::<5>();
        for (i, tick) in run.iter().enumerate() {
            filter.predict(&mut belief, &model, &(), ms(20)).unwrap();
            let (sensor, speeds) = BodySpeed::of(&tick.wheels);
            filter.update(&mut belief, &sensor, &speeds).unwrap();
            if let Some(deviation) = gyro {
                filter.update(&mut belief, &TurnRate { deviation }, &[tick.gyro].into()).unwrap();
            }
            if let Some(fix) = &tick.gps {
                let (sensor, place) = Position::<2>::of(fix);
                filter.update(&mut belief, &sensor, &place).unwrap();
            }
            if ears { for heard in &tick.heard {
                let place = LANDMARKS[heard.landmark as usize].into();
                let (sensor, reading) = Landmark::of(heard, place, Transform2::identity());
                filter.update(&mut belief, &sensor, &reading).unwrap();
            } }
            score.add(i, &tick.truth, &belief);
        }
    }
    score
}

#[test]
fn the_rover_is_found() {
    let runs: Vec<_> = (0..40).map(|seed| drive(seed, 60)).collect();
    let u = Ukf::default();
    driven(&runs, Ekf, false, None, false).say("wheels alone");
    let [a, _, sa] = driven(&runs, Ekf, true, None, false).say("Ekf, wheels drive, GPS");
    driven(&runs, u, true, None, false).say("Ukf, wheels drive, GPS");
    driven(&runs, Ekf, true, Some(0.005), false).say("Ekf, wheels and gyro drive, GPS");
    let m = Unicycle::default();
    read(&runs, Ekf, m, None, false).say("Ekf, wheels read, GPS");
    read(&runs, Ekf, m, Some(0.005), false).say("Ekf, wheels and gyro read, GPS");
    read(&runs, u, m, Some(0.005), false).say("Ukf, wheels and gyro read, GPS");
    let [b, _, sb] = driven(&runs, Ekf, false, None, true).say("Ekf, wheels drive, landmarks");
    driven(&runs, u, false, None, true).say("Ukf, wheels drive, landmarks");
    read(&runs, Ekf, m, Some(0.005), true).say("Ekf, everything");
    assert!(a < 0.4 && b < 0.1);
    assert!((2.0..4.5).contains(&sa) && (2.0..4.5).contains(&sb));
}

/// Any filter goes in the same place, whatever it keeps for a belief.
#[test]
fn the_filters_swap() {
    let runs: Vec<_> = (0..4).map(|seed| drive(seed, 40)).collect();
    driven(&runs, Ekf, false, None, true).say("Ekf, landmarks, 4 runs");
    let mut found = [0.0; 2];
    std::thread::scope(|scope| {
        let runs = &runs;
        let one = |count, gps, ears| scope.spawn(move || driven(runs, ParticleFilter { count, ..Default::default() }, gps, None, ears).say(&format!("{count} particles, gps {gps}, landmarks {ears}")));
        let (a, b) = (one(1000, false, true), one(3000, false, true));
        one(1000, true, false);
        found = [a.join().unwrap()[0], b.join().unwrap()[0]];
    });
    driven(&runs, Ekf, true, None, false).say("Ekf, GPS, 4 runs");
    assert!(found[0] < 0.1 && found[1] < 0.1);
}

/// Dropped anywhere near two landmarks, with little idea of the heading, and one reading of each.
/// The truth is drawn from the starting belief, so an honest filter scores 3. `away` moves the
/// whole scene from the origin, which costs digits.
fn dropped<T: Float, F: Filter<3, T, Belief = Gaussian<3, T>>>(filter: F, away: f64, name: &str) -> [f64; 3] {
    let l = T::lit;
    let deviations = [0.5, 0.5, 0.6].map(l);
    let start = Gaussian { mean: [l(away), l(away), l(0.0)].into(), covariance: Matrix::from_diagonal(&deviations.map(|d| d * d).into()) };
    let mut rng = Rng::new(4);
    let (mut score, mut failed) = (Score::default(), 0);
    for _ in 0..4000 {
        let truth = start.sample(&mut rng).unwrap();
        let mut belief = start;
        let done = [[2.0, 0.0], [0.0, 2.0]].iter().try_for_each(|[x, y]| {
            let place = Point2::new(l(*x + away), l(*y + away));
            let sensor = Landmark { place, body_to_sensor: Transform2::new(l(0.0), l(0.0), l(0.0)), range_deviation: l(0.1), bearing_deviation: l(0.03) };
            let reading = sensor.predict(&truth) + Vector::from([rng.gaussian(l(0.0), l(0.1)), rng.gaussian(l(0.0), l(0.03))]);
            filter.update(&mut belief, &sensor, &reading).map(|_| ())
        });
        let sound = done.is_ok() && belief.covariance.cholesky().is_some();
        if !sound { failed += 1; continue; }
        let (mean, covariance) = (belief.mean.map(Float::to_f64), belief.covariance.map(Float::to_f64));
        score.add(500, &truth.map(Float::to_f64), &Gaussian { mean, covariance });
    }
    println!("{failed} of 4000 failed");
    score.say(name)
}

#[test]
fn a_bad_start_makes_both_too_sure() {
    let ekf = dropped::<f64, _>(Ekf, 0.0, "dropped, Ekf");
    let ukf = dropped::<f64, _>(Ukf::default(), 0.0, "dropped, Ukf");
    for away in [0.0, 100.0, 1000.0] {
        for reach in [2f64.sqrt(), 0.1, 1e-3] {
            dropped::<f64, _>(Ukf { reach }, away, &format!("dropped, Ukf, reach {reach:.3}, {away} m away"));
            dropped::<f32, _>(Ukf { reach: reach as f32 }, away, "  the same in f32");
        }
    }
    assert!(ukf[2] < ekf[2] && ukf[2] > 5.0);
}

/// Ten metres ahead with the heading half a radian unsure. Where it ends up is a banana, whose
/// mean and spread have known answers: 10·exp(-σ²/2) ahead, for one.
#[test]
fn driving_with_an_unsure_heading() {
    let sigma = 0.5_f64;
    let ahead = Odometry { pose: Transform3::identity(), twist: Twist3::planar(10.0, 0.0, 0.0), twist_covariance: Matrix::zeros() };
    let start = Gaussian { mean: Vector::zeros(), covariance: Matrix::from_diagonal(&[1e-6, 1e-6, sigma * sigma].into()) };
    let (e1, e2) = ((-sigma * sigma / 2.0).exp(), (-2.0 * sigma * sigma).exp());
    let exact = [10.0 * e1, (50.0 * (1.0 + e2) - 100.0 * e1 * e1).sqrt(), (50.0 * (1.0 - e2)).sqrt()];
    println!("exact       ahead {:.2} ± {:.2} m, across ± {:.2} m", exact[0], exact[1], exact[2]);
    let mut found = vec![];
    let mut one = |name: &str, filter: &dyn Fn(&mut Gaussian<3>)| {
        let mut belief = start;
        filter(&mut belief);
        let d = belief.covariance.diagonal().map(f64::sqrt);
        println!("{name:<11} ahead {:.2} ± {:.2} m, across ± {:.2} m", belief.mean[0], d[0], d[1]);
        found.push([belief.mean[0], d[0], d[1]]);
    };
    let model = DeadReckoning::default();
    one("Ekf", &|b| Ekf.predict(b, &model, &ahead, ms(1000)).unwrap());
    for reach in [2f64.sqrt(), 1e-3] {
        one(&format!("Ukf {reach:.3}"), &|b| Ukf { reach }.predict(b, &model, &ahead, ms(1000)).unwrap());
    }
    let off = |f: &[f64; 3]| f.iter().zip(exact).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    assert!(off(&found[1]) < 0.4 && off(&found[0]) > 1.0);
}
