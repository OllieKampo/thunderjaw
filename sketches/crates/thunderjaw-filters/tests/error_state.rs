//! The error-state filter: its slopes, its noise, and a rover and a quadrotor flown with it.
use thunderjaw_core::*;
use thunderjaw_filters::error_state::{Belief, MeasurementModel, MotionModel, State};
use thunderjaw_filters::{Angles, Antenna, BodyVelocity, DeadReckoning, Ekf, ErrorStateEkf, Filter, Heading, Inertial, Innovation, Navigation, Position};
use thunderjaw_sim::{DiffDrive, Flying, Gps, Imu, Kinematic, Quadrotor, Simulation, WheelOdometry, World};

fn ms(ms: i64) -> Duration { Duration::from_millis(ms) }
fn vector<T: Float>(rng: &mut Rng, size: f64) -> Vector3<T> { Vector3::from_fn(|_, _| rng.gaussian(T::zero(), T::lit(size))) }
fn random_state<T: Float>(rng: &mut Rng) -> Navigation<T> {
    let pose = Transform3::new(Rotation::from_scaled_axis(vector(rng, 1.5)), vector(rng, 5.0));
    Navigation { pose, velocity: vector(rng, 3.0), gyro_bias: vector(rng, 0.01), accelerometer_bias: vector(rng, 0.1) }
}

/// The default slope, by small steps, beside the one written out.
pub struct Steps<M>(M);
impl<T: Float> MotionModel<Navigation<T>, 15, T> for Steps<Inertial<T>> {
    type Control = ImuSample<T>;
    fn predict(&self, s: &Navigation<T>, c: &ImuSample<T>, dt: Duration) -> Navigation<T> { self.0.predict(s, c, dt) }
    fn process_noise(&self, s: &Navigation<T>, c: &ImuSample<T>, dt: Duration) -> Matrix<T, 15, 15> { self.0.process_noise(s, c, dt) }
}
impl<T: Float, M: MeasurementModel<Navigation<T>, 15, 3, T>> MeasurementModel<Navigation<T>, 15, 3, T> for Steps<M> {
    fn predict(&self, s: &Navigation<T>) -> Vector<T, 3> { self.0.predict(s) }
    fn noise(&self) -> Matrix<T, 3, 3> { self.0.noise() }
}

fn slopes<T: Float>() -> [f64; 3] {
    let mut rng = Rng::new(1);
    let mut worst = [0f64; 3];
    for _ in 0..500 {
        let s = random_state::<T>(&mut rng);
        let reading = ImuSample { angular_velocity: vector(&mut rng, 2.0), acceleration: vector(&mut rng, 8.0) };
        let (m, dt) = (Inertial::<T>::default(), ms(10));
        let a = Antenna { arm: vector(&mut rng, 1.0), covariance: Matrix::identity() };
        let b = BodyVelocity { covariance: Matrix::identity() };
        let motion = (m.jacobian(&s, &reading, dt) - Steps(m).jacobian(&s, &reading, dt)).abs().max();
        let antenna = (a.jacobian(&s) - Steps(a).jacobian(&s)).abs().max();
        let body = (b.jacobian(&s) - Steps(b).jacobian(&s)).abs().max();
        for (w, x) in worst.iter_mut().zip([motion, antenna, body]) { *w = w.max(x.to_f64()); }
        let other = random_state::<T>(&mut rng);
        let back = s.plus(&other.minus(&s)).minus(&other).abs().max().to_f64();
        assert!(back < 1e2 * T::default_epsilon().to_f64(), "{back}");
    }
    worst
}

#[test]
fn slopes_match_small_steps() {
    let (a, b) = (slopes::<f64>(), slopes::<f32>());
    println!("worst slope, motion, antenna, body velocity: f64 {a:?} f32 {b:?}");
    assert!(a[0] < 1e-3 && a[1] < 1e-8 && a[2] < 1e-8 && b[0] < 2e-2 && b[1] < 1e-2);
}

/// Three seconds at 10 Hz give the same noise as at 1 kHz.
#[test]
fn noise_does_not_care_about_the_rate() {
    let run = |hz: u32| {
        let model = Inertial::<f64>::default();
        let state = Navigation { pose: Transform3::identity(), velocity: Vector3::zeros(), gyro_bias: Vector3::zeros(), accelerometer_bias: Vector3::zeros() };
        let mut belief = Belief { state, covariance: Matrix::<f64, 15, 15>::zeros() };
        let still = ImuSample { angular_velocity: Vector3::zeros(), acceleration: Vector3::z() * GRAVITY };
        for _ in 0..hz * 3 { ErrorStateEkf.predict(&mut belief, &model, &still, Duration::from_hz(hz)).unwrap(); }
        belief.covariance.diagonal().map(f64::sqrt)
    };
    let (slow, quick) = (run(10), run(1000));
    println!("10 Hz place {:.6} turn {:.6} speed {:.6}; 1 kHz {:.6} {:.6} {:.6}", slow[0], slow[3], slow[6], quick[0], quick[3], quick[6]);
    for i in 0..15 { assert!((slow[i] / quick[i] - 1.0).abs() < 0.02, "{i} {} {}", slow[i], quick[i]); }
}

/// A flat state is a special case: with `plus` and `minus` written for x, y, heading, the
/// error-state filter gives what `Ekf` gives, to the last digits.
#[derive(Clone, Copy)]
struct Planar(Vector<f64, 3>);
impl State<3> for Planar {
    fn plus(&self, change: &Vector<f64, 3>) -> Self { let mut x = self.0 + change; x[2] = wrap_angle(x[2]); Self(x) }
    fn minus(&self, from: &Self) -> Vector<f64, 3> { let mut x = self.0 - from.0; x[2] = wrap_angle(x[2]); x }
}
impl MotionModel<Planar, 3> for DeadReckoning {
    type Control = Odometry;
    fn predict(&self, s: &Planar, c: &Odometry, dt: Duration) -> Planar { Planar(Vector::zeros()).plus(&thunderjaw_filters::MotionModel::predict(self, &s.0, c, dt)) }
    fn process_noise(&self, s: &Planar, c: &Odometry, dt: Duration) -> Matrix<f64, 3, 3> { thunderjaw_filters::MotionModel::process_noise(self, &s.0, c, dt) }
    fn jacobian(&self, s: &Planar, c: &Odometry, dt: Duration) -> Matrix<f64, 3, 3> { thunderjaw_filters::MotionModel::jacobian(self, &s.0, c, dt) }
}
impl MeasurementModel<Planar, 3, 2> for Position<2> {
    fn predict(&self, s: &Planar) -> Vector<f64, 2> { s.0.xy() }
    fn noise(&self) -> Matrix<f64, 2, 2> { self.covariance }
}
#[test]
fn a_flat_state_is_a_special_case() {
    let mut rng = Rng::new(3);
    let start = Matrix::<f64, 3, 3>::identity();
    let (mut a, mut b) = (Gaussian { mean: Vector::zeros(), covariance: start }, Belief { state: Planar(Vector::zeros()), covariance: start });
    let mut worst = 0.0_f64;
    for step in 0..5000 {
        let twist = Twist3::planar(rng.uniform(), 0.0, rng.uniform::<f64>() - 0.3);
        let wheels = Odometry { pose: Transform3::identity(), twist, twist_covariance: Matrix::identity() * 1e-3 };
        Ekf.predict(&mut a, &DeadReckoning::default(), &wheels, ms(20)).unwrap();
        ErrorStateEkf.predict(&mut b, &DeadReckoning::default(), &wheels, ms(20)).unwrap();
        if step % 10 == 0 {
            let fix = a.mean.xy() + Vector2::new(rng.gaussian(0.0, 1.0), rng.gaussian(0.0, 1.0));
            let sensor = Position { covariance: Matrix::identity() };
            Ekf.update(&mut a, &sensor, &fix).unwrap();
            ErrorStateEkf.update(&mut b, &sensor, &fix).unwrap();
        }
        worst = worst.max(Planar(a.mean).minus(&b.state).abs().max()).max((a.covariance - b.covariance).abs().max());
    }
    println!("flat state, Ekf beside the error-state filter: {worst:.1e}");
    assert!(worst < 1e-10);
}

// --- simulated flights and drives

pub struct Flight { pub imu: Vec<ImuSample>, pub truth: Vec<(Transform3, Vector3<f64>)>, pub gps: Vec<Option<PositionFix>>, pub wheels: Vec<Option<Odometry>> }
pub const ARM: [f64; 3] = [0.3, 0.0, 0.2];

/// Ten seconds of standing still first when `rest` is set. IMU at 100 Hz, GPS at 5, wheels at 50.
pub fn run(seed: u64, seconds: usize, fly: bool, noisy: bool) -> Flight {
    let mut s = Simulation::new(World::new(), ms(2), seed);
    let mut rng = Rng::new(seed ^ 0x77);
    let heading = 6.0 * rng.uniform::<f64>() - 3.0;
    let start = Transform3::new(Rotation::from_euler_angles(0.0, 0.0, heading), Vector3::new(0.0, 0.0, if fly { 20.0 } else { 0.0 }));
    let robot = if fly { s.add_robot("quad", Flying::new(Quadrotor::default(), start)) } else { s.add_robot("rover", Kinematic::new(DiffDrive::default(), start)) }.unwrap();
    let o = Transform3::identity();
    let imu = s.mount(robot, "imu", o, 100.0, if noisy { Imu::default() } else { Imu::perfect() }).unwrap();
    let gps = s.mount(robot, "gps", Transform3::from_translation(ARM[0], ARM[1], ARM[2]), 5.0, Gps::default()).unwrap();
    let wheels = (!fly).then(|| s.mount(robot, "wheels", o, 50.0, WheelOdometry::default()).unwrap());
    let mut flight = Flight { imu: vec![], truth: vec![], gps: vec![], wheels: vec![] };
    let (mut fix, mut rolled) = (None, None);
    for step in 0..seconds * 500 {
        if step % 1000 == 0 && step >= 1000 {
            let mut u = |size: f64| size * (2.0 * rng.uniform::<f64>() - 1.0);
            let order = if fly { VelocityCommand { forward: u(4.0), sideways: u(4.0), up: u(1.0), turn: u(1.0) } } else { VelocityCommand { forward: 0.5 + u(0.5), turn: u(1.0), ..Default::default() } };
            s.send(robot, Action::Velocity(order)).unwrap();
        }
        let report = s.step().unwrap().clone();
        for r in report.readings_of(gps) { fix = Some(*r.value); }
        if let Some(wheels) = wheels { for r in report.readings_of(wheels) { rolled = Some(*r.value); } }
        if let Some(r) = report.readings_of(imu).next() {
            let state = s.robot(robot).unwrap().state();
            flight.imu.push(*r.value);
            flight.truth.push((state.pose, state.velocity()));
            flight.gps.push(fix.take());
            flight.wheels.push(rolled.take());
        }
    }
    flight
}

/// A perfect IMU is undone exactly: adding its readings up gives back the flight.
#[test]
fn a_perfect_imu_gives_the_flight_back() {
    for fly in [false, true] {
        let flight = run(5, 60, fly, false);
        let model = Inertial::<f64>::default();
        let (pose, velocity) = flight.truth[0];
        let mut state = Navigation { pose, velocity, gyro_bias: Vector3::zeros(), accelerometer_bias: Vector3::zeros() };
        let mut worst = [0.0_f64; 2];
        for (reading, truth) in flight.imu.iter().zip(&flight.truth).skip(1) {
            state = model.predict(&state, reading, ms(10));
            worst[0] = worst[0].max((state.pose.translation - truth.0.translation).norm());
            worst[1] = worst[1].max((state.pose.rotation.inverse() * truth.0.rotation).angle());
        }
        println!("perfect IMU, {}: {:.4} m and {:.1e} rad after a minute", if fly { "quadrotor" } else { "rover" }, worst[0], worst[1]);
        assert!(worst[0] < 0.2 && worst[1] < 1e-6);
    }
}

#[derive(Default, Clone, Copy)]
struct Score { place: f64, turn: f64, tilt: f64, all: f64, seen: f64, readings: f64, count: f64 }
impl Score {
    fn add(&mut self, belief: &Belief<Navigation, 15>, truth: &(Transform3, Vector3<f64>)) {
        let s = &belief.state;
        let there = Navigation { pose: truth.0, velocity: truth.1, ..*s };
        let off = there.minus(s).fixed_rows::<9>(0).into_owned();
        let p = belief.covariance.fixed_view::<9, 9>(0, 0).into_owned();
        self.all += off.dot(&p.cholesky().unwrap().solve(&off));
        self.place += off.fixed_rows::<3>(0).norm_squared();
        self.turn += off.fixed_rows::<3>(3).norm_squared();
        let up = |r: &Rotation<f64>| r.inverse() * Vector3::z();
        self.tilt += up(&s.pose.rotation).angle(&up(&truth.0.rotation)).powi(2);
        self.count += 1.0;
    }
    fn say(&self, name: &str) {
        let r = |x: f64| (x / self.count).sqrt();
        println!("{name:<52} {:.3} m  {:.4} rad  tilt {:.5} rad  surprise {:.2} of 9", r(self.place), r(self.turn), r(self.tilt), self.all / self.count);
    }
}

fn follow(flights: &[Flight], start_heading: f64, wheels: bool, heading: Option<f64>, arm: bool, from: usize) -> Score {
    let mut score = Score::default();
    let mut rng = Rng::new(9);
    for flight in flights {
        let model = Inertial::<f64>::default();
        // Two seconds of standing still, averaged.
        let mean = |f: fn(&ImuSample) -> Vector3<f64>| flight.imu[..200].iter().map(f).sum::<Vector3<f64>>() / 200.0;
        let rest = ImuSample { angular_velocity: mean(|r| r.angular_velocity), acceleration: mean(|r| r.acceleration) };
        let truth = flight.truth[199].0;
        let near = truth.to_planar().angle + rng.gaussian(0.0, start_heading);
        let first = PositionFix { position: Point3::from(truth.translation + vector(&mut rng, 1.0)), covariance: Matrix::identity() };
        let mut belief = model.at_rest(&rest, &first, near, start_heading);
        for i in 200..flight.imu.len() {
            ErrorStateEkf.predict(&mut belief, &model, &flight.imu[i], ms(10)).unwrap();
            if let Some(fix) = &flight.gps[i] {
                let (sensor, place) = Antenna::of(fix, if arm { ARM.into() } else { Vector3::zeros() });
                let told: Innovation<3> = ErrorStateEkf.update(&mut belief, &sensor, &place).unwrap();
                score.seen += told.distance_squared; score.readings += 1.0;
                if let Some(deviation) = heading {
                    let reading = [truth_heading(&flight.truth[i].0) + rng.gaussian(0.0, deviation)].into();
                    ErrorStateEkf.update(&mut belief, &Heading { deviation }, &reading).unwrap();
                }
            }
            if let (true, Some(rolled)) = (wheels, &flight.wheels[i]) {
                let (sensor, speed) = BodyVelocity::of(rolled);
                ErrorStateEkf.update(&mut belief, &sensor, &speed).unwrap();
            }
            if i >= from { score.add(&belief, &flight.truth[i]); }
        }
    }
    score
}
fn truth_heading(pose: &Transform3) -> f64 { pose.to_planar().angle }

#[test]
fn rover_and_quadrotor_are_found() {
    let rovers: Vec<_> = (0..40).map(|seed| run(seed, 60, false, true)).collect();
    let quads: Vec<_> = (0..40).map(|seed| run(seed, 60, true, true)).collect();
    let mut all = vec![];
    for (name, wheels, spread) in [("rover, IMU and GPS", false, 0.3), ("rover, IMU, GPS and wheels", true, 0.3), ("rover, the same, start 1 rad off", true, 1.0)] {
        let score = follow(&rovers, spread, wheels, None, true, 1200); score.say(name); all.push(score.all / score.count);
    }
    for (name, spread, heading) in [("quadrotor, IMU and GPS", 0.3, None), ("quadrotor, the same, start 1 rad off", 1.0, None), ("quadrotor, IMU, GPS and compass", 0.3, Some(0.05))] {
        let score = follow(&quads, spread, false, heading, true, 1200); score.say(name); all.push(score.all / score.count);
    }
    follow(&rovers, 0.3, true, None, false, 1200).say("rover, antenna taken to sit on the IMU");
    println!("{all:?}");
}

#[test]
fn a_wrong_reading_changes_nothing() {
    let model = Inertial::<f64>::default();
    let still = ImuSample { angular_velocity: Vector3::zeros(), acceleration: Vector3::z() * GRAVITY };
    let fix = PositionFix { position: Point3::origin(), covariance: Matrix::identity() };
    let belief = model.at_rest(&still, &fix, 0.0, 0.1);
    let mut b = belief;
    let nan = ImuSample { acceleration: Vector3::new(f64::NAN, 0.0, 0.0), ..still };
    assert!(ErrorStateEkf.predict(&mut b, &model, &nan, ms(10)).is_err() && b == belief);
    assert!(ErrorStateEkf.predict(&mut b, &model, &still, ms(-10)).is_err() && b == belief);
    let (sensor, _) = Antenna::of(&fix, Vector3::zeros());
    assert!(ErrorStateEkf.update(&mut b, &sensor, &[f64::NAN, 0.0, 0.0].into()).is_err() && b == belief);
    assert_eq!(<Heading as MeasurementModel<Navigation, 15, 1>>::angles(&Heading { deviation: 0.1 }), Angles::at(&[0]));
}
