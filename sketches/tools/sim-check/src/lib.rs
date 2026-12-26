//! One busy run, so that two platforms can compare fingerprints.
use thunderjaw_core::*;
use thunderjaw_sim::*;

pub fn busy_run() -> (u64, u64) { (busy::<f64>(), busy::<f32>()) }

pub fn busy<T: Float>() -> u64 {
    let l = T::lit;
    let hall = WorldGen { place: Place::Hall { crates: 60 }, size: [20.0, 20.0], seed: 3, robot_radius: 0.3 };
    let hall = hall.build().expect("seed 3 has a way through");
    let mut s = Simulation::<T>::new(hall.world, Duration::from_millis(2), 7);
    let start = |x: f64, y: f64, z: f64| Transform3::from_translation(l(x), l(y), l(z));
    let a = s.add_robot("rover", Kinematic::new(DiffDrive::default(), start(0.8, 0.8, 0.0))).unwrap();
    let b = s.add_robot("car", Kinematic::new(Ackermann::default(), start(1.6, 0.8, 0.0))).unwrap();
    let c = s.add_robot("crab", Kinematic::new(Omni::default(), start(0.8, 1.6, 0.0))).unwrap();
    let d = s.add_robot("drone", Flying::new(Quadrotor::default(), start(1.6, 1.6, 1.5))).unwrap();
    for i in 0..5 {
        s.add_target(Point3::new(l(i as f64), l(3.0), l(0.0)), Vector3::new(l(0.5), l(0.2), l(0.0)), TargetMotion::Wander { turn: l(0.1), push: l(0.2) });
    }
    let c0 = |t, x, y| (Duration::from_millis(t), Point3::new(l(x), l(y), l(0.0)));
    s.add_mover(Figure::Person { height: l(1.75) }, Route::Corners { corners: vec![c0(0, 10.0, 2.0), c0(8000, 2.0, 2.0), c0(16000, 10.0, 2.0)], looped: true }, l(0.7));
    let mut rng = Rng::new(11);
    let mut hash = 0u64;
    for step in 0..15_000 {
        if step % 500 == 0 {
            for robot in [a, b, c, d] {
                let mut u = |m: f64| l(m * (2.0 * rng.uniform::<f64>() - 1.0));
                let order = VelocityCommand { forward: u(1.0), sideways: u(1.0), up: u(0.4), turn: u(1.5) };
                s.send(robot, Action::Velocity(order)).unwrap();
            }
        }
        s.step().unwrap();
        hash = hash.rotate_left(1) ^ s.fingerprint();
    }
    hash
}

/// The same idea for the sensors: every kind of them on one robot, with every fault on. The
/// text form of a number is exact, so hashing it catches a difference in the last bit.
pub fn sensors<T: Float>() -> u64 {
    let l = T::lit;
    let hall = WorldGen { place: Place::Hall { crates: 60 }, size: [20.0, 20.0], seed: 3, robot_radius: 0.3 };
    let hall = hall.build().expect("seed 3 has a way through");
    let mut s = Simulation::<T>::new(hall.world, Duration::from_millis(2), 7);
    let at = |x: f64, y: f64, z: f64| Transform3::from_translation(l(x), l(y), l(z));
    let r = s.add_robot("rover", Kinematic::new(DiffDrive::default(), at(0.8, 0.8, 0.0))).unwrap();
    for i in 0..5 {
        let place = |x: f64, y: f64| Point3::new(l(x), l(y), l(0.5));
        s.add_target(place(i as f64 * 4.0, 5.0), Vector3::new(l(0.2), l(0.1), l(0.0)), TargetMotion::Wander { turn: l(0.1), push: l(0.2) });
        s.add_landmark(place(4.0, i as f64 * 4.0));
    }
    let slip = Some(Slip { every: l(2.0), length: l(0.3), extra: l(0.3) });
    let drift = Some(GpsDrift { size: l(1.0), memory: Duration::from_secs(10.0), jump: l(3.0), jump_every: Duration::from_secs(5.0) });
    let sweep = Duration::from_millis(100);
    let up = at(0.1, 0.0, 0.4);
    let faults = Faults { delay: Duration::from_millis(5), jitter: Duration::from_millis(20), loss: l(0.05) };
    macro_rules! mount { ($($name:literal $hz:literal $sensor:expr;)*) => { $(
        let id = s.mount(r, $name, up, $hz, $sensor).unwrap(); s.set_faults(id, faults);
    )* } }
    mount! {
        "wheels" 50.0 WheelOdometry { slip, ..Default::default() };
        "imu" 250.0 Imu::default();
        "gps" 5.0 Gps { drift, ..Default::default() };
        "lidar" 10.0 Lidar2 { sweep, ..Default::default() };
        "lidar3" 5.0 Lidar3 { sweep, ..Default::default() };
        "camera" 5.0 DepthCamera::default();
        "radar" 10.0 Detector::default();
        "ears" 10.0 BeaconReceiver::default();
    }
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    for step in 0..5_000 {
        if step % 1000 == 0 {
            let order = VelocityCommand { forward: l(0.6), turn: l(0.4 - step as f64 * 2e-4), ..Default::default() };
            s.send(r, Action::Velocity(order)).unwrap();
        }
        for (from, reading) in &s.step().unwrap().readings {
            for byte in format!("{from} {reading:?}").bytes() {
                hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3);
            }
        }
    }
    hash
}

#[unsafe(no_mangle)]
pub extern "C" fn sensors_f64() -> u64 { sensors::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn sensors_f32() -> u64 { sensors::<f32>() }
#[unsafe(no_mangle)]
pub extern "C" fn busy_f64() -> u64 { busy::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn busy_f32() -> u64 { busy::<f32>() }

/// Everything a scenario file can hold: each robot, each sensor with every fault, both kinds of
/// mover, targets, landmarks, a script and pass conditions, in odd numbers that no decimal ends.
pub fn everything<T: Float>() -> Scenario<T> {
    let l = T::lit;
    let third = |x: f64| l(x / 3.0);
    let mut s = Scenario::<T> { seed: 7, duration: Duration::from_millis(4000), ..Default::default() };
    s.world.generate = Some(WorldGen { place: Place::Hall { crates: 20 }, size: [20.0, 20.0], seed: 3, robot_radius: 0.3 });
    s.world.add(Shape::Sphere { radius: third(1.0) }, At { x: l(5.0), y: third(20.0), z: l(1.0), ..At::default() });
    let rover = s.add_robot("rover", DiffDrive { wheel_base: l(0.3), ..Default::default() }, At::new(l(0.8), l(0.8), third(1.0)));
    let faults = Faults { delay: Duration::from_millis(5), jitter: Duration::from_millis(20), loss: third(0.1) };
    let up = At { x: l(0.1), z: l(0.4), pitch: third(-0.1), ..At::default() };
    let sweep = Duration::from_millis(100);
    let slip = Some(Slip { every: l(2.0), length: l(0.3), extra: l(0.3) });
    let drift = Some(GpsDrift { size: l(1.0), memory: Duration::from_secs(10.0), jump: l(3.0), jump_every: Duration::from_secs(5.0) });
    let outages = vec![Outage::During { from: Time::from_nanos(1_000_000_000), to: Time::from_nanos(2_000_000_000) }];
    rover.mount("wheels", WheelOdometry { slip, ..Default::default() }, 50.0, At::default()).faults = faults;
    rover.mount("imu", Imu::default(), 250.0, At::default()).faults = faults;
    rover.mount("gps", Gps { drift, outages, ..Default::default() }, 5.0, up).faults = faults;
    rover.mount("lidar", Lidar2 { sweep, ..Default::default() }, 10.0, up).faults = faults;
    rover.mount("lidar3", Lidar3 { beams: 60, ..Default::default() }, 2.0, up).faults = faults;
    let small = CameraIntrinsics { width: 32, height: 24, focal: [l(30.0); 2], centre: [l(15.5), l(11.5)] };
    rover.mount("camera", DepthCamera { camera: small, ..Default::default() }, 2.0, up).faults = faults;
    rover.mount("radar", Detector::default(), 10.0, up).faults = faults;
    rover.mount("ears", BeaconReceiver::default(), 10.0, up).faults = faults;
    s.add_robot("car", Ackermann::default(), At::new(l(1.6), l(0.8), l(0.0)));
    s.add_robot("crab", Omni::default(), At::new(l(0.8), l(1.6), l(0.0)));
    s.add_robot("drone", Quadrotor::default(), At { x: l(1.6), y: l(1.6), z: l(1.5), ..At::default() })
        .mount("imu", Imu::default(), 250.0, At::default());
    for i in 0..5 {
        let place = |x: f64, y: f64| Point3::new(third(x), l(y), l(0.5));
        s.targets.push(TargetSpec { position: place(i as f64 * 10.0, 5.0), velocity: Vector3::new(l(0.2), l(0.1), l(0.0)), motion: TargetMotion::Wander { turn: l(0.1), push: l(0.2) } });
        s.landmarks.push(place(10.0, i as f64 * 4.0));
    }
    let corner = |t, x, y| (Duration::from_millis(t), Point3::new(l(x), l(y), l(0.0)));
    let route = |x: f64| Route::Corners { corners: vec![corner(0, x, 2.0), corner(3000, 2.0, 2.0), corner(6000, x, 2.0)], looped: true };
    s.movers.push(MoverSpec { figure: FigureSpec::Person { height: l(1.75) }, route: route(4.0), reactivity: l(0.7) });
    let door = SolidSpec { shape: Shape::Box { size: Vector3::new(l(1.0), l(0.1), l(2.0)) }, at: At { z: l(1.0), ..At::default() } };
    s.movers.push(MoverSpec { figure: FigureSpec::Solid(door), route: route(9.0), reactivity: l(0.0) });
    for (i, robot) in ["rover", "car", "crab", "drone"].into_iter().enumerate() {
        let order = VelocityCommand { forward: l(0.6), turn: third(i as f64), up: l(0.1), ..Default::default() };
        s.cue(Duration::from_millis(100 * i as i64), robot, Order::Velocity(order));
        s.cue(Duration::from_millis(3000), robot, Order::Stop);
    }
    let measure = Measure::Distance { robot: "rover".into(), to: Point3::new(l(2.0), l(1.0), l(0.0)) };
    let because = Some("a made-up limit".to_owned());
    s.pass.push(Check { name: "gets there".into(), measure, at_most: Some(third(10.0)), at_least: None, when: When::AtEnd, because });
    s
}

/// The whole log of that run, as one number.
pub fn logged<T: Float>() -> u64 {
    use std::sync::{Arc, Mutex};
    struct Bytes(Arc<Mutex<Vec<u8>>>);
    impl std::io::Write for Bytes {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> { self.0.lock().unwrap().write(bytes) }
        fn flush(&mut self) -> std::io::Result<()> { Ok(()) }
    }
    let bytes = Arc::new(Mutex::new(vec![]));
    let mut run = Run::new(everything::<T>()).unwrap();
    run.record(Bytes(bytes.clone()), Keep::default()).unwrap();
    run.finish().unwrap();
    // Between the header, which says what machine it was, and the index, which counts from the
    // start of the file.
    let bytes = bytes.lock().unwrap();
    let header = u32::from_le_bytes(bytes[9..13].try_into().unwrap()) as usize + 13;
    let index = u64::from_le_bytes(bytes[bytes.len() - 13..bytes.len() - 5].try_into().unwrap()) as usize;
    bytes[header..index].iter().fold(0xcbf2_9ce4_8422_2325, |sum: u64, byte| (sum ^ u64::from(*byte)).wrapping_mul(0x0100_0000_01b3))
}

#[unsafe(no_mangle)]
pub extern "C" fn logged_f64() -> u64 { logged::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn logged_f32() -> u64 { logged::<f32>() }

/// Every filter and every ready-made model on readings from the simulator, with each belief
/// hashed after each step.
pub fn filtered<T: Float>() -> u64 {
    use thunderjaw_filters::{BodySpeed, DeadReckoning, Ekf, Filter, Landmark, Position, TurnRate, Ukf, Unicycle, ConstantVelocity, KalmanFilter};
    let l = T::lit;
    let mut s = Simulation::<T>::new(World::new(), Duration::from_millis(2), 7);
    let at = |x: f64, y: f64| Transform3::from_translation(l(x), l(y), l(0.0));
    let r = s.add_robot("rover", Kinematic::new(DiffDrive::default(), at(0.0, 0.0))).unwrap();
    let place = |i: u32| Point3::new(l(3.0 * f64::from(i % 2)), l(2.0 * f64::from(i)), l(0.0));
    for i in 0..4 { s.add_landmark(place(i)); }
    let wheels = s.mount(r, "wheels", at(0.0, 0.0), 50.0, WheelOdometry::default()).unwrap();
    let imu = s.mount(r, "imu", at(0.0, 0.0), 50.0, Imu::default()).unwrap();
    let gps = s.mount(r, "gps", at(0.0, 0.0), 5.0, Gps::default()).unwrap();
    let ears = s.mount(r, "ears", at(0.0, 0.0), 5.0, BeaconReceiver::default()).unwrap();
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |numbers: &[T]| for number in numbers {
        for byte in number.to_f64().to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3); }
    };
    let dt = Duration::from_millis(20);
    let start = |s: f64| s * s;
    let mut a = Gaussian::<3, T> { mean: Vector::zeros(), covariance: Matrix::identity() * l(start(0.5)) };
    let mut b = a;
    let mut c = Gaussian::<5, T> { mean: Vector::zeros(), covariance: Matrix::identity() * l(start(0.5)) };
    let mut d = Gaussian::<4, T> { mean: Vector::zeros(), covariance: Matrix::identity() * l(start(0.5)) };
    let (ukf, drive, line) = (Ukf::<T>::default(), DeadReckoning::default(), ConstantVelocity::<2, T> { wander: l(1.0) });
    for step in 0..30_000 {
        if step % 1000 == 0 {
            let order = VelocityCommand { forward: l(0.6), turn: l(0.4 - step as f64 * 2e-5), ..Default::default() };
            s.send(r, Action::Velocity(order)).unwrap();
        }
        let report = s.step().unwrap();
        for reading in report.readings_of(wheels) {
            Ekf.predict(&mut a, &drive, reading.value, dt).unwrap();
            ukf.predict(&mut b, &drive, reading.value, dt).unwrap();
            Ekf.predict(&mut c, &Unicycle::default(), &(), dt).unwrap();
            KalmanFilter.predict(&mut d, &line, &(), dt).unwrap();
            let (model, speeds) = BodySpeed::of(reading.value);
            Ekf.update(&mut c, &model, &speeds).unwrap();
        }
        for reading in report.readings_of(imu) {
            Ekf.update(&mut c, &TurnRate { deviation: l(0.005) }, &[reading.value.angular_velocity.z].into()).unwrap();
        }
        for reading in report.readings_of(gps) {
            let (model, fix) = Position::<2, T>::of(reading.value);
            Ekf.update(&mut a, &model, &fix).unwrap();
            ukf.update(&mut b, &model, &fix).unwrap();
            KalmanFilter.update(&mut d, &model, &fix).unwrap();
        }
        for heard in report.readings_of(ears).flat_map(|reading| reading.value) {
            let (model, reading) = Landmark::of(heard, place(heard.landmark).xy(), Transform2::new(l(0.0), l(0.0), l(0.0)));
            Ekf.update(&mut a, &model, &reading).unwrap();
            ukf.update(&mut b, &model, &reading).unwrap();
            let seen = Ekf.update(&mut c, &model, &reading).unwrap();
            add(&[seen.log_likelihood]);
        }
        if step % 10 == 9 {
            for belief in [a, b] { add(belief.mean.as_slice()); add(belief.covariance.as_slice()); }
            add(c.mean.as_slice()); add(c.covariance.as_slice()); add(d.mean.as_slice()); add(d.covariance.as_slice());
        }
    }
    hash
}

/// The rover followed with the other filters: error-state, particles, attitude and low-pass.
pub fn others<T: Float>() -> u64 {
    use thunderjaw_filters::{Angles, Antenna, Attitude, BodyVelocity, ComplementaryAttitude, DeadReckoning, ErrorStateEkf, Filter, Inertial, Landmark, LowPass, ParticleFilter, Resampling};
    let l = T::lit;
    let mut s = Simulation::<T>::new(World::new(), Duration::from_millis(2), 11);
    let at = |x: f64, y: f64| Transform3::from_translation(l(x), l(y), l(0.0));
    let r = s.add_robot("rover", Kinematic::new(DiffDrive::default(), at(0.0, 0.0))).unwrap();
    let place = |i: u32| Point3::new(l(3.0 * f64::from(i % 2)), l(2.0 * f64::from(i)), l(0.0));
    for i in 0..4 { s.add_landmark(place(i)); }
    let wheels = s.mount(r, "wheels", at(0.0, 0.0), 50.0, WheelOdometry::default()).unwrap();
    let imu = s.mount(r, "imu", at(0.0, 0.0), 100.0, Imu::default()).unwrap();
    let gps = s.mount(r, "gps", at(0.3, 0.0), 5.0, Gps::default()).unwrap();
    let ears = s.mount(r, "ears", at(0.0, 0.0), 5.0, BeaconReceiver::default()).unwrap();
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |numbers: &[T]| for number in numbers {
        for byte in number.to_f64().to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3); }
    };
    let model = Inertial::<T>::default();
    let still = ImuSample { angular_velocity: Vector3::zeros(), acceleration: Vector3::z() * l(GRAVITY) };
    let fix = PositionFix { position: Point3::origin(), covariance: Matrix::identity() };
    let mut whole = model.at_rest(&still, &fix, l(0.1), l(0.2));
    let guess = Gaussian::<3, T> { mean: Vector::zeros(), covariance: Matrix::identity() * l(0.25) };
    let crowds = [Resampling::Systematic, Resampling::Stratified, Resampling::Multinomial].map(|resampling| ParticleFilter { count: 200, resampling, ..Default::default() });
    let mut beliefs = crowds.map(|filter| filter.start(&guess, Angles::at(&[2])).unwrap());
    let (level, calm) = (ComplementaryAttitude::<T>::default(), LowPass { cutoff: l(3.0) });
    let (mut attitude, mut smooth) = (Attitude::default(), None);
    for step in 0..20_000 {
        if step % 1000 == 0 {
            let order = VelocityCommand { forward: l(0.6), turn: l(0.4 - step as f64 * 3e-5), ..Default::default() };
            s.send(r, Action::Velocity(order)).unwrap();
        }
        let report = s.step().unwrap();
        for reading in report.readings_of(imu) {
            let dt = Duration::from_millis(10);
            ErrorStateEkf.predict(&mut whole, &model, reading.value, dt).unwrap();
            level.step(&mut attitude, reading.value, None, dt).unwrap();
            add(calm.step(&mut smooth, reading.value.acceleration, dt).unwrap().as_slice());
        }
        for reading in report.readings_of(wheels) {
            let (sensor, speed) = BodyVelocity::of(reading.value);
            ErrorStateEkf.update(&mut whole, &sensor, &speed).unwrap();
            for (filter, belief) in crowds.iter().zip(&mut beliefs) {
                filter.predict(belief, &DeadReckoning::default(), reading.value, Duration::from_millis(20)).unwrap();
            }
        }
        for reading in report.readings_of(gps) {
            let (sensor, place) = Antenna::of(reading.value, Vector3::new(l(0.3), l(0.0), l(0.0)));
            add(&[ErrorStateEkf.update(&mut whole, &sensor, &place).unwrap().log_likelihood]);
        }
        for heard in report.readings_of(ears).flat_map(|reading| reading.value) {
            let (sensor, reading) = Landmark::of(heard, place(heard.landmark).xy(), Transform2::identity());
            for (filter, belief) in crowds.iter().zip(&mut beliefs) {
                add(&[filter.update(belief, &sensor, &reading).unwrap().log_likelihood]);
            }
        }
        if step % 50 == 49 {
            add(whole.state.pose.translation.as_slice()); add(whole.state.pose.rotation.coords.as_slice());
            add(whole.state.velocity.as_slice()); add(whole.covariance.as_slice()); add(attitude.rotation.coords.as_slice());
            for (filter, belief) in crowds.iter().zip(&beliefs) {
                let found = filter.summary(belief);
                add(found.mean.as_slice()); add(found.covariance.as_slice());
            }
        }
    }
    hash
}

#[unsafe(no_mangle)]
pub extern "C" fn others_f64() -> u64 { others::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn others_f32() -> u64 { others::<f32>() }

#[unsafe(no_mangle)]
pub extern "C" fn filtered_f64() -> u64 { filtered::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn filtered_f32() -> u64 { filtered::<f32>() }

/// A crowd followed from a moving rover, with each model, two filters and both solvers.
pub fn tracked<T: Float>() -> u64 {
    use thunderjaw_filters::{ConstantAcceleration, ConstantVelocity, CoordinatedTurn, Ekf, Ukf};
    use thunderjaw_sim::{Detector, TargetMotion};
    use thunderjaw_tracking::{Assignment, Greedy, TargetModel, Tracker, Tracks};
    let l = T::lit;
    let mut s = Simulation::<T>::new(World::new(), Duration::from_millis(10), 21);
    let mount = Transform3::from_translation(l(0.2), l(0.0), l(1.0));
    let r = s.add_robot("rover", Kinematic::new(DiffDrive::default(), Transform3::identity())).unwrap();
    s.send(r, Action::Velocity(VelocityCommand { forward: l(0.5), turn: l(0.3), ..Default::default() })).unwrap();
    for i in 0..12 {
        let (row, column) = (f64::from(i / 4), f64::from(i % 4));
        let place = Point3::new(l(column * 4.0 - 6.0), l(row * 4.0 - 4.0), l(0.5 * column));
        s.add_target(place, Vector3::new(l(0.5 - 0.3 * row), l(0.4 - 0.2 * column), l(0.0)), TargetMotion::Wander { turn: l(0.1 * row), push: l(0.2) });
    }
    let detector = Detector::<T> { false_alarms: l(10.0), ..Default::default() };
    let clutter = detector.clutter();
    let radar = s.mount(r, "radar", mount, 10.0, detector).unwrap();
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;

    fn go<const N: usize, const D: usize, T: Float, P: TargetModel<N, D, T>, F: thunderjaw_filters::Filter<N, T>, A: Assignment<T>>(
        hash: &mut u64, tracker: &Tracker<P, F, A, T>, tracks: &mut Tracks<F::Belief, T>, time: Time, seen: &[Detection<T>],
    ) {
        let mut add = |number: u64| for byte in number.to_le_bytes() { *hash = (*hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3); };
        for id in tracker.step(tracks, time, seen).unwrap() { add(u64::from(id.0)); }
        for object in tracks.objects() {
            let numbers = object.position.iter().chain(object.velocity.iter()).chain(object.covariance.iter());
            numbers.for_each(|number| add(number.to_f64().to_bits()));
        }
    }
    let line = Tracker { clutter, ..Tracker::<_, _, _, T>::new(ConstantVelocity::<2, T> { wander: l(0.3) }) };
    let greedy = line.with_solver(Greedy);
    let sigma = line.with_filter(Ukf::<T>::default());
    let turn = Tracker { clutter, ..Tracker::<_, Ekf, _, T>::new(CoordinatedTurn { wander: l(0.3), turn_wander: l(0.2) }) };
    let space = Tracker { clutter: clutter * l(0.2), ..Tracker::<_, _, _, T>::new(ConstantAcceleration::<3, T> { wander: l(0.5) }) };
    let (mut a, mut b, mut c, mut d, mut e) = (Tracks::new(), Tracks::new(), Tracks::new(), Tracks::new(), Tracks::new());
    for _ in 0..6_000 {
        s.step().unwrap();
        let report = s.report();
        for reading in report.readings_of(radar) {
            let world_to_radar = s.robot(r).unwrap().state().pose * mount;
            let seen: Vec<_> = reading.value.iter().map(|found| found.to_parent(&world_to_radar)).collect();
            go(&mut hash, &line, &mut a, reading.time, &seen);
            go(&mut hash, &greedy, &mut b, reading.time, &seen);
            go(&mut hash, &sigma, &mut c, reading.time, &seen);
            go(&mut hash, &turn, &mut d, reading.time, &seen);
            go(&mut hash, &space, &mut e, reading.time, &seen);
        }
    }
    hash
}

#[unsafe(no_mangle)]
pub extern "C" fn tracked_f64() -> u64 { tracked::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn tracked_f32() -> u64 { tracked::<f32>() }

/// Every search of the lab on one small problem: each setting it tried and each score, in order.
pub fn tuned() -> u64 {
    use thunderjaw_lab::*;
    let mut hash = 0u64;
    let searches: [Method; 6] = [Random {}.into(), Grid { steps: 2 }.into(), Halving::default().into(), CmaEs::default().into(), Bayes { batch: 2, ..Default::default() }.into(), Pareto::default().into()];
    for search in searches {
        let space = Space::new().real("x", -1.0, 2.0).log("y", 0.01, 100.0).whole("n", 1, 12);
        let mut goals = vec![Goal::least("off")];
        if matches!(search, Method::Pareto(_)) { goals.push(Goal::least("cost")) }
        let e = Experiment { seeds: 6, budget: 600, fresh: 6, goals, search, ..Experiment::new("", space, Goal::least("")) };
        let objective = |setting: &Setting, seed: u64| {
            let (x, y, n) = (setting.real("x")?, setting.real("y")?, setting.real("n")?);
            let luck: f64 = Rng::new(seed).gaussian(0.0, 0.2);
            Ok([("off", (x - 0.4).powi(2) + (y / n - 0.5).powi(2) / (1.0 + y) + luck), ("cost", x + n)])
        };
        let results = Runner { threads: 1, record: None }.run(&e, &objective).unwrap();
        for byte in format!("{:?}", results.trials).bytes() {
            hash = (hash ^ u64::from(byte)).wrapping_mul(0x100_0000_01b3);
        }
        if let Some(best) = results.best().unwrap() { hash ^= results.summary(best, "off").high.to_bits() }
    }
    hash
}
#[unsafe(no_mangle)]
pub extern "C" fn tuned_f64() -> u64 { tuned() }

/// The three grid planners in drawn and generated places, in 2D and 3D, with D* Lite repairing
/// its path as the place changes: every node in the order it was opened, and every path.
pub fn planned<T: Float>() -> u64 {
    use thunderjaw_core::{Bounds, Grid, Occupancy, Point};
    use thunderjaw_planning::*;
    use thunderjaw_sim::{Place, WorldGen};
    fn all<const D: usize, T: Float>(hash: &mut u64, request: &Request<D, T>, world: &dyn Occupancy<D, T>, cell: T) {
        for planner in [&AStar { cell, weight: T::lit(1.2) } as &dyn Planner<D, T>, &ThetaStar { cell, weight: T::one() }, &DStarLite { cell }] {
            let watch = &mut |step: Step<D, T>| add(hash, step.at);
            let plan = planner.plan_watched(request, world, &Budget::default(), watch);
            let plan = plan.or_else(|no| no.toward.clone().ok_or(no));
            if let Ok(plan) = plan { plan.points.iter().for_each(|p| add(hash, *p)) }
        }
    }
    fn add<const D: usize, T: Float>(hash: &mut u64, point: Point<T, D>) {
        for i in 0..D {
            for byte in point[i].to_f64().to_bits().to_le_bytes() { *hash = (*hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3) }
        }
    }
    let l = T::lit;
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    for (seed, place) in [(1, Place::Warehouse { aisle_width: 2.0, shelf_depth: 1.0 }), (2, Place::Hall { crates: 30 })] {
        let made = WorldGen { place, size: [16.0, 12.0], seed, robot_radius: 0.3 }.build().unwrap();
        let [a, b] = [made.start, made.goal].map(|p| [l(p.x), l(p.y)]);
        all::<2, T>(&mut hash, &Request::new(a, b, Bounds::new([l(0.0); 2], [l(16.0), l(12.0)])), &made.world, l(0.2));
        let box3 = Bounds::new([l(0.0), l(0.0), l(0.3)], [l(16.0), l(12.0), l(1.5)]);
        all::<3, T>(&mut hash, &Request::new([a[0], a[1], l(0.5)], [b[0], b[1], l(1.0)], box3), &made.world, l(0.3));
    }
    let mut rng = Rng::new(4);
    let grid = Grid::over(&Bounds::new([l(-1.0); 2], [l(5.0); 2]), l(0.1)).unwrap();
    let mut map = CellMap::new(grid, |_| rng.happens(0.2));
    let mut request = Request::new([l(-0.9); 2], [l(4.77); 2], grid.bounds());
    for corner in [request.start, request.goal] { map.fill(&Bounds { low: corner, high: corner }.grown(l(0.3)), false); }
    all::<2, T>(&mut hash, &request, &map, l(0.1));
    let mut route = Planner::<2, T>::route(&DStarLite { cell: l(0.1) });
    let mut changed = vec![];
    for _ in 0..20 {
        if let Ok(plan) = route.replan_watched(&request, &changed, &map, &Budget::default(), &mut |step| add(&mut hash, step.at)) {
            plan.points.iter().for_each(|p| add(&mut hash, *p));
            request.start = plan.points[1.min(plan.points.len() - 1)];
        }
        let low = Point::<T, 2>::from([l(rng.uniform::<f64>() * 5.0 - 1.0), l(rng.uniform::<f64>() * 5.0 - 1.0)]);
        changed = vec![map.fill(&Bounds { low, high: low }.grown(l(0.2)), rng.happens(0.6))];
    }
    hash
}
#[unsafe(no_mangle)]
pub extern "C" fn planned_f64() -> u64 { planned::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn planned_f32() -> u64 { planned::<f32>() }

/// The planners that sample, in 2D and 3D, with their routes in a place that changes, and the
/// smoothing and the speeds of what they find.
pub fn shaped<T: Float>() -> u64 {
    use thunderjaw_core::{Bounds, Grid, Point};
    use thunderjaw_planning::*;
    use thunderjaw_sim::{Place, WorldGen};
    let l = T::lit;
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |value: T| for byte in value.to_f64().to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3) };
    let made = WorldGen { place: Place::Office { rooms: [2, 2], door_width: 1.0 }, size: [16.0, 12.0], seed: 3, robot_radius: 0.3 }.build().unwrap();
    let [a, b] = [made.start, made.goal].map(|p| [l(p.x), l(p.y)]);
    let request = Request::new(a, b, Bounds::new([l(0.0); 2], [l(16.0), l(12.0)]));
    let limits = SpeedLimits::<T>::default();
    let rrt = Rrt { seed: 1, ..Default::default() };
    let star = RrtStar { samples: 1500, seed: 1, ..Default::default() };
    let prm = Prm { samples: 800, seed: 1 };
    for world in [Inflated::new(&made.world, l(0.3)), Inflated::new(&made.world, l(0.3)).shy(l(0.3), l(1.0))] {
        for planner in [&rrt as &dyn Planner<2, T>, &star, &prm] {
            let Ok(plan) = planner.plan_watched(&request, &world, &Budget::default(), &mut |step| step.at.iter().for_each(|v| add(*v))) else { continue };
            add(plan.cost);
            let path = limits.along(&Smooth::default().path(&plan, &limits, &world), l(0.0), l(0.0));
            for pose in &path.poses { pose.translation.iter().chain(pose.rotation.coords.iter()).for_each(|v| add(*v)) }
            path.speeds.unwrap().into_iter().for_each(&mut add);
        }
    }
    let high = Request::new([a[0], a[1], l(0.5)], [b[0], b[1], l(1.0)], Bounds::new([l(0.0), l(0.0), l(0.35)], [l(16.0), l(12.0), l(2.0)]));
    for planner in [&rrt as &dyn Planner<3, T>, &star, &prm] {
        if let Ok(plan) = planner.plan(&high, &Inflated::new(&made.world, l(0.3)), &Budget::default()) { plan.points.iter().flat_map(|p| p.iter()).for_each(|v| add(*v)) }
    }
    let mut rng = Rng::new(4);
    let mut map = CellMap::new(Grid::over(&Bounds::new([l(0.0); 2], [l(6.0); 2]), l(0.1)).unwrap(), |_| false);
    let mut request = Request::new([l(0.3); 2], [l(5.72); 2], map.grid().bounds());
    let mut routes = [Planner::<2, T>::route(&star), Planner::<2, T>::route(&prm)];
    let mut changed = vec![];
    for _ in 0..15 {
        for route in &mut routes {
            if let Ok(plan) = route.replan(&request, &changed, &Inflated::new(&map, l(0.12)), &Budget::nodes(2000)) {
                plan.points.iter().flat_map(|p| p.iter()).for_each(|v| add(*v));
                let next = plan.points[0].lerp(&plan.points[1], l(0.3));
                if (next - request.goal).norm() > l(0.5) { request.start = next }
            }
        }
        let low = Point::<T, 2>::from([l(rng.uniform::<f64>() * 5.0 + 0.5), l(rng.uniform::<f64>() * 5.0 + 0.5)]);
        changed = vec![map.fill(&Bounds { low, high: low }.grown(l(0.3)), rng.happens(0.6)).grown(l(0.12))];
    }
    hash
}
#[unsafe(no_mangle)]
pub extern "C" fn shaped_f64() -> u64 { shaped::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn shaped_f32() -> u64 { shaped::<f32>() }

/// A cart-pole held by an `Lqr`, a pendulum held by a `Pid`, and three robots on their paths.
pub fn held<T: Float>() -> u64 {
    use thunderjaw_control::*;
    use thunderjaw_core::{Action, Matrix, Path, Vector};
    use thunderjaw_planning::SpeedLimits;
    use thunderjaw_sim::*;
    let l = T::lit;
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |value: T| for byte in value.to_f64().to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3) };
    let (dt, ms) = (Duration::from_millis(10), Duration::from_millis(1));
    let mut rng = Rng::new(5);

    let plant = CartPole { cart_friction: l(0.1), pole_friction: l(0.002), ..Default::default() };
    let model = Linear::around(|x, u: &Vector<T, 1>| plant.after(x, u[0], dt), &Vector::zeros(), &Vector::zeros(), CartPole::<T>::ANGLES);
    let lqr = Lqr::new(&model, &price([0.2, 0.1, 0.5, 0.5].map(l)), &price([l(3.0)])).unwrap().with_angles(CartPole::<T>::ANGLES);
    lqr.gain.iter().for_each(|v| add(*v));
    let mut state = Vector::from([l(0.0), l(0.2), l(0.0), l(0.0)]);
    let rod = Pendulum { friction: l(0.05), ..Default::default() };
    let pid = Pid { p: l(30.0), i: l(40.0), d: l(5.0), limits: [l(-8.0), l(8.0)], smoothing: l(0.03), angle: true };
    let (mut angle, mut memory) = (Vector::from([l(3.0), l(0.0)]), PidState::default());
    for i in 0..2000 {
        let push = lqr.push(&state.map(|v| v + rng.gaussian(l(0.0), l(0.01))), &Vector::zeros())[0];
        let target = l(if i < 1000 { 0.3 } else { -3.0 });
        let torque = pid.step(&mut memory, target, angle[0], dt).unwrap();
        for _ in 0..10 { (state, angle) = (plant.after(&state, push, ms), rod.after(&angle, torque, ms)) }
        state.iter().chain(angle.iter()).for_each(|v| add(*v));
    }
    let (a, b) = (Matrix::<T, 3, 3>::from_fn(|r, c| l((r * 3 + c) as f64).sin() * l(4.0)), Matrix::<T, 3, 1>::from_fn(|r, _| l(r as f64)));
    let steps = Linear::from_rates(&a, &b, Duration::from_millis(300));
    steps.a.iter().chain(steps.b.iter()).for_each(|v| add(*v));

    let places: Vec<_> = (0..=400).map(|i| { let t = l(i as f64 * 0.01 * 6.0 / 4.0); Vector3::new(t * l(2.0), (t * l(1.3)).sin(), l(1.0) + t * l(0.2)) }).collect();
    let limits = SpeedLimits { sideways: l(1.0), ..Default::default() };
    let path = limits.along(&Path::through(&places), l(0.0), l(0.0));
    let start = path.poses[0];
    let level = Path { poses: path.poses.iter().map(|p| Transform3::from_translation(p.translation.x, p.translation.y, l(0.0))).collect(), ..path.clone() };
    let floor = Transform3::identity();
    let (pursuit, stanley) = (PurePursuit::default(), Stanley::default());
    type Run<'a, T> = (Box<dyn Robot<T>>, &'a dyn Tracker<T>, &'a Path<T>);
    let mut runs: [Run<T>; 3] = [
        (Box::new(Kinematic::new(DiffDrive::default(), floor)), &pursuit, &level),
        (Box::new(Kinematic::new(Ackermann::default(), floor)), &stanley, &level),
        (Box::new(Flying::new(Quadrotor::default(), start)), &PurePursuit { delay: l(0.33), ..pursuit }, &path),
    ];
    for (robot, tracker, path) in &mut runs {
        let mut way = Following::new(path.clone()).unwrap();
        for _ in 0..1000 {
            let order = tracker.step(&mut way, &robot.state().pose, Duration::from_millis(20)).unwrap();
            robot.command(&Action::Velocity(order)).unwrap();
            for _ in 0..4 { robot.advance(&World::new(), Duration::from_millis(5)).unwrap(); }
            for v in [order.forward, order.up, order.turn, way.done(), way.off()] { add(v) }
        }
        robot.state().pose.translation.iter().for_each(|v| add(*v));
    }
    hash
}
#[unsafe(no_mangle)]
pub extern "C" fn held_f64() -> u64 { held::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn held_f32() -> u64 { held::<f32>() }

/// A rover that finds its way through a hall with people on what its sensors tell, and a quadrotor
/// that flies over a wall on its IMU and GPS.
pub fn navigated<T: Float>() -> u64 {
    use thunderjaw_control::PurePursuit;
    use thunderjaw_core::{Action, Bounds, Matrix, Time, TrackId, TrackedObject};
    use thunderjaw_nav::*;
    use thunderjaw_planning::{AStar, DStarLite, DynamicWindow};
    use thunderjaw_sim::*;
    let l = T::lit;
    let ms = Duration::from_millis;
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |value: T| for byte in value.to_f64().to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3) };

    let mut hall = World::new();
    hall.add(Solid::block([0.4, 5.0, 2.0], 6.0, 2.5, 0.0));
    let mut s = Simulation::<T>::new(hall.clone(), ms(5), 7);
    let rover = s.add_robot("rover", Kinematic::new(DiffDrive::default(), Transform3::from_translation(l(1.0), l(2.0), l(0.0)))).unwrap();
    let at = Transform3::identity();
    s.mount(rover, "wheels", at, 50.0, WheelOdometry::default()).unwrap();
    s.mount(rover, "imu", at, 100.0, Imu::default()).unwrap();
    let gps = s.mount(rover, "gps", Transform3::from_translation(l(0.1), l(0.0), l(0.5)), 5.0, Gps { level_noise: l(0.2), ..Default::default() }).unwrap();
    s.set_faults(gps, Faults { delay: ms(150), jitter: ms(100), loss: l(0.1) });
    s.switch_faults(true);
    for (y, there) in [(1.0, 7.5), (7.0, 2.0), (4.0, 6.5)] {
        let corners = vec![(ms(0), Point3::new(l(9.0), l(y), l(0.0))), (ms(9000), Point3::new(l(3.0), l(there), l(0.0))), (ms(18_000), Point3::new(l(9.0), l(y), l(0.0)))];
        s.add_mover(Figure::Person { height: l(1.75) }, Route::Corners { corners, looped: true }, l(1.0));
    }
    let fusion = PoseFusion { antenna: Vector3::new(l(0.1), l(0.0), l(0.5)), drift: Some(Drift { size: l(0.2), memory: ms(20_000) }), ..Default::default() };
    let place = |x: f64, y: f64, z: f64| Stamped { time: Time::ZERO, frame: FrameId::WORLD, value: PositionFix { position: Point3::new(l(x), l(y), l(z)), covariance: Matrix::<T, 3, 3>::from_diagonal_element(l(0.0025)) } };
    let mut whereabouts = fusion.start(&place(1.1, 2.0, 0.5), l(0.0), l(0.05)).unwrap();
    let mut navigator = Navigator::<2, T>::new(DStarLite { cell: l(0.1) }, PurePursuit::default(), l(0.3), Bounds::new([l(0.0); 2], [l(12.0), l(8.0)]));
    (navigator.room, navigator.window) = (l(0.2), Some(DynamicWindow::default()));
    let mut trip = navigator.start(Goal::at([l(11.0), l(2.0)]).facing(l(1.0))).unwrap();
    while !trip.state().is_over() && s.report().time < Time::ZERO + ms(60_000) {
        let report = s.run(ms(20)).unwrap();
        for (_, reading) in &report.readings { fusion.hear(&mut whereabouts, reading).unwrap(); }
        let now = fusion.at(&whereabouts, report.time).unwrap();
        now.pose.translation.iter().chain(&now.covariance).for_each(|v| add(*v));
        let tracks: Vec<_> = s.movers().iter().enumerate().map(|(i, m)| TrackedObject { id: TrackId(i as u32), position: m.position, velocity: m.velocity, covariance: Matrix::<T, 6, 6>::zeros() }).collect();
        let order = navigator.step(&mut trip, &now.pose, &Around::new(&hall).tracks(&tracks), ms(20)).unwrap();
        [order.forward, order.turn, trip.status().left].into_iter().for_each(&mut add);
        s.send(rover, Action::Velocity(order)).unwrap();
    }
    assert_eq!(trip.state(), State::Arrived);

    let mut wall = World::new();
    wall.add(Solid::block([0.2, 6.0, 1.5], 3.0, 3.0, 0.0));
    let mut s = Simulation::<T>::new(wall, ms(2), 8);
    let craft = s.add_robot("craft", Flying::new(Quadrotor::default(), Transform3::from_translation(l(1.0), l(3.0), l(1.0)))).unwrap();
    s.mount(craft, "imu", at, 100.0, Imu::default()).unwrap();
    s.mount(craft, "gps", at, 10.0, Gps { level_noise: l(0.02), height_noise: l(0.04), ..Default::default() }).unwrap();
    let fusion = PoseFusion::inertial();
    let mut whereabouts = fusion.start(&place(1.0, 3.0, 1.0), l(0.0), l(0.05)).unwrap();
    let mut pilot = Navigator::<3, T>::new(AStar { cell: l(0.25), weight: l(1.0) }, PurePursuit { delay: l(0.33), ..Default::default() }, l(0.35), Bounds::new([l(0.0), l(0.0), l(0.4)], [l(6.0), l(6.0), l(4.0)]));
    pilot.room = l(0.2);
    let mut trip = pilot.start(Goal::at([l(5.0), l(3.0), l(1.0)])).unwrap();
    while !trip.state().is_over() && s.report().time < Time::ZERO + ms(40_000) {
        let report = s.run(ms(20)).unwrap();
        for (_, reading) in &report.readings { fusion.hear(&mut whereabouts, reading).unwrap(); }
        let Some(now) = fusion.at(&whereabouts, report.time) else { continue };
        now.pose.translation.iter().chain(now.pose.rotation.coords.iter()).chain(&now.covariance).for_each(|v| add(*v));
        let order = pilot.step(&mut trip, &now.pose, &Around::new(s.world()), ms(20)).unwrap();
        s.send(craft, Action::Velocity(order)).unwrap();
    }
    assert_eq!(trip.state(), State::Arrived);
    hash
}
#[unsafe(no_mangle)]
pub extern "C" fn navigated_f64() -> u64 { navigated::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn navigated_f32() -> u64 { navigated::<f32>() }

/// A robot of links from a file, thrown about by torques and pushes, by itself and in the simulator.
pub fn moved<T: Float>() -> u64 {
    use thunderjaw_core::{Action, JointCommand};
    use thunderjaw_dynamics::{Push, Scratch, Wrench3, load};
    use thunderjaw_sim::*;
    let l = T::lit;
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |value: T| for byte in value.to_f64().to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3) };
    let (text, leave_out) = (include_str!("../../../crates/thunderjaw-dynamics/tests/models/quadruped.xml"), ["own contact"]);
    // The angles make every way of giving a turn go through its own sines and roots.
    let text = text.replace("<body name=\"FL shin\"", "<body euler=\"0.1 0.2 0.3\" name=\"FL shin\"").replace("<body name=\"FR shin\"", "<body axisangle=\"1 2 3 0.4\" name=\"FR shin\"");
    let read = load::mjcf_text(&text, &leave_out).unwrap();
    let (body, mut state) = (read.body.cast::<T>(), read.postures[0].1.cast::<T>());
    let foot = body.find("RR foot").unwrap();
    let mut scratch = Scratch::default();
    for i in 0..2000_i32 {
        let t = f64::from(i) * 1e-3;
        let torques: Vec<T> = (0..12).map(|j| T::lit(0.4) * T::lit(6.0 * t * f64::from(j + 3) / 5.0).sin()).collect();
        let push = Push { site: foot, wrench: Wrench3 { force: Vector3::new(l(1.0), l(-t), l(2.0)), torque: Vector3::zeros() } };
        body.step(&mut state, &torques, &[push], Duration::from_millis(1), &mut scratch).unwrap();
        if i % 20 == 0 { state.pose.translation.iter().chain(state.pose.rotation.coords.iter()).chain(&state.positions).chain(&state.velocities).for_each(|v| add(*v)) }
    }
    let mut now = body.look(&state, &mut scratch).unwrap();
    now.mass_matrix().iter().for_each(|v| add(*v));
    now.inverse_dynamics(&thunderjaw_dynamics::Acceleration { base: thunderjaw_core::Twist3::zero(), joints: vec![T::one(); 12] }, &[]).unwrap().1.iter().for_each(|v| add(*v));

    let mut s = Simulation::<T>::new(World::new(), Duration::from_millis(1), 9);
    let model = Dynamic { text: Some(text), leave_out: leave_out.map(str::to_owned).to_vec(), posture: Some("stand".into()), ..Dynamic::default() };
    let robot = s.add_robot("walker", model.robot(Transform3::from_translation(l(0.0), l(0.0), l(2.0)), &[]).unwrap()).unwrap();
    s.mount(robot, "encoders", Transform3::identity(), 500.0, JointEncoders { resolution: l(0.001), velocity_noise: l(0.05) }).unwrap();
    s.mount(robot, "imu", Transform3::identity(), 200.0, Imu::default()).unwrap();
    for i in 0..500_u32 {
        s.send(robot, Action::Joints(JointCommand::Torques((0..12).map(|j| l(0.2 * f64::from((i / 50 + j) % 3) - 0.2)).collect()))).unwrap();
        s.step().unwrap();
        if i % 10 == 0 { for byte in s.fingerprint().to_le_bytes() { add(l(f64::from(byte))) } }
    }
    hash
}
#[unsafe(no_mangle)]
pub extern "C" fn moved_f64() -> u64 { moved::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn moved_f32() -> u64 { moved::<f32>() }

/// Robots of links that touch things, with both solvers: a stand on hills, steps to aims found by
/// inverse kinematics, shoves into a box and a wall, targets through a slow motor, and what the feet say.
pub fn touched<T: Float>() -> u64 {
    use thunderjaw_core::{Action, FootContacts, JointCommand, JointState, Shape, Solid};
    use thunderjaw_dynamics::contact::{Impulses, Soft};
    use thunderjaw_dynamics::{Aim, Gains, LegOdometry, Reach, Scratch, Site, Walked};
    let l = T::lit;
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |value: T| for byte in value.to_f64().to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3) };
    let text = include_str!("../../../crates/thunderjaw-dynamics/tests/models/quadruped.xml");
    for contact in [ContactModel::Hard(Impulses::default()), ContactModel::Soft(Soft::default())] {
        let mut world = World::new();
        world.set_terrain(Terrain { corner: [-1.0, -2.0], ..Terrain::rough([5.0, 4.0], 0.04, 0.4, 5) }).unwrap();
        world.add(Solid::block([0.4, 1.0, 0.6], 0.7, 0.0, 0.0));
        world.add(Solid::new(Shape::Cylinder { radius: 0.2, height: 0.5 }, Transform3::from_translation(-0.6, 0.1, 0.25)));
        world.add(Solid::new(Shape::Sphere { radius: 0.15 }, Transform3::from_translation(0.0, 0.5, 0.1)));
        world.add(Solid::new(Shape::Capsule { radius: 0.1, height: 0.6 }, Transform3::from_translation(0.0, -0.5, 0.2)));
        let gains = Some(Gains { stiffness: 60.0, damping: 0.5 });
        let model = Dynamic { text: Some(text.into()), leave_out: vec!["own contact".into()], posture: Some("stand".into()), gains, contact, ..Dynamic::default() };
        let mut robot = model.robot(Transform3::from_translation(l(0.0), l(0.0), l(0.05)), &[]).unwrap();
        for (i, motor) in robot.machine.motors.iter_mut().enumerate() { motor.delay = Duration::from_millis(i as i64 % 3) }
        let (body, stand) = (robot.machine.body().clone(), robot.motion().state.clone());
        let mut s = Simulation::<T>::new(world, Duration::from_millis(2), 9);
        let id = s.add_robot("walker", robot).unwrap();
        let knees = s.mount(id, "knees", Transform3::identity(), 250.0, JointEncoders { resolution: l(0.001), velocity_noise: l(0.02) }).unwrap();
        let feet = s.mount(id, "feet", Transform3::identity(), 250.0, FootSwitches { threshold: l(3.0) }).unwrap();

        let mut scratch = Scratch::default();
        let mut plan = thunderjaw_dynamics::State { pose: Transform3::identity(), ..stand };
        let sites: Vec<Site<T>> = body.feet().iter().map(|&foot| { let part = &body.parts()[foot]; Site { link: part.link, place: part.solid.at } }).collect();
        let now = body.look(&plan, &mut scratch).unwrap();
        let rest: Vec<_> = sites.iter().map(|site| now.point(site)).collect();
        let (legs, mut walked) = (LegOdometry::default(), Walked::new(Transform3::identity()));
        for i in 0..2000_u32 {
            if i % 10 == 0 && i > 250 {
                let aims: Vec<_> = (0..4).map(|leg| {
                    let turn = l(f64::from(i) * 0.02) + if leg == 0 || leg == 3 { T::zero() } else { T::pi() };
                    (sites[leg], Aim::Point(rest[leg] + Vector3::new(l(0.03) * turn.cos(), T::zero(), l(0.03) * turn.sin().max(T::zero()))))
                }).collect();
                let found = Reach::default().solve(&body, &plan, &aims, &mut scratch).unwrap();
                plan.positions = found.positions;
                s.send(id, Action::Joints(JointCommand::Targets { positions: plan.positions.clone(), feed_forward: None })).unwrap();
            }
            if i % 400 == 300 {
                let to = [[1.0, 0.0], [-1.0, 0.1], [0.1, 1.0], [0.0, -1.0]][i as usize / 400 % 4];
                s.push(id, Shove { force: Vector3::new(l(30.0 * to[0]), l(30.0 * to[1]), T::zero()), time: Duration::from_millis(100), on: None }).unwrap();
            }
            let report = s.step().unwrap();
            for (joints, down) in report.readings_of::<JointState<T>>(knees).zip(report.readings_of::<FootContacts<T>>(feet)) {
                let moved = legs.step(&body, &mut walked, joints.value, down.value, None, Duration::from_millis(4), &mut scratch).unwrap();
                moved.pose.translation.iter().chain(moved.twist.linear.iter()).chain(down.value.forces.iter().flat_map(|force| force.iter())).for_each(|v| add(*v));
            }
            if i % 10 == 0 { for byte in s.fingerprint().to_le_bytes() { add(l(f64::from(byte))) } }
        }
        let end = s.robot(id).unwrap().state();
        assert!(end.pose.translation.iter().all(|v| v.to_f64().abs() < 3.0) && end.pose.translation.z > l(0.0), "{end:?}");
    }
    hash
}
#[unsafe(no_mangle)]
pub extern "C" fn touched_f64() -> u64 { touched::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn touched_f32() -> u64 { touched::<f32>() }

/// Every task for a while with orders from nowhere, and then a network that knows nothing in a
/// robot's own loop, with ice, a push and a load.
pub fn trained<T: Float>() -> u64 {
    use std::sync::Arc;
    use thunderjaw_core::VelocityCommand;
    use thunderjaw_dynamics::Gains;
    use thunderjaw_gym::{CartPoleTask, Layer, PendulumTask, Policy, QuadrupedVelocity, Task};
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |value: f64| for byte in value.to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3) };
    let text = include_str!("../../../crates/thunderjaw-dynamics/tests/models/quadruped.xml");
    let gains = Some(Gains { stiffness: 10.0, damping: 0.3 });
    let load = Some(Load { mass: 0.3, at: [0.0, 0.0, 0.05], size: [0.1, 0.05, 0.03], on: None });
    let robot = Dynamic { text: Some(text.into()), leave_out: vec!["own contact".into()], posture: Some("stand".into()), gains, load, ..Dynamic::default() };
    let walk = QuadrupedVelocity::new(robot.clone());
    let mut rng = Rng::new(11);
    let mut some = |count: usize, size: f64| -> Vec<f32> { (0..count).map(|_| rng.gaussian(0.0, size) as f32).collect() };
    for task in [Task::from(PendulumTask::default()), CartPoleTask::default().into(), walk.clone().into()] {
        let mut batch = task.batch::<T>(6, 4).unwrap();
        let mut rows = batch.rows();
        batch.reset(&mut rows.observations).unwrap();
        for _ in 0..150 {
            batch.step(&some(6 * batch.sizes().action, 1.5), rows.each()).unwrap();
            rows.observations.iter().chain(&rows.rewards).for_each(|&v| add(v.into()));
            rows.failed.iter().chain(&rows.timed_out).for_each(|&over| add(f64::from(u8::from(over))));
        }
        let tally = batch.take_tally();
        [tally.length, tally.reward].into_iter().chain(tally.terms.iter().map(|(_, sum)| *sum)).for_each(&mut add);
    }

    let layers = vec![Layer { weights: some(45 * 32, 0.1), biases: some(32, 0.1) }, Layer { weights: some(32 * 12, 0.1), biases: some(12, 0.1) }];
    let policy = Arc::new(Policy::new(walk.into(), some(45, 0.1), vec![1.0; 45], layers).unwrap());
    let mut s = Scenario::<T> { duration: Duration::from_millis(4000), seed: 3, ..Scenario::default() };
    let on = s.add_robot("dog", robot, At::default());
    on.mount("joints", JointEncoders { resolution: T::lit(0.001), velocity_noise: T::lit(0.05) }, 50.0, At::default());
    on.mount("imu", Imu::default(), 50.0, At::default());
    s.world.patches.push(Patch { center: [0.0, 0.0], size: [1.0, 0.1], yaw: 0.4, friction: 0.1 });
    s.cue(Duration::from_millis(500), "dog", Order::Velocity(VelocityCommand { forward: T::lit(0.5), ..VelocityCommand::default() }));
    s.cue(Duration::from_millis(1500), "dog", Order::Push(Shove { force: Vector3::new(T::lit(5.0), T::lit(15.0), T::zero()), time: Duration::from_millis(100), on: None }));
    let mut dog = Lockstep::new(Run::new(s).unwrap(), "dog").unwrap();
    dog.drive(&mut policy.control().unwrap()).unwrap();
    let gait = dog.gait();
    dog.senses().joints.positions.iter().chain(&gait.speed_error).chain(&gait.turn_error).chain(&gait.at_torque).chain(&gait.at_speed).for_each(|v| add(v.to_f64()));
    hash
}

#[unsafe(no_mangle)]
pub extern "C" fn trained_f64() -> u64 { trained::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn trained_f32() -> u64 { trained::<f32>() }

/// A hall seen by a lidar from two places: thinned, cleaned, cut into floor and things, and laid
/// onto each other in both ways, down to every number.
pub fn scanned<T: Float>() -> u64 {
    use thunderjaw_cloud::*;
    use thunderjaw_sim::{Lidar3, Place, WorldGen};
    let l = T::lit;
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |number: f64| for byte in number.to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3) };
    for seed in 0..4 {
        let hall = WorldGen { place: Place::Hall { crates: 12 }, size: [20.0, 14.0], seed, robot_radius: 0.3 }.build().unwrap();
        let mut s = Simulation::<T>::new(hall.world, Duration::from_millis(10), seed);
        let start = Transform3::from_translation(l(hall.start.x), l(hall.start.y), T::zero());
        let robot = s.add_robot("rover", Kinematic::new(Omni::default(), start)).unwrap();
        let eye = Transform3::from_translation(T::zero(), T::zero(), l(0.5));
        let id = s.mount(robot, "eye", eye, 10.0, Lidar3 { sweep: Duration::from_millis(50), ..Default::default() }).unwrap();
        let mut clouds = vec![];
        for step in 0..100 {
            if step == 20 { s.send(robot, Action::Velocity(VelocityCommand { forward: l(0.6), turn: l(0.5), ..Default::default() })).unwrap() }
            clouds.extend(s.step().unwrap().readings_of(id).map(|reading| reading.value.clone()));
        }
        let velocity = Twist3 { linear: Vector3::new(l(0.6), T::zero(), T::zero()), angular: Vector3::new(T::zero(), T::zero(), l(0.5)) };
        let (first, last) = (&clouds[0], steady(&clouds[clouds.len() - 1], &velocity).unwrap());
        let mut fixed = CloudIndex::new(Voxels::default().thin(first).unwrap()).unwrap();
        for kept in [StatisticalOutliers::default().keep(&fixed).unwrap(), RadiusOutliers::default().keep(&fixed).unwrap()] { kept.iter().for_each(|&i| add(f64::from(i))) }
        Normals::default().add_to(&mut fixed).unwrap();
        for normal in fixed.cloud().normals.as_ref().unwrap() { normal.iter().for_each(|n| add(n.to_f64())) }
        let floor = PlaneFit::ground().find(first, &mut Rng::new(seed)).unwrap().unwrap();
        floor.plane.normal.iter().for_each(|n| add(n.to_f64()));
        for thing in Clusters::default().find(&CloudIndex::new(first.without(&floor.points)).unwrap()).unwrap() {
            add(thing.points.len() as f64);
            thing.detection.position.iter().chain(thing.detection.covariance.iter()).for_each(|n| add(n.to_f64()));
        }
        for pairing in [Pairing::PointToPlane, Pairing::PointToPoint] {
            let found = Icp { pairing, ..Default::default() }.align(&Voxels::default().thin(&last).unwrap(), &fixed, Transform3::identity()).unwrap();
            let pose = found.fixed_to_moving;
            pose.translation.iter().chain(pose.rotation.coords.iter()).chain(found.grip.iter()).for_each(|n| add(n.to_f64()));
        }
        ToScan::default().scan(&last, &eye).unwrap().ranges.iter().for_each(|n| add(n.to_f64()));
    }
    hash
}
#[unsafe(no_mangle)]
pub extern "C" fn scanned_f64() -> u64 { scanned::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn scanned_f32() -> u64 { scanned::<f32>() }

/// A robot in a hall it has never seen: what its map says about every cell after the drive, the
/// distances around, and where it went. And the same hall in three dimensions.
pub fn mapped<T: Float>() -> u64 {
    use thunderjaw_mapping::*;
    use thunderjaw_nav::{Around, Goal, Navigator};
    use thunderjaw_sim::{DiffDrive, Lidar2, Lidar3, Place, WorldGen};
    let l = T::lit;
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |number: f64| for byte in number.to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3) };
    for seed in 0..2 {
        let hall = WorldGen { place: Place::Hall { crates: 20 }, size: [20.0, 14.0], seed, robot_radius: 0.3 }.build().unwrap();
        let mut s = Simulation::<T>::new(hall.world, Duration::from_millis(5), seed);
        let start = Transform3::from_translation(l(hall.start.x), l(hall.start.y), T::zero());
        let robot = s.add_robot("rover", Kinematic::new(DiffDrive::default(), start)).unwrap();
        let eye = Transform3::from_translation(l(0.1), T::zero(), l(0.4));
        let (scans, clouds) = (s.mount(robot, "eye", eye, 10.0, Lidar2::default()).unwrap(), s.mount(robot, "rings", eye, 1.0, Lidar3::default()).unwrap());
        let area = Bounds::new([l(0.0), l(0.0)], [l(20.0), l(14.0)]);
        let mut map = OccupancyGrid::<T>::new(MapSettings::default()).unwrap();
        let mut space = VoxelMap::<T>::new(MapSettings { cell: l(0.1), ..Default::default() }).unwrap();
        let mut field = DistanceField::new(&map.hopeful(), map.grid_over(&area), l(1.0)).unwrap();
        let navigator = Navigator::new(thunderjaw_planning::DStarLite { cell: l(0.1) }, thunderjaw_control::PurePursuit::default(), l(0.3), area);
        let mut trip = navigator.start(Goal::at([l(hall.goal.x), l(hall.goal.y)])).unwrap();
        let mut changed = vec![];
        for _ in 0..1000 {
            let pose = s.robot(robot).unwrap().state().pose;
            let order = navigator.step(&mut trip, &pose, &Around::new(&field).changed(&changed), Duration::from_millis(20)).unwrap();
            changed.clear();
            s.send(robot, Action::Velocity(order)).unwrap();
            for _ in 0..4 {
                let report = s.step().unwrap();
                let (scan, cloud) = (report.readings_of(scans).next().map(|r| r.value.clone()), report.readings_of(clouds).next().map(|r| r.value.clone()));
                let pose = s.robot(robot).unwrap().state().pose * eye;
                if let Some(scan) = scan {
                    changed.extend(map.add_scan(&scan, &pose).unwrap());
                    field.update(&map.hopeful(), &changed);
                }
                if let Some(cloud) = cloud { space.add_cloud(&cloud, &pose).unwrap(); }
            }
        }
        s.robot(robot).unwrap().state().pose.translation.iter().for_each(|n| add(n.to_f64()));
        field.distances().iter().for_each(|n| add(n.to_f64()));
        let flat = space.flatten(l(0.15), l(0.8));
        for map in [&map, &flat] {
            let grid = map.grid();
            for index in 0..grid.len() {
                let at = grid.center(grid.cell(index));
                add(map.chance(&at).to_f64());
                if index % 97 == 0 { add(map.hopeful().clearance(&at).unwrap().to_f64()) }
            }
        }
    }
    hash
}
#[unsafe(no_mangle)]
pub extern "C" fn mapped_f64() -> u64 { mapped::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn mapped_f32() -> u64 { mapped::<f32>() }

/// A robot that maps a hall by itself, drives to its goal and back on what it says, and is then
/// looked for on that map. And a pose graph in space with one wrong edge.
pub fn surveyed<T: Float>() -> u64 {
    use thunderjaw_nav::{Around, Goal, Navigator};
    use thunderjaw_sim::{DiffDrive, Imu, Lidar2, Place as Kind, WheelOdometry, WorldGen};
    use thunderjaw_slam::*;
    let l = T::lit;
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |number: f64| for byte in number.to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3) };
    let hall = WorldGen { place: Kind::Hall { crates: 12 }, size: [16.0, 12.0], seed: 1, robot_radius: 0.3 }.build().unwrap();
    let mut s = Simulation::<T>::new(hall.world, Duration::from_millis(5), 1);
    let start = Transform3::from_translation(l(hall.start.x), l(hall.start.y), T::zero());
    let robot = s.add_robot("rover", Kinematic::new(DiffDrive::default(), start)).unwrap();
    let rig = Rig { lidar: Transform3::from_translation(l(0.1), T::zero(), l(0.4)), ..Default::default() };
    s.mount(robot, "eye", rig.lidar, 10.0, Lidar2::default()).unwrap();
    s.mount(robot, "wheels", Transform3::identity(), 50.0, WheelOdometry::default()).unwrap();
    s.mount(robot, "imu", Transform3::identity(), 100.0, Imu::default()).unwrap();
    let slam = Slam2d { rig, ..Default::default() };
    let mut survey = slam.start().unwrap();
    while survey.graph().poses.is_empty() { for (_, reading) in &s.step().unwrap().readings { slam.hear(&mut survey, reading).unwrap(); } }
    let area = Bounds::new([l(-18.0), l(-18.0)], [l(18.0), l(18.0)]);
    let mut field = thunderjaw_mapping::DistanceField::new(&survey.map().hopeful(), survey.map().grid_over(&area), l(1.0)).unwrap();
    let navigator = Navigator::new(thunderjaw_planning::DStarLite { cell: l(0.1) }, thunderjaw_control::PurePursuit::default(), l(0.3), area);
    let mut changed = vec![];
    for goal in [[l(hall.goal.x - hall.start.x), l(hall.goal.y - hall.start.y)], [T::zero(); 2]] {
        let mut trip = navigator.start(Goal::at(goal)).unwrap();
        for _ in 0..3000 {
            if trip.state().is_over() { break }
            let order = navigator.step(&mut trip, &survey.pose().to_spatial(T::zero()), &Around::new(&field).changed(&changed), Duration::from_millis(20)).unwrap();
            changed.clear();
            s.send(robot, Action::Velocity(order)).unwrap();
            for _ in 0..4 {
                for (_, reading) in &s.step().unwrap().readings {
                    let news = slam.hear(&mut survey, reading).unwrap();
                    news.closed.into_iter().chain(news.kept).for_each(|k| add(k as f64));
                    field.update(&survey.map().hopeful(), &news.changed);
                    changed.extend(news.changed);
                }
            }
        }
    }
    let numbers = |pose: &Transform2<T>| [pose.translation.x, pose.translation.y, pose.angle].map(|n| n.to_f64());
    survey.graph().poses.iter().flat_map(numbers).for_each(&mut add);
    let grid = survey.map().grid();
    (0..grid.len()).for_each(|index| add(survey.map().chance(&grid.center(grid.cell(index))).to_f64()));

    let place = Place::new(survey.map(), l(0.3)).unwrap();
    let localizer = Localizer { rig, ..Default::default() };
    for start in [Start::Search, Start::Spread(3000)] {
        let mut tracked = localizer.start(&place, &start).unwrap();
        s.send(robot, Action::Velocity(VelocityCommand { turn: l(0.4), ..Default::default() })).unwrap();
        for _ in 0..400 { for (_, reading) in &s.step().unwrap().readings { if let Some(fits) = localizer.hear(&place, &mut tracked, reading).unwrap() { add(fits.to_f64()) } } }
        let found = localizer.located(&tracked).unwrap();
        numbers(&found.pose).into_iter().chain(found.covariance.iter().map(|n| n.to_f64())).for_each(&mut add);
    }

    // Round a helix twice, with an edge from every pose to the one below it.
    let step = Transform3::new(Rotation::from_euler_angles(l(0.05), l(-0.03), l(0.63)), Vector3::new(l(1.0), l(0.1), l(0.2)));
    let mut graph = PoseGraph3 { poses: vec![Transform3::identity()], edges: vec![] };
    for k in 1..20 { graph.poses.push(graph.poses[k - 1] * step) }
    let truth = graph.poses.clone();
    for (from, to) in (1..20).map(|k| (k - 1, k)).chain((10..20).map(|k| (k - 10, k))) {
        let off = l((from * 7 % 5) as f64 * 0.01 - 0.02);
        let wrong = if from == 3 && to == 13 { l(2.0) } else { off };
        let measured = truth[from].inverse() * truth[to] * Transform3::new(Rotation::from_euler_angles(off, -off, off), Vector3::new(wrong, off, -off));
        graph.edges.push(Edge { from, to, measured, information: Matrix::from_diagonal_element(l(2500.0)), doubted: to > from + 1 });
    }
    Solve::default().run(&mut graph).unwrap().strain.iter().for_each(|n| add(n.to_f64()));
    graph.poses.iter().flat_map(|pose| pose.translation.iter().chain(pose.rotation.coords.iter()).copied().collect::<Vec<_>>()).for_each(|n| add(n.to_f64()));
    hash
}
#[unsafe(no_mangle)]
pub extern "C" fn surveyed_f64() -> u64 { surveyed::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn surveyed_f32() -> u64 { surveyed::<f32>() }

/// Two robots that explore an office together, each on a map of its own that begins where it does,
/// and then swap places through its doors: where they went, what they saw, and what they told each other.
pub fn explored<T: Float>() -> u64 {
    use thunderjaw_mapping::*;
    use thunderjaw_nav::{Among, Around, FrontierBoard, Navigator, Pilot, Scene, Shift};
    use thunderjaw_planning::{DStarLite, DynamicWindow};
    use thunderjaw_sim::{DiffDrive, Lidar2, Place, WorldGen};
    let l = T::lit;
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |number: f64| for byte in number.to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3) };
    let office = WorldGen { place: Place::Office { rooms: [3, 2], door_width: 1.0 }, size: [15.0, 10.0], seed: 1, robot_radius: 0.3 }.build().unwrap();
    let mut s = Simulation::<T>::new(office.world, Duration::from_millis(10), 1);
    let (eye, tick) = (Transform3::from_translation(T::zero(), T::zero(), l(0.45)), Duration::from_millis(20));
    let area = Bounds::new([l(-16.0); 2], [l(16.0); 2]);
    let mut navigator = Navigator::new(DStarLite { cell: l(0.1) }, thunderjaw_control::PurePursuit::default(), l(0.3), area);
    navigator.window = Some(DynamicWindow { size: l(0.35), ..Default::default() });
    let pilot = Pilot::new(navigator);
    let starts = [(0.0, 0.5), (1.2, -0.5)].map(|(x, yaw)| Transform3::new(Rotation::from_euler_angles(T::zero(), T::zero(), l(yaw)), Vector3::new(l(office.start.x + x), l(office.start.y), T::zero())));
    let mut robots: Vec<_> = starts.iter().enumerate().map(|(i, start)| {
        let id = s.add_robot(&format!("rover{i}"), Kinematic::new(DiffDrive::default(), *start)).unwrap();
        let lidar = s.mount(id, "eye", eye, 10.0, Lidar2::default()).unwrap();
        let map = OccupancyGrid::<T>::new(MapSettings::default()).unwrap();
        let field = DistanceField::new(&map.hopeful(), map.grid_over(&area), l(1.0)).unwrap();
        let mut shift = Shift::default();
        pilot.take(&mut shift, &Action::Explore).unwrap();
        (id, lidar, *start, map, field, vec![], shift)
    }).collect();
    let mut board = FrontierBoard::default();
    for step in 0..2800 {
        let report = s.run(tick).unwrap();
        if step == 1750 {
            assert!(robots.iter().all(|robot| robot.6.activity() == Activity::Explored));
            for (i, (_, _, start, .., shift)) in robots.iter_mut().enumerate() {
                let there = start.inverse().to_parent(starts[1 - i].translation.into());
                pilot.take(shift, &Action::Waypoint(there)).unwrap();
            }
        }
        for (id, lidar, start, map, field, changed, shift) in &mut robots {
            let truth = s.robot(*id).unwrap().state().pose;
            let pose = start.inverse() * truth;
            for scan in report.readings_of(*lidar) {
                let mut scan = scan.value.clone();
                board.without_robots(&mut scan, &(truth * eye), *id, report.time);
                let new = map.add_scan(&scan, &(pose * eye)).unwrap();
                field.update(&map.hopeful(), &new);
                changed.extend(new);
            }
            let among = Some(Among { board: &mut board, me: *id, now: report.time, shared_to_map: *start });
            let order = pilot.step(shift, Scene { pose, known: Some(&*map), around: Around::new(&*field).changed(changed), among }, tick).unwrap();
            changed.clear();
            s.send(*id, Action::Velocity(order)).unwrap();
        }
    }
    assert!(robots.iter().all(|robot| robot.6.activity() == Activity::Arrived));
    for robot in s.truth().robots { robot.pose.translation.iter().for_each(|n| add(n.to_f64())) }
    for post in board.posts() {
        add(post.tiles.len() as f64);
        for y in -160..160 { for x in -160..160 { add(post.seen([x, y]) as u8 as f64) } }
    }
    hash
}
#[unsafe(no_mangle)]
pub extern "C" fn explored_f64() -> u64 { explored::<f64>() }
#[unsafe(no_mangle)]
pub extern "C" fn explored_f32() -> u64 { explored::<f32>() }

/// A showcase program with what is wrong with its sensors, as far as this many seconds: where its
/// robots went, step by step. They are in f64 only.
fn shown(file: &str, seconds: f64) -> u64 {
    use thunderjaw_demos::{Play, start};
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut scenario = thunderjaw_sim::Scenario::<f64>::from_toml(file).unwrap();
    for robot in &mut scenario.robots {
        // A browser has no files, so the robot's own goes into the scenario's.
        if let thunderjaw_sim::RobotModel::Dynamic(model) = &mut robot.model { (model.file, model.text) = (None, Some(include_str!("../../../scenarios/quadruped.xml").into())) }
    }
    let mut demo = start(scenario, &Play { faults: true, ..Play::default() }).unwrap();
    let end = Time::ZERO + Duration::from_secs(seconds);
    while !demo.run().done() && demo.run().simulation().clock().now() < end && demo.step().unwrap() {
        for robot in demo.run().simulation().truth().robots {
            for number in robot.pose.translation.iter().chain(robot.pose.rotation.coords.iter()) {
                for byte in number.to_bits().to_le_bytes() { hash = (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3) }
            }
        }
    }
    hash
}
/// All of the race.
#[unsafe(no_mangle)]
pub extern "C" fn raced_f64() -> u64 { shown(include_str!("../../../scenarios/planner_race.toml"), 1e3) }
/// The first of its way through the yard.
#[unsafe(no_mangle)]
pub extern "C" fn fetched_f64() -> u64 { shown(include_str!("../../../scenarios/errand.toml"), 20.0) }
/// The first rooms.
#[unsafe(no_mangle)]
pub extern "C" fn shared_f64() -> u64 { shown(include_str!("../../../scenarios/fleet.toml"), 20.0) }
