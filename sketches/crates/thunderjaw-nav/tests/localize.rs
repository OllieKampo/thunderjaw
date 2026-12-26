//! Pose fusion on the simulator's sensors, with everything that can go wrong with them.
use thunderjaw_core::*;
use thunderjaw_filters::DeadReckoning;
use thunderjaw_nav::{Around, Drift, Error, Estimate, Goal, Heard, Motion, Navigator, PoseFusion, State};
use thunderjaw_control::PurePursuit;
use thunderjaw_planning::{AStar, ThetaStar};
use thunderjaw_sim::*;

fn ms(ms: i64) -> Duration { Duration::from_millis(ms) }

/// A course of orders for a rover, and what its sensors said of it.
#[derive(Clone)]
struct Drive {
    seconds: usize,
    gps: Gps,
    wheels: WheelOdometry,
    imu: Imu,
    faults: Faults,      // of the GPS
    all: Faults,         // of the others
    antenna: Vector3<f64>,
    heading_off: f64,    // what the filter is told, less the truth
    lie: f64,            // m, the same for the place, which it is not warned of
    lies: bool,          // nor of the heading
    runs_off: bool,      // drives before its first reading
    settle: usize,       // s before the score begins
}

impl Default for Drive {
    fn default() -> Self {
        Self {
            seconds: 120,
            gps: Gps::default(),
            wheels: WheelOdometry::default(),
            imu: Imu::default(),
            faults: Faults::default(),
            all: Faults::default(),
            antenna: Vector3::zeros(),
            heading_off: 0.0,
            lie: 0.0,
            lies: false,
            runs_off: false,
            settle: 10,
        }
    }
}

/// How far the filter was off, and how surprised it should have been.
#[derive(Default, Clone, Copy, Debug)]
struct Score { place: f64, worst: f64, heading: f64, surprise: f64, count: f64, refused: usize, late: usize }

impl Score {
    fn add(&mut self, estimate: &Estimate, truth: &Transform3) {
        let off = (estimate.pose.translation - truth.translation).xy();
        let turn = (estimate.pose.rotation * truth.rotation.inverse()).scaled_axis().z;
        let off = Vector::<f64, 3>::from([off.x, off.y, turn]);
        let flat = [0, 1, 5];
        let spread = Matrix::<f64, 3, 3>::from_fn(|r, c| estimate.covariance[(flat[r], flat[c])]);
        self.place += off.xy().norm_squared();
        self.worst = self.worst.max(off.xy().norm());
        self.heading += turn * turn;
        self.surprise += off.dot(&spread.cholesky().expect("a covariance").solve(&off));
        self.count += 1.0;
    }
    fn join(self, more: Self) -> Self {
        Self { place: self.place + more.place, worst: self.worst.max(more.worst), heading: self.heading + more.heading,
            surprise: self.surprise + more.surprise, count: self.count + more.count, refused: self.refused + more.refused, late: self.late + more.late }
    }
    fn say(&self, name: &str) -> [f64; 3] {
        let [p, h, s] = [(self.place / self.count).sqrt(), (self.heading / self.count).sqrt(), self.surprise / self.count];
        println!("{name:<52} {p:.3} m (worst {:.2})  {:.2}°  surprise {s:.2} of 3  refused {} late {}", self.worst, h.to_degrees(), self.refused, self.late);
        [p, h, s]
    }
}

impl Drive {
    fn go(&self, seed: u64, fusion: &PoseFusion) -> Score {
        let mut s = Simulation::new(World::new(), ms(2), seed);
        let rover = s.add_robot("rover", Kinematic::new(DiffDrive::default(), Transform3::identity())).unwrap();
        let o = Transform3::identity();
        let wheels = s.mount(rover, "wheels", o, 50.0, self.wheels).unwrap();
        let imu = s.mount(rover, "imu", o, 100.0, self.imu).unwrap();
        let mast = Transform3::new(Rotation::identity(), self.antenna);
        let gps = s.mount(rover, "gps", mast, 5.0, self.gps.clone()).unwrap();
        s.set_faults(gps, self.faults);
        s.set_faults(wheels, self.all);
        s.set_faults(imu, self.all);
        s.switch_faults(true);
        let mut rng = Rng::new(seed ^ 0xabc);
        let place = PositionFix { position: Point3::new(self.lie + rng.gaussian(0.0, 0.5), rng.gaussian(0.0, 0.5), 0.0) + self.antenna, covariance: Matrix::<f64, 3, 3>::from_diagonal_element(0.25) };
        let place = Stamped { time: Time::ZERO, frame: FrameId::WORLD, value: place };
        let mut robot = fusion.start(&place, self.heading_off, if self.lies { 0.05 } else { self.heading_off.abs().max(0.05) }).unwrap();
        let mut score = Score::default();
        for step in 0..self.seconds * 500 {
            if step % 1000 == 0 {
                let order = VelocityCommand { forward: rng.uniform::<f64>(), turn: 2.0 * rng.uniform::<f64>() - 1.0, ..Default::default() };
                // Every fifth time it rests.
                let order = if step % 5000 == 4000 || step == 0 && !self.runs_off { VelocityCommand::default() } else { order };
                s.send(rover, Action::Velocity(order)).unwrap();
            }
            let report = s.step().unwrap().clone();
            for (_, reading) in &report.readings {
                match fusion.hear(&mut robot, reading).unwrap_or_else(|e| panic!("{e} at {:?}", report.time)) {
                    Heard::Refused => score.refused += 1,
                    Heard::TooLate => score.late += 1,
                    _ => {}
                }
            }
            if step % 50 == 0 && step > self.settle * 500 {
                let truth = s.robot(rover).unwrap().state().pose;
                score.add(&fusion.at(&robot, report.time).unwrap(), &truth);
            }
        }
        score
    }

    fn many(&self, runs: u64, fusion: &PoseFusion) -> Score { (0..runs).map(|seed| self.go(seed, fusion)).fold(Score::default(), Score::join) }
}

fn wheels_only() -> PoseFusion { PoseFusion { motion: Motion::Wheels { wheels: DeadReckoning::default(), gyro: None }, ..PoseFusion::default() } }

fn both(name: &str, runs: u64, drive: &Drive, change: impl Fn(&mut PoseFusion)) {
    std::thread::scope(|scope| {
        let kinds = [("wheels", wheels_only()), ("wheels, gyro", PoseFusion::default()), ("IMU, wheels", PoseFusion::inertial())];
        let all: Vec<_> = kinds.into_iter().map(|(kind, mut fusion)| {
            change(&mut fusion);
            (kind, scope.spawn(move || drive.many(runs, &fusion)))
        }).collect();
        println!("{name}");
        for (kind, score) in all { score.join().unwrap().say(&format!("    {kind}")); }
    });
}

const RUNS: u64 = 12;

#[test]
#[ignore = "measures"]
fn ordinary() {
    let d = Drive::default();
    both("ordinary", RUNS, &d, |_| {});
    let drift = Some(GpsDrift { size: 2.0, memory: ms(20_000), jump: 0.0, jump_every: ms(1_000_000_000) });
    let drifting = Drive { gps: Gps { drift, ..Gps::default() }, ..d.clone() };
    both("GPS drifts 2 m, not told", RUNS, &drifting, |_| {});
    both("GPS drifts 2 m, told", RUNS, &drifting, |f| f.drift = Some(Drift { size: 2.0, memory: ms(20_000) }));
    both("told, and it does not drift", RUNS, &d, |f| f.drift = Some(Drift { size: 2.0, memory: ms(20_000) }));
    let mast = Drive { antenna: Vector3::new(0.3, 0.1, 0.5), ..d.clone() };
    both("antenna on a mast", RUNS, &mast, |f| f.antenna = mast.antenna);
}

#[test]
#[ignore = "measures"]
fn lies() {
    let d = Drive::default();
    let start = Drive { settle: 60, ..d.clone() };
    both("heading 46° off, told", RUNS, &Drive { heading_off: 0.8, ..start.clone() }, |_| {});
    both("heading 46° off, not told", RUNS, &Drive { heading_off: 0.8, lies: true, ..start.clone() }, |_| {});
    both("place 10 m off, not told", RUNS, &Drive { lie: 10.0, ..start.clone() }, |_| {});
}

#[test]
#[ignore = "measures"]
fn faults() {
    let d = Drive::default();
    let slip = Some(Slip { every: 10.0, length: 1.0, extra: 0.5 });
    both("wheels slip", RUNS, &Drive { wheels: WheelOdometry { slip, ..WheelOdometry::default() }, ..d.clone() }, |_| {});
    let sized = WheelOdometry { radius_error: 0.02, base_error: 0.03, ..WheelOdometry::default() };
    both("wheels 2% too large, base 3% off", RUNS, &Drive { wheels: sized, ..d.clone() }, |_| {});
    let jumps = Some(GpsDrift { size: 0.01, memory: ms(10_000), jump: 5.0, jump_every: ms(20_000) });
    both("GPS jumps 5 m every 20 s", RUNS, &Drive { gps: Gps { drift: jumps, ..Gps::default() }, ..d.clone() }, |_| {});
    let gone = vec![Outage::During { from: Time::from_nanos(60_000_000_000), to: Time::from_nanos(90_000_000_000) }];
    both("no GPS for 30 s", RUNS, &Drive { gps: Gps { outages: gone, ..Gps::default() }, settle: 60, seconds: 91, ..d.clone() }, |_| {});
}

#[test]
#[ignore = "measures"]
fn post() {
    let d = Drive::default();
    let late = Faults { delay: ms(200), jitter: ms(100), loss: 0.1 };
    both("GPS 0.2-0.3 s late, a tenth lost", RUNS, &Drive { faults: late, ..d.clone() }, |_| {});
    let all = Faults { delay: ms(5), jitter: ms(40), loss: 0.2 };
    both("everything late, a fifth lost", RUNS, &Drive { faults: late, all, ..d.clone() }, |_| {});
    both("the same, and late readings left out", RUNS, &Drive { faults: late, all, ..d.clone() }, |f| f.late = ms(1));
}

fn at(time: Time, x: f64, y: f64, deviation: f64) -> Stamped<PositionFix> {
    let value = PositionFix { position: Point3::new(x, y, 0.0), covariance: Matrix::<f64, 3, 3>::from_diagonal_element(deviation * deviation) };
    Stamped { time, frame: FrameId::WORLD, value }
}

#[test]
fn a_rover_is_found_and_the_filter_knows_how_well() {
    let drive = Drive { seconds: 60, ..Drive::default() };
    for (fusion, off) in [(wheels_only(), 0.25), (PoseFusion::default(), 0.16), (PoseFusion::inertial(), 0.18)] {
        let [place, _, surprise] = drive.many(6, &fusion).say("ordinary");
        assert!(place < off && (1.5..4.5).contains(&surprise));
    }
}

/// Everything a rover hears in some seconds, in the order it arrives.
fn heard(seconds: usize, delay: i64) -> Vec<Stamped<Reading>> {
    let mut s = Simulation::new(World::new(), ms(2), 5);
    let rover = s.add_robot("rover", Kinematic::new(DiffDrive::default(), Transform3::identity())).unwrap();
    let o = Transform3::identity();
    s.mount(rover, "wheels", o, 50.0, WheelOdometry::default()).unwrap();
    s.mount(rover, "imu", o, 100.0, Imu::default()).unwrap();
    let gps = s.mount(rover, "gps", o, 5.0, Gps::default()).unwrap();
    s.set_faults(gps, Faults { delay: ms(delay), ..Faults::default() });
    s.switch_faults(true);
    s.run(ms(1000)).unwrap();
    s.send(rover, Action::Velocity(VelocityCommand { forward: 0.8, turn: 0.4, ..Default::default() })).unwrap();
    s.run(ms(1000 * seconds as i64)).unwrap().readings.into_iter().map(|(_, reading)| reading).collect()
}

#[test]
fn the_order_in_which_readings_come_changes_nothing() {
    for fusion in [wheels_only(), PoseFusion::default(), PoseFusion::inertial()] {
        let start = Stamped { time: Time::from_nanos(1_000_000_000), ..at(Time::ZERO, 0.0, 0.0, 0.5) };
        let run = |readings: &[Stamped<Reading>]| {
            // It stands still for a second first, so that the IMU can show which way is up.
            let mut robot = fusion.start(&Stamped { time: Time::ZERO, ..start }, 0.0, 0.1).unwrap();
            let still = ImuSample { angular_velocity: Vector3::zeros(), acceleration: Vector3::new(0.0, 0.0, 9.81) };
            for k in 1..=60 { fusion.hear(&mut robot, &Stamped { time: Time::ZERO + ms(10 * k), frame: FrameId::WORLD, value: still }).unwrap(); }
            for reading in readings { assert_ne!(fusion.hear(&mut robot, reading).unwrap(), Heard::TooLate); }
            fusion.at(&robot, Time::from_nanos(4_000_000_000)).unwrap()
        };
        let sorted = heard(3, 0);
        let late = heard(3, 300);
        // The late ones begin and end with other fixes, so keep to those both have.
        let known: Vec<_> = sorted.iter().filter(|r| late.contains(r)).cloned().collect();
        let late: Vec<_> = late.into_iter().filter(|r| sorted.contains(r)).collect();
        assert!(known.len() == late.len() && known.len() > 450 && known != late);
        assert_eq!(run(&known), run(&late));
        // Shuffled among their neighbours, and some of them twice.
        let mut rng = Rng::new(1);
        let mut mixed: Vec<_> = known.iter().cloned().enumerate().map(|(i, r)| (i as f64 + 20.0 * rng.uniform::<f64>(), r)).collect();
        mixed.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mixed: Vec<_> = mixed.into_iter().map(|(_, r)| r).collect();
        let twice = mixed.iter().flat_map(|r| [r.clone(), r.clone()]).collect::<Vec<_>>();
        assert_eq!(run(&known), run(&mixed));
        assert_eq!(run(&known), run(&twice));
    }
}

#[test]
fn a_fix_far_off_is_refused_until_nothing_else_comes() {
    let fusion = PoseFusion { drift: None, ..wheels_only() };
    let mut robot = fusion.start(&at(Time::ZERO, 0.0, 0.0, 0.5), 0.0, 0.1).unwrap();
    let mut hear = |millis: i64, x: f64| fusion.hear(&mut robot, &at(Time::ZERO + ms(millis), x, 0.0, 0.5)).unwrap();
    assert_eq!((hear(200, 0.3), hear(400, 9.0), hear(400, 9.0), hear(600, 0.1)), (Heard::Used, Heard::Refused, Heard::Again, Heard::Used));
    // It was carried off, and the wheels never turned.
    assert!((1..=99).all(|k| hear(600 + 200 * k, 9.0) == Heard::Refused));
    assert_eq!((hear(20_600, 9.0), hear(20_800, 9.0), hear(19_000, 9.0)), (Heard::Used, Heard::Used, Heard::TooLate));
    let now = fusion.at(&robot, robot.time()).unwrap();
    assert!((now.pose.translation.x - 9.0).abs() < 0.5);
    assert!(fusion.at(&robot, Time::ZERO + ms(19_000)).is_none() && fusion.at(&robot, Time::ZERO + ms(20_500)).is_some());
}

#[test]
fn an_imu_that_moves_at_first_is_not_taken_for_one_that_stands() {
    let fusion = PoseFusion::inertial();
    let mut robot = fusion.start(&at(Time::ZERO, 0.0, 0.0, 0.5), 0.0, 0.1).unwrap();
    let imu = |k: i64, x: f64| Stamped { time: Time::ZERO + ms(10 * k), frame: FrameId::WORLD, value: ImuSample { angular_velocity: Vector3::zeros(), acceleration: Vector3::new(x, 0.0, 9.81) } };
    for k in 1..50 { fusion.hear(&mut robot, &imu(k, if k < 30 { 0.0 } else { 1.0 })).unwrap(); }
    assert!(fusion.at(&robot, robot.time()).is_none());
    assert!(matches!(fusion.hear(&mut robot, &imu(50, 1.0)), Err(Error::Moving)));
    assert_eq!(robot.time(), Time::ZERO + ms(490));
}

#[test]
fn a_gps_that_drifts_does_not_make_it_sure() {
    let drift = Some(GpsDrift { size: 2.0, memory: ms(20_000), jump: 0.0, jump_every: ms(1_000_000_000) });
    let drifting = Drive { gps: Gps { drift, ..Gps::default() }, ..Drive::default() };
    let told = PoseFusion { drift: Some(Drift { size: 2.0, memory: ms(20_000) }), ..PoseFusion::default() };
    let [place, _, surprise] = drifting.many(6, &told).say("told that the GPS drifts");
    let [worse, _, surprised] = drifting.many(6, &PoseFusion::default()).say("not told");
    assert!(place < 0.9 && surprise < 4.0 && worse > 1.2 && surprised > 100.0);
}

/// A rover that knows where it is from its sensors alone, in a hall of crates.
fn on_its_own(seed: u64, fusion: &PoseFusion, noise: f64, room: f64) -> (State, u32, f64, f64) {
    let Ok(m) = (WorldGen { place: Place::Hall { crates: 25 }, size: [30.0, 20.0], seed, robot_radius: 0.6 }).build() else { return (State::Arrived, 0, 0.0, 9.0) };
    let start = Transform3::new(Rotation::from_euler_angles(0.0, 0.0, 1.0), Vector3::new(m.start.x, m.start.y, 0.0));
    let body = Solid::new(Shape::Cylinder { radius: 0.3, height: 0.3 }, Transform3::from_translation(0.0, 0.0, 0.2));
    let mut s = Simulation::new(m.world, ms(2), seed);
    let rover = s.add_robot("rover", Kinematic::new(DiffDrive::default(), start).with_body(body)).unwrap();
    let o = Transform3::identity();
    s.mount(rover, "wheels", o, 50.0, WheelOdometry::default()).unwrap();
    s.mount(rover, "imu", o, 100.0, Imu::default()).unwrap();
    let gps = s.mount(rover, "gps", o, 5.0, Gps { level_noise: noise, ..Gps::default() }).unwrap();
    s.set_faults(gps, Faults { delay: ms(150), jitter: ms(100), loss: 0.1 });
    s.switch_faults(true);
    let mut navigator = Navigator::new(AStar { cell: 0.1, weight: 1.0 }, PurePursuit::default(), 0.3, Bounds::new([0.0; 2], [30.0, 20.0]));
    navigator.room = room;
    let mut whereabouts = fusion.start(&at(Time::ZERO, m.start.x, m.start.y, 0.05), 1.0, 0.05).unwrap();
    let goal = Point2::new(m.goal.x, m.goal.y);
    let mut trip = navigator.start(Goal::at([goal.x, goal.y]).within((noise * 0.3).max(0.1))).unwrap();
    let (mut worst, mut least, mut touches) = (0.0_f64, f64::INFINITY, 0);
    while !trip.state().is_over() && s.report().time < Time::ZERO + ms(200_000) {
        let report = s.run(ms(20)).unwrap();
        touches += report.collisions.len() as u32;
        for (_, reading) in &report.readings { fusion.hear(&mut whereabouts, reading).unwrap(); }
        let Some(now) = fusion.at(&whereabouts, report.time) else { continue };
        let truth = s.robot(rover).unwrap().state().pose.translation;
        worst = worst.max((now.pose.translation - truth).xy().norm());
        least = least.min(Occupancy::<2, f64>::clearance(s.world(), &truth.xy().into()).unwrap() - 0.3);
        let order = navigator.step(&mut trip, &now.pose, &Around::new(s.world()), ms(20)).unwrap();
        s.send(rover, Action::Velocity(order)).unwrap();
    }
    (trip.state(), touches, worst, least)
}

#[test]
#[ignore = "measures"]
fn alone_in_halls() {
    for (noise, room) in [(0.02, 0.05), (0.3, 0.05), (0.3, 0.2), (1.0, 0.05), (1.0, 0.3), (1.0, 0.4)] {
        let runs: Vec<_> = std::thread::scope(|scope| {
            let all: Vec<_> = (0..4).map(|part| scope.spawn(move || (0..5).map(|k| on_its_own(4 * k + part, &PoseFusion::default(), noise, room)).collect::<Vec<_>>())).collect();
            all.into_iter().flat_map(|part| part.join().unwrap()).collect()
        });
        let arrived = runs.iter().filter(|r| r.0 == State::Arrived).count();
        println!("GPS {noise} m, room {room} m: {arrived} of {} arrived, {} touches, off by {:.2} m at worst, least room {:.2} m", runs.len(),
            runs.iter().map(|r| r.1).sum::<u32>(), runs.iter().map(|r| r.2).fold(0.0, f64::max), runs.iter().map(|r| r.3).fold(9.0, f64::min));
        for r in runs.iter().filter(|r| r.0 != State::Arrived) { println!("   {r:?}"); }
    }
}

/// Nothing but an IMU and GPS, and a wall to fly over.
#[test]
fn a_quadrotor_flies_on_what_its_sensors_tell() {
    for seed in 0..4 {
        let mut world = World::new();
        world.add(Solid::block([0.2, 6.0, 2.0], 5.0, 3.0, 0.0));
        let start = Transform3::from_translation(1.0, 3.0, 1.0);
        let mut s = Simulation::new(world, ms(1), seed);
        let craft = s.add_robot("craft", Flying::new(Quadrotor::default(), start)).unwrap();
        let mast = Transform3::from_translation(0.0, 0.0, 0.1);
        s.mount(craft, "imu", Transform3::identity(), 200.0, Imu::default()).unwrap();
        // GPS with a base station nearby, as a craft that flies between walls needs.
        let gps = s.mount(craft, "gps", mast, 10.0, Gps { level_noise: 0.02, height_noise: 0.04, ..Gps::default() }).unwrap();
        s.set_faults(gps, Faults { delay: ms(100), jitter: ms(50), loss: 0.1 });
        s.switch_faults(true);
        let fusion = PoseFusion { antenna: mast.translation, ..PoseFusion::inertial() };
        let place = PositionFix { position: Point3::new(1.0, 3.0, 1.1), covariance: Matrix::<f64, 3, 3>::from_diagonal_element(0.0004) };
        let mut whereabouts = fusion.start(&Stamped { time: Time::ZERO, frame: FrameId::WORLD, value: place }, 0.0, 0.05).unwrap();
        let mut navigator = Navigator::<3>::new(ThetaStar { cell: 0.25, ..Default::default() }, PurePursuit { delay: 0.33, ..Default::default() }, 0.35, Bounds::new([0.0, 0.0, 0.4], [10.0, 6.0, 5.0]));
        navigator.room = 0.2;
        let mut trip = navigator.start(Goal::at([9.0, 3.0, 1.0]).facing(1.0)).unwrap();
        let (mut worst, mut tilt, mut touches, mut surprise, mut count) = (0.0_f64, 0.0_f64, 0, 0.0, 0.0);
        while !trip.state().is_over() && s.report().time < Time::ZERO + ms(60_000) {
            let report = s.run(ms(20)).unwrap();
            touches += report.collisions.len();
            for (_, reading) in &report.readings { fusion.hear(&mut whereabouts, reading).unwrap(); }
            let Some(now) = fusion.at(&whereabouts, report.time) else { continue };
            let truth = s.robot(craft).unwrap().state().pose;
            let (off, turn) = (now.pose.translation - truth.translation, (now.pose.rotation * truth.rotation.inverse()).scaled_axis());
            let error = Vector::<f64, 6>::from([off.x, off.y, off.z, turn.x, turn.y, turn.z]);
            surprise += error.dot(&now.covariance.cholesky().unwrap().solve(&error));
            count += 1.0;
            (worst, tilt) = (worst.max(off.norm()), tilt.max(turn.xy().norm()));
            let order = navigator.step(&mut trip, &now.pose, &Around::new(s.world()), ms(20)).unwrap();
            s.send(craft, Action::Velocity(order)).unwrap();
        }
        let end = s.robot(craft).unwrap().state().pose.translation;
        println!("{:?} at {:.1} s, {touches} touches, off by {worst:.3} m and leaning {:.2}° wrong at worst, surprise {:.1} of 6, end {end:?}", trip.state(), s.report().time.as_nanos() as f64 * 1e-9, tilt.to_degrees(), surprise / count);
        assert!(trip.state() == State::Arrived && touches == 0 && worst < 0.12 && tilt < 0.02);
    }
}

/// Single precision, a kilometre from the origin.
#[test]
fn single_precision_will_do() {
    let mut robot32 = None;
    let fusion = PoseFusion::<f32>::default();
    let double = PoseFusion::<f64>::default();
    let mut robot64 = double.start(&at(Time::ZERO + ms(1000), 1000.0, -500.0, 0.5), 0.0, 0.1).unwrap();
    for reading in heard(30, 0) {
        let robot = robot32.get_or_insert_with(|| {
            let value = PositionFix { position: Point3::new(1000.0_f32, -500.0, 0.0), covariance: Matrix::<f32, 3, 3>::from_diagonal_element(0.25) };
            fusion.start(&Stamped { time: Time::ZERO + ms(1000), frame: FrameId::WORLD, value }, 0.0, 0.1).unwrap()
        });
        let moved = match reading.value {
            Reading::Position(fix) => Reading::Position(PositionFix { position: fix.position + Vector3::new(1000.0, -500.0, 0.0), ..fix }),
            other => other,
        };
        let single = match &moved {
            Reading::Position(fix) => Reading::Position(PositionFix { position: fix.position.map(|v| v as f32), covariance: fix.covariance.map(|v| v as f32) }),
            Reading::Imu(imu) => Reading::Imu(ImuSample { angular_velocity: imu.angular_velocity.map(|v| v as f32), acceleration: imu.acceleration.map(|v| v as f32) }),
            Reading::Odometry(o) => Reading::Odometry(Odometry { pose: o.pose.cast(), twist: Twist3 { linear: o.twist.linear.map(|v| v as f32), angular: o.twist.angular.map(|v| v as f32) }, twist_covariance: o.twist_covariance.map(|v| v as f32) }),
            _ => continue,
        };
        double.hear(&mut robot64, &Stamped { value: moved, time: reading.time, frame: reading.frame }).unwrap();
        fusion.hear(robot, &Stamped { value: single, time: reading.time, frame: reading.frame }).unwrap();
    }
    let (a, b) = (double.at(&robot64, robot64.time()).unwrap(), fusion.at(robot32.as_ref().unwrap(), robot64.time()).unwrap());
    let off = (a.pose.translation - b.pose.translation.map(f64::from)).norm();
    println!("single precision is {:.1} mm off after 30 s", off * 1000.0);
    assert!(off < 0.02 && (b.covariance.map(f64::from) - a.covariance).norm() < 0.05 * a.covariance.norm());
}
