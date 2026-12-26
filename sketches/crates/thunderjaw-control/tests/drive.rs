//! Robots in the simulator that drive the paths of the planners.
use thunderjaw_control::{Error, Following, PurePursuit, Stanley, Tracker};
use thunderjaw_core::{Action, Bounds, Duration, Float, Path, Rng, Transform3, Rotation, Vector3, VelocityCommand, angle_between};
use thunderjaw_planning::{AStar, Budget, Inflated, Planner, Request, RrtStar, Smooth, SpeedLimits};
use thunderjaw_sim::{Ackermann, DiffDrive, Flying, Kinematic, Place, Quadrotor, Robot, World, WorldGen};

const MS: Duration = Duration::from_millis(1);

#[derive(Clone, Copy, Debug, Default)]
struct Driven { worst: f64, usual: f64, end: f64, seconds: f64, planned: f64, last: VelocityCommand }

/// Drives a path to its end and a second longer, with a new order `every` so many milliseconds
/// from a pose that is off by `noise` metres and a tenth as many radians per centimetre.
fn drive<T: Float>(robot: &mut dyn Robot<T>, tracker: &dyn Tracker<T>, path: &Path<T>, every: u64, noise: f64) -> Driven {
    let world = World::new();
    let mut way = Following::new(path.clone()).unwrap();
    let mut truly = way.clone();
    let mut rng = Rng::new(1);
    let planned = path.duration().unwrap().as_secs::<f64>();
    let (mut worst, mut sum, mut seconds, mut n, mut last) = (0.0_f64, 0.0, 0.0, 0, VelocityCommand::default());
    let end = path.poses.last().unwrap().translation;
    let steps = ((planned * 1.5 + 5.0) * 1e3) as u64 / every;
    for k in 0..steps {
        let mut pose = robot.state().pose;
        truly.locate(&pose.translation).unwrap();
        if truly.left() > T::lit(0.05) { // how it stops is another matter
            worst = worst.max(truly.off().to_f64());
            (sum, n) = (sum + truly.off().to_f64().powi(2), n + 1);
        }
        if (pose.translation - end).norm() > T::lit(0.05) { seconds = (k * every) as f64 * 1e-3 }
        let mut some = |size: f64| rng.gaussian(T::zero(), T::lit(size));
        pose.translation += Vector3::new(some(noise), some(noise), T::zero());
        pose.rotation = Rotation::from_euler_angles(T::zero(), T::zero(), some(noise)) * pose.rotation;
        last = tracker.step(&mut way, &pose, Duration::from_millis(every as i64)).unwrap();
        robot.command(&Action::Velocity(last)).unwrap();
        for _ in 0..every { robot.advance(&world, MS).unwrap(); }
    }
    let gap = (robot.state().pose.translation - end).norm().to_f64();
    let last = VelocityCommand { forward: last.forward.to_f64(), sideways: 0.0, up: last.up.to_f64(), turn: last.turn.to_f64() };
    Driven { worst, usual: (sum / n as f64).sqrt(), end: gap, seconds, planned, last }
}

fn curve<T: Float>(limits: &SpeedLimits<T>, count: usize, at: impl Fn(f64) -> [f64; 3]) -> Path<T> {
    let poses = (0..=count).map(|i| { let [x, y, z] = at(i as f64 / count as f64); Transform3::from_translation(T::lit(x), T::lit(y), T::lit(z)) }).collect();
    limits.along(&Path { poses, speeds: None }, T::zero(), T::zero())
}

fn facing<T: Float>(path: &Path<T>, turned: f64) -> Transform3<T> {
    let (a, b) = (path.poses[0].translation, path.poses[1].translation);
    Transform3::new(Rotation::from_euler_angles(T::zero(), T::zero(), (b.y - a.y).atan2(b.x - a.x) + T::lit(turned)), a)
}

fn show(name: &str, d: Driven) {
    println!("  {name:44} off {:5.1} cm at worst, {:4.1} usually, {:4.1} cm from the end after {:5.1} s of {:5.1}", d.worst * 100.0, d.usual * 100.0, d.end * 100.0, d.seconds, d.planned);
}

/// A path by its shape: a loop, an eight that crosses itself, and a weave.
fn shapes<T: Float>() -> [(&'static str, Path<T>); 3] {
    use std::f64::consts::TAU;
    let limits = SpeedLimits { top: T::lit(0.9), ..Default::default() };
    [
        ("circle of 1 m", curve(&limits, 400, |t| [(t * TAU).sin(), 1.0 - (t * TAU).cos(), 0.0])),
        ("eight", curve(&limits, 800, |t| [3.0 * (t * TAU).sin(), 1.5 * (2.0 * t * TAU).sin(), 0.0])),
        ("weave", curve(&limits, 800, |t| [12.0 * t, (t * 2.0 * TAU).sin(), 0.0])),
    ]
}

fn stays_on<T: Float>() {
    for (name, path) in shapes::<T>() {
        println!("{name}, {}", std::any::type_name::<T>());
        for noise in [0.0, 0.02] {
            let start = facing(&path, 0.0);
            let runs = [
                ("pure pursuit, two wheels", drive(&mut Kinematic::new(DiffDrive::default(), start), &PurePursuit::default(), &path, 20, noise)),
                ("pure pursuit, car", drive(&mut Kinematic::new(Ackermann::default(), start), &PurePursuit { spin: None, ..Default::default() }, &path, 20, noise)),
                ("Stanley, car", drive(&mut Kinematic::new(Ackermann::default(), start), &Stanley::default(), &path, 20, noise)),
            ];
            for (tracker, driven) in runs {
                show(&format!("{tracker}, noise {noise}"), driven);
                assert!(driven.worst < 0.05 && driven.end < 0.06 && driven.seconds < driven.planned * 1.02);
                if noise == 0.0 { assert!(driven.worst < 0.03 && driven.end < 0.005 && driven.last == VelocityCommand::default()) }
            }
        }
    }
}
#[test]
fn a_robot_stays_on_its_path() { stays_on::<f64>(); stays_on::<f32>() }

#[test]
fn it_turns_on_the_spot_to_a_path_behind_it() {
    let path: Path = curve(&SpeedLimits::default(), 100, |t| [5.0 * t, 0.0, 0.0]);
    let gone = drive(&mut Kinematic::new(DiffDrive::default(), facing(&path, 3.1)), &PurePursuit::default(), &path, 20, 0.0);
    show("facing away", gone);
    assert!(gone.worst < 0.1 && gone.end < 0.01 && gone.seconds < gone.planned + 3.0);
}

#[test]
fn a_quadrotor_flies_up_and_along() {
    let limits = SpeedLimits { speed_up: 1.0, slow_down: 1.0, sideways: 1.0, ..Default::default() };
    let path: Path = curve(&limits, 400, |t| [6.0 * t, (6.0 * t).sin(), 1.0 + 2.0 * t]);
    let up: Path = curve(&limits, 1, |t| [0.0, 0.0, 1.0 + 3.0 * t]);
    for (name, path) in [("weave", &path), ("straight up", &up)] {
        let mut craft = Flying::new(Quadrotor::default(), facing(path, 0.0));
        let flown = drive(&mut craft, &PurePursuit { delay: 0.33, ..Default::default() }, path, 20, 0.0);
        show(name, flown);
        assert!(flown.worst < 0.05 && flown.end < 0.03);
        if name != "weave" { assert!(craft.state().pose.to_planar().angle.abs() < 1e-6) }
    }
}

#[test]
fn a_path_knows_where_the_robot_is() {
    let limits = SpeedLimits::default();
    let bare = Path { poses: vec![Transform3::identity(); 2], speeds: None };
    assert_eq!(Following::<f64>::new(bare.clone()).unwrap_err(), Error::NotDrivable);
    let mut still = Following::new(Path { speeds: Some(vec![0.0; 2]), ..bare }).unwrap();
    still.locate(&Vector3::new(3.0, 4.0, 0.0)).unwrap();
    assert_eq!((still.off(), still.left()), (5.0, 0.0));

    // Out and back, 30 cm apart: the place beside it is on the way back, 9 m further on.
    let there = [[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [5.0, 0.3, 0.0], [0.0, 0.3, 0.0]];
    let mut way = Following::<f64>::new(curve(&limits, 3, |t| there[(t * 3.0).round() as usize])).unwrap();
    way.locate(&Vector3::new(0.5, 0.2, 0.0)).unwrap();
    assert!((way.done() - 0.5).abs() < 1e-12 && (way.off() - 0.2).abs() < 1e-12);
    way.locate(&Vector3::new(4.0, -0.1, 0.0)).unwrap(); // carried forward, a long way
    assert!((way.done() - 4.0).abs() < 1e-12);
    let before = way.clone();
    assert_eq!(way.locate(&Vector3::new(f64::NAN, 0.0, 0.0)).unwrap_err(), Error::NotFinite);
    assert_eq!(way, before);
    // Past the end it goes straight on, so there is still a direction to steer in.
    assert!((way.at(way.length() + 1.0).point - Vector3::new(-1.0, 0.3, 0.0)).norm() < 1e-12);
}

fn planned(place: Place, smooth: &Smooth) -> Vec<Path> {
    let made = (0..9).filter_map(|seed| WorldGen { place: place.clone(), size: [30.0, 20.0], seed, robot_radius: 0.3 }.build().ok());
    made.map(|m| {
        let request = Request::new([m.start.x, m.start.y], [m.goal.x, m.goal.y], Bounds::new([0.0, 0.0], [30.0, 20.0]));
        let world = Inflated::new(&m.world, 0.3);
        let limits = SpeedLimits::default();
        let plan = AStar { cell: 0.1, weight: 1.0 }.plan(&request, &world, &Budget::default()).unwrap();
        limits.along(&smooth.path(&plan, &limits, &world), 0.0, 0.0)
    }).collect()
}

fn all(name: &str, paths: &[Path], every: u64, noise: f64, tracker: &dyn Tracker, robot: impl Fn(Transform3) -> Box<dyn Robot>) {
    let runs: Vec<_> = paths.iter().map(|path| drive(&mut *robot(facing(path, 0.0)), tracker, path, every, noise)).collect();
    let count = runs.len() as f64;
    let sum = |f: fn(&Driven) -> f64| runs.iter().map(f).sum::<f64>() / count;
    let most = |f: fn(&Driven) -> f64| runs.iter().map(f).fold(0.0, f64::max);
    println!("  {name:36} off {:5.1} cm at worst, {:4.1} usually, end {:4.1} cm, {:5.1} s of {:5.1}", most(|r| r.worst) * 100.0, sum(|r| r.usual) * 100.0, most(|r| r.end) * 100.0, sum(|r| r.seconds), sum(|r| r.planned));
}

#[test]
#[ignore = "takes time"]
fn on_planned_paths() {
    let places = [("office", Place::Office { rooms: [4, 3], door_width: 1.0 }), ("warehouse", Place::Warehouse { aisle_width: 2.0, shelf_depth: 1.0 }), ("hall", Place::Hall { crates: 40 })];
    for (name, place) in places {
        let paths = planned(place.clone(), &Smooth::default());
        println!("{name}, {} paths of {:.1?} m, diff drive", paths.len(), paths.iter().map(|path| path.length()).collect::<Vec<_>>());
        for ahead in [0.3, 0.5, 0.8] { for noise in [0.0, 0.02] {
            all(&format!("pursuit {ahead} s, noise {noise}"), &paths, 20, noise, &PurePursuit { ahead, ..Default::default() }, |start| Box::new(Kinematic::new(DiffDrive::default(), start)));
        } }
        for curve in [2.0, 4.0] {
            let paths = planned(place.clone(), &Smooth { curve, ..Default::default() });
            let sharpest: Vec<_> = paths.iter().map(|path| {
                let way = Following::new(path.clone()).unwrap();
                (0..(way.length() / 0.02) as usize).map(|i| way.at(i as f64 * 0.02).bend.abs()).fold(0.0, f64::max)
            }).collect();
            println!(" car, curves up to {curve} m; sharpest bends {:.1?} 1/m", sharpest);
            for noise in [0.0, 0.02] {
                all(&format!("pursuit, noise {noise}"), &paths, 20, noise, &PurePursuit { spin: None, ..Default::default() }, |start| Box::new(Kinematic::new(Ackermann::default(), start)));
                all(&format!("Stanley, noise {noise}"), &paths, 20, noise, &Stanley::default(), |start| Box::new(Kinematic::new(Ackermann::default(), start)));
            }
        }
    }
}

/// As Hoffmann et al. wrote it, with the front axle on the path.
struct FrontAxle(Stanley);
impl Tracker for FrontAxle {
    fn step(&self, way: &mut Following, pose: &Transform3, dt: Duration) -> Result<VelocityCommand, Error> {
        let Stanley { wheel_base, max_steer, gain, soft, .. } = self.0;
        let facing = pose.to_planar().angle;
        let front = pose.translation + Vector3::new(facing.cos(), facing.sin(), 0.0) * wheel_base;
        let place = way.locate(&front)?;
        let speed = way.speed_after(dt.as_secs());
        let off = place.point - front;
        let left = off.y * place.heading.cos() - off.x * place.heading.sin();
        let steer = angle_between(facing, place.heading) + (gain * left / (soft + speed)).atan();
        Ok(VelocityCommand { forward: speed, turn: speed * steer.clamp(-max_steer, max_steer).tan() / wheel_base, ..Default::default() })
    }
}

#[test]
#[ignore = "takes time"]
fn which_axle() {
    use std::f64::consts::TAU;
    let limits = SpeedLimits { top: 0.9, ..Default::default() };
    for r in [0.8, 1.0, 2.0, 4.0] {
        let path: Path = curve(&limits, 400, |t| [r * (t * TAU).sin(), r - r * (t * TAU).cos(), 0.0]);
        for (name, tracker) in [("front axle", &FrontAxle(Stanley::default()) as &dyn Tracker), ("rear axle", &Stanley::default()), ("pure pursuit", &PurePursuit { spin: None, ..Default::default() })] {
            show(&format!("circle of {r} m, {name}"), drive(&mut Kinematic::new(Ackermann::default(), facing(&path, 0.0)), tracker, &path, 20, 0.0));
        }
    }
    println!("from 1 m beside a straight path");
    let path: Path = curve(&limits, 100, |t| [15.0 * t, 0.0, 0.0]);
    for gain in [1.0, 2.0, 4.0] {
        let start = Transform3::from_translation(0.0, 1.0, 0.0);
        let mut robot = Kinematic::new(Ackermann::default(), start);
        let (mut way, tracker) = (Following::new(path.clone()).unwrap(), Stanley { gain, ..Default::default() });
        let mut low = 0.0_f64;
        let mut row = vec![];
        for k in 0..900 {
            let order = tracker.step(&mut way, &robot.state().pose, Duration::from_millis(20)).unwrap();
            robot.command(&Action::Velocity(order)).unwrap();
            for _ in 0..20 { robot.advance(&World::new(), MS).unwrap(); }
            let at = robot.state().pose.translation;
            low = low.min(at.y);
            if k % 100 == 99 { row.push(at.y) }
        }
        println!("  gain {gain}: every 2 s {row:.2?} m, over by {:.1} cm", -low * 100.0);
    }
}

#[test]
#[ignore = "takes time"]
fn in_the_air() {
    let made = (0..9).filter_map(|seed| WorldGen { place: Place::Hall { crates: 60 }, size: [20.0, 15.0], seed, robot_radius: 0.3 }.build().ok());
    for top in [1.0, 2.0] {
        let limits = SpeedLimits { top, speed_up: 1.0, slow_down: 1.0, sideways: 1.0, ..Default::default() };
        let paths: Vec<_> = made.clone().map(|m| {
            let request = Request::new([m.start.x, m.start.y, 0.5], [m.goal.x, m.goal.y, 1.5], Bounds::new([0.0, 0.0, 0.3], [20.0, 15.0, 2.5]));
            let world = Inflated::new(&m.world, 0.3);
            let plan = RrtStar { samples: 1000, ..Default::default() }.plan(&request, &world, &Budget::default()).unwrap();
            limits.along(&Smooth::default().path(&plan, &limits, &world), 0.0, 0.0)
        }).collect();
        println!("{} paths, up to {top} m/s", paths.len());
        for delay in [0.0, 0.2, 0.33, 0.5] { for ahead in [0.3, 0.5, 0.7] { for noise in [0.0, 0.02] {
            all(&format!("pursuit {ahead} s, delay {delay}, noise {noise}"), &paths, 20, noise, &PurePursuit { ahead, delay, ..Default::default() }, |start| Box::new(Flying::new(Quadrotor::default(), start)));
        } } }
    }
}

#[test]
#[ignore = "takes time"]
fn starting_turned_away() {
    let limits = SpeedLimits::default();
    let path: Path = curve(&limits, 100, |t| [5.0 * t, 0.0, 0.0]);
    for turned in [0.0, 0.8, 1.6, 2.5, 3.1] {
        for spin in [Some(1.5), None] {
            show(&format!("turned by {turned}, spin {spin:?}"), drive(&mut Kinematic::new(DiffDrive::default(), facing(&path, turned)), &PurePursuit { spin, ..Default::default() }, &path, 20, 0.0));
        }
    }
}

/// At the start of a path the speed is zero. A robot that stands beside it would never set out.
#[test]
fn a_robot_beside_the_start_sets_out() {
    let limits = SpeedLimits::default();
    let mut way = Following::<f64>::new(limits.along(&Path::through(&[Vector3::zeros(), Vector3::new(3.0, 0.0, 0.0)]), 0.0, 0.0)).unwrap();
    way.locate(&Vector3::new(-0.05, 0.0, 0.0)).unwrap();
    assert!(way.done() == 0.0 && way.speed_after(0.0) > 0.1, "{}", way.speed_after(0.0));
    way.locate(&Vector3::zeros()).unwrap();
    assert_eq!(way.speed_after(0.0), 0.0);
}
