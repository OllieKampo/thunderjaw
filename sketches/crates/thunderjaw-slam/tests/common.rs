#![allow(dead_code)]
use thunderjaw_control::PurePursuit;
use thunderjaw_core::*;
use thunderjaw_nav::{Around, Goal, Navigator, State};
use thunderjaw_planning::{DStarLite, Inflated};
use thunderjaw_sim::*;

/// What a robot's sensors said on a drive, and where it really was.
#[derive(Clone)]
pub struct Driven<T: Float = f64> {
    pub world: World,
    pub size: [f64; 2],
    pub eye: Transform3<T>,
    pub readings: Vec<Stamped<Reading<T>>>,
    pub truth: Vec<(Time, Transform3)>,
}

#[derive(Clone)]
pub struct Trip { pub lidar: Lidar2, pub wheels: WheelOdometry, pub goals: usize, pub people: usize, pub top: f64, pub rings: bool }
impl Default for Trip { fn default() -> Self { Self { lidar: Lidar2::default(), wheels: WheelOdometry::default(), goals: 8, people: 0, top: 1.0, rings: false } } }

pub fn made(kind: u64, seed: u64) -> Option<(Generated, [f64; 2])> {
    let (place, size) = match kind {
        0 => (Place::Office { rooms: [4, 3], door_width: 1.0 }, [30.0, 20.0]),
        1 => (Place::Warehouse { aisle_width: 2.0, shelf_depth: 1.0 }, [30.0, 20.0]),
        _ => (Place::Hall { crates: 25 }, [20.0, 14.0]),
    };
    Some((WorldGen { place, size, seed, robot_radius: 0.3 }.build().ok()?, size))
}

/// Takes a robot to places all over a world and back to where it began. The robot knows the world
/// and its pose, so that its sensors are all that a test is about.
pub fn drive(made: &Generated, size: [f64; 2], seed: u64, trip: &Trip) -> Driven {
    let start = Transform3::from_translation(made.start.x, made.start.y, 0.0);
    let mut s = Simulation::<f64>::new(made.world.clone(), Duration::from_millis(5), seed);
    let rover = s.add_robot("rover", Kinematic::new(DiffDrive::default(), start)).unwrap();
    let eye = Transform3::new(Rotation::from_euler_angles(0.0, 0.0, 0.3), Vector3::new(0.1, 0.05, 0.45));
    if trip.rings { s.mount(rover, "lidar", eye, 10.0, Lidar3::default()).unwrap(); } else { s.mount(rover, "lidar", eye, 10.0, trip.lidar.clone()).unwrap(); }
    s.mount(rover, "wheels", Transform3::identity(), 50.0, trip.wheels).unwrap();
    s.mount(rover, "imu", Transform3::identity(), 100.0, Imu::default()).unwrap();
    let mut rng = Rng::new(seed ^ 5);
    let any = |rng: &mut Rng, room: f64| loop { let p = Point2::new(rng.uniform::<f64>() * size[0], rng.uniform::<f64>() * size[1]); if Inflated::new(&made.world, room).is_free(&p) { break p } };
    for _ in 0..trip.people {
        let from = any(&mut rng, 0.4);
        let to = loop { let p = any(&mut rng, 0.4); if (p - from).norm() > 3.0 && Inflated::new(&made.world, 0.35).is_segment_free(&from, &p) { break p } };
        let secs = (to - from).norm() / (0.6 + 0.8 * rng.uniform::<f64>());
        let place = |p: Point2<f64>| Point3::new(p.x, p.y, 0.0);
        let corners = vec![(Duration::from_secs(0.0), place(from)), (Duration::from_secs(secs), place(to)), (Duration::from_secs(2.0 * secs), place(from))];
        s.add_mover(Figure::Person { height: 1.75 }, Route::Corners { corners, looped: true }, 0.0);
    }
    let mut goals: Vec<Point2<f64>> = (1..trip.goals).map(|_| any(&mut rng, 0.5)).collect();
    goals.push(made.start);
    let mut navigator = Navigator::new(DStarLite { cell: 0.1 }, PurePursuit::default(), 0.3, Bounds::new([0.0, 0.0], size));
    navigator.limits.top = trip.top;
    let (mut readings, mut truth) = (vec![], vec![]);
    for goal in goals {
        let mut trip = navigator.start(Goal::at([goal.x, goal.y])).unwrap();
        while !trip.state().is_over() {
            let pose = s.robot(rover).unwrap().state().pose;
            let order = navigator.step(&mut trip, &pose, &Around::new(&made.world), Duration::from_millis(20)).unwrap();
            s.send(rover, Action::Velocity(order)).unwrap();
            for _ in 0..4 {
                let report = s.step().unwrap();
                let time = report.time;
                readings.extend(report.readings.iter().map(|reading| reading.1.clone()));
                truth.push((time, s.robot(rover).unwrap().state().pose));
            }
        }
        if trip.state() != State::Arrived { println!("    {:?} on the way to {goal}", trip.state()) }
    }
    Driven { world: made.world.clone(), size, eye, readings, truth }
}

impl<T: Float> Driven<T> {
    pub fn at(&self, time: Time) -> Transform3 { self.truth[self.truth.partition_point(|(t, _)| *t < time).min(self.truth.len() - 1)].1 }
    pub fn long(&self) -> f64 { self.truth.windows(2).map(|two| (two[1].1.translation - two[0].1.translation).norm()).sum() }
}

/// How the robot of `drive` is built.
pub fn rig() -> thunderjaw_slam::Rig { thunderjaw_slam::Rig { lidar: Transform3::new(Rotation::from_euler_angles(0.0, 0.0, 0.3), Vector3::new(0.1, 0.05, 0.45)), ..Default::default() } }
