//! The step of a whole simulation: its orders, its clock and its robots, and
//! that the same orders give the same run.

mod common;

use common::{between, some_world};
use std::error::Error as _;
use thunderjaw_core::{
    Action, Duration, Float, Rng, RobotId, Solid, Time, Transform2, Transform3, VelocityCommand,
};
use thunderjaw_sim::{
    Ackermann, BodyState, DiffDrive, Error, Kinematic, Omni, Result, Robot, Simulation, SolidId,
    Touch, World,
};

const STEP: Duration = Duration::from_millis(10);

fn order<T: Float>(forward: f64, turn: f64) -> Action<T> {
    Action::Velocity(VelocityCommand {
        forward: T::lit(forward),
        turn: T::lit(turn),
        ..Default::default()
    })
}

fn body<T: Float>() -> Solid<T> {
    Solid::block([0.4, 0.3, 0.2].map(T::lit), T::zero(), T::zero(), T::zero())
}

fn wheels<T: Float>(x: f64, y: f64) -> Kinematic<DiffDrive<T>, T> {
    let start = Transform2::new(0.0, x, y).cast();
    Kinematic::new(DiffDrive::default(), body(), start).expect("it makes sense")
}

/// An empty world with one robot at its origin.
fn with_one() -> (Simulation, RobotId) {
    let mut simulation = Simulation::new(World::new(), STEP, 1).expect("it is a step");
    let id = simulation.add_robot("rover", wheels(0.0, 0.0));
    (simulation, id.expect("it fits"))
}

fn state<T: Float>(simulation: &Simulation<T>, robot: RobotId) -> BodyState<T> {
    *simulation.robot(robot).expect("it is there").state()
}

#[test]
fn an_order_acts_in_the_next_step_and_until_another_comes() {
    let (mut simulation, rover) = with_one();
    simulation.step().expect("nothing is wrong");
    assert_eq!(state(&simulation, rover).pose, Transform3::identity());

    // Of two for one step, the later one counts.
    for forward in [-1.0, 0.5] {
        simulation
            .send(rover, order(forward, 0.0))
            .expect("it can do so");
    }
    assert_eq!(state(&simulation, rover).twist.linear.x, 0.0);
    simulation.step().expect("nothing is wrong");
    let started = state(&simulation, rover).twist.linear.x;
    assert!(started > 0.0, "{started}");
    for _ in 0..100 {
        simulation.step().expect("nothing is wrong");
    }
    assert!((state(&simulation, rover).twist.linear.x - 0.5).abs() < 1e-12);

    simulation.send(rover, Action::Stop).expect("it can do so");
    for _ in 0..100 {
        simulation.step().expect("nothing is wrong");
    }
    assert_eq!(state(&simulation, rover).twist.linear.x, 0.0);
}

#[test]
fn a_report_has_the_time_and_the_orders_of_its_step() {
    let (mut simulation, rover) = with_one();
    let other = simulation.add_robot("other", wheels(0.0, 2.0));
    let other = other.expect("it fits");
    assert_eq!(simulation.report().time, Time::ZERO);
    let orders = [
        (other, order(1.0, 0.0)),
        (rover, Action::Stop),
        (other, order(0.5, 0.1)),
    ];
    for (robot, action) in orders {
        simulation.send(robot, action).expect("it can do so");
    }
    let report = simulation.step().expect("nothing is wrong").clone();
    assert_eq!(report.orders, orders);
    assert_eq!(report.time, Time::from_nanos(10_000_000));
    assert_eq!(*simulation.report(), report);
    assert_eq!(simulation.clock().steps(), 1);

    let report = simulation.step().expect("nothing is wrong");
    assert_eq!(report.orders, []);
    assert_eq!(report.time, Time::from_nanos(20_000_000));
}

#[test]
fn every_robot_has_a_frame_at_its_pose() {
    let (mut simulation, rover) = with_one();
    let other = simulation.add_robot("other", wheels(0.0, 2.0));
    let other = other.expect("it fits");
    let names: Vec<_> = simulation.robots().collect();
    assert_eq!(names, [(rover, "rover"), (other, "other")]);
    simulation.send(rover, order(1.0, 0.5)).expect("it can");
    for steps in [0, 1, 100] {
        for _ in 0..steps {
            simulation.step().expect("nothing is wrong");
        }
        let frames = simulation.frames().iter();
        let frames: Vec<_> = frames
            .map(|(from, name, pose)| (from, name, *pose))
            .collect();
        let robots = simulation.robots();
        let robots = robots.map(|(robot, name)| ("world", name, state(&simulation, robot).pose));
        assert_eq!(frames, robots.collect::<Vec<_>>());
    }
    assert!(state(&simulation, rover).pose.translation.x > 0.5);
}

/// Robots of all three kinds on the floor of a full world, as far as they
/// find room.
fn crowd<T: Float>(count: usize) -> Simulation<T> {
    let mut simulation =
        Simulation::new(some_world::<T>(3, 80, 12.0), STEP, 1).expect("it is a step");
    let mut rng = Rng::new(3).named("starts");
    for _ in 0..1000 {
        if simulation.robots().len() == count {
            return simulation;
        }
        let (x, y) = (between(&mut rng, 0.0, 12.0), between(&mut rng, 0.0, 12.0));
        let start: Transform2<T> = Transform2::new(between(&mut rng, -3.0, 3.0), x, y).cast();
        let i = simulation.robots().len();
        let name = format!("robot {i}");
        let sense = "it makes sense";
        // One that starts in a solid is refused, and tries another place.
        let _ = match i % 3 {
            0 => {
                let robot = Kinematic::new(DiffDrive::default(), body(), start).expect(sense);
                simulation.add_robot(&name, robot)
            }
            1 => {
                let robot = Kinematic::new(Ackermann::default(), body(), start).expect(sense);
                simulation.add_robot(&name, robot)
            }
            _ => {
                let robot = Kinematic::new(Omni::default(), body(), start).expect(sense);
                simulation.add_robot(&name, robot)
            }
        };
    }
    panic!("there is no room");
}

/// Gives one of the first six robots an order at random, now and then.
fn some_order<T: Float>(simulation: &mut Simulation<T>, rng: &mut Rng) {
    if rng.below(5) == 0 {
        let robot = RobotId(rng.below(6) as u16);
        let action = order(between(rng, -1.0, 1.5), between(rng, -2.0, 2.0));
        simulation.send(robot, action).expect("it can do so");
    }
}

fn same_orders_same_run<T: Float>() {
    let mut runs = [crowd::<T>(6), crowd(6), crowd(7)];
    let mut orders = [(); 3].map(|()| Rng::new(4).named("orders"));
    let mut collisions = 0;
    for step in 0..1500 {
        for (simulation, rng) in runs.iter_mut().zip(&mut orders) {
            some_order(simulation, rng);
            collisions += simulation
                .step()
                .expect("nothing is wrong")
                .collisions
                .len();
        }
        let [first, second, more] = &runs;
        assert_eq!(first.fingerprint(), second.fingerprint(), "step {step}");
        // One more robot shows, and moves none of the others.
        assert_ne!(first.fingerprint(), more.fingerprint(), "step {step}");
        for (robot, name) in first.robots() {
            assert_eq!(state(first, robot), state(more, robot), "{name}, {step}");
        }
    }
    assert!(collisions > 20, "{collisions}");
}

#[test]
fn the_same_orders_give_the_same_run() {
    same_orders_same_run::<f32>();
    same_orders_same_run::<f64>();
}

#[test]
fn an_order_that_differs_in_its_last_bit_shows_in_the_fingerprint() {
    let run = |speed: f64| {
        let (mut simulation, rover) = with_one();
        simulation.send(rover, order(speed, 0.0)).expect("it can");
        let mut all = vec![simulation.fingerprint()];
        for _ in 0..100 {
            simulation.step().expect("nothing is wrong");
            all.push(simulation.fingerprint());
        }
        all
    };
    let (one, other) = (run(0.5), run(0.5_f64.next_up()));
    // It differs from where the robot has reached its speed.
    let (before, after) = (one[0] == other[0], one[100] == other[100]);
    assert_eq!((before, after), (true, false));
    // The clock alone makes two steps differ.
    let mut resting = with_one().0;
    let first = resting.fingerprint();
    resting.step().expect("nothing is wrong");
    assert_ne!(resting.fingerprint(), first);
}

#[test]
fn what_is_refused_changes_nothing() {
    for step in [Duration::ZERO, Duration::from_millis(-1)] {
        let refused = Simulation::<f64>::new(World::new(), step, 1).err();
        assert_eq!(refused, Some(Error::NotAStep { step }));
    }

    let mut world = World::new();
    let wall = world.add(Solid::block([0.2, 4.0, 1.0], 3.0, 0.0, 0.0));
    let wall = wall.expect("it makes sense");
    let mut simulation = Simulation::new(world, STEP, 1).expect("it is a step");
    let rover = simulation.add_robot("rover", wheels(0.0, 0.0));
    let rover = rover.expect("it fits");
    let car: Kinematic<Ackermann> =
        Kinematic::new(Ackermann::default(), body(), Transform2::new(0.0, 0.0, 2.0))
            .expect("it makes sense");
    let car = simulation.add_robot("car", car).expect("it fits");
    simulation.send(rover, order(0.5, 0.2)).expect("it can");
    simulation.step().expect("nothing is wrong");
    let (before, robots) = (simulation.fingerprint(), simulation.robots().len());

    let in_the_wall = simulation.add_robot("late", wheels(2.8, 0.0));
    assert_eq!(in_the_wall, Err(Error::StartsInside { solid: wall }));
    let mut low = body();
    low.at.translation.z -= 0.01;
    let low = Kinematic::new(DiffDrive::default(), low, Transform2::identity());
    let too_low = simulation.add_robot("late", low.expect("it makes sense"));
    let solid = SolidId::GROUND;
    assert_eq!(too_low, Err(Error::StartsInside { solid }));
    let taken = simulation.add_robot("rover", wheels(0.0, -2.0));
    let name = "rover".to_owned();
    assert_eq!(taken, Err(Error::NameIsTaken { name }));

    let sideways = Action::Velocity(VelocityCommand {
        sideways: 0.1,
        ..Default::default()
    });
    for robot in [rover, car] {
        let refused = simulation.send(robot, sideways);
        assert!(matches!(refused, Err(Error::CannotObey { .. })));
        let refused = simulation.send(robot, order(f64::NAN, 0.0));
        assert!(matches!(refused, Err(Error::Core(_))), "{refused:?}");
    }
    let nobody = RobotId(2);
    assert_eq!(
        simulation.send(nobody, Action::Stop),
        Err(Error::NoSuchRobot {
            robot: nobody,
            count: 2
        })
    );
    assert!(simulation.robot(nobody).is_none());

    assert_eq!(simulation.fingerprint(), before);
    assert_eq!(simulation.robots().len(), robots);
    assert_eq!(simulation.frames().iter().count(), robots);
    // Nothing of it was kept for later, and the earlier order holds on.
    let report = simulation.step().expect("nothing is wrong");
    assert_eq!(report.orders, []);
    for _ in 0..100 {
        simulation.step().expect("nothing is wrong");
    }
    let twist = state(&simulation, rover).twist;
    assert!((twist.linear.x - 0.5).abs() < 1e-12 && (twist.angular.z - 0.2).abs() < 1e-12);
}

/// A robot of somebody's own, which breaks down after some steps.
struct Breaks {
    state: BodyState,
    left: [f64; 1],
}

/// Its own kind of error, with another one behind it.
#[derive(Debug)]
struct BrokeDown(Box<dyn std::error::Error + Send + Sync>);

impl std::fmt::Display for BrokeDown {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "the robot broke down")
    }
}

impl std::error::Error for BrokeDown {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(&*self.0)
    }
}

/// One that breaks down after so many.
fn breaks(left: f64) -> Breaks {
    Breaks {
        state: BodyState::at_rest(Transform3::from_translation(0.0, 5.0, 0.0)),
        left: [left],
    }
}

impl Robot for Breaks {
    fn state(&self) -> &BodyState {
        &self.state
    }

    fn body(&self) -> &[Solid] {
        &[]
    }

    fn remembered(&self) -> &[f64] {
        &self.left
    }

    fn check(&self, _: &Action) -> Result<()> {
        Ok(())
    }

    fn command(&mut self, _: &Action) -> Result<()> {
        Ok(())
    }

    fn advance(&mut self, _: &World, _: Duration, _: &mut Vec<Touch>) -> Result<()> {
        if self.left == [0.0] {
            return Err(Error::outside(BrokeDown("no oil".into())));
        }
        self.left[0] -= 1.0;
        Ok(())
    }
}

#[test]
fn what_a_robot_remembers_shows_in_the_fingerprint() {
    let [one, same, other] = [2.0, 2.0, 3.0].map(|left| {
        let mut simulation = with_one().0;
        let breaks = simulation.add_robot("breaks", breaks(left));
        breaks.expect("it fits");
        simulation.fingerprint()
    });
    assert_eq!(one, same);
    assert_ne!(one, other);
}

#[test]
fn a_step_that_fails_ends_the_simulation() {
    let (mut simulation, rover) = with_one();
    let breaks = simulation.add_robot("breaks", breaks(2.0));
    breaks.expect("it fits");
    simulation.send(rover, order(1.0, 0.0)).expect("it can");
    for _ in 0..2 {
        simulation.step().expect("nothing is wrong yet");
    }
    let failed = simulation.step().expect_err("it breaks down");
    // The robot's own error comes back as it was.
    assert_eq!(failed.to_string(), "the robot broke down");
    let behind = failed.source().map(ToString::to_string);
    assert_eq!(behind.as_deref(), Some("no oil"));
    let Error::Outside(inside) = &failed else {
        panic!("it came as something else: {failed:?}");
    };
    assert!(inside.downcast_ref::<BrokeDown>().is_some());
    assert_eq!(failed, failed.clone());
    assert_ne!(failed, Error::outside(BrokeDown("no oil".into())));
    for _ in 0..2 {
        assert_eq!(simulation.step().err(), Some(Error::StoppedHalfway));
    }
    // It can still be looked at.
    assert_eq!(simulation.clock().steps(), 2);
}

#[test]
fn a_simulation_can_move_to_another_thread() {
    fn is_send<V: Send>() {}
    is_send::<Simulation<f64>>();
    is_send::<Simulation<f32>>();
}

// WebAssembly has no threads here.
#[cfg(not(target_family = "wasm"))]
#[test]
fn it_goes_on_the_same_in_another_thread() {
    let (mut simulation, rover) = with_one();
    simulation.send(rover, order(1.0, 0.3)).expect("it can");
    let other = std::thread::spawn(move || {
        for _ in 0..100 {
            simulation.step().expect("nothing is wrong");
        }
        simulation.fingerprint()
    });
    let (mut simulation, rover) = with_one();
    simulation.send(rover, order(1.0, 0.3)).expect("it can");
    for _ in 0..100 {
        simulation.step().expect("nothing is wrong");
    }
    assert_eq!(other.join().expect("it ran"), simulation.fingerprint());
}
