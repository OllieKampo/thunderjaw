//! How long one step of a simulation takes, in 2 ms steps, for one robot among
//! 100 solids. `just bench sim` runs this.

use criterion::{BenchmarkId, Criterion};
use std::f64::consts::FRAC_PI_4;
use thunderjaw_core::{
    Action, Duration, Float, RobotId, Shape, Solid, Transform2, Vector2, VelocityCommand,
};
use thunderjaw_sim::{DiffDrive, Kinematic, Simulation, World};

/// What the robot does, and whether it and the solids are round. A round pair
/// takes longest to work out.
struct Case {
    name: &'static str,
    is_round: bool,
    /// The heading, x and y.
    start: [f64; 3],
    forward: f64,
    turn: f64,
    collisions: usize,
}

/// Each goes on for ever, so a step late in the run does what an early one
/// does.
const CASES: [Case; 4] = [
    // A circle half a metre wide, between four of the solids.
    Case {
        name: "in the open",
        is_round: false,
        start: [0.0, 9.0, 8.75],
        forward: 0.25,
        turn: 1.0,
        collisions: 0,
    },
    // A circle 10 cm wide, so close to one that every step has to work out
    // whether they touch. They do not.
    Case {
        name: "past a solid",
        is_round: false,
        start: [0.0, 8.45, 8.4],
        forward: 0.05,
        turn: 1.0,
        collisions: 0,
    },
    // Into the corner of one, and it never stops pushing.
    Case {
        name: "against a solid",
        is_round: false,
        start: [0.0, 7.0, 8.0],
        forward: 1.0,
        turn: 0.0,
        collisions: 1,
    },
    // Straight at the middle of one.
    Case {
        name: "round against round",
        is_round: true,
        start: [0.0, 7.0, 8.0],
        forward: 1.0,
        turn: 0.0,
        collisions: 1,
    },
];

/// A box that stands on the floor, or the post that fills it.
fn solid(is_round: bool, size: [f64; 3], x: f64, y: f64, turn: f64) -> Solid {
    let mut solid = Solid::block(size, x, y, turn);
    if is_round {
        solid.shape = Shape::Cylinder {
            radius: size[0] * 0.5,
            height: size[2],
        };
    }
    solid
}

/// Posts 50 cm wide, 2 m apart, each with a corner toward the next one.
fn posts(is_round: bool) -> World {
    let mut world = World::new();
    for (x, y) in (0..100).map(|i| (i % 10, i / 10)) {
        let (x, y) = (f64::from(x) * 2.0, f64::from(y) * 2.0);
        let post = solid(is_round, [0.5, 0.5, 1.0], x, y, FRAC_PI_4);
        world.add(post).expect("it makes sense");
    }
    world
}

/// The simulation as it is once the robot has reached its speed, or its post.
fn underway<T: Float>(case: &Case) -> Simulation<T> {
    let (posts, step) = (posts(case.is_round), Duration::from_millis(2));
    let mut simulation = Simulation::new(posts, step, 1).expect("it is a step");
    let body = solid(case.is_round, [0.4, 0.4, 0.3], 0.0, 0.0, 0.0).cast();
    let [angle, x, y] = case.start;
    let start = Transform2::new(angle, x, y).cast();
    let robot = Kinematic::new(DiffDrive::default(), body, start).expect("it makes sense");
    let robot = simulation.add_robot("rover", robot).expect("it fits");
    let order = Action::Velocity(VelocityCommand {
        forward: T::lit(case.forward),
        turn: T::lit(case.turn),
        ..Default::default()
    });
    simulation.send(robot, order).expect("it can do so");
    let mut collisions = 0;
    for _ in 0..10_000 {
        let report = simulation.step().expect("nothing is wrong");
        collisions += report.collisions.len();
    }
    assert_eq!(collisions, case.collisions, "{}", case.name);
    simulation
}

fn steps<T: Float>(criterion: &mut Criterion, number: &str) {
    let mut group = criterion.benchmark_group("step");
    for case in &CASES {
        let mut simulation = underway::<T>(case);
        group.bench_function(BenchmarkId::new(case.name, number), |bencher| {
            bencher.iter(|| simulation.step().expect("nothing is wrong").time)
        });
        // Rounding may not have carried it off in the millions of steps.
        let robot = simulation.robot(RobotId(0)).expect("it is there");
        let place = robot.state().pose.translation.xy().map(T::to_f64);
        let gone = (place - Vector2::new(case.start[1], case.start[2])).norm();
        assert!(gone < 0.56, "{}: {gone} m", case.name);
    }
    group.finish();
}

fn main() {
    let mut criterion = Criterion::default().configure_from_args();
    steps::<f64>(&mut criterion, "f64");
    steps::<f32>(&mut criterion, "f32");
    criterion.final_summary();
}
