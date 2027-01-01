//! Robots that run into things, and what the simulation says of it.

mod common;

use common::{Turn, between, outside, some_shape, some_turn};
use std::f64::consts::{PI, SQRT_2};
use thunderjaw_core::nalgebra::ComplexField;
use thunderjaw_core::{
    Action, Duration, Float, Rng, RobotId, Shape, Solid, Time, Transform2, Transform3, Twist3,
    Vector3, VelocityCommand, angle_between,
};
use thunderjaw_sim::{
    Ackermann, Collision, DiffDrive, Drive, Kinematic, Limits, Omni, Result, Simulation, SolidId,
    World,
};

fn order<T: Float>(forward: f64, sideways: f64, turn: f64) -> Action<T> {
    Action::Velocity(VelocityCommand {
        forward: T::lit(forward),
        sideways: T::lit(sideways),
        up: T::zero(),
        turn: T::lit(turn),
    })
}

fn world_of(solids: &[Solid<f64>]) -> World {
    let mut world = World::new();
    for solid in solids {
        world.add(*solid).expect("it makes sense");
    }
    world
}

/// A round robot, 40 cm wide and 30 cm tall, and a square one.
fn bodies() -> [Solid<f64>; 2] {
    let round = Solid {
        shape: Shape::Cylinder {
            radius: 0.2,
            height: 0.3,
        },
        at: Transform3::from_translation(0.0, 0.0, 0.17),
    };
    [round, Solid::block([0.4, 0.4, 0.3], 0.0, 0.0, 0.0)]
}

/// A simulation with one robot, and that robot.
fn with_one<D: Drive<T> + 'static, T: Float>(
    world: World,
    step: Duration,
    drive: D,
    body: &Solid<f64>,
    start: Transform2<f64>,
) -> (Simulation<T>, RobotId)
where
    D::State: 'static,
{
    let robot = Kinematic::new(drive, body.cast(), start.cast()).expect("it makes sense");
    let mut simulation = Simulation::new(world, step, 1).expect("it is a step");
    let id = simulation.add_robot("rover", robot);
    (simulation, id.expect("it fits"))
}

/// Makes so many steps, and gives every collision.
fn run<T: Float>(simulation: &mut Simulation<T>, steps: i64) -> Vec<Collision<T>> {
    let mut all = Vec::new();
    for _ in 0..steps {
        let report = simulation.step().expect("nothing is wrong");
        assert!(report.collisions.iter().all(|met| met.time == report.time));
        all.extend_from_slice(&report.collisions);
    }
    all
}

fn place<T: Float>(simulation: &Simulation<T>, robot: RobotId) -> Transform3<f64> {
    let robot = simulation.robot(robot).expect("it is there");
    robot.state().pose.cast()
}

/// Drives a robot straight at the middle of a solid, from a random side, and holds what is reported against closed forms.
fn bumps_once<D: Drive<T> + 'static, T: Float>(
    rng: &mut Rng,
    drive: D,
    [kind, turn, millis]: [usize; 3],
) where
    D::State: 'static,
{
    // Its middle is as high as the robot's, so the robot cannot pass below.
    let solid = Solid {
        shape: some_shape(rng, kind),
        at: Transform3::new(some_turn(rng, Turn::ALL[turn]), Vector3::z() * 0.17),
    };
    let body = bodies()[rng.below(2) as usize];

    // There is room in front of it to reach the full speed. It is a little
    // more now and then, so that they meet anywhere within a step.
    let side = between(rng, -PI, PI);
    let out = Vector3::new(ComplexField::cos(side), ComplexField::sin(side), 0.0);
    let far = solid.extent(&out) + 0.9 + between(rng, 0.0, 0.05);
    let start = Transform2::new(side + PI, far * out.x, far * out.y);
    let step = Duration::from_millis(millis as i64);
    let (mut simulation, rover) = with_one(world_of(&[solid]), step, drive, &body, start);
    simulation
        .send(rover, order(1.0, 0.0, 0.0))
        .expect("it can do so");
    let mut collisions = Vec::new();
    while collisions.is_empty() && simulation.clock().now() < Time::from_nanos(6_000_000_000) {
        collisions = run(&mut simulation, 1);
    }
    // It goes on pushing.
    collisions.extend(run(&mut simulation, 400 / millis as i64));
    let case = || format!("{body:?} from {start:?} at {solid:?}, {millis} ms");
    let [collision] = collisions[..] else {
        panic!("{collisions:?} for {}", case());
    };
    assert_eq!(collision.robot, rover);
    let touch = collision.touch;
    assert_eq!(touch.solid.as_u32(), 0);
    // Its speed was reached long before.
    assert!((touch.speed.to_f64() - 1.0).abs() < 1e-5, "{}", case());

    // The place is on both, and a plane fits between the two.
    let end = place(&simulation, rover);
    let (placed, near) = (body.to_parent(&end), 1e-5);
    let point = touch.point.map(T::to_f64);
    for solid in [&solid, &placed] {
        assert!(outside(solid, &point) < near, "{}", case());
    }
    let normal = touch.normal.map(T::to_f64);
    assert!((normal.norm() - 1.0).abs() < 1e-6);
    let between = placed.at.translation - solid.at.translation;
    let gap = normal.dot(&between) - solid.extent(&normal) - placed.extent(&normal);
    assert!(gap.abs() < near, "{gap} for {}", case());

    // It took as long as the way is, and half a second to get going.
    let gone = (end.translation.xy() - start.translation).norm();
    let seconds = (collision.time - Time::ZERO).as_secs::<f64>();
    let expected = gone + 0.25;
    let late = 2.0 * step.as_secs::<f64>();
    assert!(
        (seconds - expected).abs() < late,
        "{seconds} for {}",
        case()
    );
}

fn each_bumps_once<T: Float>(rounds: usize) {
    let mut rng = Rng::new(12).named("bumps");
    for i in 0..rounds * 12 {
        let millis = [1, 2, 5, 10, 20, 50][rng.below(6) as usize];
        let case = [i % 4, i / 4 % 3, millis];
        bumps_once::<_, T>(&mut rng, DiffDrive::default(), case);
        bumps_once::<_, T>(&mut rng, Ackermann::default(), case);
        bumps_once::<_, T>(&mut rng, Omni::default(), case);
    }
}

#[test]
fn a_robot_that_drives_at_something_stops_there_and_says_so_once() {
    each_bumps_once::<f64>(1);
    each_bumps_once::<f32>(1);
}

#[test]
#[ignore = "takes minutes without optimisation: run it with --release"]
fn a_robot_says_so_once_in_many_tries() {
    each_bumps_once::<f64>(400);
}

#[test]
#[ignore = "takes minutes without optimisation: run it with --release"]
fn a_robot_says_so_once_in_many_tries_in_f32() {
    each_bumps_once::<f32>(400);
}

/// How far a robot turns in half a second, after it went ahead for some time.
fn turns<T: Float>(simulation: &mut Simulation<T>, rover: RobotId) -> f64 {
    let half = Duration::from_millis(500).div_steps(simulation.clock().step());
    let before = place(simulation, rover).to_planar().angle;
    simulation
        .send(rover, order(0.0, 0.0, 1.0))
        .expect("it can do so");
    run(simulation, half);
    angle_between(before, place(simulation, rover).to_planar().angle)
}

/// A round robot runs into something at random, and then turns there as it
/// does where nothing is. Without a gap in between, one in 1000 was held.
fn round_ones_turn_where_they_are<T: Float>(tries: usize) {
    let mut rng = Rng::new(13).named("turns");
    let [body, _] = bodies();
    for i in 0..tries {
        let turn = some_turn(&mut rng, Turn::ALL[i / 4 % 3]);
        let solid = Solid {
            shape: some_shape(&mut rng, i % 4),
            at: Transform3::new(turn, Vector3::z() * 0.17),
        };
        let side = between(&mut rng, -PI, PI);
        let (x, y) = (ComplexField::cos(side), ComplexField::sin(side));
        let far = solid.extent(&Vector3::new(x, y, 0.0)) + between(&mut rng, 0.3, 0.35);
        let start = Transform2::new(side + PI, far * x, far * y);
        let step = Duration::from_millis([1, 5, 10][i % 3]);

        let worlds = [world_of(&[solid]), World::new()];
        let [beside, free] = worlds.map(|world| {
            let drive = DiffDrive::default();
            let (mut simulation, rover) = with_one::<_, T>(world, step, drive, &body, start);
            simulation
                .send(rover, order(1.0, 0.0, 0.0))
                .expect("it can do so");
            let is_empty = simulation.world().solids().len() == 0;
            let mut met = 0;
            while met == 0 && !is_empty {
                met = run(&mut simulation, 1).len();
                assert!(simulation.clock().now() < Time::from_nanos(9_000_000_000));
            }
            // It pushes on for a while, and comes to rest where it is free.
            run(&mut simulation, Duration::from_millis(50).div_steps(step));
            if is_empty {
                simulation
                    .send(rover, order(0.0, 0.0, 0.0))
                    .expect("it can do so");
                run(&mut simulation, Duration::from_millis(500).div_steps(step));
            }
            turns(&mut simulation, rover)
        });
        assert!(free > 0.3, "{free}");
        assert!(
            (beside - free).abs() < 1e-5,
            "{beside} and {free} in try {i}: {solid:?} from {start:?}"
        );
    }
}

#[test]
fn a_round_robot_can_turn_where_it_ran_into_something() {
    round_ones_turn_where_they_are::<f64>(60);
    round_ones_turn_where_they_are::<f32>(60);
}

#[test]
#[ignore = "takes minutes without optimisation: run it with --release"]
fn round_robots_can_turn_in_many_tries() {
    round_ones_turn_where_they_are::<f64>(12_000);
}

/// Two walls that meet at a corner, which a robot of 40 cm reaches at (0.8,
/// 0.8). The one across y is number 0.
fn corner() -> World {
    world_of(&[
        Solid::block([4.0, 0.2, 1.0], 0.0, 1.1, 0.0),
        Solid::block([0.2, 4.0, 1.0], 1.1, 0.0, 0.0),
    ])
}

#[test]
fn in_a_corner_each_wall_is_reported_once() {
    for body in bodies() {
        for millis in [1, 10, 50] {
            let step = Duration::from_millis(millis);
            let start = Transform2::new(0.0, 0.1, 0.0);
            let (mut simulation, rover) =
                with_one::<_, f64>(corner(), step, Omni::default(), &body, start);
            let mut met = Vec::new();
            // It pushes now more at the one wall and now more at the other.
            for i in 0..40 {
                let (ahead, left) = if i % 2 == 0 { (0.5, 0.4) } else { (0.4, 0.5) };
                simulation
                    .send(rover, order(ahead, left, 0.0))
                    .expect("it can do so");
                met.extend(run(&mut simulation, 200 / millis));
                // It stands against one wall. Off it, and it finds the other.
                let off = if i % 2 == 0 {
                    (-0.02, 0.5)
                } else {
                    (0.5, -0.02)
                };
                simulation
                    .send(rover, order(off.0, off.1, 0.0))
                    .expect("it can do so");
                met.extend(run(&mut simulation, 200 / millis));
            }
            let solids: Vec<_> = met.iter().map(|met| met.touch.solid.as_u32()).collect();
            assert_eq!(solids, [1, 0], "{millis} ms");
        }
    }
}

/// A wall across x whose near side is at 1 m.
fn wall() -> World {
    world_of(&[Solid::block([0.2, 4.0, 1.0], 1.1, 0.0, 0.0)])
}

#[test]
fn it_is_a_new_collision_only_after_a_centimetre() {
    let step = Duration::from_millis(1);
    let start = Transform2::new(0.0, 0.5, 0.0);
    for (back, is_new) in [(0.0095, false), (0.0105, true)] {
        let (mut simulation, rover) =
            with_one::<_, f64>(wall(), step, Omni::default(), &bodies()[1], start);
        let mut go = |ahead: f64, left: f64, seconds: f64| {
            let order = order(ahead, left, 0.0);
            simulation.send(rover, order).expect("it can do so");
            run(
                &mut simulation,
                Duration::from_secs(seconds).div_steps(step),
            )
        };
        assert_eq!(go(0.5, 0.0, 1.5).len(), 1);
        // Along the wall, still at it, and never away from it.
        assert_eq!(go(0.0, 0.5, 1.0), []);
        assert_eq!(go(0.1, 0.0, 0.5), []);
        // It speeds up and brakes at 2 m/s², so it goes this far back.
        let (speed, seconds) = (0.01, back / 0.01);
        assert_eq!(go(-speed, 0.0, seconds), []);
        assert_eq!(go(0.0, 0.0, 0.1), []);
        assert_eq!(go(0.1, 0.0, 1.0).len(), usize::from(is_new), "{back} m");
    }
}

fn leaves_and_turns<T: Float>() {
    let [round, square] = bodies();
    let step = Duration::from_millis(5);
    for (body, can_turn) in [(round, true), (square, false)] {
        let start = Transform2::new(0.0, 0.5, 0.0);
        let (mut simulation, rover) =
            with_one::<_, T>(wall(), step, DiffDrive::default(), &body, start);
        simulation
            .send(rover, order(0.5, 0.0, 0.0))
            .expect("it can do so");
        assert_eq!(run(&mut simulation, 400).len(), 1);
        let at = place(&simulation, rover);

        simulation
            .send(rover, order(0.0, 0.0, 1.0))
            .expect("it can do so");
        assert_eq!(run(&mut simulation, 100).len(), 0);
        let turned = place(&simulation, rover).to_planar().angle;
        assert_eq!(turned > 0.3, can_turn, "{turned}");
        if can_turn {
            // Until it faces away, and then it drives off.
            run(&mut simulation, 450);
            simulation
                .send(rover, order(0.5, 0.0, 0.0))
                .expect("it can do so");
        } else {
            simulation
                .send(rover, order(-0.5, 0.0, 0.0))
                .expect("it can do so");
        }
        assert_eq!(run(&mut simulation, 100).len(), 0);
        let gone = at.translation.x - place(&simulation, rover).translation.x;
        assert!(gone > 0.1, "{gone}");
    }
}

#[test]
fn a_robot_leaves_what_it_ran_into() {
    leaves_and_turns::<f64>();
    leaves_and_turns::<f32>();
}

#[test]
fn a_corner_that_swings_into_a_wall_has_a_speed() {
    // A robot 1 m long that stands along the wall, and turns toward it.
    let body = Solid::block([1.0, 0.2, 0.3], 0.0, 0.0, 0.0);
    let limits = Limits {
        turn: 1.0,
        ..Limits::default()
    };
    let drive = DiffDrive {
        limits,
        ..DiffDrive::default()
    };
    let start = Transform2::new(PI / 2.0, 0.6, 0.0);
    let step = Duration::from_millis(1);
    let (mut simulation, rover) = with_one::<_, f64>(wall(), step, drive, &body, start);
    simulation
        .send(rover, order(0.0, 0.0, -1.0))
        .expect("it can do so");
    let collisions = run(&mut simulation, 2000);
    assert_eq!(collisions.len(), 1);
    // 1 rad/s, at half a diagonal from the middle.
    assert!((collisions[0].touch.speed - 0.26_f64.sqrt()).abs() < 1e-5);
    assert!((collisions[0].touch.point.x - 1.0).abs() < 1e-6);
}

#[test]
fn it_brakes_at_once_where_it_hits() {
    let step = Duration::from_millis(10);
    let start = Transform2::new(0.0, 0.0, 0.0);
    let (mut simulation, rover) =
        with_one::<_, f64>(wall(), step, DiffDrive::default(), &bodies()[1], start);
    simulation
        .send(rover, order(1.0, 0.0, 0.0))
        .expect("it can do so");
    while simulation
        .step()
        .expect("nothing is wrong")
        .collisions
        .is_empty()
    {}
    let state = *simulation.robot(rover).expect("it is there").state();
    assert_eq!(state.velocity(), Vector3::zeros());
    assert!((state.acceleration - Vector3::x() * -100.0).norm() < 1e-9);
    assert!((state.pose.translation.x - 0.8).abs() < 3e-6);
}

#[test]
fn what_hangs_above_or_lies_below_the_body_is_not_hit() {
    // A doorstep 1.5 cm high, and a beam 35 cm up. The round robot is 2 cm
    // off the floor and 32 cm tall.
    let mut beam = Solid::block([0.1, 4.0, 0.1], 1.5, 0.0, 0.0);
    beam.at.translation.z = 0.4;
    let world = world_of(&[Solid::block([0.1, 4.0, 0.015], 0.8, 0.0, 0.0), beam]);
    let (step, start) = (Duration::from_millis(5), Transform2::identity());
    let (mut simulation, rover) =
        with_one::<_, f64>(world, step, DiffDrive::default(), &bodies()[0], start);
    simulation
        .send(rover, order(1.0, 0.0, 0.0))
        .expect("it can do so");
    assert_eq!(run(&mut simulation, 600), []);
    assert!(place(&simulation, rover).translation.x > 2.0);
    // The square one is on the floor, where the doorstep stops it.
    let world = simulation.world().clone();
    let (mut simulation, rover) =
        with_one::<_, f64>(world, step, DiffDrive::default(), &bodies()[1], start);
    simulation
        .send(rover, order(1.0, 0.0, 0.0))
        .expect("it can do so");
    let collisions = run(&mut simulation, 600);
    assert_eq!(collisions.len(), 1);
    assert_ne!(collisions[0].touch.solid, SolidId::GROUND);
}

/// Goes ahead and sinks, and so slides along the floor once it is there.
struct Sinks;

impl<T: Float> Drive<T> for Sinks {
    const NAME: &'static str = "a stone";
    type State = [T; 0];

    fn twist(
        &self,
        _: &mut [T; 0],
        order: &VelocityCommand<T>,
        _: &Twist3<T>,
        _: T,
    ) -> Result<Twist3<T>> {
        let mut twist = Twist3::planar(order.forward, T::zero(), T::zero());
        twist.linear.z = -order.forward;
        Ok(twist)
    }
}

fn sinks_once<T: Float>() {
    for mut body in bodies() {
        body.at.translation.z = 0.5;
        let (step, start) = (Duration::from_millis(10), Transform2::identity());
        let (mut simulation, stone) = with_one::<_, T>(World::new(), step, Sinks, &body, start);
        simulation
            .send(stone, order(0.5, 0.0, 0.0))
            .expect("it can do so");
        let collisions = run(&mut simulation, 200);
        let [collision] = collisions[..] else {
            panic!("{collisions:?}");
        };
        let touch = collision.touch;
        assert_eq!(touch.solid, SolidId::GROUND);
        assert_eq!(touch.normal, Vector3::z());
        // As fast ahead as down.
        assert!((touch.speed.to_f64() - 0.5 * SQRT_2).abs() < 1e-6);
        let low = place(&simulation, stone).translation.z + 0.35;
        assert!(low.abs() < 3e-6, "{low}");
    }
}

#[test]
fn a_robot_that_presses_on_the_floor_says_so_once() {
    sinks_once::<f64>();
    sinks_once::<f32>();
}
