//! The plots, held to what a run of the simulator alone gives at each step.

#[allow(dead_code, reason = "these tests need only some of it")]
mod common;

use common::{ROVER, advance, arrive, go, open, run_alone, steps, tell};
use thunderjaw_core::{Action, Duration, Reading, RobotId, Time, Transform3, Vector3};
use thunderjaw_shell::{Driver, Kind, Live, Spot};
use thunderjaw_sim::{BodyState, Run};

/// What the simulator alone says of a robot.
#[derive(Default)]
struct Truth {
    /// After every step, from the first on.
    speed: Vec<f64>,
    turn: Vec<f64>,
    ordered_speed: Vec<f64>,
    ordered_turn: Vec<f64>,
    /// How far each sensor is off, with when it measured.
    off: Vec<(Kind, Vec<Spot>)>,
}

/// Runs the same again, and notes everything.
fn truth(live: &Live, robot: RobotId, orders: &[(i64, RobotId, Action)]) -> Truth {
    let (mut run, _) = run_alone(live.run().scenario().clone(), &[], 0);
    let state = |run: &Run| -> BodyState { *run.simulation().robot(robot).unwrap().state() };
    let start = state(&run).pose;
    let mut poses = vec![start];
    let mut truth = Truth::default();
    let mut told = (0.0, 0.0);
    let spec = &live.run().scenario().robots[usize::from(robot.0)];
    // The sensors are counted through all robots.
    let before = &live.run().scenario().robots[..usize::from(robot.0)];
    let first: usize = before.iter().map(|robot| robot.sensors.len()).sum();
    let mut off = vec![(None, Vec::new()); spec.sensors.len()];
    for step in 0..steps(live) {
        for (_, robot, action) in orders.iter().filter(|(at, ..)| *at == step) {
            run.send(*robot, *action).unwrap();
        }
        let report = run.step().unwrap().clone();
        for (_, order) in report.orders.iter().filter(|(to, _)| *to == robot) {
            told = match order {
                Action::Velocity(order) => {
                    let along = Vector3::new(order.forward, order.sideways, 0.0).norm();
                    (along, order.turn)
                }
                _ => (0.0, 0.0),
            };
        }
        let BodyState { pose, twist, .. } = state(&run);
        poses.push(pose);
        truth.speed.push(twist.linear.norm());
        truth.turn.push(twist.angular.z);
        truth.ordered_speed.push(told.0);
        truth.ordered_turn.push(told.1);
        for (sensor, reading) in &report.readings {
            let Some(at) = usize::from(*sensor).checked_sub(first) else {
                continue;
            };
            let Some(mounted) = spec.sensors.get(at) else {
                continue;
            };
            let time = reading.time - Time::ZERO;
            let then: Transform3 = poses[time.div_steps(Duration::from_millis(2)) as usize];
            let (kind, told, is) = match &reading.value {
                Reading::Odometry(odometry) => {
                    let counted = start.to_parent(odometry.pose.translation.into());
                    (Kind::Counted, counted, then.translation.into())
                }
                Reading::Position(fix) => {
                    let antenna = then.to_parent(mounted.at.transform().translation.into());
                    (Kind::Measured, fix.position, antenna)
                }
                _ => continue,
            };
            let by: Vector3<f64> = told - is;
            off[at].0 = Some(kind);
            off[at].1.push([time.as_secs(), by.xy().norm()]);
        }
    }
    let told = off.into_iter().filter_map(|(kind, off)| Some((kind?, off)));
    truth.off = told.collect();
    truth
}

/// Whether these points are all from that list, with its lowest, its highest
/// and its last value.
fn is_of(line: &[Spot], all: &[Spot], what: &str) {
    let near = |one: &Spot, other: &Spot| {
        (one[0] - other[0]).abs() < 1e-9 && (one[1] - other[1]).abs() < 1e-9
    };
    let mut rest = all.iter();
    for spot in line {
        // Each comes after the one before.
        assert!(rest.any(|other| near(spot, other)), "{what}: {spot:?}");
    }
    assert!(near(line.last().unwrap(), all.last().unwrap()), "{what}");
    for side in [-1.0, 1.0] {
        let best = |spots: &[Spot]| -> f64 {
            let values = spots.iter().map(|spot| side * spot[1]);
            values.fold(f64::NEG_INFINITY, |best, value| match value > best {
                true => value,
                false => best,
            })
        };
        assert!((best(line) - best(all)).abs() < 1e-9, "{what}");
    }
}

#[test]
fn every_point_is_what_the_simulator_has_at_its_step() {
    for name in ["route.toml", "everything.toml"] {
        let mut live = open(name);
        let mut orders = Vec::new();
        advance(&mut live, 1_500);
        live.hand_over(ROVER, Driver::Person).unwrap();
        orders.push((1_500, ROVER, Action::Stop));
        for action in [go(-0.5, 0.0), go(0.3, 1.5), go(5.0, 0.0)] {
            arrive(&mut live);
            advance(&mut live, 700);
            tell(&mut live, ROVER, action);
            orders.push((steps(&live), ROVER, action));
        }
        advance(&mut live, 1_400);
        for robot in 0..live.stage().robots.len() {
            let id = RobotId(robot as u16);
            live.plot(Some(id)).unwrap();
            let truth = truth(&live, id, &orders);
            let over_time = |values: &[f64]| -> Vec<Spot> {
                let spots = (1..).zip(values);
                spots
                    .map(|(step, value)| [0.002 * f64::from(step), *value])
                    .collect()
            };
            let mut all = [
                &truth.speed,
                &truth.ordered_speed,
                &truth.turn,
                &truth.ordered_turn,
            ]
            .map(|values| over_time(values))
            .to_vec();
            all.extend(truth.off.iter().map(|(_, off)| off.clone()));

            let frame = live.frame(1);
            let plots = &frame.values.plots;
            let lines: Vec<_> = plots.iter().flat_map(|plot| &plot.lines).collect();
            assert_eq!(lines.len(), all.len());
            assert_eq!(frame.lines.len(), all.len());
            let kinds: Vec<_> = lines[4..].iter().map(|line| line.kind).collect();
            let wanted: Vec<_> = truth.off.iter().map(|(kind, _)| *kind).collect();
            assert_eq!(kinds, wanted);
            for ((line, spots), all) in lines.iter().zip(&frame.lines).zip(&all) {
                is_of(spots, all, &format!("{name}, robot {robot}, {line:?}"));
            }

            let mut rest = &frame.lines[..];
            for plot in plots {
                let (own, others) = rest.split_at(plot.lines.len());
                rest = others;
                let count: usize = own.iter().map(Vec::len).sum();
                assert!(count <= 1_024, "{name}: {count} points");
                let (bottom, top) = (plot.heights[0], *plot.heights.last().unwrap());
                let mut values = own.iter().flatten().map(|[_, value]| *value);
                assert!(values.all(|value| (bottom..=top).contains(&value)));
                assert!(plot.times.iter().all(|time| *time <= frame.values.time));
            }
        }
    }
}

#[test]
fn a_frame_has_plots_only_while_somebody_looks_at_them() {
    let mut live = open("route.toml");
    advance(&mut live, 100);
    let frame = live.frame(1);
    assert!(frame.values.plots.is_empty() && frame.lines.is_empty());
    live.plot(Some(ROVER)).unwrap();
    assert!(live.changed());
    let names: Vec<_> = (live.frame(2).values.plots.iter())
        .map(|plot| (plot.name, plot.unit))
        .collect();
    let wanted = [
        ("Speed", "m/s"),
        ("Turn", "rad/s"),
        ("Off the true place", "m"),
    ];
    assert_eq!(names, wanted);
    assert!(live.plot(Some(RobotId(1))).is_err());
    assert!(!live.changed());
    live.plot(None).unwrap();
    assert!(live.frame(3).values.plots.is_empty());
}

#[test]
fn the_stage_says_when_a_robot_was_taken_over() {
    let mut live = open("route.toml");
    for driver in [Driver::Person, Driver::Script, Driver::Person] {
        advance(&mut live, 500);
        live.hand_over(ROVER, driver).unwrap();
        arrive(&mut live);
    }
    assert_eq!(live.stage().robots[0].taken_over, [1.0, 3.0]);
}
