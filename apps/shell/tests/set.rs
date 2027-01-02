//! Runs that a person changes settings of, held to runs that had them from the
//! start.

mod common;

use common::{ROVER, advance, arrive, go, log, open, run_alone, scenario, steps, tell};
use thunderjaw_core::{Rng, RobotId};
use thunderjaw_shell::{Change, Driver, Fact, Live, State};
use thunderjaw_sim::Scenario;

const BOTH: [&str; 2] = ["route.toml", "everything.toml"];

/// Every setting of a robot or a sensor that can be changed, put to each end
/// of its range, with where the stage then shows what.
fn ends(live: &Live) -> Vec<(Change, f64)> {
    type Kind = fn(usize, String, f64) -> Change;
    let of = |kind: Kind, at: usize, facts: &[Fact]| -> Vec<_> {
        let ranges = facts.iter().filter_map(|fact| Some((fact, fact.range?)));
        ranges
            .flat_map(|(fact, range)| {
                [range.from, range.to].map(|to| (kind(at, fact.name.to_owned(), to), to))
            })
            .collect()
    };
    let (robots, sensors) = (&live.stage().robots, &live.stage().sensors);
    let robots = robots.iter().enumerate();
    let robots = robots.flat_map(|(at, robot)| of(Change::Robot, at, &robot.facts));
    let sensors = sensors.iter().enumerate();
    let sensors = sensors.flat_map(|(at, sensor)| of(Change::Sensor, at, &sensor.facts));
    robots.chain(sensors).collect()
}

/// What the stage shows of this setting.
fn shown(live: &Live, change: &Change) -> f64 {
    let (facts, name) = match change {
        Change::Robot(at, name, _) => (&live.stage().robots[*at].facts, name),
        Change::Sensor(at, name, _) => (&live.stage().sensors[*at].facts, name),
        other => panic!("{other:?} has no facts"),
    };
    facts.iter().find(|fact| fact.name == name).unwrap().value[0]
}

#[test]
fn every_setting_can_be_put_to_both_ends() {
    for (name, count) in BOTH.into_iter().zip([20, 90]) {
        let mut live = open(name);
        advance(&mut live, 50);
        let ends = ends(&live);
        assert_eq!(ends.len(), count, "{name}");
        // Each stays as the next one is changed, so they also go together.
        for (change, to) in ends {
            live.change(&change).unwrap();
            arrive(&mut live);
            assert_eq!(shown(&live, &change), to, "{change:?}");
            advance(&mut live, 5);
            assert_eq!(live.problem(), None, "{change:?}");
        }
        // It can be saved and played as a file too.
        let played = live.run().scenario();
        let text = played.to_toml().unwrap();
        assert!(Scenario::from_toml(&text).unwrap() == *played);
    }
}

#[test]
fn the_route_with_changes_is_as_if_it_had_always_been_so() {
    is_as_if_it_had_always_been_so("route.toml");
}

/// This one has each kind of robot and sensor, with faults.
#[test]
fn everything_with_changes_is_as_if_it_had_always_been_so() {
    is_as_if_it_had_always_been_so("everything.toml");
}

/// Somebody drives the first robot, and changes anything at any moment.
fn is_as_if_it_had_always_been_so(name: &str) {
    let mut random = Rng::new(3);
    let mut live = open(name);
    let changes = ends(&live);
    let mut orders = Vec::new();
    advance(&mut live, 1_000);
    live.hand_over(ROVER, Driver::Person).unwrap();
    let stop = thunderjaw_core::Action::Stop;
    orders.push((1_000, ROVER, stop));
    while steps(&live) < 5_000 {
        arrive(&mut live);
        let now = steps(&live);
        let action = go(random.uniform(), random.uniform::<f64>() - 0.5);
        tell(&mut live, ROVER, action);
        orders.push((now, ROVER, action));

        let change = match random.below(6) {
            0 => Change::NextSeed,
            1 => Change::Length(20.0),
            _ => changes[random.below(changes.len() as u64) as usize]
                .0
                .clone(),
        };
        live.change(&change).unwrap();
        arrive(&mut live);
        assert_eq!(steps(&live), now);
        let (alone, _) = run_alone(live.run().scenario().clone(), &orders, now);
        let (found, wanted) = (live.run().simulation(), alone.simulation());
        assert!(
            found.fingerprint() == wanted.fingerprint(),
            "{name}: {change:?} at step {now}"
        );
        advance(&mut live, 200 + random.below(800));
    }
    while !live.has_ended() {
        advance(&mut live, 1_000);
    }
    let wanted = log(live.run().scenario().clone(), &orders);
    assert!(live.tape().bytes() == wanted, "{name}: another log");
}

#[test]
fn a_run_that_is_over_goes_on_once_it_is_longer() {
    let mut live = open("route.toml");
    while !live.has_ended() {
        advance(&mut live, 1_000);
    }
    assert_eq!(live.frame(1).values.state, State::Passed);
    live.change(&Change::Length(20.0)).unwrap();
    assert_eq!(live.stage().length.value, [20.0]);
    arrive(&mut live);
    assert_eq!(steps(&live), 8_000);
    assert_eq!(live.frame(2).values.state, State::Running);
    advance(&mut live, 1_000);
    assert_eq!(steps(&live), 9_000);

    // And it is over at once if its end was before now.
    live.change(&Change::Length(17.0)).unwrap();
    arrive(&mut live);
    assert_eq!(steps(&live), 8_500);
    assert_eq!(live.frame(3).values.state, State::Passed);
}

#[test]
fn it_can_all_be_as_in_the_file_again() {
    let mut live = open("everything.toml");
    live.wait_for_route();
    let stage = live.stage().clone();
    assert!(stage.as_in_the_file);
    advance(&mut live, 500);
    for (change, _) in ends(&live) {
        live.change(&change).unwrap();
    }
    live.change(&Change::Length(20.0)).unwrap();
    live.change(&Change::Seed("7".to_owned())).unwrap();
    assert!(!live.stage().as_in_the_file);
    assert_eq!(live.stage().seed, "7");
    live.change(&Change::AsInTheFile).unwrap();
    arrive(&mut live);
    live.wait_for_route();
    assert!(*live.stage() == stage);
    while !live.has_ended() {
        advance(&mut live, 1_000);
    }
    let scenario = Scenario::load(scenario("everything.toml")).unwrap();
    assert!(live.tape().bytes() == log(scenario, &[]));
}

#[test]
fn the_scripted_route_is_looked_for_again_only_if_it_may_be_another() {
    let mut live = open("route.toml");
    live.wait_for_route();
    let before = live.stage().clone();
    let sensor = Change::Sensor(1, "Beams".to_owned(), 90.0);
    for change in [sensor, Change::NextSeed] {
        live.change(&change).unwrap();
        assert!(!live.wait_for_route(), "{change:?}");
    }
    assert_eq!(live.stage().robots[0].route, before.robots[0].route);

    // It can only go half as fast, and so does not get as far.
    let slow = Change::Robot(0, "Max speed".to_owned(), 0.25);
    live.change(&slow).unwrap();
    assert!(live.has_new_stage());
    assert_eq!(live.stage().robots[0].route, before.robots[0].route);
    assert!(live.wait_for_route());
    let now = &live.stage().robots[0].route;
    assert!(now.len() > 1 && *now != before.robots[0].route);
    // A robot that is driven by hand has no other route by the script.
    live.hand_over(RobotId(0), Driver::Person).unwrap();
    assert!(!live.wait_for_route());
}
