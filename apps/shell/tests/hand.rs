//! Runs that a person takes part in, held to runs of the simulator alone.

mod common;

use std::fs::{self, File};
use std::io::Cursor;
use std::path::{Path, PathBuf};

use common::{ROVER, advance, arrive, go, log, open, scenario, steps, tell};
use thunderjaw_core::{Action, ClockCommand, Command, Duration, Rng, RobotId, VelocityCommand};
use thunderjaw_shell::{Change, Driver, Live, Outcome, State};
use thunderjaw_sim::{Replay, Scenario};

#[test]
fn the_route_by_hand_is_what_its_scenario_and_orders_give() {
    is_what_its_scenario_and_orders_give("route.toml");
}

/// This one has each kind of robot and sensor, with faults.
#[test]
fn everything_by_hand_is_what_its_scenario_and_orders_give() {
    is_what_its_scenario_and_orders_give("everything.toml");
}

/// Somebody takes robots over at any moment, orders them about, and gives them
/// back.
fn is_what_its_scenario_and_orders_give(name: &str) {
    for seed in 1..=2 {
        let mut random = Rng::new(seed);
        let mut live = open(name);
        live.tell(&Command::Clock(ClockCommand::Pause)).unwrap();
        // What the person did, noted apart from the shell.
        let mut scenario = live.run().scenario().clone();
        let whole = scenario.script.clone();
        let mut orders = Vec::new();
        let mut by_hand = vec![None; scenario.robots.len()];
        let mut turns = Vec::new();

        while !live.has_ended() {
            advance(&mut live, random.below(1_500));
            let now = steps(&live);
            let robot = random.below(by_hand.len() as u64) as usize;
            let id = RobotId(robot as u16);
            let before = live.run().simulation().fingerprint();
            match by_hand[robot] {
                None => {
                    live.hand_over(id, Driver::Person).unwrap();
                    by_hand[robot] = Some(now);
                    orders.push((now, id, Action::Stop));
                }
                Some(from) if random.below(3) == 0 => {
                    live.hand_over(id, Driver::Script).unwrap();
                    by_hand[robot] = None;
                    turns.push((robot, from, now));
                    let last = orders.iter().rev().find(|(_, other, _)| *other == id);
                    if last.unwrap().2 != Action::Stop {
                        orders.push((now, id, Action::Stop));
                    }
                }
                // Often more than one before the next step.
                Some(_) => {
                    for _ in 0..=random.below(3) {
                        let speed = random.uniform::<f64>() * 2.0 - 1.0;
                        let action = go(speed, random.uniform::<f64>() - 0.5);
                        tell(&mut live, id, action);
                        orders.push((now, id, action));
                    }
                }
            }
            arrive(&mut live);
            assert_eq!(steps(&live), now);
            let after = live.run().simulation().fingerprint();
            assert!(before == after, "{name}: another run at step {now}");
        }

        let end = steps(&live);
        let still = by_hand.iter().enumerate();
        turns.extend(still.filter_map(|(robot, from)| Some((robot, (*from)?, end))));
        scenario.script = whole;
        let names: Vec<_> = (scenario.robots.iter())
            .map(|robot| robot.name.clone())
            .collect();
        scenario.script.retain(|cue| {
            // The first step that begins no sooner than it.
            let acts = (0..).find(|step| Duration::from_millis(2) * *step >= cue.time);
            let is_in = |(robot, from, to): &(usize, i64, i64)| {
                names[*robot] == cue.robot && (*from..*to).contains(&acts.unwrap())
            };
            !turns.iter().any(is_in)
        });
        let bytes = live.tape().bytes();
        assert!(bytes == log(scenario, &orders), "{name}: another log");
        let again = Replay::<_>::open(Cursor::new(bytes)).unwrap().rerun();
        assert!(again.unwrap().is_same(), "{name} does not repeat");
    }
}

#[test]
fn an_order_while_it_catches_up_acts_where_it_was_given() {
    let mut live = open("route.toml");
    advance(&mut live, 2_000);
    live.hand_over(ROVER, Driver::Person).unwrap();
    assert!(live.catch_up(10));
    assert_eq!(steps(&live), 10);
    tell(&mut live, ROVER, go(0.3, 0.0));
    arrive(&mut live);
    advance(&mut live, 1);
    let orders = &live.run().simulation().report().orders;
    assert_eq!(orders[..], [(ROVER, Action::Stop), (ROVER, go(0.3, 0.0))]);

    // The script has it back, and it stops until the next line.
    advance(&mut live, 999);
    live.hand_over(ROVER, Driver::Script).unwrap();
    arrive(&mut live);
    assert_eq!(steps(&live), 3_000);
    advance(&mut live, 1_000);
    let twist = |live: &Live| live.run().simulation().robot(ROVER).unwrap().state().twist;
    assert_eq!(twist(&live).linear.x, 0.0);
    advance(&mut live, 500);
    assert_eq!(twist(&live).linear.x, 0.5);
}

/// A line of the script acts on the first step that begins at its time or
/// later. Whoever has the robot before that step has it.
#[test]
fn a_line_of_the_script_is_theirs_who_have_the_robot_as_it_acts() {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("between-steps");
    fs::create_dir_all(&folder).unwrap();
    let mut scenario = Scenario::<f64>::load(scenario("route.toml")).unwrap();
    scenario.script.truncate(2);
    scenario.script[0].time = Duration::ZERO;
    // In the middle of the 501st step, so it acts on the one after it.
    scenario.script[1].time = Duration::from_millis(1_001);
    let line = scenario.script[1].order;
    let file = folder.join("between.toml");
    scenario.save(&file).unwrap();
    let orders = |live: &mut Live| {
        advance(live, 1);
        live.run().simulation().report().orders.clone()
    };

    let mut live = Live::open(&file).unwrap();
    advance(&mut live, 501);
    live.hand_over(ROVER, Driver::Person).unwrap();
    arrive(&mut live);
    assert_eq!(orders(&mut live), [(ROVER, Action::Stop)]);

    // Given back right before that step, the script has it in time.
    let mut live = Live::open(&file).unwrap();
    advance(&mut live, 500);
    live.hand_over(ROVER, Driver::Person).unwrap();
    arrive(&mut live);
    assert_eq!(orders(&mut live), [(ROVER, Action::Stop)]);
    live.hand_over(ROVER, Driver::Script).unwrap();
    arrive(&mut live);
    assert_eq!(steps(&live), 501);
    assert_eq!(orders(&mut live), [(ROVER, line)]);
}

#[test]
fn the_picture_stays_while_it_catches_up_unless_it_takes_long() {
    let mut live = open("route.toml");
    advance(&mut live, 5_000);
    live.frame(1);
    assert!(!live.changed());
    live.hand_over(ROVER, Driver::Person).unwrap();
    live.catch_up(100);
    live.pass(Duration::from_millis(300));
    assert!(!live.changed());
    live.pass(Duration::from_millis(1));
    assert!(live.changed());
    let frame = live.frame(2);
    assert_eq!(
        (frame.values.step, frame.values.state),
        (100, State::Behind)
    );
    arrive(&mut live);
    let frame = live.frame(3);
    assert_eq!(
        (frame.values.step, frame.values.state),
        (5_000, State::Running)
    );
    // No time went by meanwhile.
    live.pass(Duration::from_millis(20));
    assert_eq!(steps(&live), 5_010);
}

#[test]
fn a_robot_that_changes_hands_does_not_start_the_run_again_for_nothing() {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("for-nothing");
    _ = fs::remove_dir_all(&folder);
    let mut live = open("route.toml");
    // The last line of the script is at 15.142 s.
    advance(&mut live, 7_600);
    let file = live.keep(&folder).unwrap();
    live.hand_over(ROVER, Driver::Person).unwrap();
    assert!(!live.catch_up(0));
    advance(&mut live, 400);
    assert!(live.has_ended());
    assert_eq!(live.tape().kept_in(), Some(file));
    assert_eq!(fs::read_dir(folder).unwrap().count(), 1);
}

#[test]
fn a_run_that_was_recorded_still_is_once_somebody_drives() {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("recorded-by-hand");
    _ = fs::remove_dir_all(&folder);
    let mut live = open("route.toml");
    advance(&mut live, 1_000);
    let first = live.keep(&folder).unwrap();
    live.hand_over(ROVER, Driver::Person).unwrap();
    let second = live.tape().kept_in().unwrap();
    assert_eq!(second, folder.join("route-2.tjlog"));
    arrive(&mut live);
    tell(&mut live, ROVER, go(-0.4, 0.0));
    advance(&mut live, 7_000);

    let ends = |path: PathBuf| {
        let mut log = Replay::<_>::open(File::open(path).unwrap()).unwrap();
        assert!(log.rerun().unwrap().is_same());
        log.ends().as_nanos() / 1_000_000
    };
    assert_eq!((ends(first), ends(second)), (2_000, 16_000));
}

#[test]
fn a_recording_has_all_that_was_seen_if_the_app_ends_while_it_catches_up() {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("ended-behind");
    _ = fs::remove_dir_all(&folder);
    let mut live = open("route.toml");
    advance(&mut live, 1_000);
    live.keep(&folder).unwrap();
    live.hand_over(ROVER, Driver::Person).unwrap();
    assert!(live.catch_up(10));
    live.end();
    let file = File::open(live.tape().kept_in().unwrap()).unwrap();
    let log = Replay::<_>::open(file).unwrap();
    assert!(!log.was_cut_off());
    assert_eq!(log.ends().as_nanos(), 2_000_000_000);
}

/// The comparison of the run so far with the same one without the window.
fn compared(live: &mut Live) -> (Outcome, f64) {
    live.compare();
    assert!(live.changed());
    let busy = live.frame(1).values.compared.unwrap();
    assert_eq!(busy.is, Outcome::Busy);
    assert!(live.wait_for_comparison() && live.changed());
    let found = live.frame(2).values.compared.unwrap();
    (found.is, found.time)
}

#[test]
fn a_run_by_hand_is_the_same_without_the_window() {
    let mut live = open("everything.toml");
    advance(&mut live, 2_000);
    live.hand_over(ROVER, Driver::Person).unwrap();
    tell(&mut live, ROVER, go(0.5, 0.3));
    arrive(&mut live);
    advance(&mut live, 700);
    assert_eq!(compared(&mut live), (Outcome::Same, 5.0));
    // What was found stays true as the run goes on, and is no more once it is
    // another one.
    advance(&mut live, 300);
    assert!(live.frame(3).values.compared.is_some());
    live.change(&Change::NextSeed).unwrap();
    arrive(&mut live);
    assert_eq!(live.frame(4).values.compared, None);
    while !live.has_ended() {
        advance(&mut live, 1_000);
    }
    assert_eq!(compared(&mut live), (Outcome::Whole, 12.0));
}

#[test]
fn a_run_that_still_catches_up_is_compared_once_it_is_there() {
    let mut live = open("route.toml");
    advance(&mut live, 2_200);
    live.change(&Change::NextSeed).unwrap();
    assert!(live.catch_up(10));
    live.compare();
    assert!(!live.wait_for_comparison(), "it has not begun");
    assert_eq!(live.frame(1).values.compared.unwrap().is, Outcome::Busy);
    arrive(&mut live);
    assert!(live.wait_for_comparison());
    let found = live.frame(2).values.compared.unwrap();
    assert_eq!((found.is, found.time), (Outcome::Same, 4.0));
}

#[test]
fn a_new_start_keeps_who_drives_and_forgets_what_they_did() {
    let mut live = open("route.toml");
    advance(&mut live, 1_000);
    live.hand_over(ROVER, Driver::Person).unwrap();
    tell(&mut live, ROVER, go(0.5, 0.0));
    live.start_again().unwrap();
    assert!(!live.catch_up(0));
    assert_eq!(live.stage().robots[0].driver, Driver::Person);
    assert!(live.stage().script.iter().all(|line| line.left_out));
    while !live.has_ended() {
        advance(&mut live, 1_000);
    }
    let mut scenario = Scenario::load(scenario("route.toml")).unwrap();
    scenario.script.clear();
    assert!(live.tape().bytes() == log(scenario, &[]));

    live.hand_over(ROVER, Driver::Script).unwrap();
    live.start_again().unwrap();
    assert!(live.stage().script.iter().all(|line| !line.left_out));
    while !live.has_ended() {
        advance(&mut live, 1_000);
    }
    assert!(live.run().verdict().passed());
}

#[test]
fn the_stage_says_who_drives_and_which_lines_do_not_count() {
    let mut live = open("everything.toml");
    live.wait_for_route();
    assert!(live.has_new_stage());
    assert!(!live.has_new_stage());
    let route = live.stage().robots[0].route.clone();
    advance(&mut live, 3_500);
    let left_out = |live: &Live| -> Vec<_> {
        let lines = live.stage().script.iter();
        lines
            .filter(|line| line.left_out)
            .map(|line| (line.robot, line.time))
            .collect()
    };
    assert!(left_out(&live).is_empty());
    let gone = live.frame(1).values.given;
    live.hand_over(ROVER, Driver::Person).unwrap();
    arrive(&mut live);
    assert!(live.has_new_stage());
    assert_eq!(left_out(&live), [(0, 9.0)]);
    assert_eq!(live.stage().robots[0].route, route, "it is the script's");
    assert_eq!(live.frame(2).values.given, gone);
    // 11 s is after the line that is left out.
    advance(&mut live, 2_200);
    let script = &live.stage().script;
    let last = script.iter().position(|line| line.time == 11.0).unwrap();
    assert_eq!(live.frame(3).values.given, last + 1);
}

#[test]
fn what_nobody_may_order_is_refused_and_changes_nothing() {
    let mut live = open("route.toml");
    live.wait_for_route();
    live.has_new_stage();
    live.frame(1);
    let refused = |live: &mut Live, robot, action| {
        let command = Command::Robot { robot, action };
        let why = live.tell(&command).unwrap_err().to_string();
        assert!(!live.changed());
        why
    };
    assert_eq!(
        refused(&mut live, ROVER, Action::Stop),
        "the window cannot drive a robot that the script drives"
    );
    let nobody = "there is no robot 1: there are 1, counted from 0";
    assert_eq!(refused(&mut live, RobotId(1), Action::Stop), nobody);
    let told = live.hand_over(RobotId(1), Driver::Person).unwrap_err();
    assert_eq!(told.to_string(), nobody);
    assert!(!live.changed() && !live.has_new_stage());

    live.hand_over(ROVER, Driver::Person).unwrap();
    live.frame(2);
    let sideways = Action::Velocity(VelocityCommand {
        sideways: 0.1,
        ..VelocityCommand::default()
    });
    let why = refused(&mut live, ROVER, sideways);
    assert_eq!(why, "a robot on two wheels cannot go sideways");
    let why = refused(&mut live, ROVER, go(f64::NAN, 0.0));
    assert!(why.contains("NaN"), "{why}");
}
