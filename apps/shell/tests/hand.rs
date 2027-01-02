//! Runs that a person takes part in, held to runs of the simulator alone.

use std::fs::{self, File};
use std::io::{Cursor, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use thunderjaw_core::{Action, ClockCommand, Command, Duration, Rng, RobotId, VelocityCommand};
use thunderjaw_shell::{Driver, Live, State};
use thunderjaw_sim::{Keep, Replay, Run, Scenario};

const ROVER: RobotId = RobotId(0);

fn scenario(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../scenarios")
        .join(name)
}

fn open(name: &str) -> Live {
    Live::open(&scenario(name)).unwrap()
}

fn steps(live: &Live) -> i64 {
    live.run().simulation().clock().steps()
}

/// Goes ahead by this many steps, as somebody who presses pause would.
fn advance(live: &mut Live, steps: u64) {
    let by = Duration::from_millis(2 * steps as i64);
    live.tell(&Command::Clock(ClockCommand::Advance(by)))
        .unwrap();
    live.pass(Duration::ZERO);
}

fn arrive(live: &mut Live) {
    while live.catch_up(1_000) {}
}

fn go(forward: f64, turn: f64) -> Action {
    Action::Velocity(VelocityCommand {
        forward,
        turn,
        ..VelocityCommand::default()
    })
}

fn tell(live: &mut Live, robot: RobotId, action: Action) {
    live.tell(&Command::Robot { robot, action }).unwrap();
}

/// A log in memory.
#[derive(Clone, Default)]
struct Log(Arc<Mutex<Vec<u8>>>);

impl Write for Log {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().write(bytes)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// The log of a run without the shell, with these orders at these steps.
fn log(scenario: Scenario, orders: &[(i64, RobotId, Action)]) -> Vec<u8> {
    let (mut run, log) = (Run::new(scenario).unwrap(), Log::default());
    run.record(log.clone(), Keep::default()).unwrap();
    while !run.is_over() {
        let now = run.simulation().clock().steps();
        for (_, robot, action) in orders.iter().filter(|(step, ..)| *step == now) {
            run.send(*robot, *action).unwrap();
        }
        run.step().unwrap();
    }
    run.close_log().unwrap();
    log.0.lock().unwrap().clone()
}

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
