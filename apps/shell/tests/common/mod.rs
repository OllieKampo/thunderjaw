//! What the tests of a person at the window have in common.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use thunderjaw_core::{Action, ClockCommand, Command, Duration, RobotId, VelocityCommand};
use thunderjaw_shell::Live;
use thunderjaw_sim::{Keep, Run, Scenario};

/// The first robot of both scenarios.
pub const ROVER: RobotId = RobotId(0);

pub fn scenario(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../scenarios")
        .join(name)
}

pub fn open(name: &str) -> Live {
    Live::open(&scenario(name)).unwrap()
}

pub fn steps(live: &Live) -> i64 {
    live.run().simulation().clock().steps()
}

/// Goes ahead by this many steps, as somebody who presses pause would.
pub fn advance(live: &mut Live, steps: u64) {
    let by = Duration::from_millis(2 * steps as i64);
    live.tell(&Command::Clock(ClockCommand::Advance(by)))
        .unwrap();
    live.pass(Duration::ZERO);
}

pub fn arrive(live: &mut Live) {
    while live.catch_up(1_000) {}
}

pub fn go(forward: f64, turn: f64) -> Action {
    Action::Velocity(VelocityCommand {
        forward,
        turn,
        ..VelocityCommand::default()
    })
}

pub fn tell(live: &mut Live, robot: RobotId, action: Action) {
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

/// A run without the shell up to this step at most, with these orders at these
/// steps, and its log so far.
pub fn run_alone(
    scenario: Scenario,
    orders: &[(i64, RobotId, Action)],
    until: i64,
) -> (Run, Vec<u8>) {
    let (mut run, log) = (Run::new(scenario).unwrap(), Log::default());
    run.record(log.clone(), Keep::default()).unwrap();
    while !run.is_over() && run.simulation().clock().steps() < until {
        let now = run.simulation().clock().steps();
        for (_, robot, action) in orders.iter().filter(|(step, ..)| *step == now) {
            run.send(*robot, *action).unwrap();
        }
        run.step().unwrap();
    }
    run.close_log().unwrap();
    let bytes = log.0.lock().unwrap().clone();
    (run, bytes)
}

/// The log of all of it.
pub fn log(scenario: Scenario, orders: &[(i64, RobotId, Action)]) -> Vec<u8> {
    run_alone(scenario, orders, i64::MAX).1
}
