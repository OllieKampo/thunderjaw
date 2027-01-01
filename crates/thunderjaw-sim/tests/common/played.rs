//! Runs that were played, and their logs.

use super::Shared;
use super::draw::Draw;
use std::io::{self, Cursor, Read, Seek, SeekFrom};
use thunderjaw_core::{Action, Duration, Float, FrameTree, Rng, RobotId, VelocityCommand};
use thunderjaw_sim::{BodyState, Error, Keep, Replay, Report, Run, Scenario};

pub type Log<T> = Replay<InMemory, T>;

pub fn open<T: Float>(log: &[u8]) -> Result<Log<T>, Error> {
    Replay::open(InMemory(Cursor::new(log.to_vec())))
}

/// Bytes that are read as a file is, which refuses a place that is too large
/// for it.
pub struct InMemory(Cursor<Vec<u8>>);

impl Read for InMemory {
    fn read(&mut self, to: &mut [u8]) -> io::Result<usize> {
        self.0.read(to)
    }
}

impl Seek for InMemory {
    fn seek(&mut self, to: SeekFrom) -> io::Result<u64> {
        match to {
            SeekFrom::Start(place) if i64::try_from(place).is_err() => {
                Err(io::ErrorKind::InvalidInput.into())
            }
            _ => self.0.seek(to),
        }
    }
}

pub fn millis(millis: i64) -> Duration {
    Duration::from_millis(millis)
}

/// A step as the run itself had it.
pub struct Step<T: Float> {
    pub report: Report<T>,
    pub fingerprint: u64,
    pub truth: Vec<BodyState<T>>,
    pub frames: FrameTree<T>,
    pub notes: Vec<(String, T)>,
}

/// A run that is over, and its log.
pub struct Played<T: Float> {
    pub log: Vec<u8>,
    /// The numbers from before the first step.
    pub first_notes: Vec<(String, T)>,
    pub steps: Vec<Step<T>>,
    pub run: Run<T>,
}

/// Plays a scenario to its end, with orders by hand, faults that are switched
/// and numbers that are noted, all at random, and writes a log.
pub fn play<T: Float>(scenario: &Scenario<T>, keep: Keep, seed: u64) -> Played<T> {
    let mut rng = Rng::new(seed);
    let taken = Shared::default();
    let mut run = Run::new(scenario.clone()).expect("it makes sense");
    let (mut first_notes, mut steps) = (Vec::new(), Vec::<Step<T>>::new());
    if rng.below(2) == 0 {
        // It is before the log, and in it all the same.
        run.note("early", T::one());
        first_notes.push(("early".to_owned(), T::one()));
    }
    run.record(taken.clone(), keep).expect("there is room");
    loop {
        let notes = steps
            .last_mut()
            .map_or(&mut first_notes, |step| &mut step.notes);
        for _ in 0..rng.below(4) / 2 {
            let (name, value) = (["off", "said \"so\""][rng.below(2) as usize], rng.uniform());
            run.note(name, value);
            notes.push((name.to_owned(), value));
        }
        if run.is_over() {
            break;
        }
        if !scenario.robots.is_empty() && rng.below(20) == 0 {
            let order = Action::Velocity(VelocityCommand {
                forward: rng.uniform(),
                turn: rng.uniform(),
                ..VelocityCommand::default()
            });
            let robot = RobotId(rng.below(scenario.robots.len() as u64) as u16);
            run.send(robot, order).expect("each of them can do that");
        }
        if rng.below(20) == 0 {
            run.switch_faults(rng.below(2) == 0);
        }
        let report = run.step().expect("nothing goes wrong").clone();
        let simulation = run.simulation();
        let robots = simulation.robots().map(|(id, _)| simulation.robot(id));
        steps.push(Step {
            report,
            fingerprint: simulation.fingerprint(),
            truth: robots
                .map(|robot| *robot.expect("it is there").state())
                .collect(),
            frames: simulation.frames().clone(),
            notes: Vec::new(),
        });
    }
    run.close_log().expect("there is room");
    Played {
        log: taken.taken(),
        first_notes,
        steps,
        run,
    }
}

/// A scenario that is there for its log, of so many seconds.
pub fn random<T: Float>(rng: &mut Rng, seconds: f64) -> Scenario<T> {
    Scenario {
        duration: Duration::from_secs(seconds),
        ..Draw(rng).scenario()
    }
}

/// One whose log is short, over three seconds: a robot drives at a ball.
pub fn a_crash<T: Float>() -> Scenario<T> {
    let text = r#"
        format = 1
        seed = 4
        step = 0.25
        duration = 2.5
        world = { solids = [{ shape = { sphere = { radius = 0.5 } }, at = { x = 1.1 } }] }

        [[robots]]
        name = "Zoë"
        start = { x = 0.125 }
        model = { diff_drive = {} }
        sensors = [
            { name = "wheels", hz = 2.0, sensor = { wheel_odometry = {} }, faults = { loss = 0.5 } },
            { name = "lidar", hz = 4.0, at = { z = 0.25 }, sensor = { lidar2 = { beams = 4 } } },
        ]

        [[script]]
        time = 0.0
        robot = "Zoë"
        order = { velocity = { forward = 0.5 } }

        [[pass]]
        name = "stands still"
        measure = { collisions = { robot = "Zoë" } }
        at_most = 0

        [[pass]]
        name = "is right"
        measure = { note = "off" }
        when = "always"
        at_most = 1
    "#;
    Scenario::from_toml(text).expect("it is a scenario")
}

/// The log of a run of it.
pub fn a_log() -> Vec<u8> {
    play(&a_crash::<f64>(), Keep::default(), 1).log
}

/// How many bytes stand before those of a block: its length, the time as it
/// begins, a checksum of both of these, and one of those three.
pub const HEAD: usize = 28;

/// Where the parts of a log are, found by nothing but the lengths in it: the
/// header, each block with its first byte and the one after it, and the index.
pub fn parts(log: &[u8]) -> (std::ops::Range<usize>, Vec<std::ops::Range<usize>>, usize) {
    let length = |at: usize| {
        let bytes = log[at..at + 4].try_into().expect("they are four");
        u32::from_le_bytes(bytes) as usize
    };
    let header = 21..21 + length(9);
    let (mut blocks, mut at) = (Vec::new(), header.end);
    while length(at) > 0 {
        blocks.push(at..at + HEAD + length(at));
        at = blocks[blocks.len() - 1].end;
    }
    (header, blocks, at)
}
