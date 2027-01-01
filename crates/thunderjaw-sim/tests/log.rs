//! Logs: written, read back from any moment, cut off, damaged and refused.

mod common;

use common::draw::Draw;
use common::{Shared, nimble};
use std::io::{Cursor, ErrorKind};
use thunderjaw_core::{
    Action, Duration, Float, FrameTree, Rng, RobotId, Time, Transform2, Transform3, VelocityCommand,
};
use thunderjaw_sim::{
    BodyState, Entry, Error, Keep, Lidar2, Recorder, Replay, Report, Run, Scenario,
};

type Log<T> = Replay<Cursor<Vec<u8>>, T>;

fn open<T: Float>(log: &[u8]) -> Result<Log<T>, Error> {
    Replay::open(Cursor::new(log.to_vec()))
}

fn millis(millis: i64) -> Duration {
    Duration::from_millis(millis)
}

/// A step as the run itself had it.
struct Step<T: Float> {
    report: Report<T>,
    fingerprint: u64,
    truth: Vec<BodyState<T>>,
    frames: FrameTree<T>,
    notes: Vec<(String, T)>,
}

/// A run that is over, and its log.
struct Played<T: Float> {
    log: Vec<u8>,
    /// The numbers from before the first step.
    first_notes: Vec<(String, T)>,
    steps: Vec<Step<T>>,
    run: Run<T>,
}

/// Plays a scenario to its end, with orders by hand, faults that are switched
/// and numbers that are noted, all at random, and writes a log.
fn play<T: Float>(scenario: &Scenario<T>, keep: Keep, seed: u64) -> Played<T> {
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
fn random<T: Float>(rng: &mut Rng, seconds: f64) -> Scenario<T> {
    Scenario {
        duration: Duration::from_secs(seconds),
        ..Draw(rng).scenario()
    }
}

fn same_step<T: Float>(entry: &Entry<T>, step: &Step<T>) {
    assert_eq!(entry.report, step.report);
    assert_eq!(entry.fingerprint, step.fingerprint);
    assert_eq!(entry.notes, step.notes);
    if let Some(truth) = &entry.truth {
        assert_eq!(truth, &step.truth);
    }
}

#[test]
fn what_a_run_gave_its_log_gives() {
    fn check<T: Float>() {
        let mut rng = Rng::new(3);
        let (mut readings, mut collisions, mut off) = (0, 0, 0);
        for seed in 0..40 {
            let scenario = match seed {
                seed if seed % 8 == 0 => a_crash(),
                _ => random::<T>(&mut rng, between(1.1, 2.6, seed)),
            };
            let keep = Keep::default();
            let played = play(&scenario, keep, seed);
            let (steps, run) = (played.steps, played.run);
            let mut log = open::<T>(&played.log).expect("it is a log");
            let simulation = run.simulation();

            let header = log.header();
            assert_eq!(header.thunderjaw, env!("CARGO_PKG_VERSION"));
            assert_eq!((header.step, header.keep), (scenario.step, keep));
            let robots: Vec<_> = simulation.robots().map(|(_, name)| name).collect();
            let sensors: Vec<_> = simulation.sensors().map(|(_, name)| name).collect();
            assert_eq!(header.robots, robots);
            assert_eq!(header.sensors, sensors);
            assert_eq!(header.scenario.as_ref(), Some(&scenario));
            assert_eq!(log.world().band(), simulation.world().band());
            assert!(log.world().solids().eq(simulation.world().solids()));

            assert_eq!(log.first_notes(), played.first_notes);
            assert!(!log.was_cut_off());
            assert_eq!(log.verdict(), Some(&run.verdict()));
            assert_eq!(log.ends(), steps[steps.len() - 1].report.time);

            // True poses come with the first step at each 20 ms or after it,
            // and with the last one of each second.
            let mut stands = scenario.build().expect("it makes sense").frames().clone();
            let (mut due, mut began) = (Time::ZERO + millis(20), Time::ZERO);
            assert_eq!(log.frames(), &stands);
            for step in &steps {
                let entry = log.step().expect("it is as it was written");
                let entry = entry.expect("there is one for each step");
                same_step(&entry, step);
                let time = step.report.time;
                let is_last = time - began >= millis(1000);
                assert_eq!(entry.truth.is_some(), is_last || time >= due, "at {time:?}");
                if time >= due {
                    due += millis(20);
                }
                if is_last {
                    began = time;
                }
                if entry.truth.is_some() {
                    stands = step.frames.clone();
                }
                assert_eq!(log.frames(), &stands);
                readings += step.report.readings.len();
                collisions += step.report.collisions.len();
                off += usize::from(!step.report.faults_on);
            }
            for _ in 0..2 {
                assert!(log.step().expect("it ends well").is_none());
            }
            // At the end they stand where the run left them.
            assert_eq!(log.frames(), simulation.frames());
        }
        let all = format!("{readings} readings, {collisions} collisions, {off} without faults");
        assert!(readings > 2000 && collisions > 3 && off > 1000, "{all}");
    }
    check::<f32>();
    check::<f64>();
}

fn between(low: f64, high: f64, seed: u64) -> f64 {
    low + (high - low) * Rng::new(seed).uniform::<f64>()
}

#[test]
fn a_log_is_read_from_any_moment() {
    fn check<T: Float>() {
        let mut rng = Rng::new(8);
        let scenario = loop {
            let scenario = random::<T>(&mut rng, 4.3);
            if scenario.robots.len() == 3 && scenario.step == millis(10) {
                break scenario;
            }
        };
        let Played { log, steps, .. } = play(&scenario, Keep::default(), 5);
        let mut log = open::<T>(&log).expect("it is a log");
        // How the frames stand before each step, and at the end.
        let mut stands = Vec::new();
        while let Some(entry) = {
            stands.push(log.frames().clone());
            log.step().expect("it is as it was written")
        } {
            same_step(&entry, &steps[stands.len() - 1]);
        }
        let times: Vec<_> = steps.iter().map(|step| step.report.time).collect();
        let ends = times[times.len() - 1];
        for i in 0..1000 {
            let time = match i % 4 {
                0 => times[rng.below(times.len() as u64) as usize],
                // Where one block ends and the next begins.
                1 => {
                    let second = Time::ZERO + millis(1000 * rng.below(6) as i64);
                    second + Duration::from_nanos(rng.below(9) as i64 - 4)
                }
                _ => Time::from_nanos(rng.below(ends.as_nanos() as u64 + 99) as i64 - 50),
            };
            log.seek(time).expect("it is as it was written");
            let first = times.partition_point(|&other| other < time);
            assert_eq!(log.frames(), &stands[first], "at {time:?}");
            // Over the end of a second as well, sometimes.
            let count = [1, 3, 800][usize::from(i % 7 == 0) + usize::from(i % 50 == 0)];
            for step in (steps[first..].iter().map(Some).chain([None])).take(count) {
                let entry = log.step().expect("it is as it was written");
                assert_eq!(entry.is_some(), step.is_some());
                entry
                    .iter()
                    .zip(step)
                    .for_each(|(entry, step)| same_step(entry, step));
            }
        }
        for (time, left) in [
            (Time::from_nanos(i64::MIN), steps.len()),
            (Time::from_nanos(i64::MAX), 0),
        ] {
            log.seek(time).expect("it is as it was written");
            assert_eq!(log.frames(), &stands[steps.len() - left]);
            let first = log.step().expect("it is as it was written");
            assert_eq!(first.is_some(), left > 0);
        }
    }
    check::<f32>();
    check::<f64>();
}

/// One whose log is short, over three seconds: a robot drives at a ball.
fn a_crash<T: Float>() -> Scenario<T> {
    let text = r#"
        format = 1
        seed = 4
        step = 0.25
        duration = 2.5
        world = { solids = [{ shape = { sphere = { radius = 0.5 } }, at = { x = 1.1 } }] }

        [[robots]]
        name = "Zoë"
        model = { diff_drive = {} }
        sensors = [
            { name = "wheels", hz = 2.0, sensor = { wheel_odometry = {} }, faults = { loss = 0.5 } },
            { name = "lidar", hz = 4.0, sensor = { lidar2 = { beams = 3 } } },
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
fn a_log() -> Vec<u8> {
    play(&a_crash::<f64>(), Keep::default(), 1).log
}

/// Where the parts of a log are, found by nothing but the lengths in it: the
/// header, each block with its first byte and the one after it, and the index.
fn parts(log: &[u8]) -> (std::ops::Range<usize>, Vec<std::ops::Range<usize>>, usize) {
    let length = |at: usize| {
        let bytes = log[at..at + 4].try_into().expect("they are four");
        u32::from_le_bytes(bytes) as usize
    };
    let header = 21..21 + length(9);
    let (mut blocks, mut at) = (Vec::new(), header.end);
    while length(at) > 0 {
        blocks.push(at..at + 20 + length(at));
        at = blocks[blocks.len() - 1].end;
    }
    (header, blocks, at)
}

#[test]
fn a_log_that_was_cut_off_opens_up_to_its_last_whole_block() {
    let Played {
        log,
        first_notes,
        steps,
        run,
    } = play(&a_crash::<f64>(), Keep::default(), 1);
    let (_, blocks, index) = parts(&log);
    // The world, three parts of the run and the verdict.
    assert_eq!(blocks.len(), 5);
    for cut in 0..log.len() {
        let whole = blocks.iter().filter(|block| block.end <= cut).count();
        let opened = open::<f64>(&log[..cut]);
        if whole == 0 {
            let wanted = match cut {
                0..5 => Error::NotALog,
                _ => Error::EndsTooSoon,
            };
            assert_eq!(opened.err(), Some(wanted), "cut at {cut}");
            continue;
        }
        let mut log = opened.expect("it has the world");
        assert!(log.was_cut_off(), "cut at {cut}");
        // A block for each second, and the last one is half full.
        let count = [0, 0, 4, 8, 10, 10][whole];
        let ends = Time::ZERO + millis(250 * count as i64);
        assert_eq!(log.ends(), ends, "cut at {cut}");
        let verdict = (whole == 5).then(|| run.verdict());
        assert_eq!(log.verdict(), verdict.as_ref());
        let notes = if count > 0 { &first_notes[..] } else { &[] };
        assert_eq!(log.first_notes(), notes);
        // Most of them go on alike, so a few are read.
        if blocks.iter().any(|block| block.end == cut) || cut % 97 == 0 || cut == index {
            for step in &steps[..count] {
                let entry = log.step().expect("it is as it was written");
                same_step(&entry.expect("it is there"), step);
            }
            assert!(log.step().expect("there is no more").is_none());
            log.seek(ends + millis(250)).expect("it has an end");
            assert!(log.step().expect("there is no more").is_none());
        }
    }
}

/// Opens a log and reads all of it.
fn read_all(log: &[u8]) -> Result<usize, Error> {
    let mut log = open::<f64>(log)?;
    let mut count = 0;
    while log.step()?.is_some() {
        count += 1;
    }
    assert!(!log.was_cut_off());
    Ok(count)
}

/// Changes one bit, and looks at the error that it gives.
fn flip(log: &mut [u8], bit: usize) {
    let (_, blocks, index) = parts(log);
    let (header, place) = (parts(log).0, bit / 8);
    log[place] ^= 1 << (bit % 8);
    let error = read_all(log).expect_err("a bit is another one");
    log[place] ^= 1 << (bit % 8);
    let told = error.to_string();
    let wanted = match place {
        0..5 => "this is no log, for it does not begin as one",
        5..9 => "of Thunderjaw 0.2.0, and this version reads 1",
        _ if place < header.end => "the log was damaged in its header",
        _ if place < blocks[0].end => "the log was damaged in its world",
        _ if place < blocks[1].end => "the log was damaged in the part that begins at 0 s",
        _ if place < blocks[2].end => "the log was damaged in the part that begins at 1 s",
        _ if place < blocks[3].end => "the log was damaged in the part that begins at 2 s",
        _ if place < blocks[4].end => "the log was damaged in the part that begins at 2.5 s",
        _ if place < index + 12 => "the log was damaged in its index",
        _ if place < log.len() - 5 => "the log was damaged in its index",
        _ => "the log was damaged in its last bytes",
    };
    assert!(told.ends_with(wanted), "bit {bit} of byte {place}: {told}");
}

#[test]
fn one_bit_that_changed_is_told_with_its_place() {
    let mut log = a_log();
    assert_eq!(read_all(&log), Ok(10));
    for place in 0..log.len() {
        // Another bit in each byte.
        flip(&mut log, 8 * place + place * 5 % 8);
    }
}

#[test]
#[ignore = "takes long without --release"]
fn every_bit_that_changed_is_told_with_its_place() {
    let mut log = a_log();
    for bit in 0..8 * log.len() {
        flip(&mut log, bit);
    }
}

#[test]
fn a_log_keeps_what_it_is_told_to() {
    let scenario = Scenario {
        step: millis(10),
        ..a_crash::<f64>()
    };
    let play = |truth_every, readings| {
        let keep = Keep {
            truth_every: millis(truth_every),
            readings,
        };
        let Played { log, steps, .. } = play(&scenario, keep, 1);
        let size = log.len();
        let mut log = open::<f64>(&log).expect("it is a log");
        assert_eq!(log.header().keep, keep);
        let mut times = Vec::new();
        for step in &steps {
            let entry = log.step().expect("it is as it was written");
            let entry = entry.expect("there is one for each step");
            if entry.truth.is_some() {
                times.push(step.report.time.as_nanos() / 1_000_000);
            }
            let readings = match readings {
                true => &step.report.readings[..],
                false => &[],
            };
            assert_eq!(entry.report.readings, readings);
        }
        (size, times)
    };
    let (all, every) = play(0, true);
    assert!(every.into_iter().eq((1..=250).map(|step| 10 * step)));
    let (less, times) = play(300, true);
    assert_eq!(
        times,
        [300, 600, 900, 1000, 1200, 1500, 1800, 2000, 2100, 2400]
    );
    // Without the readings there is still a number for them.
    let (least, _) = play(300, false);
    assert!(all > less && less > least, "{all} {less} {least}");
}

#[test]
fn what_was_heard_is_known_without_the_readings() {
    let keep = Keep::default();
    let without = Keep {
        readings: false,
        ..keep
    };
    let heard = |keep| {
        let played = play(&a_crash::<f64>(), keep, 1);
        let mut log = open::<f64>(&played.log).expect("it is a log");
        let entries = std::iter::from_fn(|| log.step().expect("it is as it was written"));
        let heard = entries.map(|entry| entry.heard).collect::<Vec<_>>();
        (heard, played.steps)
    };
    let ((all, steps), (same, _)) = (heard(keep), heard(without));
    assert_eq!(all, same);
    // Steps with nothing to hear have one number, and all others another one.
    for (a, one) in all.iter().zip(&steps) {
        for (b, other) in all.iter().zip(&steps) {
            let is_same = one.report.readings == other.report.readings;
            assert_eq!(
                a == b,
                is_same,
                "at {:?} and {:?}",
                one.report.time,
                other.report.time
            );
        }
    }
}

#[test]
fn what_is_no_log_of_this_type_is_refused_with_the_reason() {
    let told = |log: &[u8]| open::<f64>(log).err().map(|error| error.to_string());
    for other in [&b""[..], b"TJL", b"{\"format\": 1}", b"format = 1\n"] {
        assert_eq!(open::<f64>(other).err(), Some(Error::NotALog));
    }
    let log = a_log();
    assert_eq!(
        open::<f32>(&log).err().map(|error| error.to_string()),
        Some("the numbers in the log are f64, and it was to be read as f32".to_owned())
    );
    // A later version may write all but this in another way.
    let later = |header: &str| {
        let (format, length) = (2_u32.to_le_bytes(), (header.len() as u32).to_le_bytes());
        [b"TJLOG", &format[..], &length, &[0; 8], header.as_bytes()].concat()
    };
    let other = "the log has the format 2, of Thunderjaw 9.1.0, and this version reads 1";
    let header = "thunderjaw = \"9.1.0\"\nplanet = \"Mars\"\n";
    assert_eq!(told(&later(header)).as_deref(), Some(other));
    let other = "the log has the format 2, and this version reads 1";
    assert_eq!(told(&later("?")).as_deref(), Some(other));
}

#[test]
fn a_reader_that_fails_is_told_of() {
    struct Broken(Cursor<Vec<u8>>, u64);
    impl std::io::Read for Broken {
        fn read(&mut self, to: &mut [u8]) -> std::io::Result<usize> {
            if self.0.position() >= self.1 {
                return Err(std::io::Error::other("the cable is out"));
            }
            self.0.read(to)
        }
    }
    impl std::io::Seek for Broken {
        fn seek(&mut self, to: std::io::SeekFrom) -> std::io::Result<u64> {
            self.0.seek(to)
        }
    }
    let log = a_log();
    for good in [0, 9, 200, log.len() as u64 - 30] {
        let broken = Broken(Cursor::new(log.clone()), good);
        let error = Replay::<_, f64>::open(broken)
            .err()
            .expect("it cannot be read");
        assert!(matches!(
            &error,
            Error::LogNotRead {
                kind: ErrorKind::Other,
                ..
            }
        ));
        assert_eq!(
            error.to_string(),
            "the log cannot be read: the cable is out"
        );
    }
}

#[test]
fn a_full_disk_ends_the_log_and_not_the_run() {
    let scenario = a_crash::<f64>();
    let log = of_a_run_alone(&scenario);
    let (whole, (_, blocks, _)) = (log.len(), parts(&log));
    let is_full = |error: &Error| {
        let told = error.to_string();
        assert!(told.starts_with("the log cannot be written: "), "{told}");
        matches!(
            error,
            Error::LogNotWritten {
                kind: ErrorKind::StorageFull,
                ..
            }
        )
    };
    let on = |room| Shared {
        room: Some(room),
        ..Shared::default()
    };
    for room in [0, 3, 50, blocks[0].end - 1] {
        let mut run = Run::new(scenario.clone()).expect("it makes sense");
        let refused = run.record(on(room), Keep::default());
        assert!(refused.is_err_and(|error| is_full(&error)), "{room}");
        // The run has no log, and can have one.
        run.record(Shared::default(), Keep::default())
            .expect("there is room");
    }
    // Full in the middle of the second block of steps.
    let disk = on(blocks[2].end - 1);
    let mut run = Run::new(scenario.clone()).expect("it makes sense");
    run.record(disk.clone(), Keep::default())
        .expect("there is room");
    let mut failed = Vec::new();
    while !run.is_over() {
        if let Err(error) = run.step() {
            assert!(is_full(&error));
            failed.push(run.simulation().clock().now());
        }
    }
    // A block is written as the next one begins.
    assert_eq!(failed, [Time::ZERO + millis(2250)]);
    assert!(run.is_over());
    run.close_log().expect("there is none to close");
    let mut log = open::<f64>(&disk.taken()).expect("it has the world");
    assert!(log.was_cut_off());
    assert_eq!(log.ends(), Time::ZERO + millis(1000));
    while log.step().expect("it is as it was written").is_some() {}

    // Full at the last moment.
    let disk = on(whole - 1);
    let mut run = Run::new(scenario).expect("it makes sense");
    run.record(disk, Keep::default()).expect("there is room");
    run.finish().expect("all steps are made");
    assert!(run.close_log().is_err_and(|error| is_full(&error)));
}

/// The log of a run that nobody takes a part in.
fn of_a_run_alone(scenario: &Scenario<f64>) -> Vec<u8> {
    let taken = Shared::default();
    let mut run = Run::new(scenario.clone()).expect("it makes sense");
    run.record(taken.clone(), Keep::default())
        .expect("there is room");
    run.finish().expect("nothing goes wrong");
    drop(run);
    taken.taken()
}

#[test]
fn a_run_that_ends_early_has_a_log_that_says_so() {
    let (taken, keep) = (Shared::default(), Keep::default());
    let mut run = Run::new(a_crash::<f64>()).expect("it makes sense");
    run.record(taken.clone(), keep).expect("there is room");
    let again = run.record(Shared::default(), keep);
    assert_eq!(again, Err(Error::IsRecorded));
    for _ in 0..3 {
        run.step().expect("nothing goes wrong");
    }
    let before = taken.taken();
    drop(run);
    let log = open::<f64>(&taken.taken()).expect("it is a log");
    let ends = Time::ZERO + millis(750);
    assert!(!log.was_cut_off());
    assert_eq!((log.ends(), log.verdict()), (ends, None));
    // As it stood when the program went on, or was killed.
    let log = open::<f64>(&before).expect("it has the world");
    assert!(log.was_cut_off());
    assert_eq!((log.ends(), log.verdict()), (Time::ZERO, None));

    let mut run = Run::new(a_crash::<f64>()).expect("it makes sense");
    run.step().expect("nothing goes wrong");
    let late = run.record(Shared::default(), keep);
    let time = Time::ZERO + millis(250);
    assert_eq!(late, Err(Error::HasBegun { time }));
}

#[test]
fn a_program_that_steps_by_hand_has_a_log_too() {
    let scenario = a_crash::<f64>();
    let mut simulation = scenario.build().expect("it makes sense");
    let keep = Keep::default();
    let mut recorder = Recorder::new(Vec::new(), keep, &simulation, None).expect("it has room");
    // One that it has not made, and one that it was told of.
    let (next, first) = (Time::ZERO + millis(250), Time::ZERO);
    let early = Error::NotTheNextStep { next, time: first };
    assert_eq!(recorder.step(&simulation), Err(early));
    recorder.note("battery", 0.5);
    let mut reports = Vec::new();
    for _ in 0..5 {
        reports.push(simulation.step().expect("nothing goes wrong").clone());
        recorder.step(&simulation).expect("it is the next one");
        recorder.note("battery", 0.4);
    }
    simulation.step().expect("nothing goes wrong");
    simulation.step().expect("nothing goes wrong");
    let (next, time) = (next + millis(1250), next + millis(1500));
    let missed = Error::NotTheNextStep { next, time };
    assert_eq!(recorder.step(&simulation), Err(missed));
    let log = recorder.finish(None).expect("it has room");

    let mut log = open::<f64>(&log).expect("it is a log");
    assert_eq!(
        (log.header().scenario.as_ref(), log.verdict()),
        (None, None)
    );
    assert!(!log.was_cut_off());
    assert_eq!(log.first_notes(), [("battery".to_owned(), 0.5)]);
    for report in &reports {
        let entry = log.step().expect("it is as it was written");
        let entry = entry.expect("there is one for each step");
        assert_eq!(&entry.report, report);
        assert_eq!(entry.notes, [("battery".to_owned(), 0.4)]);
    }
    assert!(log.step().expect("it ends well").is_none());

    let late = Recorder::new(Vec::new(), keep, &simulation, None).err();
    assert_eq!(late, Some(Error::HasBegun { time }));
}

#[test]
fn a_log_names_all_who_take_part_as_it_begins() {
    let build = || {
        let simulation = a_crash::<f64>().build().expect("it makes sense");
        let recorder = Recorder::new(Vec::new(), Keep::default(), &simulation, None);
        (simulation, recorder.expect("it has room"))
    };
    let late = |name: &str| {
        let name = name.to_owned();
        Err(Error::JoinedLate { name })
    };
    let (mut simulation, mut recorder) = build();
    let robot = nimble(Transform2::new(0.0, -3.0, 0.0));
    simulation.add_robot("late", robot).expect("it is free");
    simulation.step().expect("nothing goes wrong");
    assert_eq!(recorder.step(&simulation), late("late"));

    let (mut simulation, mut recorder) = build();
    let robot = simulation.find_robot("Zoë").expect("it is there");
    let (at, lidar) = (Transform3::identity(), Lidar2::default());
    simulation
        .mount(robot, "ears", at, 4.0, lidar)
        .expect("it is new");
    simulation.step().expect("nothing goes wrong");
    assert_eq!(recorder.step(&simulation), late("Zoë/ears"));
}

/// Whatever is done to a log, it is read or refused, and never a panic.
#[test]
fn a_log_that_is_changed_in_many_places_is_read_or_refused() {
    let log = a_log();
    let mut rng = Rng::new(21);
    let mut refused = 0;
    for _ in 0..2000 {
        let mut other = log.clone();
        for _ in 0..1 + rng.below(6) {
            let place = rng.below(other.len() as u64) as usize;
            match rng.below(3) {
                0 => other.truncate(place + 1),
                1 => other[place] = [0, 1, 0x7f, 0xff][rng.below(4) as usize],
                _ => {
                    let end = place + rng.below(30) as usize;
                    let part = place..end.min(other.len());
                    let copy = other[part].to_vec();
                    let to = rng.below(other.len() as u64) as usize;
                    other.splice(to..to, copy);
                }
            }
        }
        let read = open::<f64>(&other).and_then(|mut log| {
            while log.step()?.is_some() {}
            Ok(())
        });
        refused += usize::from(read.is_err());
    }
    assert!(refused > 1000, "{refused}");
}
