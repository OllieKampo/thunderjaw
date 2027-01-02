//! Logs: written, read back from any moment, cut off, damaged and refused.

mod common;

use common::played::{HEAD, Played, Step, a_crash, a_log, millis, open, parts, play, random};
use common::{Shared, between, nimble};
use std::io::{BufWriter, Cursor, ErrorKind, Write};
use thunderjaw_core::{Duration, Float, Rng, Time, Transform2, Transform3};
use thunderjaw_sim::{Entry, Error, Keep, Lidar2, Recorder, Replay, Run, Scenario};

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
            let seconds = between(&mut rng, 1.1, 2.6);
            let scenario = match seed {
                seed if seed % 8 == 0 => a_crash(),
                _ => random::<T>(&mut rng, seconds),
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
            // and with the last one of each second and of the run.
            let mut stands = scenario.build().expect("it makes sense").frames().clone();
            let (mut due, mut began) = (Time::ZERO + millis(20), Time::ZERO);
            assert_eq!(log.frames(), &stands);
            for step in &steps {
                let entry = log.step().expect("it is as it was written");
                let entry = entry.expect("there is one for each step");
                same_step(&entry, step);
                let time = step.report.time;
                let is_last = time - began >= millis(1000);
                let has_truth = is_last || time >= due || time == log.ends();
                assert_eq!(entry.truth.is_some(), has_truth, "at {time:?}");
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

/// Opens a log and reads all of it. Gives how many steps there are, and whether
/// it was cut off.
fn read_all(log: &[u8]) -> Result<(usize, bool), Error> {
    let mut log = open::<f64>(log)?;
    let mut count = 0;
    while log.step()?.is_some() {
        count += 1;
    }
    Ok((count, log.was_cut_off()))
}

/// Changes one bit, and looks at the error that it gives.
fn flip(log: &mut [u8], bit: usize) {
    let (_, blocks, _) = parts(log);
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
        _ if place < log.len() - 5 => "the log was damaged in its index",
        _ => "the log was damaged in its last bytes",
    };
    assert!(told.ends_with(wanted), "bit {bit} of byte {place}: {told}");
}

#[test]
fn one_bit_that_changed_is_told_with_its_place() {
    let mut log = a_log();
    assert_eq!(read_all(&log), Ok((10, false)));
    for place in 0..log.len() {
        // Another bit in each byte.
        flip(&mut log, 8 * place + place * 5 % 8);
    }
    // All of the last ones, which say where the index is.
    (8 * (log.len() - 13)..8 * log.len()).for_each(|bit| flip(&mut log, bit));
}

#[test]
#[ignore = "takes long without --release"]
fn every_bit_that_changed_is_told_with_its_place() {
    let mut log = a_log();
    for bit in 0..8 * log.len() {
        flip(&mut log, bit);
    }
}

/// Cuts a log off at some places, changes one bit at a time and looks at what
/// that gives.
fn flip_what_was_cut_off(is_quick: bool) {
    let log = a_log();
    let (_, blocks, index) = parts(&log);
    let [second, third] = [2, 3].map(|block| blocks[block].start);
    let heads = || blocks.iter().map(|block| block.start).chain([index]);
    let is_in_a_head = |place| heads().any(|start| (start..start + HEAD).contains(&place));
    // Of most places only one in seven, and of that one bit.
    let bits = |bit: &usize| !is_quick || is_in_a_head(bit / 8) || bit % 57 == 0;
    for (cut, whole) in [
        // At the end of a part.
        (third, third),
        // In a part, whose head is there.
        (second + HEAD + 9, second + HEAD),
        // In the head of one.
        (third + HEAD - 1, third),
        (index + HEAD + 3, index + HEAD),
    ] {
        let mut log = log[..cut].to_vec();
        let before = read_all(&log);
        assert!(before.as_ref().is_ok_and(|(_, was_cut_off)| *was_cut_off));
        for bit in (0..8 * cut).filter(bits) {
            log[bit / 8] ^= 1 << (bit % 8);
            let after = read_all(&log);
            log[bit / 8] ^= 1 << (bit % 8);
            if bit / 8 >= whole {
                // What is not there as a whole is lost anyway.
                assert_eq!(after, before, "bit {bit} of {cut} bytes");
                continue;
            }
            let told = after.expect_err("a bit is another one").to_string();
            if is_in_a_head(bit / 8) {
                let before = heads().take_while(|start| start + HEAD <= bit / 8).count();
                let wanted = [
                    "its world",
                    "what comes after its world",
                    "what comes after the part that begins at 0 s",
                    "what comes after the part that begins at 1 s",
                    "what comes after the part that begins at 2 s",
                    "what comes after the part that begins at 2.5 s",
                ];
                assert_eq!(told, format!("the log was damaged in {}", wanted[before]));
            }
        }
    }
}

#[test]
fn one_bit_that_changed_is_not_taken_for_the_place_of_a_cut() {
    flip_what_was_cut_off(true);
}

#[test]
#[ignore = "takes long without --release"]
fn every_bit_that_changed_is_not_taken_for_the_place_of_a_cut() {
    flip_what_was_cut_off(false);
}

#[test]
fn a_damaged_part_is_told_of_until_somebody_goes_behind_it() {
    let Played { mut log, steps, .. } = play(&a_crash::<f64>(), Keep::default(), 1);
    let (_, blocks, _) = parts(&log);
    log[blocks[2].start + HEAD + 40] ^= 1;
    let mut log = open::<f64>(&log).expect("its first and last parts are well");
    let part = "the part that begins at 1 s".to_owned();
    let damaged = Error::Damaged { part };
    for step in &steps[..4] {
        let entry = log.step().expect("it is as it was written");
        same_step(&entry.expect("it is there"), step);
    }
    for _ in 0..3 {
        assert_eq!(log.step().err(), Some(damaged.clone()));
    }
    assert_eq!(log.seek(Time::ZERO + millis(1500)), Err(damaged.clone()));
    assert_eq!(log.step().err(), Some(damaged));
    log.seek(Time::ZERO + millis(2250))
        .expect("this part is well");
    let entry = log.step().expect("it is as it was written");
    same_step(&entry.expect("it is there"), &steps[8]);
}

#[test]
fn a_log_that_was_cut_off_after_the_word_that_ends_one_is_no_other() {
    let scenario = a_crash::<f64>();
    let taken = Shared::default();
    let mut run = Run::new(scenario).expect("it makes sense");
    run.record(taken.clone(), Keep::default())
        .expect("there is room");
    for _ in 0..6 {
        run.step().expect("nothing goes wrong");
        run.note("TJLOG", 1.0);
    }
    run.finish().expect("nothing goes wrong");
    run.close_log().expect("there is room");
    let log = taken.taken();
    let ends = (0..log.len()).filter(|end| log[..*end].ends_with(b"TJLOG"));
    // The first one is where it begins.
    let ends: Vec<_> = ends.skip(1).collect();
    assert_eq!(ends.len(), 6);
    for end in ends {
        let (_, blocks, _) = parts(&log);
        let count = if end < blocks[2].start { 0 } else { 4 };
        assert_eq!(read_all(&log[..end]), Ok((count, true)));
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
        [
            300, 600, 900, 1000, 1200, 1500, 1800, 2000, 2100, 2400, 2500
        ]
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
    let ((none, _), (all, steps)) = (heard(keep), heard(without));
    assert!(none.iter().all(Option::is_none));
    // Steps with nothing to hear have none, and all others another number.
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
    /// It can be read so many times.
    struct Broken(Cursor<Vec<u8>>, usize);
    impl std::io::Read for Broken {
        fn read(&mut self, to: &mut [u8]) -> std::io::Result<usize> {
            let left = self.1.checked_sub(1);
            self.1 = left.ok_or_else(|| std::io::Error::other("the cable is out"))?;
            self.0.read(to)
        }
    }
    impl std::io::Seek for Broken {
        fn seek(&mut self, to: std::io::SeekFrom) -> std::io::Result<u64> {
            self.0.seek(to)
        }
    }
    let log = a_log();
    let open = |good| Replay::<_, f64>::open(Broken(Cursor::new(log.clone()), good));
    let count = (0..).find(|good| open(*good).is_ok()).expect("it is a log");
    // The header, the end, the index, the world, and the last and first part.
    assert_eq!(count, 15);
    for good in 0..count {
        let error = open(good).err().expect("it cannot be read");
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

    // Full at the last moment, and also if all of it is written only then.
    for buffer in [0, 1 << 20] {
        let disk = BufWriter::with_capacity(buffer, on(whole - 1));
        let mut run = Run::new(scenario.clone()).expect("it makes sense");
        run.record(disk, Keep::default()).expect("there is room");
        run.finish().expect("all steps are made");
        assert!(run.close_log().is_err_and(|error| is_full(&error)));
    }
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
fn a_run_that_goes_on_can_be_looked_back_at() {
    let scenario = random::<f64>(&mut Rng::new(4), 1.3);
    let taken = Shared::default();
    let mut run = Run::new(scenario.clone()).expect("it makes sense");
    assert!(run.log_rest().is_empty());
    run.record(taken.clone(), Keep::default())
        .expect("there is room");
    let mut steps = Vec::new();
    while !run.is_over() {
        let now = run.simulation().clock().now();
        // Also right before, at and after the step that ends a second.
        let about = (now - Time::ZERO).as_nanos() % 1_000_000_000;
        if steps.len() % 29 == 0 || !(20_000_000..=980_000_000).contains(&about) {
            let so_far = [taken.taken(), run.log_rest()].concat();
            let mut log = open::<f64>(&so_far).expect("it is a log");
            assert!(log.was_cut_off());
            assert_eq!(log.ends(), now);
            let mut truth = None;
            for (report, fingerprint) in &steps {
                let entry = log.step().expect("it is as it was written");
                let entry = entry.expect("it is there");
                assert_eq!((&entry.report, entry.fingerprint), (report, *fingerprint));
                truth = entry.truth;
            }
            assert!(log.step().expect("there is no more").is_none());
            // Where the robots are now, at whichever step that is.
            let simulation = run.simulation();
            assert_eq!(log.frames(), simulation.frames());
            let robots = simulation.robots();
            let states = robots.map(|(id, _)| *simulation.robot(id).expect("it is there").state());
            assert_eq!(truth.is_some(), !steps.is_empty());
            assert!(truth.is_none_or(|truth| states.eq(truth)));
            if steps.len() % 290 == 0 {
                let found = log.rerun().expect("it has a scenario");
                assert_eq!((found.difference, found.until), (None, now));
            }
        }
        let report = run.step().expect("nothing goes wrong").clone();
        steps.push((report, run.simulation().fingerprint()));
    }
    assert!(steps.len() > 290);
    run.close_log().expect("there is room");
    assert!(run.log_rest().is_empty());
    // Whoever looked has changed nothing.
    assert_eq!(taken.taken(), of_a_run_alone(&scenario));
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

/// A disk that fails once, as the first steps of a log come, and is well again.
struct Hiccup(Shared, usize);

impl Write for Hiccup {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        if self.1 > 0 && self.0.taken().len() >= self.1 {
            self.1 = 0;
            return Err(std::io::Error::other("it was busy"));
        }
        self.0.write(bytes)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

#[test]
fn a_log_that_has_a_hole_is_given_up() {
    let scenario = a_crash::<f64>();
    let mut simulation = scenario.build().expect("it makes sense");
    let (taken, whole) = (Shared::default(), of_a_run_alone(&scenario));
    let disk = Hiccup(taken.clone(), parts(&whole).1[0].end);
    let recorder = Recorder::new(disk, Keep::default(), &simulation, Some(&scenario));
    let mut recorder = recorder.expect("it is well so far");
    let before = taken.taken();
    let mut failed = Vec::new();
    for _ in 0..8 {
        simulation.step().expect("nothing goes wrong");
        failed.extend(recorder.step(&simulation).err());
        recorder.note("battery", 0.5);
    }
    // The first second is written as the next one begins.
    assert_eq!(failed.len(), 4);
    assert!(failed.iter().all(|error| *error == failed[0]));
    assert_eq!(recorder.finish(None).err().as_ref(), failed.first());
    assert!(taken.taken() == before);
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
