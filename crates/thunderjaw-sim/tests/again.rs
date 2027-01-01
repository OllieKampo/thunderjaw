//! Logs that run again, and logs that are compared.

mod common;

use common::played::{HEAD, a_crash, a_log, millis, open, parts, play, random};
use common::{Shared, between, nimble, velocity};
use thunderjaw_core::{Action, Float, Reading, Rng, Time, Transform2, Transform3};
use thunderjaw_sim::{
    At, Comparison, DiffDrive, Difference, Error, Keep, Lidar2, Limits, Recorder, Run, Scenario,
    Simulation, What, World,
};

fn at(after: i64) -> Time {
    Time::ZERO + millis(after)
}

/// What parted and after how many milliseconds.
fn parted(comparison: &Comparison) -> Option<(What, i64)> {
    let Difference { time, what, .. } = comparison.difference?;
    Some((what, time.as_nanos() / 1_000_000))
}

#[test]
fn a_log_runs_again() {
    fn check<T: Float>() {
        let mut rng = Rng::new(31);
        for seed in 0..16 {
            let seconds = between(&mut rng, 1.1, 2.6);
            let scenario = match seed {
                seed if seed % 8 == 0 => a_crash(),
                _ => random::<T>(&mut rng, seconds),
            };
            let keep = Keep {
                readings: seed % 3 > 0,
                ..Keep::default()
            };
            let played = play(&scenario, keep, seed);
            let mut log = open::<T>(&played.log).expect("it is a log");
            // From wherever it stands, and as often as you like.
            for from in [0, 1300] {
                log.seek(at(from)).expect("it is as it was written");
                let again = log.rerun().expect("it has all that it needs");
                assert_eq!(parted(&again), None);
                assert!(again.is_same() && again.left_out.is_empty());
                assert_eq!(again.until, log.ends());
            }
            // Played in the same way by the same program, it is the same run.
            let other = Keep::default();
            let mut other = open::<T>(&play(&scenario, other, seed).log).expect("it is a log");
            let compared = log.compare(&mut other).expect("both are as written");
            assert!(compared.is_same(), "{compared}");
            assert_eq!(compared.until, log.ends());
            assert!(log.step().expect("it ends well").is_none());
        }
    }
    check::<f32>();
    check::<f64>();
}

/// The checksum of a log, once more, with the number that comes first.
fn sum(first: u64, bytes: &[u8]) -> [u8; 8] {
    let (words, rest) = bytes.as_chunks::<8>();
    let mut last = [0; 8];
    last[..rest.len()].copy_from_slice(rest);
    let words = words
        .iter()
        .chain([&last])
        .map(|word| u64::from_le_bytes(*word));
    let mut sum = 0x9e37_79b9_7f4a_7c15_u64;
    for number in [first, bytes.len() as u64].into_iter().chain(words) {
        sum = (sum.rotate_left(23) ^ number).wrapping_mul(0x9e37_79b9_7f4a_7c15);
    }
    sum.to_le_bytes()
}

/// Puts other bytes in the place of these, where they come first after some
/// place, and makes the checksum right again.
fn edited(log: &[u8], after: usize, from: &[u8], to: &[u8]) -> Vec<u8> {
    assert_eq!(from.len(), to.len());
    let mut log = log.to_vec();
    let place = log[after..]
        .windows(from.len())
        .position(|bytes| bytes == from);
    let place = after + place.expect("it is in there");
    log[place..place + to.len()].copy_from_slice(to);
    mend(&mut log, place);
    log
}

/// Makes the checksum right of what has this place in it.
fn mend(log: &mut [u8], place: usize) {
    let (header, blocks, _) = parts(log);
    match blocks.iter().find(|block| block.contains(&place)) {
        Some(block) => {
            let (head, block) = log[block.clone()].split_at_mut(HEAD);
            // The time as the block begins.
            let began = head[4..12].try_into().expect("it has eight");
            head[12..20].copy_from_slice(&sum(u64::from_le_bytes(began), block));
            let own = sum(0, &head[..20]);
            head[20..].copy_from_slice(&own);
        }
        None => {
            let sum = sum(0, &log[header]);
            log[13..21].copy_from_slice(&sum);
        }
    }
}

#[test]
fn a_number_that_is_changed_in_the_scenario_is_found() {
    fn check<T: Float>(readings: bool) {
        let keep = Keep {
            readings,
            ..Keep::default()
        };
        let log = play(&a_crash::<T>(), keep, 1).log;
        let from = log.windows(10).position(|bytes| bytes == b"[scenario]");
        let from = from.expect("it has a scenario");
        for (one, other, what, time) in [
            ("step = 0.25", "step = 0.24", What::Step, 0),
            ("radius = 0.5", "radius = 0.6", What::World, 0),
            ("x = 1.1", "x = 1.2", What::World, 0),
            ("x = 0.125", "x = 0.126", What::Robots, 0),
            ("z = 0.25", "z = 0.26", What::Sensors, 0),
            ("seed = 4", "seed = 5", What::Readings, 250),
            (
                "acceleration = 2.0",
                "acceleration = 1.0",
                What::Motion,
                250,
            ),
            // The first reading that was lost.
            ("loss = 0.5", "loss = 0.0", What::Readings, 500),
            ("hz = 4.0", "hz = 2.0", What::Readings, 250),
            (
                "range_noise = 0.01",
                "range_noise = 0.02",
                What::Readings,
                250,
            ),
            ("forward = 0.5", "forward = 0.6", What::Orders, 250),
            // That it was given earlier could be by hand. Here it is missing.
            ("time = 0.0", "time = 0.3", What::Orders, 750),
            ("at_most = 1.0", "at_most = 2.0", What::Verdict, 2500),
            ("duration = 2.5", "duration = 1.5", What::Length, 1750),
            ("duration = 2.5", "duration = 3.5", What::Length, 2750),
        ] {
            let log = edited(&log, from, one.as_bytes(), other.as_bytes());
            let mut log = open::<T>(&log).expect("it is a log");
            let again = log.rerun().expect("it has all that it needs");
            assert_eq!(parted(&again), Some((what, time)), "{other}");
            assert!(!again.is_same());
            // The step before it is the last one that is the same.
            let until = Ord::max(time - 250, 0);
            let until = if what == What::Verdict { time } else { until };
            assert_eq!(again.until, at(until), "{other}");
        }
    }
    check::<f32>(true);
    check::<f64>(true);
    check::<f64>(false);
}

#[test]
fn a_number_that_is_changed_in_a_step_is_found() {
    let played = play(&a_crash::<f64>(), Keep::default(), 1);
    let (_, blocks, _) = parts(&played.log);
    let change = |number: f64| {
        // By its last bit.
        let other = f64::from_bits(number.to_bits() ^ 1);
        let (one, other) = (number.to_le_bytes(), other.to_le_bytes());
        edited(&played.log, blocks[1].start, &one, &other)
    };
    let steps = || played.steps.iter().map(|step| &step.report);
    let time = |time: Time| time.as_nanos() / 1_000_000;

    let by_hand = steps().skip(1).find(|report| !report.orders.is_empty());
    let by_hand = by_hand.expect("there is an order by hand");
    let Action::Velocity(order) = by_hand.orders[0].1 else {
        panic!("it is a velocity");
    };
    let reading = steps().nth(6).expect("it is there");
    let Reading::Scan(scan) = &reading.readings.last().expect("one came").1.value else {
        panic!("it is a scan");
    };
    let range = scan.ranges.iter().find(|range| **range < 12.0);
    let crash = steps().find(|report| !report.collisions.is_empty());
    let crash = crash.expect("it drives into the ball");
    for (number, what, when, compared) in [
        (order.turn, What::Motion, by_hand.time, What::Orders),
        (
            *range.expect("one hits"),
            What::Readings,
            reading.time,
            What::Readings,
        ),
        (
            crash.collisions[0].touch.point.x,
            What::Collisions,
            crash.time,
            What::Collisions,
        ),
    ] {
        let mut log = open::<f64>(&change(number)).expect("it is a log");
        let again = log.rerun().expect("it has all that it needs");
        assert_eq!(parted(&again), Some((what, time(when))));
        let mut other = open::<f64>(&played.log).expect("it is a log");
        let difference = log.compare(&mut other).expect("both can be read");
        assert_eq!(parted(&difference), Some((compared, time(when))));
    }
}

/// Somebody can write a log that holds anything and has the right checksums.
/// It is read, run again and compared, or refused, and never a panic.
fn anything_is_read_or_refused(seed: u64, count: usize) {
    let log = a_log();
    let (_, blocks, index) = parts(&log);
    let mut rng = Rng::new(seed);
    let (mut refused, mut apart, mut same) = (0, 0, 0);
    for _ in 0..count {
        let mut other = log.clone();
        for _ in 0..=rng.below(3) {
            // As often in the steps as in the world and the verdict.
            let block = blocks[rng.below(blocks.len() as u64) as usize].clone();
            let place = block.start + 20 + rng.below(block.len() as u64 - 20) as usize;
            // In the time as it begins, or in the block itself.
            let place = if place < block.start + HEAD {
                place - 16
            } else {
                place
            };
            let some = rng.below(256) as u8;
            let byte = [0, 1, 0x7f, 0x80, 0xff, some, log[place] ^ 1];
            other[place] = byte[rng.below(7) as usize];
            mend(&mut other, place);
        }
        assert_eq!(parts(&other).2, index);
        let answer = open::<f64>(&other).and_then(|mut other| {
            let mut whole = open::<f64>(&log)?;
            other.seek(Time::from_nanos(1_234_567_890))?;
            while other.step()?.is_some() {}
            Ok((other.rerun()?, other.compare(&mut whole)?))
        });
        match answer {
            Err(error) => refused += usize::from(!error.to_string().is_empty()),
            Ok((again, compared)) if again.is_same() && compared.is_same() => same += 1,
            Ok((again, compared)) => {
                apart += usize::from(!again.to_string().is_empty());
                assert!(!compared.to_string().is_empty());
            }
        }
    }
    // Where the robots truly are is only there to be drawn.
    let all = format!("{refused} refused, {apart} apart, {same} the same");
    assert!(
        Ord::min(Ord::min(refused, apart), same) > count / 20,
        "{all}"
    );
}

#[test]
fn a_log_that_somebody_made_up_is_read_or_refused() {
    anything_is_read_or_refused(6, 400);
}

#[test]
#[ignore = "takes long without --release"]
fn many_logs_that_somebody_made_up_are_read_or_refused() {
    anything_is_read_or_refused(7, 200_000);
}

/// The log of a run with somebody at the controls, who is asked before each
/// step and knows how many there were.
fn led(scenario: &Scenario<f64>, mut lead: impl FnMut(&mut Run<f64>, usize)) -> Vec<u8> {
    let taken = Shared::default();
    let mut run = Run::new(scenario.clone()).expect("it makes sense");
    run.record(taken.clone(), Keep::default())
        .expect("there is room");
    for count in 0.. {
        lead(&mut run, count);
        if run.is_over() {
            break;
        }
        run.step().expect("nothing goes wrong");
    }
    drop(run);
    taken.taken()
}

/// Compares two logs both ways, for that makes no difference.
fn compare(one: &[u8], other: &[u8]) -> Comparison {
    let [mut one, mut other] = [one, other].map(|log| open::<f64>(log).expect("it is a log"));
    let compared = one.compare(&mut other).expect("both can be read");
    let back = other.compare(&mut one).expect("both can be read");
    assert_eq!(compared, back);
    compared
}

#[test]
fn two_runs_are_told_apart() {
    let scenario = a_crash::<f64>();
    let changed = |change: fn(&mut Scenario<f64>)| {
        let mut other = scenario.clone();
        change(&mut other);
        led(&other, |_, _| {})
    };
    let first = led(&scenario, |_, _| {});
    assert!(compare(&first, &first).is_same());
    for (other, what, time) in [
        (changed(|other| other.step = millis(125)), What::Step, 0),
        (changed(|other| other.world.solids.clear()), What::World, 0),
        (
            changed(|other| other.world.solids[0].at.y = 1e-12),
            What::World,
            0,
        ),
        (
            changed(|other| {
                let robot = other.robots[0].clone();
                let start = At {
                    y: 5.0,
                    ..robot.start
                };
                other.add_robot("another", robot.model, start);
            }),
            What::Robots,
            0,
        ),
        (
            changed(|other| other.robots[0].start.yaw = 1e-12),
            What::Robots,
            0,
        ),
        (
            changed(|other| drop(other.robots[0].sensors.pop())),
            What::Sensors,
            0,
        ),
        (
            changed(|other| other.robots[0].sensors.swap(0, 1)),
            What::Sensors,
            0,
        ),
        (
            changed(|other| other.robots[0].sensors[1].at.yaw = 1e-12),
            What::Sensors,
            0,
        ),
        (changed(|other| other.seed += 1), What::Readings, 250),
        (
            changed(|other| other.script[0].time = millis(1)),
            What::Orders,
            250,
        ),
        (
            changed(|other| other.duration = millis(3000)),
            What::Length,
            2750,
        ),
        (
            changed(|other| other.pass[0].at_most = Some(2.0)),
            What::Verdict,
            2500,
        ),
        (changed(|other| drop(other.pass.pop())), What::Verdict, 2500),
        (
            changed(|other| {
                let diff_drive = DiffDrive {
                    limits: Limits {
                        speed: 0.4,
                        ..Default::default()
                    },
                    ..Default::default()
                };
                other.robots[0].model = diff_drive.into();
            }),
            What::Motion,
            250,
        ),
        (
            led(&scenario, |run, count| {
                let robot = run.simulation().find_robot("Zoë").expect("it is there");
                if count == 5 {
                    run.send(robot, velocity(0.5, 0.0, 0.0)).expect("it can");
                }
            }),
            What::Orders,
            1500,
        ),
        (
            led(&scenario, |run, count| run.switch_faults(count != 3)),
            What::Faults,
            1000,
        ),
        (
            led(&scenario, |run, _| run.note("battery", 1.0)),
            What::Notes,
            0,
        ),
        (
            led(&scenario, |run, count| {
                if count == 2 {
                    run.note("battery", 1.0);
                }
            }),
            What::Notes,
            500,
        ),
    ] {
        let compared = compare(&first, &other);
        assert_eq!(parted(&compared), Some((what, time)));
        assert!(!compared.is_same() && !compared.was_cut_off);
    }
}

#[test]
fn what_is_not_a_number_is_the_same_in_both() {
    let log = || {
        led(&a_crash(), |run, count| {
            let value = if count == 3 { f64::NAN } else { 0.5 };
            run.note("off", value);
        })
    };
    assert!(compare(&log(), &log()).is_same());
    let mut log = open::<f64>(&log()).expect("it is a log");
    let verdict = log.verdict().expect("it was over").results[1].clone();
    assert!(verdict.decided_by.expect("it was measured").value.is_nan());
    assert!(log.rerun().expect("it has all that it needs").is_same());
    let other = led(&a_crash(), |run, _| run.note("off", 0.5));
    let mut other = open::<f64>(&other).expect("it is a log");
    let compared = log.compare(&mut other).expect("both can be read");
    assert_eq!(parted(&compared), Some((What::Notes, 750)));
}

#[test]
fn a_log_that_was_cut_off_is_never_the_same_run() {
    let scenario = a_crash::<f64>();
    let whole = led(&scenario, |_, _| {});
    let (_, blocks, _) = parts(&whole);
    let ends = [(0, 0), (1, 1000), (2, 2000), (3, 2500), (4, 2500)];
    for (block, until) in ends {
        let cut = &whole[..blocks[block].end];
        let compared = compare(cut, &whole);
        assert_eq!(parted(&compared), None);
        assert!(!compared.is_same() && compared.was_cut_off);
        assert_eq!(compared.until, at(until));
        assert!(!compare(cut, cut).is_same());
        let again = open::<f64>(cut).expect("it has the world").rerun();
        assert_eq!(again, Ok(compared));
    }
    // What is there counts all the same.
    let cut = &whole[..blocks[2].end];
    let other = led(
        &Scenario {
            seed: 5,
            ..scenario.clone()
        },
        |_, _| {},
    );
    let compared = compare(cut, &other);
    assert_eq!(parted(&compared), Some((What::Readings, 250)));
    // A run that ended before the cut is shorter, whatever came after it.
    let duration = millis(1500);
    let shorter = led(
        &Scenario {
            duration,
            ..scenario
        },
        |_, _| {},
    );
    assert_eq!(parted(&compare(cut, &shorter)), Some((What::Length, 1750)));
}

#[test]
fn a_run_that_was_stopped_runs_again_as_far_as_it_went() {
    let taken = Shared::default();
    let mut run = Run::new(a_crash::<f64>()).expect("it makes sense");
    run.record(taken.clone(), Keep::default())
        .expect("there is room");
    for _ in 0..7 {
        run.step().expect("nothing goes wrong");
    }
    drop(run);
    let stopped = taken.taken();
    let again = open::<f64>(&stopped).expect("it is a log").rerun();
    let again = again.expect("it has all that it needs");
    assert!(again.is_same());
    assert_eq!(again.until, at(1750));
    let whole = led(&a_crash(), |_, _| {});
    assert_eq!(
        parted(&compare(&stopped, &whole)),
        Some((What::Length, 2000))
    );
}

/// One that is stepped by hand need not follow the script, nor end when a run
/// does.
#[test]
fn a_log_that_was_written_by_hand_runs_again_as_it_was() {
    let scenario = a_crash::<f64>();
    let mut simulation = scenario.build().expect("it makes sense");
    let (to, keep) = (Vec::new(), Keep::default());
    let recorder = Recorder::new(to, keep, &simulation, Some(&scenario));
    let mut recorder = recorder.expect("it has room");
    for _ in 0..14 {
        simulation.step().expect("nothing goes wrong");
        recorder.step(&simulation).expect("it has room");
    }
    let log = recorder.finish(None).expect("it has room");
    let again = open::<f64>(&log).expect("it is a log").rerun();
    let again = again.expect("it has all that it needs");
    assert!(again.is_same(), "{again}");
    assert_eq!(again.until, at(3500));
}

#[test]
fn another_band_is_another_world() {
    let write = |high| {
        let mut world = World::new();
        world.set_band(0.1, high).expect("it goes up");
        let simulation = Simulation::<f64>::new(world, millis(10), 1).expect("it goes on");
        let log = Recorder::new(Vec::new(), Keep::default(), &simulation, None);
        log.and_then(|log| log.finish(None)).expect("it has room")
    };
    assert!(compare(&write(0.5), &write(0.5)).is_same());
    let compared = compare(&write(0.5), &write(0.6));
    assert_eq!(parted(&compared), Some((What::World, 0)));
}

/// What a program put in beside the scenario.
#[test]
fn what_no_scenario_has_is_left_out_or_refused() {
    let scenario = a_crash::<f64>();
    let record = |readings, seed| {
        let scenario = Scenario {
            seed,
            ..scenario.clone()
        };
        let mut simulation = scenario.build().expect("it makes sense");
        let robot = simulation.find_robot("Zoë").expect("it is there");
        let (place, lidar) = (Transform3::identity(), Lidar2::default());
        simulation
            .mount(robot, "ears", place, 4.0, lidar)
            .expect("it is new");
        let taken = Shared::default();
        let mut run = Run::with_simulation(scenario, simulation).expect("it makes sense");
        let keep = Keep {
            readings,
            ..Keep::default()
        };
        run.record(taken.clone(), keep).expect("there is room");
        run.finish().expect("nothing goes wrong");
        drop(run);
        taken.taken()
    };
    let rerun = |log: &[u8]| {
        let mut log = open::<f64>(log).expect("it is a log");
        log.rerun().expect("it has all that it needs")
    };
    let log = record(true, 4);
    let again = rerun(&log);
    assert!(again.is_same());
    assert_eq!(again.left_out, ["Zoë/ears"]);
    // The others still count. Their noise goes by the seed.
    let from = log.windows(10).position(|bytes| bytes == b"[scenario]");
    let from = from.expect("it has a scenario");
    let other = edited(&log, from, b"seed = 4", b"seed = 5");
    assert_eq!(parted(&rerun(&other)), Some((What::Readings, 250)));
    // Of readings that were not kept there is one number for all.
    let again = rerun(&record(false, 4));
    assert!(again.is_same());
    assert_eq!(again.left_out, ["Zoë/wheels", "Zoë/lidar", "Zoë/ears"]);
    // Two logs with it have it both, and nothing is left out.
    let compared = compare(&log, &record(false, 4));
    assert!(compared.is_same() && compared.left_out.is_empty());

    let mut simulation = scenario.build().expect("it makes sense");
    let robot = nimble(Transform2::new(0.0, -3.0, 0.0));
    simulation.add_robot("mine", robot).expect("it is free");
    let run = |scenario: Option<&Scenario<f64>>| {
        let log = Recorder::new(Vec::new(), Keep::default(), &simulation, scenario);
        let log = log.and_then(|log| log.finish(None)).expect("it has room");
        let again = open::<f64>(&log).expect("it is a log").rerun();
        again.expect_err("it cannot run").to_string()
    };
    assert_eq!(
        run(Some(&scenario)),
        "the log's scenario: there is no robot `mine`, only `Zoë`"
    );
    assert_eq!(
        run(None),
        "the log has no scenario, so there is nothing to run again"
    );
}

#[test]
fn a_damaged_log_is_told_with_which_one_it_is() {
    let whole = a_log();
    let (_, blocks, _) = parts(&whole);
    let mut other = whole.clone();
    other[blocks[2].start + 40] ^= 1;
    let [mut whole, mut other] = [whole, other].map(|log| open::<f64>(&log).expect("it is a log"));
    let part = "the part that begins at 1 s".to_owned();
    let damaged = Error::Damaged { part };
    assert_eq!(other.compare(&mut whole), Err(damaged.clone()));
    assert_eq!(other.rerun(), Err(damaged));
    let told = whole.compare(&mut other).expect_err("it is damaged");
    assert_eq!(
        told.to_string(),
        "the other log: the log was damaged in the part that begins at 1 s"
    );
}

#[test]
fn a_comparison_is_printed_for_a_person() {
    let whole = led(&a_crash(), |_, _| {});
    let same = compare(&whole, &whole);
    assert_eq!(
        same.to_string(),
        "the runs are the same, up to their end at 2.5 s"
    );
    let cut = compare(&whole, &whole[..parts(&whole).1[2].end]);
    let told = "the runs are the same up to 2 s, where a log was cut off";
    assert_eq!(cut.to_string(), told);
    let seed = led(
        &Scenario {
            seed: 5,
            ..a_crash()
        },
        |_, _| {},
    );
    let mut other = compare(&whole, &seed);
    assert_eq!(
        other.to_string(),
        "the runs part at 0.25 s: the sensors read something else"
    );
    other.left_out = vec!["rover/ears".to_owned(), "rover/nose".to_owned()];
    assert!(
        other
            .to_string()
            .ends_with("; not compared: `rover/ears`, `rover/nose`")
    );
}
