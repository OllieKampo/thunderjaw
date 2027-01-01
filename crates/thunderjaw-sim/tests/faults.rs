//! Readings that come late or never: how late, in which order and how many,
//! and that nothing else about a run changes.

mod common;

use common::{alone, nimble, velocity};
use std::ops::Range;
use thunderjaw_core::{
    Duration, Float, Measurement, PositionFix, Rng, RobotId, Solid, Time, Transform2, Transform3,
};
use thunderjaw_sim::{
    Error, Faults, Gps, Lidar2, Result, Scene, Sensor, SensorId, Simulation, WheelOdometry, World,
};

const SEED: u64 = 11;

fn faults<T: Float>(delay: i64, jitter: i64, loss: f64) -> Faults<T> {
    Faults {
        delay: Duration::from_millis(delay),
        jitter: Duration::from_millis(jitter),
        loss: T::lit(loss),
    }
}

/// A robot that stands in an empty world.
fn resting<T: Float>() -> (Simulation<T>, RobotId) {
    let robot = nimble(Transform2::identity());
    alone(World::new(), Duration::from_millis(1), SEED, robot)
}

/// A robot that drives a circle by a wall.
fn circling<T: Float>() -> (Simulation<T>, RobotId) {
    let mut world = World::new();
    let wall = Solid::block([0.2, 8.0, 1.0], 4.0, 0.0, 0.0);
    world.add(wall).expect("it makes sense");
    let step = Duration::from_millis(2);
    let (mut simulation, rover) = alone(world, step, SEED, nimble(Transform2::identity()));
    (simulation.send(rover, velocity(1.0, 0.0, 0.5))).expect("it can");
    (simulation, rover)
}

fn mount<T: Float, S: Sensor<T> + 'static>(
    simulation: &mut Simulation<T>,
    robot: RobotId,
    name: &str,
    hz: f64,
    sensor: S,
) -> SensorId<S::Output> {
    let sensor = simulation.mount(robot, name, Transform3::identity(), hz, sensor);
    sensor.expect("it can be mounted")
}

/// A robot at rest with a GPS, which has these faults, and steps of 1 ms.
fn with_gps<T: Float>(hz: f64, faults: Faults<T>) -> (Simulation<T>, SensorId<PositionFix<T>>) {
    let (mut simulation, rover) = resting();
    let gps = mount(&mut simulation, rover, "gps", hz, Gps::default());
    simulation.set_faults(gps, faults).expect("they make sense");
    (simulation, gps)
}

/// A reading as it came: when that was and when it was taken, in
/// milliseconds.
type Came = (i64, i64);

fn millis(time: Time) -> i64 {
    let nanos = time.as_nanos();
    assert_eq!(nanos % 1_000_000, 0);
    nanos / 1_000_000
}

fn listen<T: Float, M: Measurement<T>>(
    simulation: &mut Simulation<T>,
    sensor: SensorId<M>,
    steps: usize,
) -> Vec<Came> {
    let mut heard = Vec::new();
    for _ in 0..steps {
        let report = simulation.step().expect("nothing is wrong");
        let readings = report.readings_of(sensor);
        heard.extend(readings.map(|reading| (millis(report.time), millis(reading.time))));
    }
    heard
}

/// How many of so many should be one of something that has this chance, give
/// or take four standard deviations.
fn about(chance: f64, of: usize) -> Range<f64> {
    let (mean, spread) = (
        chance * of as f64,
        (of as f64 * chance * (1.0 - chance)).sqrt(),
    );
    mean - 4.0 * spread..mean + 4.0 * spread
}

#[test]
fn with_a_delay_alone_every_reading_is_that_late() {
    fn check<T: Float>() {
        // What does not fit the steps comes with the next one.
        for (delay, late) in [
            (0, 0),
            (1, 1),
            (300_000, 1),
            (1_000_000, 1),
            (1_000_001, 2),
            (30_000_000, 30),
            (250_000_000, 250),
        ] {
            let delay = Duration::from_nanos(delay);
            let faults = Faults {
                delay,
                ..Faults::default()
            };
            let (mut simulation, gps) = with_gps::<T>(50.0, faults);
            let heard = listen(&mut simulation, gps, 1000);
            let wanted = (1..).map(|i| (20 * i + late, 20 * i));
            let wanted: Vec<Came> = wanted.take_while(|(came, _)| *came <= 1000).collect();
            assert_eq!(heard, wanted, "{delay:?}");
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn jitter_is_spread_evenly_from_nothing_to_all_of_it() {
    fn check<T: Float>() {
        // As long as the time between two readings, so none waits for
        // another.
        let (mut simulation, gps) = with_gps::<T>(100.0, faults(30, 10, 0.0));
        let heard = listen(&mut simulation, gps, 200_040);
        let late: Vec<i64> = heard.iter().map(|(came, taken)| came - taken).collect();
        assert!((20_000..=20_004).contains(&heard.len()));
        assert!(late.iter().all(|late| (31..=40).contains(late)));

        for fifth in 0..5 {
            let within = 31 + 2 * fifth..33 + 2 * fifth;
            let count = late.iter().filter(|&late| within.contains(late)).count();
            let wanted = about(0.2, late.len());
            assert!(wanted.contains(&(count as f64)), "{count} in {within:?}");
        }
        let count = late.len() as f64;
        let mean = late.iter().sum::<i64>() as f64 / count;
        // Each of ten steps is as likely. Their squares around the mean are
        // (10 * 10 - 1) / 12 on average.
        assert!(
            (mean - 35.5).abs() < 4.0 * (99.0 / 12.0 / count).sqrt(),
            "{mean}"
        );
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn readings_never_overtake_each_other() {
    fn check<T: Float>() {
        // Ten times as long as the time between two readings.
        let (mut simulation, gps) = with_gps::<T>(100.0, faults(30, 100, 0.0));
        let heard = listen(&mut simulation, gps, 50_000);
        // Every one comes, and in the order in which it was taken.
        let taken = heard.iter().map(|(_, taken)| *taken);
        let wanted = (1..).map(|i| 10 * i).take(heard.len());
        assert!(taken.eq(wanted));
        assert!((4987..=4997).contains(&heard.len()));
        let late = |came: &Came| came.0 - came.1;
        assert!(
            heard
                .iter()
                .map(late)
                .all(|late| (31..=130).contains(&late))
        );
        // It does happen that several wait for one and come with it.
        let together = heard.windows(2).filter(|two| two[0].0 == two[1].0);
        assert!(together.count() > 1000);
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_set_share_goes_missing_and_each_by_itself() {
    fn check<T: Float>() {
        for loss in [0.0, 0.05, 0.3, 0.98, 1.0] {
            let (mut simulation, gps) = with_gps::<T>(1000.0, faults(0, 0, loss));
            let heard = listen(&mut simulation, gps, 20_000);
            let lost = 20_000 - heard.len();
            if loss == 0.0 || loss == 1.0 {
                assert_eq!(lost, if loss == 0.0 { 0 } else { 20_000 });
                continue;
            }
            assert!(
                about(loss, 20_000).contains(&(lost as f64)),
                "{lost} at {loss}"
            );
            // What is not lost is on time.
            assert!(heard.iter().all(|(came, taken)| came == taken));
            // After one that came, the next is as likely to come as ever.
            let in_a_row = heard.windows(2).filter(|two| two[0].0 + 1 == two[1].0);
            let (in_a_row, wanted) = (in_a_row.count() as f64, about(1.0 - loss, heard.len()));
            assert!(wanted.contains(&in_a_row), "{in_a_row} at {loss}");
        }
    }
    check::<f32>();
    check::<f64>();
}

/// When each reading comes, by a model of its own: the draws from the stream
/// of this name, and a look at all the readings before for each one.
fn modelled(
    name: &str,
    every: i64,
    until: i64,
    (delay, jitter, loss): (i64, i64, f64),
) -> Vec<Came> {
    let mut draws = Rng::new(SEED).named(name).named("faults");
    let sent: Vec<(f64, i64)> = (1..=until / every)
        .filter_map(|i| {
            let later = draws.uniform::<f64>() * jitter as f64;
            let is_lost = draws.uniform::<f64>() < loss;
            (!is_lost).then_some(((i * every + delay) as f64 + later, i * every))
        })
        .collect();
    let came = sent.iter().enumerate().map(|(i, (_, taken))| {
        let before = sent[..=i].iter().map(|(arrival, _)| arrival.ceil() as i64);
        (before.max().expect("it is among them itself"), *taken)
    });
    came.filter(|(came, _)| *came <= until).collect()
}

#[test]
fn the_draws_come_from_a_stream_named_after_the_sensor() {
    fn check<T: Float>() {
        // A half and a quarter are the same number in both types.
        for (delay, jitter, loss) in [(25, 60, 0.25), (0, 300, 0.5), (40, 0, 0.5), (7, 9, 0.0)] {
            let (mut simulation, gps) = with_gps::<T>(50.0, faults(delay, jitter, loss));
            let heard = listen(&mut simulation, gps, 10_000);
            let wanted = modelled("rover/gps", 20, 10_000, (delay, jitter, loss));
            assert!(heard.len() > 200);
            assert_eq!(heard, wanted);
        }
    }
    check::<f32>();
    check::<f64>();
}

/// One reading in a report: the time of that, the sensor, the reading's own
/// time, and all of it as a text. That tells any two numbers apart, and holds
/// two that are not a number to be the same.
type Line = (Time, u16, Time, String);

fn lines<T: Float>(simulation: &mut Simulation<T>, steps: usize) -> Vec<Line> {
    let mut lines = Vec::new();
    for _ in 0..steps {
        let report = simulation.step().expect("nothing is wrong");
        let readings = report.readings.iter().map(|(sensor, reading)| {
            let text = format!("{reading:?}");
            (report.time, *sensor, reading.time, text)
        });
        lines.extend(readings);
    }
    lines
}

/// Counts its readings, draws a number for each, and now and then has none.
struct Counter;

impl<T: Float> Sensor<T> for Counter {
    type Output = Vec<T>;
    type State = u32;

    fn sense(&self, count: &mut u32, _: &Scene<'_, T>, rng: &mut Rng) -> Result<Option<Vec<T>>> {
        *count += 1;
        let numbers = vec![T::lit(f64::from(*count)), rng.uniform()];
        Ok((*count % 5 != 0).then_some(numbers))
    }
}

fn beside<T: Float, S: Sensor<T> + 'static>(
    simulation: &mut Simulation<T>,
    robot: RobotId,
    name: &str,
    hz: f64,
    sensor: S,
    faults: Option<Faults<T>>,
) {
    let sensor = mount(simulation, robot, name, hz, sensor);
    if let Some(faults) = faults {
        (simulation.set_faults(sensor, faults)).expect("they make sense");
    }
}

/// Two seconds of a robot with four sensors, of which each has the faults at
/// its place, and how the robot stood at the end.
fn four<T: Float>(faults: [Option<Faults<T>>; 4], is_on: bool) -> (Vec<Line>, u64) {
    let (mut simulation, rover) = circling::<T>();
    let [gps, wheels, lidar, counter] = faults;
    let lidar_2 = Lidar2 {
        beams: 9,
        ..Lidar2::default()
    };
    beside(&mut simulation, rover, "gps", 20.0, Gps::default(), gps);
    let odometry = WheelOdometry::default();
    beside(&mut simulation, rover, "wheels", 50.0, odometry, wheels);
    beside(&mut simulation, rover, "lidar", 10.0, lidar_2, lidar);
    beside(&mut simulation, rover, "counter", 100.0, Counter, counter);
    if !is_on {
        simulation.switch_faults(false);
    }
    let lines = lines(&mut simulation, 1000);
    (lines, simulation.fingerprint())
}

/// All of them, for a sensor whose readings are 10 to 100 ms apart.
fn bad<T: Float>() -> Faults<T> {
    faults(30, 120, 0.2)
}

#[test]
fn switched_off_a_run_is_the_same_as_one_without_faults() {
    fn check<T: Float>() {
        let without = four::<T>([None; 4], true);
        assert_eq!(without.0.len(), 40 + 100 + 20 + 160);
        assert!(without.0.iter().all(|line| line.0 == line.2));
        assert!(without == four([Some(bad::<T>()); 4], false));
        // Nor does it matter that there is a switch, or faults of zero.
        assert!(without == four::<T>([None; 4], false));
        assert!(without == four([Some(Faults::<T>::default()); 4], true));
        assert!(without.0 != four([Some(bad::<T>()); 4], true).0);
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn faults_change_when_a_reading_comes_and_never_what_it_says() {
    fn check<T: Float>() {
        let (without, robot) = four::<T>([None; 4], true);
        let (with, same_robot) = four::<T>([Some(bad()); 4], true);
        assert_eq!(robot, same_robot);
        let said = |line: &Line| (line.1, line.3.clone());
        let mut all: Vec<_> = without.iter().map(said).collect();
        let mut some: Vec<_> = with.iter().map(said).collect();
        all.sort();
        some.sort();
        assert!(some.iter().all(|line| all.binary_search(line).is_ok()));
        let share = some.len() as f64 / all.len() as f64;
        assert!((0.6..0.85).contains(&share), "{share}");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_faults_of_one_sensor_change_nothing_of_another() {
    fn check<T: Float>() {
        let of = |lines: &[Line], sensor| {
            let lines = lines.iter().filter(move |line| line.1 == sensor);
            lines.cloned().collect::<Vec<_>>()
        };
        let all_bad = four::<T>([Some(bad()); 4], true).0;
        let none_bad = four::<T>([None; 4], true).0;
        for one in 0..4 {
            let mut faults = [None; 4];
            faults[usize::from(one)] = Some(bad());
            let one_bad = four::<T>(faults, true).0;
            for sensor in 0..4 {
                let wanted = if sensor == one { &all_bad } else { &none_bad };
                assert!(of(&one_bad, sensor) == of(wanted, sensor));
            }
        }
        // No two have the same luck either.
        let luck = |sensor| {
            let lines = of(&all_bad, sensor);
            let late = lines.iter().map(|line| (line.0 - line.2).as_nanos());
            late.take(10).collect::<Vec<_>>()
        };
        for (one, other) in [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)] {
            assert_ne!(luck(one), luck(other));
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn which_readings_are_lost_does_not_depend_on_how_late_they_are() {
    fn check<T: Float>() {
        let taken = |delay, jitter| {
            let (mut simulation, gps) = with_gps::<T>(50.0, faults(delay, jitter, 0.4));
            let heard = listen(&mut simulation, gps, 5000);
            let taken: Vec<i64> = heard.iter().map(|(_, taken)| *taken).collect();
            assert!(taken.len() > 100);
            taken
        };
        let wanted = taken(0, 0);
        for (delay, jitter) in [(50, 0), (0, 50), (70, 300)] {
            let found = taken(delay, jitter);
            // The last ones are still on their way.
            assert!(wanted.len() - found.len() < 20);
            assert_eq!(found, wanted[..found.len()]);
        }

        // Nor on what was set before, or whether it was switched on.
        for (delay, jitter, loss, is_on) in [
            (0, 0, 0.0, true),
            (5, 0, 0.0, true),
            (0, 5, 0.0, true),
            (0, 0, 0.4, false),
            (5, 5, 0.9, false),
        ] {
            let (mut simulation, gps) = with_gps::<T>(50.0, faults(delay, jitter, loss));
            simulation.switch_faults(is_on);
            listen(&mut simulation, gps, 1010);
            let then = simulation.set_faults(gps, faults(0, 0, 0.4));
            then.expect("they make sense");
            simulation.switch_faults(true);
            let heard = listen(&mut simulation, gps, 3990);
            let found: Vec<i64> = heard.iter().map(|(_, taken)| *taken).collect();
            let later = wanted.iter().copied().filter(|taken| *taken > 1010);
            assert_eq!(
                found,
                later.collect::<Vec<_>>(),
                "{delay}, {jitter}, {loss}"
            );
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_report_lists_what_came_by_sensor_and_then_from_old_to_new() {
    fn check<T: Float>() {
        let lines = four::<T>([Some(bad()), None, Some(bad()), Some(bad())], true).0;
        let order = |line: &Line| (line.0, line.1, line.2);
        assert!(lines.iter().map(order).is_sorted_by(|one, next| one < next));
        // Of one sensor several came at once, and of several too.
        let (mut of_one, mut of_two) = (0, 0);
        for two in lines.windows(2).filter(|two| two[0].0 == two[1].0) {
            match two[0].1 == two[1].1 {
                true => of_one += 1,
                false => of_two += 1,
            }
        }
        assert!(of_one > 10 && of_two > 10, "{of_one} and {of_two}");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_change_during_a_run_counts_from_the_next_reading_on() {
    /// What is done after 100 ms to a sensor that reads every 10 ms and is
    /// 45 ms late.
    enum Change<T: Float> {
        Set(Faults<T>),
        Switch,
    }

    fn check<T: Float>() {
        let run = |change, steps| {
            let (mut simulation, gps) = with_gps::<T>(100.0, faults(45, 0, 0.0));
            let mut heard = listen(&mut simulation, gps, 100);
            match change {
                Change::Set(faults) => simulation.set_faults(gps, faults).expect("it makes sense"),
                Change::Switch => simulation.switch_faults(false),
            }
            heard.extend(listen(&mut simulation, gps, steps));
            (heard, simulation, gps)
        };
        // Those on their way, which were taken before the change.
        let before: Vec<Came> = (1..=10).map(|i| (10 * i + 45, 10 * i)).collect();
        let then = |came: &[Came]| [&before[..], came].concat();

        // Without faults, a new one still waits for the last of the old ones.
        let waits = [
            (145, 110),
            (145, 120),
            (145, 130),
            (145, 140),
            (150, 150),
            (160, 160),
        ];
        for change in [Change::Set(Faults::default()), Change::Switch] {
            assert_eq!(run(change, 60).0, then(&waits));
        }
        // Sooner, later and never.
        let sooner = [(145, 110), (145, 120), (150, 130), (160, 140)];
        assert_eq!(run(Change::Set(faults(20, 0, 0.0)), 60).0, then(&sooner));
        let later = [(190, 110), (200, 120)];
        assert_eq!(run(Change::Set(faults(80, 0, 0.0)), 100).0, then(&later));
        assert_eq!(run(Change::Set(faults(0, 0, 1.0)), 100).0, before);

        // Back on, it has the faults that were set.
        let (_, mut simulation, gps) = run(Change::Switch, 100);
        simulation.switch_faults(true);
        let wanted = [(255, 210), (265, 220)];
        assert_eq!(listen(&mut simulation, gps, 70), wanted);

        // Each report says which it was in its step.
        let mut on = |on: bool| {
            simulation.switch_faults(on);
            simulation.step().expect("nothing is wrong").faults_on
        };
        assert_eq!(
            [true, false, false, true].map(&mut on),
            [true, false, false, true]
        );
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn faults_that_make_no_sense_are_refused_and_change_nothing() {
    fn check<T: Float>() {
        let (mut simulation, gps) = with_gps::<T>(50.0, faults(25, 60, 0.25));
        let good = faults::<T>(1, 2, 0.5);
        let hair = Duration::from_nanos(-1);
        let wrong = [
            (
                "delay",
                Faults {
                    delay: hair,
                    ..good
                },
            ),
            (
                "jitter",
                Faults {
                    jitter: hair,
                    ..good
                },
            ),
            ("loss", faults(1, 2, -1e-9)),
            ("loss", faults(1, 2, 1.000_001)),
            ("loss", faults(1, 2, 5.0)),
            ("loss", faults(1, 2, f64::NAN)),
            ("loss", faults(1, 2, f64::INFINITY)),
        ];
        for (name, faults) in wrong {
            let refused = simulation.set_faults(gps, faults);
            let Err(Error::Core(error)) = refused else {
                panic!("{faults:?} gave {refused:?}");
            };
            assert!(error.to_string().contains(name), "{error}");
        }

        // A sensor of a simulation that has more of them.
        let (mut other, rover) = resting::<T>();
        mount(&mut other, rover, "gps", 50.0, Gps::default());
        let second = mount(&mut other, rover, "gps 2", 50.0, Gps::default());
        let (sensor, count) = (1, 1);
        let refused = simulation.set_faults(second, good);
        assert_eq!(refused, Err(Error::NoSuchSensor { sensor, count }));
        let text = Error::NoSuchSensor { sensor, count }.to_string();
        assert_eq!(text, "there is no sensor 1: there are 1, counted from 0");

        let wanted = modelled("rover/gps", 20, 5000, (25, 60, 0.25));
        assert_eq!(listen(&mut simulation, gps, 5000), wanted);
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_longest_faults_there_are_do_no_harm() {
    let longest = Duration::from_nanos(i64::MAX);
    let never = Faults {
        delay: longest,
        jitter: longest,
        loss: 0.0,
    };
    let (mut simulation, gps) = with_gps::<f64>(100.0, never);
    assert_eq!(listen(&mut simulation, gps, 1000), []);
}
