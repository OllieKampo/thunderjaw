//! Runs: the script that they follow, and the verdict that they end in.

mod common;

use common::Puppet;
use thunderjaw_core::{
    Action, Duration, Float, Point3, Reading, Rng, RobotId, Shape, Time, Transform3, Twist3,
    Vector3, VelocityCommand,
};
use thunderjaw_sim::{
    At, Check, DiffDrive, Error, Faults, Lidar2, Measure, Omni, Result, Run, Scenario, Scene,
    Sensor, Standing, Verdict, WheelOdometry, When,
};

fn at<T: Float>(x: f64, y: f64, yaw: f64) -> At<T> {
    At {
        x: T::lit(x),
        y: T::lit(y),
        yaw: T::lit(yaw),
        ..At::default()
    }
}

fn ahead<T: Float>(speed: f64) -> Action<T> {
    Action::Velocity(VelocityCommand {
        forward: T::lit(speed),
        ..VelocityCommand::default()
    })
}

fn millis(millis: i64) -> Duration {
    Duration::from_millis(millis)
}

/// So many milliseconds after the start.
fn moment(millis: i64) -> Time {
    Time::ZERO + Duration::from_millis(millis)
}

/// Two robots that go any way, 4 m apart, for 100 ms in steps of 10 ms.
fn two<T: Float>() -> Scenario<T> {
    let mut scenario = Scenario {
        step: millis(10),
        duration: millis(100),
        ..Scenario::default()
    };
    scenario.add_robot("one", Omni::default(), at(0.0, 0.0, 0.0));
    scenario.add_robot("two", Omni::default(), at(0.0, 4.0, 0.0));
    scenario
}

fn run<T: Float>(scenario: Scenario<T>) -> Run<T> {
    Run::new(scenario).unwrap_or_else(|error| panic!("{error}"))
}

/// What a run was told in each step, with the time at which the step began.
fn told<T: Float>(run: &mut Run<T>) -> Vec<(i64, RobotId, Action<T>)> {
    let mut all = Vec::new();
    while !run.is_over() {
        let begins = run.simulation().clock().now().as_nanos() / 1_000_000;
        let report = run.step().expect("nothing goes wrong");
        all.extend((report.orders.iter()).map(|(robot, order)| (begins, *robot, *order)));
        assert_eq!(run.orders_given(), all.len());
    }
    all
}

#[test]
fn an_order_acts_on_the_first_step_that_begins_at_its_time_or_later() {
    fn check<T: Float>() {
        let mut scenario = two::<T>();
        // Neither in the order of their times nor in that of the robots.
        scenario.cue(millis(90), "one", ahead(0.1));
        scenario.cue(Duration::from_nanos(20_000_001), "one", ahead(0.2));
        scenario.cue(millis(20), "two", ahead(0.3));
        scenario.cue(Duration::ZERO, "two", ahead(0.4));
        scenario.cue(millis(20), "one", ahead(0.5));
        scenario.cue(millis(20), "two", Action::Stop);
        scenario.cue(millis(0), "one", ahead(0.6));
        let (one, two) = (RobotId(0), RobotId(1));
        let expected = [
            (0, two, ahead(0.4)),
            (0, one, ahead(0.6)),
            (20, two, ahead(0.3)),
            (20, one, ahead(0.5)),
            (20, two, Action::Stop),
            (30, one, ahead(0.2)),
            (90, one, ahead(0.1)),
        ];
        let step = scenario.step;
        let begins = scenario.script.iter().map(|cue| {
            let begins = step * cue.steps_before(step);
            begins.as_nanos() / 1_000_000
        });
        assert_eq!(begins.collect::<Vec<_>>(), [90, 30, 20, 0, 20, 20, 0]);
        assert_eq!(told(&mut run(scenario)), expected);
    }
    check::<f32>();
    check::<f64>();
}

/// The same for a script that is long and goes back and forth in time.
#[test]
fn orders_of_one_time_act_in_the_order_of_the_file() {
    let mut scenario = two::<f64>();
    let speed = |place: i64| 0.01 * place as f64;
    for place in 0..90 {
        scenario.cue(
            millis([50, 20, 70][place as usize % 3]),
            "one",
            ahead(speed(place)),
        );
    }
    let expected: Vec<_> = [(1, 20), (0, 50), (2, 70)]
        .iter()
        .flat_map(|&(first, time)| {
            let places = (0..30).map(move |i| first + 3 * i);
            places.map(move |place| (time, RobotId(0), ahead(speed(place))))
        })
        .collect();
    assert_eq!(told(&mut run(scenario)), expected);
}

/// The same run, with the orders given by hand before each step.
#[test]
fn a_script_moves_the_robots_as_a_program_would() {
    fn check<T: Float>() {
        let mut scenario = two::<T>();
        scenario.duration = millis(3000);
        scenario.cue(millis(500), "one", ahead(0.7));
        scenario.cue(millis(1500), "two", ahead(-0.3));
        scenario.cue(millis(2000), "one", Action::Stop);
        let mut by_hand = scenario.build().expect("it makes sense");
        let mut run = run(scenario);
        for step in 0..300 {
            let order = match step {
                50 => Some((RobotId(0), ahead(0.7))),
                150 => Some((RobotId(1), ahead(-0.3))),
                200 => Some((RobotId(0), Action::Stop)),
                _ => None,
            };
            if let Some((robot, order)) = order {
                by_hand.send(robot, order).expect("it can do that");
            }
            let expected = by_hand.step().expect("nothing goes wrong");
            assert_eq!(run.step().expect("nothing goes wrong"), expected);
            assert_eq!(run.simulation().fingerprint(), by_hand.fingerprint());
        }
        assert!(run.is_over());
        let state = |robot| run.simulation().robot(robot).expect("it is there").state();
        assert!(state(RobotId(0)).pose.translation.x > T::lit(0.9));
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn of_two_orders_for_one_step_that_of_the_script_counts() {
    let mut scenario = two::<f64>();
    scenario.cue(millis(50), "one", ahead(0.5));
    let mut run = run(scenario);
    let one = RobotId(0);
    for _ in 0..5 {
        run.step().expect("nothing goes wrong");
    }
    run.send(one, ahead(-1.0)).expect("it can do that");
    run.send(RobotId(1), ahead(-1.0)).expect("it can do that");
    let report = run.step().expect("nothing goes wrong");
    let orders = [
        (one, ahead(-1.0)),
        (RobotId(1), ahead(-1.0)),
        (one, ahead(0.5)),
    ];
    assert_eq!(report.orders, orders);
    let speed = |robot| {
        let robot = run.simulation().robot(robot).expect("it is there");
        robot.state().twist.linear.x
    };
    assert!(speed(one) > 0.0 && speed(RobotId(1)) < 0.0);
}

#[test]
fn a_run_ends_with_the_first_step_that_reaches_its_end() {
    // The step, the duration, and how many steps that makes.
    for (step, duration, count) in [
        (10, 100, 10),
        (10, 101, 11),
        (10, 109, 11),
        (10, 1, 1),
        (10, 10, 1),
        (7, 50, 8),
    ] {
        let last = millis(step * (count - 1));
        let timed = |time| {
            let mut scenario = two::<f64>();
            scenario.step = millis(step);
            scenario.duration = millis(duration);
            scenario.cue(time, "one", ahead(0.5));
            Run::new(scenario)
        };
        // An order as the last step begins still acts.
        let mut run = timed(last).unwrap_or_else(|error| panic!("{error}"));
        assert_eq!(run.total_steps(), count);
        for made in 0..count {
            assert!(!run.is_over(), "after {made} of {count}");
            let report = run.step().expect("nothing goes wrong");
            assert_eq!(report.orders.len(), usize::from(made == count - 1));
        }
        assert!(run.is_over());
        let fingerprint = run.simulation().fingerprint();
        assert_eq!(run.step().err(), Some(Error::IsOver));
        assert_eq!(run.simulation().fingerprint(), fingerprint);

        // And one that comes a nanosecond later does not.
        let time = last + Duration::from_nanos(1);
        let place = "script entry 1".to_owned();
        let error = Box::new(Error::NeverActs { time, last });
        assert_eq!(timed(time).err(), Some(Error::In { place, error }));
    }
}

/// A scenario that checks one number of the program's own.
fn noting<T: Float>(when: When, at_most: Option<f64>, at_least: Option<f64>) -> Run<T> {
    let mut scenario = two::<T>();
    scenario.pass.push(Check {
        at_most: at_most.map(T::lit),
        at_least: at_least.map(T::lit),
        when,
        ..Check::new("good", Measure::Note("number".to_owned()))
    });
    run(scenario)
}

/// The rules in words: at the end the last value is within the limits, always
/// every one, and once any one.
#[test]
fn a_verdict_follows_from_the_values_by_their_rule() {
    fn check<T: Float>() {
        let mut rng = Rng::new(6);
        let (mut passed, mut failed) = ([0; 3], [0; 3]);
        for _ in 0..3000 {
            let kind = rng.below(3) as usize;
            let when = [When::AtEnd, When::Always, When::Once][kind];
            // Whole numbers, so that many are equal and many are at a limit.
            let (low, high) = (rng.below(3) as f64, 3.0 + rng.below(3) as f64);
            let (at_most, at_least) = match rng.below(3) {
                0 => (Some(high), None),
                1 => (None, Some(low)),
                _ => (Some(high), Some(low)),
            };
            let values: Vec<f64> = (0..1 + rng.below(6))
                .map(|_| match rng.below(12) {
                    0 => f64::NAN,
                    1 => f64::INFINITY,
                    2 => f64::NEG_INFINITY,
                    _ => rng.below(8) as f64 - 1.0,
                })
                .collect();
            let mut run = noting::<T>(when, at_most, at_least);
            for (i, value) in values.iter().enumerate() {
                run.note("number", T::lit(*value));
                run.note("another number", T::lit(1e9));
                let so_far = expected::<T>(&values[..=i], when, at_most, at_least);
                assert_eq!(text(&run.verdict()), text(&so_far));
                run.step().expect("nothing goes wrong");
            }
            let verdict = run.finish().expect("nothing goes wrong");
            let all = expected::<T>(&values, when, at_most, at_least);
            assert_eq!(text(&verdict), text(&all));
            match verdict.passed() {
                true => passed[kind] += 1,
                false => failed[kind] += 1,
            }
        }
        assert!(
            (passed.iter().chain(&failed)).all(|count| *count > 100),
            "{passed:?} {failed:?}"
        );
    }

    /// The verdict by the rules, with a value of each step.
    fn expected<T: Float>(
        values: &[f64],
        when: When,
        at_most: Option<f64>,
        at_least: Option<f64>,
    ) -> Verdict<T> {
        let is_within = |value: f64| {
            at_most.is_none_or(|most| value <= most) && at_least.is_none_or(|least| value >= least)
        };
        let passed = match when {
            When::AtEnd => is_within(values[values.len() - 1]),
            When::Always => values.iter().all(|value| is_within(*value)),
            When::Once => values.iter().any(|value| is_within(*value)),
        };
        // How far inside, by the two limits one after the other.
        let inside = |value: f64| match value.is_nan() {
            true => f64::NEG_INFINITY,
            false => [
                at_most.map(|most| most - value),
                at_least.map(|least| value - least),
            ]
            .into_iter()
            .flatten()
            .fold(
                f64::INFINITY,
                |least, next| if next < least { next } else { least },
            ),
        };
        let mut margins: Vec<_> = values
            .iter()
            .map(|value| inside(*value))
            .enumerate()
            .collect();
        // Sorting keeps the earlier of two that are equal in front.
        match when {
            When::AtEnd => margins.reverse(),
            When::Always => margins.sort_by(|(_, a), (_, b)| a.total_cmp(b)),
            When::Once => margins.sort_by(|(_, a), (_, b)| b.total_cmp(a)),
        }
        let (place, margin) = margins[0];
        let result = thunderjaw_sim::CheckResult {
            name: "good".to_owned(),
            passed,
            decided_by: Some(thunderjaw_sim::Measured {
                value: T::lit(values[place]),
                margin: T::lit(margin),
                time: moment(10 * place as i64),
            }),
        };
        Verdict {
            results: vec![result],
        }
    }

    /// As text, in which a NaN is equal to itself.
    fn text<T: Float>(verdict: &Verdict<T>) -> String {
        format!("{verdict:?}")
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn what_was_never_measured_did_not_pass() {
    for when in [When::AtEnd, When::Always, When::Once] {
        let mut run = noting::<f64>(when, Some(1.0), None);
        run.note("numbre", 0.5);
        let verdict = run.finish().expect("nothing goes wrong");
        assert!(!verdict.passed());
        assert!(!verdict.results[0].passed && verdict.results[0].decided_by.is_none());

        // A number for the whole run can still come.
        run.note("number", 0.5);
        let verdict = run.verdict();
        assert!(verdict.passed());
        let time = verdict.results[0].decided_by.map(|measured| measured.time);
        assert_eq!(time, Some(moment(100)));
    }
}

#[test]
fn a_run_that_checks_nothing_did_not_pass() {
    let verdict = run(two::<f64>()).finish().expect("nothing goes wrong");
    assert!(verdict.results.is_empty() && !verdict.passed());
}

/// A robot drives past a place, once round a circle and into a wall. What is
/// measured is compared with the truth after every step.
#[test]
fn distances_and_collisions_are_those_of_the_truth() {
    fn check<T: Float>() {
        let mut scenario = two::<T>();
        scenario.duration = millis(20_000);
        let size = Vector3::new(T::lit(0.2), T::lit(2.0), T::one());
        for (x, y) in [(3.0, 0.0), (-3.0, 0.0), (3.0, 4.0)] {
            let wall = At {
                z: T::lit(0.5),
                ..at(x, y, 0.0)
            };
            scenario.world.add(Shape::Box { size }, wall);
        }
        // Into one wall, along it, back into the other, and there again.
        scenario.cue(millis(0), "one", ahead(1.0));
        scenario.cue(millis(6000), "one", ahead(-1.0));
        scenario.cue(millis(14_000), "one", ahead(1.0));
        scenario.cue(millis(1000), "two", ahead(1.0));
        let to = Point3::new(T::lit(1.0), T::lit(0.3), T::lit(0.2));
        for (robot, when) in [
            ("one", When::AtEnd),
            ("one", When::Always),
            ("one", When::Once),
            ("two", When::AtEnd),
        ] {
            let robot = robot.to_owned();
            let name = robot.clone();
            scenario.pass.push(Check {
                at_most: Some(T::one()),
                when,
                ..Check::new(&format!("{name} {when:?}"), Measure::Distance { robot, to })
            });
            let robot = name.clone();
            scenario.pass.push(Check {
                at_least: Some(T::lit(3.0)),
                when,
                ..Check::new(
                    &format!("{name} hits {when:?}"),
                    Measure::Collisions { robot },
                )
            });
        }
        let mut run = run(scenario);
        let (mut far, mut hits) = (vec![], [0, 0]);
        while !run.is_over() {
            let report = run.step().expect("nothing goes wrong");
            for collision in &report.collisions {
                hits[usize::from(collision.robot.0)] += 1;
            }
            let place = |robot| {
                let robot = run.simulation().robot(robot).expect("it is there");
                robot.state().pose.translation
            };
            far.push([0, 1].map(|robot| (place(RobotId(robot)) - to.coords).norm()));
        }
        assert_eq!(hits, [3, 1]);
        let verdict = run.verdict();
        for (stands, result) in run.standings().iter().zip(&verdict.results) {
            // After the end, nothing is open any more.
            let wanted = match result.passed {
                true => Standing::Passed,
                false => Standing::Failed,
            };
            assert_eq!(*stands, wanted, "{result}");
        }
        let decided = |place: usize| {
            let result = &verdict.results[place];
            let measured = result.decided_by.expect("it was measured");
            (result.passed, measured.value, measured.time)
        };
        let one = || far.iter().map(|[one, _]| *one);
        let last = one().next_back().expect("there are steps");
        let end = moment(20_000);
        assert_eq!(decided(0), (false, last, end));
        let farthest = one().fold(T::zero(), Float::larger);
        let nearest = one().fold(T::INFINITY, Float::smaller);
        let when = |value| {
            let step = one()
                .position(|one| one == value)
                .expect("it was one of them");
            moment(10 * (step as i64 + 1))
        };
        assert_eq!(decided(2), (false, farthest, when(farthest)));
        assert_eq!(decided(4), (true, nearest, when(nearest)));
        let [_, two] = far[far.len() - 1];
        assert_eq!(decided(6), (false, two, end));
        // The third hit is the one that is enough.
        let three = T::lit(3.0);
        assert_eq!(decided(1), (true, three, end));
        assert_eq!(decided(3), (false, T::zero(), moment(10)));
        let (passed, value, time) = decided(5);
        assert!(passed && value == three && moment(14_000) < time && time < end);
        assert_eq!(decided(7), (false, T::one(), end));
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_mistake_in_a_script_or_a_check_is_refused_with_its_place() {
    type Change = fn(&mut Scenario);
    fn good(scenario: &mut Scenario) {
        scenario.cue(millis(50), "two", ahead(0.5));
        let to = Point3::origin();
        let robot = "one".to_owned();
        scenario.pass.push(Check {
            at_most: Some(1.0),
            ..Check::new("near", Measure::Distance { robot, to })
        });
        let robot = "two".to_owned();
        scenario.pass.push(Check {
            at_most: Some(0.0),
            ..Check::new("no harm", Measure::Collisions { robot })
        });
    }
    let changes: [(Change, &str); 21] = [
        (
            |s| s.duration = Duration::ZERO,
            "a run takes some time, and not 0 s",
        ),
        (
            |s| s.duration = millis(-10),
            "a run takes some time, and not -0.01 s",
        ),
        (
            |s| s.cue(millis(50), "tow", ahead(0.5)),
            "script entry 2: there is no robot `tow`, only `one`, `two`",
        ),
        (
            |s| s.script[0].time = millis(-1),
            "script entry 1: an order acts on the first step that begins at its time or later, so from 0 s to 0.09 s, and never at -0.001 s",
        ),
        (
            |s| s.cue(millis(91), "one", ahead(0.5)),
            "script entry 2: an order acts on the first step that begins at its time or later, so from 0 s to 0.09 s, and never at 0.091 s",
        ),
        (
            |s| {
                s.add_robot("rover", DiffDrive::default(), at(0.0, 8.0, 0.0));
                let order = VelocityCommand {
                    sideways: 1.0,
                    ..Default::default()
                };
                s.cue(millis(0), "rover", Action::Velocity(order));
            },
            "script entry 2: a robot on two wheels cannot go sideways",
        ),
        (
            |s| s.cue(millis(0), "one", ahead(f64::NAN)),
            "script entry 2: number 1 of `forward` is NaN, and must be finite",
        ),
        (
            |s| {
                s.pass[1].measure = Measure::Collisions {
                    robot: "three".to_owned(),
                }
            },
            "pass condition `no harm`: there is no robot `three`, only `one`, `two`",
        ),
        (
            |s| {
                s.pass[0].measure = Measure::Distance {
                    robot: "three".to_owned(),
                    to: Point3::origin(),
                }
            },
            "pass condition `near`: there is no robot `three`, only `one`, `two`",
        ),
        (
            |s| {
                s.pass[0].measure = Measure::Distance {
                    robot: "one".to_owned(),
                    to: Point3::new(0.0, f64::NAN, 0.0),
                }
            },
            "pass condition `near`: number 2 of `to` is NaN, and must be finite",
        ),
        (
            |s| s.pass[1].name = "near".to_owned(),
            "pass condition `near`: a name stands for one thing alone, and `near` is taken",
        ),
        (
            |s| s.pass[0].at_most = None,
            "pass condition `near`: it needs a limit, `at_most` or `at_least` or both, and has none",
        ),
        (
            |s| s.pass[0].at_most = Some(f64::INFINITY),
            "pass condition `near`: number 1 of `at_most` is inf, and must be finite",
        ),
        (
            |s| s.pass[0].at_least = Some(f64::NAN),
            "pass condition `near`: number 1 of `at_least` is NaN, and must be finite",
        ),
        (
            |s| s.pass[0].at_most = Some(-1.0),
            "pass condition `near`: it would have to be 0 or more and -1 or less, which nothing is",
        ),
        (
            |s| s.pass[1].at_most = Some(-0.5),
            "pass condition `no harm`: it would have to be 0 or more and -0.5 or less, which nothing is",
        ),
        (
            |s| s.pass[0].at_least = Some(1.5),
            "pass condition `near`: it would have to be 1.5 or more and 1 or less, which nothing is",
        ),
        (
            |s| (s.pass[1].at_least, s.pass[1].at_most) = (Some(1.25), Some(1.75)),
            "pass condition `no harm`: it would have to be 2 or more and 1.75 or less, which nothing is",
        ),
        (
            |s| {
                s.pass[0].measure = Measure::Note("height".to_owned());
                (s.pass[0].at_least, s.pass[0].at_most) = (Some(-1.0), Some(-2.0));
            },
            "pass condition `near`: it would have to be -1 or more and -2 or less, which nothing is",
        ),
        // What does not build does not run.
        (|s| s.step = Duration::ZERO, "a step takes some time"),
        (
            |s| s.robots[1].start.z = 1.0,
            "robot `two`: a robot on wheels starts on the floor",
        ),
    ];
    for (change, says) in changes {
        let mut scenario = two();
        good(&mut scenario);
        assert!(Run::new(scenario.clone()).is_ok());
        change(&mut scenario);
        let Some(error) = Run::new(scenario).err() else {
            panic!("this ran, and was not refused: {says}");
        };
        assert!(error.to_string().starts_with(says), "{error}");
    }

    // These are strange, and can be met.
    let limits: [(Option<f64>, Option<f64>); 4] = [
        (Some(0.0), Some(0.0)),
        (Some(1.0), Some(1.0)),
        (None, Some(-1.0)),
        (Some(1.5), Some(0.5)),
    ];
    for (at_most, at_least) in limits {
        for place in [0, 1] {
            let mut scenario = two();
            good(&mut scenario);
            (scenario.pass[place].at_most, scenario.pass[place].at_least) = (at_most, at_least);
            assert!(Run::new(scenario).is_ok(), "{at_most:?} {at_least:?}");
        }
    }
}

/// How far away the nearest thing ahead is, for a sensor that no file knows.
struct Sonar;

impl<T: Float> Sensor<T> for Sonar {
    type Output = Vec<T>;
    type State = ();

    fn sense(&self, (): &mut (), scene: &Scene<'_, T>, _: &mut Rng) -> Result<Option<Vec<T>>> {
        let pose = scene.pose();
        let ahead = pose.direction_to_parent(Vector3::x());
        let hit = (scene.world).cast_ray(&pose.translation.into(), &ahead, T::lit(9.0))?;
        Ok(hit.map(|hit| vec![hit.range]))
    }
}

#[test]
fn a_run_takes_robots_and_sensors_that_no_file_knows() {
    fn check<T: Float>() {
        let mut scenario = two::<T>();
        let size = Vector3::new(T::lit(0.2), T::lit(2.0), T::one());
        let wall = At {
            z: T::lit(0.5),
            ..at(3.1, 0.0, 0.0)
        };
        scenario.world.add(Shape::Box { size }, wall);
        scenario.cue(millis(0), "one", ahead(0.5));
        // It goes 0.5 m up in 100 ms.
        let to = Point3::new(T::zero(), T::lit(-4.0), T::lit(0.5));
        let robot = "ghost".to_owned();
        scenario.pass.push(Check {
            at_most: Some(T::lit(1e-6)),
            ..Check::new("rises", Measure::Distance { robot, to })
        });
        scenario.pass.push(Check {
            at_least: Some(T::lit(2.9)),
            at_most: Some(T::lit(3.0)),
            when: When::Always,
            ..Check::new("hears the wall", Measure::Note("heard".to_owned()))
        });
        let refused = Run::new(scenario.clone())
            .err()
            .map(|error| error.to_string());
        let says = "pass condition `rises`: there is no robot `ghost`, only `one`, `two`";
        assert_eq!(refused.as_deref(), Some(says));

        let mut simulation = scenario.build().expect("it makes sense");
        let rises = |seconds: f64| {
            let pose = Transform3::from_translation(0.0, -4.0, 5.0 * seconds);
            (pose, Twist3::zero())
        };
        let ghost = Puppet::new(rises);
        simulation
            .add_robot("ghost", ghost)
            .expect("it is free there");
        let nose = Transform3::from_translation(T::zero(), T::zero(), T::lit(0.2));
        let one = simulation.find_robot("one").expect("it is there");
        let sonar = simulation.mount(one, "sonar", nose, 100.0, Sonar);
        let sonar = sonar.expect("it can be mounted");

        let mut run = Run::with_simulation(scenario.clone(), simulation).expect("it makes sense");
        while !run.is_over() {
            let report = run.step().expect("nothing goes wrong");
            let heard = report.readings_of(sonar).next().expect("one a step").value[0];
            run.note("heard", heard);
        }
        let verdict = run.verdict();
        assert!(verdict.passed(), "{verdict:?}");

        // One that has begun is refused, for its past would be missing.
        let mut begun = scenario.build().expect("it makes sense");
        begun.step().expect("nothing goes wrong");
        let refused = Run::with_simulation(scenario, begun).err();
        assert_eq!(refused, Some(Error::HasBegun { time: moment(10) }));
    }
    check::<f32>();
    check::<f64>();
}

/// A run without faults is the same as one of a scenario that has none.
#[test]
fn a_run_can_leave_the_faults_out() {
    let mut scenario = two::<f64>();
    scenario.duration = millis(2000);
    let one = &mut scenario.robots[0];
    one.mount("wheels", WheelOdometry::default(), 50.0, At::default());
    one.mount("lidar", Lidar2::default(), 10.0, At::default());
    let perfect = scenario.clone();
    for sensor in &mut scenario.robots[0].sensors {
        sensor.faults = Faults {
            delay: millis(30),
            jitter: millis(20),
            loss: 0.3,
        };
    }
    type Arrived = Vec<(Time, u16, Time, Reading<f64>)>;
    let readings = |mut run: Run| {
        let mut all: Arrived = Vec::new();
        while !run.is_over() {
            let report = run.step().expect("nothing goes wrong");
            for (sensor, reading) in &report.readings {
                all.push((report.time, *sensor, reading.time, reading.value.clone()));
            }
        }
        all
    };
    let mut off = run(scenario.clone());
    off.switch_faults(false);
    let (off, none) = (readings(off), readings(run(perfect)));
    assert_eq!(off, none);
    assert!(readings(run(scenario)).len() < none.len());
}
