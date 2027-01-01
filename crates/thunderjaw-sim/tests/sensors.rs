//! What all sensors share: when they read, how a reading is stamped, whose
//! noise is whose, and what is refused as one is mounted.

mod common;

use common::{Puppet, alone, listen, nimble, velocity};
use thunderjaw_core::{
    Duration, Float, FrameId, Measurement, Point3, PositionFix, Reading, Rng, RobotId, Rotation,
    Time, Transform2, Transform3, Twist3, Vector3,
};
use thunderjaw_sim::{
    Error, Gps, Outage, Result, Scene, Sensor, SensorFrame, SensorId, Simulation, World,
};

const STEP: Duration = Duration::from_millis(10);

/// A robot that stands at the origin, in an empty world.
fn with_one(seed: u64) -> (Simulation, RobotId) {
    alone(World::new(), STEP, seed, nimble(Transform2::identity()))
}

fn is_core(error: Option<Error>) -> bool {
    matches!(error, Some(Error::Core(_)))
}

/// Tells what it was shown: how often it followed a step since its last
/// reading, the time, the two lengths of time, and where it was.
#[derive(Clone)]
struct Probe {
    frame: SensorFrame,
}

impl<T: Float> Sensor<T> for Probe {
    type Output = Vec<T>;
    type State = u32;

    fn frame(&self) -> SensorFrame {
        self.frame
    }

    fn start(&self, scene: &Scene<'_, T>, _: &mut Rng) -> Result<u32> {
        assert_eq!(scene.time, Time::from_nanos(30_000_000));
        Ok(1000)
    }

    fn follow(&self, steps: &mut u32, _: &Scene<'_, T>, _: &mut Rng) -> Result<()> {
        *steps += 1;
        Ok(())
    }

    fn sense(&self, steps: &mut u32, scene: &Scene<'_, T>, _: &mut Rng) -> Result<Option<Vec<T>>> {
        let time = scene.time - Time::ZERO;
        let seconds = [time, scene.step, scene.interval].map(Duration::as_secs);
        let steps = T::lit(f64::from(std::mem::take(steps)));
        let place = scene.pose().translation;
        Ok(Some([&[steps][..], &seconds, place.as_slice()].concat()))
    }
}

#[test]
fn a_reading_is_of_the_end_of_its_step_and_has_its_time_and_frame() {
    fn check<T: Float>() {
        let start = Transform2::new(0.0, 0.0, 5.0);
        let (mut simulation, rover) = alone::<T>(World::new(), STEP, 1, nimble(start));
        (simulation.send(rover, velocity(1.0, 0.0, 0.0))).expect("it can");
        for _ in 0..3 {
            simulation.step().expect("nothing is wrong");
        }
        let at = Transform3::from_translation(T::lit(0.5), T::zero(), T::one());
        let here = Transform3::identity();
        let mut mount = |name, at, hz, frame| {
            let sensor = simulation.mount(rover, name, at, hz, Probe { frame });
            sensor.expect("it can be mounted")
        };
        let own = mount("own", at, 25.0, SensorFrame::Own);
        let world = mount("world", at, 50.0, SensorFrame::World);
        let started = mount("start", here, 25.0, SensorFrame::Start);

        let mut heard = [vec![], vec![], vec![]];
        let mut order = vec![];
        for _ in 0..8 {
            let report = simulation.step().expect("nothing is wrong");
            for (heard, sensor) in heard.iter_mut().zip([own, world, started]) {
                let readings = report.readings_of(sensor);
                heard.extend(
                    readings.map(|reading| (reading.time, reading.frame, reading.value.clone())),
                );
            }
            let places = report.readings.iter();
            order.push(places.map(|(index, _)| *index).collect::<Vec<_>>());
        }
        // In the order in which they were mounted, each at its own steps.
        let (none, one, all) = (vec![], vec![1], vec![0, 1, 2]);
        let four = [none.clone(), one, none, all];
        assert_eq!(order, [four.clone(), four].concat());
        assert_eq!([own, world, started].map(SensorId::index), [0, 1, 2]);

        let near = |found: &[T], wanted: [f64; 7]| {
            for (found, wanted) in found.iter().zip(wanted) {
                let off = found.to_f64() - wanted;
                assert!(off.abs() < 1e-6, "{found} and not {wanted}");
            }
            assert_eq!(found.len(), 7);
        };
        let millis = |millis| Time::from_nanos(millis * 1_000_000);
        let [own, world, started] = heard;
        for (i, (time, frame, value)) in own.iter().enumerate() {
            let t = 0.07 + 0.04 * i as f64;
            assert_eq!(*time, millis(70 + 40 * i as i64));
            assert_eq!(*frame, FrameId::named("rover/own"));
            // It starts at what `start` gave.
            let steps = [1004.0, 4.0][i];
            near(value, [steps, t, 0.01, 0.04, 0.5 + t, 5.0, 1.0]);
        }
        for (i, (time, frame, value)) in world.iter().enumerate() {
            let t = 0.05 + 0.02 * i as f64;
            assert_eq!(*time, millis(50 + 20 * i as i64));
            assert_eq!(*frame, FrameId::WORLD);
            let steps = [1002.0, 2.0, 2.0, 2.0][i];
            near(value, [steps, t, 0.01, 0.02, 0.5 + t, 5.0, 1.0]);
        }
        assert_eq!([own.len(), world.len(), started.len()], [2, 4, 2]);
        assert!(
            started
                .iter()
                .all(|(_, frame, _)| *frame == FrameId::named("rover/start"))
        );

        // The frames are in the tree: two on the robot, and one where it was
        // as that sensor was mounted.
        let frames = simulation.frames();
        let between = |parent, child| {
            let pose = frames.between(FrameId::named(parent), FrameId::named(child));
            pose.expect("both are there")
        };
        assert_eq!(between("rover", "rover/own"), at);
        assert_eq!(between("rover", "rover/world"), at);
        let started = between("world", "rover/start").translation;
        assert!((started.x.to_f64() - 0.03).abs() < 1e-6 && started.y == T::lit(5.0));
        let names: Vec<_> = simulation.sensors().collect();
        assert_eq!(
            names,
            [(0, "rover/own"), (1, "rover/world"), (2, "rover/start")]
        );
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_scene_has_the_place_and_the_speed_of_the_sensor() {
    /// Gives the pose and the velocity of itself.
    struct Itself;

    impl<T: Float> Sensor<T> for Itself {
        type Output = Vec<T>;
        type State = ();

        fn sense(&self, _: &mut (), scene: &Scene<'_, T>, _: &mut Rng) -> Result<Option<Vec<T>>> {
            let (pose, velocity) = (scene.pose(), scene.velocity());
            let turn = pose.rotation.coords;
            let parts = [
                turn.as_slice(),
                pose.translation.as_slice(),
                velocity.as_slice(),
            ];
            Ok(Some(parts.concat()))
        }
    }

    fn check<T: Float>() {
        // It flies a curve and rolls, and the sensor is at the end of a wing.
        let twist = Twist3 {
            linear: Vector3::new(3.0, -0.5, 0.4),
            angular: Vector3::new(0.7, 0.2, -0.5),
        };
        let start = Transform3::new(Rotation::from_euler_angles(0.3, -0.4, 2.0), Vector3::z());
        let motion = move |seconds| (start.plus(&(twist * seconds)), twist);
        let at = Transform3::new(
            Rotation::from_euler_angles(-1.0, 0.5, 0.2),
            Vector3::new(-0.2, 1.5, 0.3),
        );
        let (mut simulation, plane) = alone::<T>(World::new(), STEP, 1, Puppet::new(motion));
        let sensor = simulation.mount(plane, "itself", at.cast(), 10.0, Itself);
        let heard = listen(&mut simulation, sensor.expect("it can be mounted"), 50);
        assert_eq!(heard.len(), 5);
        let close = T::default_epsilon().to_f64() * 64.0;
        for (i, found) in (1..).zip(&heard) {
            let found: Vec<f64> = found.iter().map(|number| number.to_f64()).collect();
            let pose = |seconds| motion(seconds).0 * at;
            let (seconds, hair) = (0.1 * f64::from(i), 1e-5);
            let wanted = pose(seconds);
            let turn = Rotation::new_normalize(thunderjaw_core::nalgebra::Quaternion::from_vector(
                thunderjaw_core::Vector::<f64, 4>::from_column_slice(&found[..4]),
            ));
            assert!(turn.angle_to(&wanted.rotation) < close);
            let place = Vector3::from_column_slice(&found[4..7]);
            assert!((place - wanted.translation).norm() < close);
            // How fast it goes is how far it comes in next to no time.
            let (before, after) = (pose(seconds - hair), pose(seconds + hair));
            let speed = (after.translation - before.translation) / (2.0 * hair);
            let off = (Vector3::from_column_slice(&found[7..]) - speed).norm();
            assert!(off < close.larger(1e-9), "{off}");
        }
    }
    check::<f32>();
    check::<f64>();
}

/// The bits of every fix in two seconds of a robot that drives in a circle.
fn bits(simulation: &mut Simulation, gps: SensorId<PositionFix>) -> Vec<u64> {
    let fixes = listen(simulation, gps, 200);
    assert_eq!(fixes.len(), 20);
    let numbers = fixes.iter().flat_map(|fix| fix.position.iter());
    numbers.map(|number| number.to_bits()).collect()
}

#[test]
fn the_noise_of_a_sensor_goes_by_the_seed_and_its_name_alone() {
    let here = Transform3::identity();
    /// What is beside the sensor that is looked at.
    #[derive(Clone, Copy, PartialEq)]
    enum Beside {
        Nothing,
        OneBefore,
        OneAfter,
        AnotherRobot,
    }
    let run = |seed, name, beside| {
        let (mut simulation, rover) = with_one(seed);
        let other = simulation.add_robot("other", nimble(Transform2::new(0.0, 0.0, 9.0)));
        let other = other.expect("it fits");
        for robot in [rover, other] {
            (simulation.send(robot, velocity(1.0, 0.0, 0.5))).expect("it can");
        }
        let mut mount = |robot, name| {
            let gps = simulation.mount(robot, name, here, 10.0, Gps::default());
            gps.expect("it can be mounted")
        };
        if beside == Beside::OneBefore {
            mount(rover, "first");
        }
        if beside == Beside::AnotherRobot {
            mount(other, name);
        }
        let gps = mount(rover, name);
        if beside == Beside::OneAfter {
            mount(rover, "last");
        }
        bits(&mut simulation, gps)
    };
    let wanted = run(7, "gps", Beside::Nothing);
    for beside in [Beside::OneBefore, Beside::OneAfter, Beside::AnotherRobot] {
        assert!(run(7, "gps", beside) == wanted);
    }
    // Another seed or another name changes every number.
    for other in [
        run(8, "gps", Beside::Nothing),
        run(7, "gps 2", Beside::Nothing),
    ] {
        assert_eq!(other.len(), wanted.len());
        assert!(other.iter().zip(&wanted).all(|(a, b)| a != b));
    }
}

#[test]
fn a_sensor_draws_from_the_stream_of_its_full_name() {
    /// Gives what it drew as it started, and then a new number each time.
    struct Draws;

    impl Sensor for Draws {
        type Output = Vec<f64>;
        type State = f64;

        fn start(&self, _: &Scene, noise: &mut Rng) -> Result<f64> {
            Ok(noise.uniform())
        }

        fn sense(&self, first: &mut f64, _: &Scene, noise: &mut Rng) -> Result<Option<Vec<f64>>> {
            Ok(Some(vec![*first, noise.uniform()]))
        }
    }

    let (mut simulation, rover) = with_one(7);
    let other = simulation.add_robot("other", nimble(Transform2::new(0.0, 0.0, 9.0)));
    let here = Transform3::identity();
    for (robot, name) in [
        (rover, "rover/draws"),
        (other.expect("it fits"), "other/draws"),
    ] {
        let draws = simulation.mount(robot, "draws", here, 100.0, Draws);
        let heard = listen(&mut simulation, draws.expect("it can be mounted"), 3);
        let mut wanted = Rng::new(7).named(name);
        let first = wanted.uniform();
        assert_eq!(heard, [(); 3].map(|()| vec![first, wanted.uniform()]));
    }
}

#[test]
fn what_cannot_be_mounted_leaves_the_simulation_as_it_was() {
    /// Has settings that make no sense, or breaks as it starts.
    struct Bad {
        breaks: bool,
    }

    impl Sensor for Bad {
        type Output = Vec<f64>;
        type State = ();

        fn validate(&self) -> Result<()> {
            match self.breaks {
                true => Ok(()),
                false => Err(Error::NoDirection),
            }
        }

        fn start(&self, _: &Scene, _: &mut Rng) -> Result<()> {
            Err(Error::StoppedHalfway)
        }

        fn sense(&self, _: &mut (), _: &Scene, _: &mut Rng) -> Result<Option<Vec<f64>>> {
            unreachable!("it was never mounted")
        }
    }

    let (mut simulation, rover) = with_one(3);
    let here = Transform3::identity();
    let gps = simulation.mount(rover, "gps", here, 10.0, Gps::default());
    let gps = gps.expect("it can be mounted");
    let frames = simulation.frames().iter().count();

    let good = Gps::<f64>::default;
    let nobody = simulation.mount(RobotId(1), "late", here, 10.0, good());
    let robot = RobotId(1);
    assert_eq!(nobody, Err(Error::NoSuchRobot { robot, count: 1 }));
    let taken = simulation.mount(rover, "gps", here, 10.0, good());
    let name = "rover/gps".to_owned();
    assert_eq!(taken.err(), Some(Error::NameIsTaken { name }));
    let off = simulation.mount(rover, "late", here, 70.0, good());
    let wanted = Error::NotARate {
        hz: 70.0,
        below: 50.0,
        above: Some(100.0),
    };
    assert_eq!(off, Err(wanted));
    for hz in [0.0, -10.0, f64::NAN, f64::INFINITY] {
        let no_rate = simulation.mount(rover, "late", here, hz, good());
        assert!(is_core(no_rate.err()), "{hz}");
    }
    let mut nowhere = [here; 2];
    nowhere[0].translation.y = f64::INFINITY;
    nowhere[1].rotation = Rotation::new_unchecked(nowhere[1].rotation.into_inner() * f64::NAN);
    for at in nowhere {
        // Before the sensor gets to see it.
        let refused = simulation.mount(rover, "late", at, 10.0, Bad { breaks: true });
        assert!(is_core(refused.err()));
    }
    let senseless = simulation.mount(rover, "late", here, 10.0, Bad { breaks: false });
    assert_eq!(senseless, Err(Error::NoDirection));
    let broken = simulation.mount(rover, "late", here, 10.0, Bad { breaks: true });
    assert_eq!(broken, Err(Error::StoppedHalfway));
    let frame = SensorFrame::Start;
    let up = Transform3::from_translation(0.0, 0.0, 0.1);
    let no_place = simulation.mount(rover, "late", up, 10.0, Probe { frame });
    assert_eq!(no_place, Err(Error::HasNoPlace));

    assert_eq!(simulation.sensors().collect::<Vec<_>>(), [(0, "rover/gps")]);
    assert_eq!(simulation.frames().iter().count(), frames);
    // It goes on as one to which nobody tried to add anything, and the name
    // is still free.
    let late = simulation.mount(rover, "late", here, 10.0, good());
    let late = late.expect("it can be mounted");
    let found = [gps, late].map(|sensor| bits(&mut simulation, sensor));
    let (mut simulation, rover) = with_one(3);
    let wanted = ["gps", "late"].map(|name| simulation.mount(rover, name, here, 10.0, good()));
    let wanted = wanted.map(|gps| bits(&mut simulation, gps.expect("it can be mounted")));
    assert_eq!(found, wanted);
}

#[test]
fn a_rate_moves_to_the_nearest_that_fits() {
    let (mut simulation, rover) = with_one(1);
    let here = Transform3::identity();
    for (hz, millis) in [
        (100.0, 10),
        (104.0, 10),
        (48.0, 20),
        (10.3, 100),
        (0.1, 10_000),
    ] {
        let gps = simulation.mount(rover, &hz.to_string(), here, hz, Gps::default());
        let gps = gps.expect("it can be mounted");
        let interval = simulation.interval(gps);
        assert_eq!(interval, Some(Duration::from_millis(millis)), "{hz}");
        let steps = 2 * usize::try_from(millis / 10).expect("it is a number of steps");
        assert_eq!(listen(&mut simulation, gps, steps).len(), 2);
    }
}

#[test]
fn a_report_gives_no_reading_to_who_asks_for_something_else() {
    let (mut simulation, rover) = with_one(1);
    let here = Transform3::identity();
    let gps = simulation.mount(rover, "gps", here, 100.0, Gps::default());
    let gps = gps.expect("it can be mounted");
    // The id of a sensor in another simulation: the same number, and another
    // type.
    let (mut other, rover) = with_one(1);
    for _ in 0..3 {
        other.step().expect("nothing is wrong");
    }
    let frame = SensorFrame::Own;
    let probe = other.mount(rover, "probe", here, 100.0, Probe { frame });
    let probe = probe.expect("it can be mounted");
    assert_eq!(gps.index(), probe.index());

    let report = simulation.step().expect("nothing is wrong").clone();
    assert_eq!(report.readings_of(gps).count(), 1);
    assert_eq!(report.readings_of(probe).count(), 0);
    let (index, reading) = &report.readings[0];
    assert_eq!((*index, report.readings.len()), (0, 1));
    assert_eq!(PositionFix::from_reading(&reading.value), {
        report.readings_of(gps).next().map(|fix| fix.value)
    });
    // And the next step begins with none.
    other.step().expect("nothing is wrong");
    let report = other.step().expect("nothing is wrong");
    assert_eq!(report.readings.len(), 1);
    assert_eq!(other.interval(probe), Some(STEP));
}

/// Gives the number of its reading, and at some of them none or something
/// that is not valid.
struct Moody;

impl Sensor for Moody {
    type Output = Reading;
    type State = u32;

    fn sense(&self, count: &mut u32, _: &Scene, _: &mut Rng) -> Result<Option<Reading>> {
        *count += 1;
        match *count {
            2 => Ok(None),
            5 => Ok(Some(vec![f64::NAN].into())),
            n => Ok(Some(vec![f64::from(n)].into())),
        }
    }
}

#[test]
fn a_sensor_can_have_nothing_to_tell_but_nothing_that_is_not_valid() {
    let (mut simulation, rover) = with_one(1);
    let here = Transform3::identity();
    let moody = simulation.mount(rover, "moody", here, 100.0, Moody);
    let heard = listen(&mut simulation, moody.expect("it can be mounted"), 4);
    let wanted: [Reading; 3] = [1.0, 3.0, 4.0].map(|number| vec![number].into());
    assert_eq!(heard, wanted);
    let failed = simulation.step().expect_err("it is not valid");
    assert_eq!(
        failed.to_string(),
        "number 1 of `numbers` is NaN, and must be finite"
    );
    assert_eq!(simulation.step().err(), Some(Error::StoppedHalfway));
}

/// Breaks after so many calls of `follow`, or so many of `sense`.
struct Breaks {
    follows: u32,
    senses: u32,
}

impl Sensor for Breaks {
    type Output = Vec<f64>;
    type State = [u32; 2];

    fn follow(&self, [follows, _]: &mut [u32; 2], _: &Scene, _: &mut Rng) -> Result<()> {
        *follows += 1;
        fails_if("follow", *follows > self.follows)
    }

    fn sense(&self, count: &mut [u32; 2], _: &Scene, _: &mut Rng) -> Result<Option<Vec<f64>>> {
        count[1] += 1;
        fails_if("read", count[1] > self.senses)?;
        Ok(None)
    }
}

fn fails_if(what: &'static str, it_does: bool) -> Result<()> {
    let who = "a broken sensor";
    match it_does {
        true => Err(Error::CannotObey { who, what }),
        false => Ok(()),
    }
}

#[test]
fn a_sensor_that_fails_ends_the_simulation() {
    // It reads in every other step.
    for (follows, senses, steps, what) in [(3, 9, 3, "follow"), (9, 2, 5, "read")] {
        let (mut simulation, rover) = with_one(1);
        let hz = 0.5 / STEP.as_secs::<f64>();
        let breaks = Breaks { follows, senses };
        let mounted = simulation.mount(rover, "breaks", Transform3::identity(), hz, breaks);
        mounted.expect("it can be mounted");
        for _ in 0..steps {
            simulation.step().expect("nothing is wrong yet");
        }
        let who = "a broken sensor";
        let wanted = Error::CannotObey { who, what };
        assert_eq!(simulation.step().err(), Some(wanted));
        assert_eq!(simulation.step().err(), Some(Error::StoppedHalfway));
    }
}

#[test]
fn settings_that_make_no_sense_are_refused() {
    let (mut simulation, rover) = with_one(1);
    let here = Transform3::identity();
    let mut refused = |gps: Gps| {
        let refused = simulation.mount(rover, "gps", here, 10.0, gps);
        refused.expect_err("it makes no sense").to_string()
    };
    let perfect = Gps::<f64>::perfect;
    let level_noise = -0.1;
    assert_eq!(
        refused(Gps {
            level_noise,
            ..perfect()
        }),
        "number 1 of `level_noise` is -0.1, and must be zero or more"
    );
    let height_noise = f64::NAN;
    assert_eq!(
        refused(Gps {
            height_noise,
            ..perfect()
        }),
        "number 1 of `height_noise` is NaN, and must be finite"
    );
    let [one, two] = [1, 2].map(|seconds| Time::from_nanos(seconds * 1_000_000_000));
    let mut without = |outage| {
        // After one that makes sense.
        let outages = vec![Outage::During { from: one, to: two }, outage];
        refused(Gps {
            outages,
            ..perfect()
        })
    };
    assert_eq!(
        without(Outage::During { from: two, to: one }),
        "what begins at 2 s ends at that time or later, and not at 1 s"
    );
    let (low, high) = (Point3::new(0.0, 1.0, 0.0), Point3::new(5.0, 0.5, 3.0));
    assert_eq!(
        without(Outage::Inside { low, high }),
        "number 2 of `high - low` is -0.5, and must be zero or more"
    );
    let high = Point3::new(5.0, 2.0, f64::INFINITY);
    assert_eq!(
        without(Outage::Inside { low, high }),
        "number 3 of `high` is inf, and must be finite"
    );
}
