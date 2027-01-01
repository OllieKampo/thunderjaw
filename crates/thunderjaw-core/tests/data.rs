//! The shared data, stored and read back in the formats that hold it: TOML
//! as in the scenario files, postcard as in the logs and the messages of
//! `link`, and JSON as other programs like it.
#![cfg(feature = "serde")]

use serde::{Serialize, de::DeserializeOwned};
use std::fmt::Debug;
use thunderjaw_core::{Action, ClockCommand, Command, RobotId};
use thunderjaw_core::{CameraIntrinsics, DepthImage, Duration, LaserScan};
use thunderjaw_core::{CellState, Shape, Solid};
use thunderjaw_core::{Detection, ImuNoise, ImuSample, PositionFix, TrackId, TrackedObject};
use thunderjaw_core::{Float, Matrix, Odometry, Path, Rotation, Transform3, Twist3, Vector3};
use thunderjaw_core::{JointCommand, JointState, Point3, PointCloud, VelocityCommand};
use thunderjaw_core::{Measurement, Reading};

fn read<V: DeserializeOwned>(text: &str) -> Result<V, String> {
    toml::from_str(text).map_err(|error| error.message().to_owned())
}

/// Why this text is refused.
fn refused<V: DeserializeOwned + Debug>(text: &str) -> String {
    read::<V>(text).expect_err("it is not valid")
}

/// Stores a value in each format and reads it back. Gives the TOML.
fn comes_back<V: Serialize + DeserializeOwned + Debug>(value: &V) -> String {
    // Not with `==`, for which NaN is not itself and zero is minus zero.
    // Printed, no two numbers look the same.
    let same =
        |found: V, format| assert_eq!(format!("{found:?}"), format!("{value:?}"), "{format}");
    let text = toml::to_string(value).expect("it can be written");
    same(read(&text).expect("it can be read"), "TOML");
    let json = serde_json::to_string(value).expect("it can be written");
    same(serde_json::from_str(&json).expect("it can be read"), "JSON");
    let bytes = postcard::to_allocvec(value).expect("it can be written");
    same(
        postcard::from_bytes(&bytes).expect("it can be read"),
        "postcard",
    );
    text
}

/// Fails unless a cast from `f32` to `f64` changes no number and puts each
/// where it was, and the cast back does the same.
macro_rules! assert_casts {
    ($value:expr, $name:ident) => {
        let single: $name<f32> = $value;
        let double: $name<f64> = single.cast();
        assert_eq!(double.validate(), Ok(()));
        // By name, for there and back alone would not show two parts that
        // changed places.
        let single_parts = serde_json::to_value(&single).expect("it can be written");
        let double_parts = serde_json::to_value(&double).expect("it can be written");
        assert_eq!(double_parts, single_parts);
        let back: $name<f32> = double.cast();
        assert_eq!(format!("{back:?}"), format!("{single:?}"));
    };
}

/// A number whose digits are as untidy as they get, near this one.
fn untidy<T: Float>(near: f64) -> T {
    T::lit(near) + T::lit(0.1) / T::lit(3.0)
}

fn pose<T: Float>() -> Transform3<T> {
    let turn = Rotation::from_euler_angles(untidy(0.1), untidy(-0.2), untidy(0.3));
    Transform3::new(turn, Vector3::new(untidy(1.0), untidy(-2.0), T::lit(-0.0)))
}

/// A covariance with variance in two directions only.
fn covariance<const N: usize, T: Float>() -> Matrix<T, N, N> {
    let part =
        Matrix::<T, N, 2>::from_fn(|row, column| untidy(0.1 * (row * 2) as f64 - column as f64));
    part * part.transpose()
}

fn odometry<T: Float>() -> Odometry<T> {
    Odometry {
        pose: pose(),
        twist: Twist3::planar(untidy(0.5), T::zero(), untidy(-0.1)),
        twist_covariance: covariance(),
    }
}

fn command<T: Float>() -> VelocityCommand<T> {
    VelocityCommand {
        forward: untidy(0.5),
        sideways: untidy(-0.1),
        up: T::zero(),
        turn: untidy(0.2),
    }
}

fn path<T: Float>(speeds: Option<Vec<T>>) -> Path<T> {
    let poses = vec![Transform3::identity(), pose(), pose().inverse()];
    Path { poses, speeds }
}

#[test]
fn motion_comes_back() {
    fn check<T: Float>() {
        comes_back(&odometry::<T>());
        comes_back(&command::<T>());
        comes_back(&path::<T>(None));
        comes_back(&path::<T>(Some(vec![T::zero(), untidy(0.5), untidy(1.0)])));
        comes_back(&Path::<T>::default());
    }
    check::<f32>();
    check::<f64>();
    assert_casts!(command(), VelocityCommand);
    // Not turned, for a cast brings the length of a rotation back to 1, and
    // that can change its last digit.
    let level = Transform3::from_translation(untidy(1.0), untidy(-2.0), -0.0);
    let mut start = odometry();
    start.pose = level;
    assert_casts!(start, Odometry);
    let mut way = path(Some(vec![0.1, 0.2, 0.3]));
    way.poses = vec![level; 3];
    assert_casts!(way, Path);
}

/// One command of every kind.
fn commands<T: Float>() -> [Command<T>; 6] {
    let tell = |action| Command::Robot {
        robot: RobotId(300),
        action,
    };
    [
        tell(Action::Velocity(command())),
        tell(Action::Stop),
        Command::Clock(ClockCommand::Pause),
        Command::Clock(ClockCommand::Resume),
        Command::Clock(ClockCommand::Advance(Duration::from_nanos(20_000_001))),
        Command::Clock(ClockCommand::Speed(untidy(0.5))),
    ]
}

#[test]
fn commands_come_back() {
    fn check<T: Float>() {
        commands::<T>().iter().for_each(|command| {
            comes_back(command);
        });
    }
    check::<f32>();
    check::<f64>();
    for command in commands() {
        assert_casts!(command, Command);
    }
    assert_casts!(Action::Velocity(command()), Action);
    assert_casts!(Action::Stop, Action);
}

#[test]
fn an_older_log_still_says_the_same() {
    // The bytes hold the place of each kind in its list. If this fails, a kind
    // was put before another, and every stored log would be misread.
    let robot = RobotId(3);
    let velocity = VelocityCommand {
        turn: 1.0_f32,
        ..Default::default()
    };
    let action = Action::Velocity(velocity);
    let one = 1.0_f32.to_le_bytes();
    let half = 0.5_f64.to_le_bytes();
    let check = |command: Command<f32>, bytes: &[u8]| {
        assert_eq!(postcard::to_allocvec(&command).unwrap(), bytes);
        assert_eq!(postcard::from_bytes(bytes), Ok(command));
    };
    let clock = |command, bytes: &[u8]| check(Command::Clock(command), bytes);

    let bytes = [&[0, 3, 0][..], &[0; 12], &one].concat();
    check(Command::Robot { robot, action }, &bytes);
    let action = Action::Stop;
    check(Command::Robot { robot, action }, &[0, 3, 1]);
    clock(ClockCommand::Pause, &[1, 0]);
    clock(ClockCommand::Resume, &[1, 1]);
    let advance = ClockCommand::Advance(Duration::from_nanos(5));
    clock(advance, &[1, 2, 10]);
    let bytes = [&[1, 3][..], &half].concat();
    clock(ClockCommand::Speed(0.5), &bytes);
}

#[test]
fn a_script_says_what_a_robot_should_do() {
    #[derive(serde::Deserialize, Debug)]
    #[serde(bound = "")]
    struct Entry<T: Float> {
        order: Action<T>,
    }

    fn check<T: Float>() {
        // As the design writes them in a scenario file.
        let entry: Entry<T> = read("order = { velocity = { forward = 0.5, turn = 0.5 } }").unwrap();
        let half = T::lit(0.5);
        let wanted = VelocityCommand {
            forward: half,
            turn: half,
            ..Default::default()
        };
        assert_eq!(entry.order, Action::Velocity(wanted));
        let entry: Entry<T> = read("order = \"stop\"").unwrap();
        assert_eq!(entry.order, Action::Stop);

        for (order, wanted) in [
            (
                "\"go\"",
                "unknown variant `go`, expected `velocity` or `stop`",
            ),
            (
                "{ velocity = { forwards = 1 } }",
                "unknown field `forwards`",
            ),
            ("{ velocity = { turn = nan } }", "number 1 of `turn` is NaN"),
        ] {
            let found = refused::<Entry<T>>(&format!("order = {order}"));
            assert!(found.starts_with(wanted), "{found}");
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn commands_are_checked_as_they_are_read() {
    let found: Command = read("clock = { speed = 2 }").unwrap();
    assert_eq!(found, Command::Clock(ClockCommand::Speed(2.0)));
    let found: Command = read("robot = { robot = 1, action = \"stop\" }").unwrap();
    let (robot, action) = (RobotId(1), Action::Stop);
    assert_eq!(found, Command::Robot { robot, action });
    for (text, wanted) in [
        (
            "clock = { speed = 0 }",
            "number 1 of `speed` is 0, and must be above zero",
        ),
        (
            "clock = { speed = inf }",
            "number 1 of `speed` is inf, and must be finite",
        ),
        (
            "clock = { advance = -1 }",
            "number 1 of `advance` is -1, and must be zero or more",
        ),
        ("clock = \"stop\"", "unknown variant `stop`"),
        ("time = \"pause\"", "unknown variant `time`"),
        ("robot = { action = \"stop\" }", "missing field `robot`"),
    ] {
        let found = refused::<Command>(text);
        assert!(found.starts_with(wanted), "{found}");
    }
    let more = "{\"robot\": {\"robot\": 1, \"action\": \"stop\", \"when\": 2}}";
    let found = serde_json::from_str::<Command>(more).expect_err("it is not valid");
    assert!(
        found.to_string().starts_with("unknown field `when`"),
        "{found}"
    );
}

fn imu<T: Float>() -> ImuSample<T> {
    ImuSample {
        angular_velocity: Vector3::new(untidy(0.1), untidy(-0.2), T::zero()),
        acceleration: Vector3::new(untidy(0.0), untidy(0.3), untidy(9.8)),
    }
}

fn noise<T: Float>() -> ImuNoise<T> {
    ImuNoise {
        density: untidy(1e-3),
        bias_walk: T::zero(),
        start_bias: untidy(1e-2),
    }
}

fn fix<T: Float>() -> PositionFix<T> {
    PositionFix {
        position: Point3::new(untidy(100.0), untidy(-20.0), untidy(3.0)),
        covariance: covariance(),
    }
}

fn detection<T: Float>() -> Detection<T> {
    Detection {
        position: Point3::new(untidy(4.0), untidy(-1.0), untidy(0.5)),
        covariance: covariance(),
    }
}

fn object<T: Float>() -> TrackedObject<T> {
    TrackedObject {
        id: TrackId(u32::MAX),
        position: Point3::new(untidy(4.0), untidy(-1.0), T::zero()),
        velocity: Vector3::new(untidy(-1.0), untidy(0.5), T::zero()),
        covariance: covariance(),
    }
}

#[test]
fn small_readings_come_back() {
    fn check<T: Float>() {
        comes_back(&imu::<T>());
        comes_back(&noise::<T>());
        comes_back(&fix::<T>());
        comes_back(&detection::<T>());
        let text = comes_back(&object::<T>());
        assert!(text.starts_with("id = 4294967295\n"), "{text}");
        // As a detection from another frame is, too.
        comes_back(&detection::<T>().to_parent(&pose()));
    }
    check::<f32>();
    check::<f64>();
    assert_casts!(imu(), ImuSample);
    assert_casts!(noise(), ImuNoise);
    assert_casts!(fix(), PositionFix);
    assert_casts!(detection(), Detection);
    assert_casts!(object(), TrackedObject);
}

#[test]
fn small_readings_are_checked_as_they_are_read() {
    fn check<T: Float>() {
        let found = refused::<ImuNoise<T>>("density = 0.1\nbias_walk = -1\nstart_bias = 0");
        assert_eq!(
            found,
            "number 1 of `bias_walk` is -1, and must be zero or more"
        );
        let found = refused::<ImuNoise<T>>("density = 0.1\nbias_walk = 1");
        assert!(found.starts_with("missing field `start_bias`"), "{found}");
        let found =
            refused::<ImuSample<T>>("angular_velocity = [0, 0, 0]\nacceleration = [0, nan, 0]");
        assert!(
            found.starts_with("number 2 of `acceleration` is NaN,"),
            "{found}"
        );
        // The covariance is written column after column.
        let bad = "position = [1, 2, 3]\ncovariance = [1, 0, 0, 0.5, 1, 0, 0, 0, 1]";
        for found in [refused::<PositionFix<T>>(bad), refused::<Detection<T>>(bad)] {
            assert!(
                found.contains("which 0.5 at row 1, column 2 breaks"),
                "{found}"
            );
        }
        let text = toml::to_string(&object::<T>()).unwrap();
        let bad = text.replace("velocity = [", "velocity = [inf, 0, 0] # ");
        let found = refused::<TrackedObject<T>>(&bad);
        assert!(
            found.starts_with("number 1 of `velocity` is inf,"),
            "{found}"
        );
    }
    check::<f32>();
    check::<f64>();
}

/// A scan with every kind of range there is.
fn scan<T: Float>() -> LaserScan<T> {
    let (hole, near, lost) = (T::INFINITY, -T::INFINITY, T::lit(f64::NAN));
    LaserScan {
        start_angle: untidy(-1.6),
        angle_step: untidy(0.0),
        min_range: untidy(0.1),
        max_range: untidy(12.0),
        ranges: vec![untidy(1.0), hole, near, lost, untidy(0.1), untidy(12.0)],
        sweep: Duration::from_millis(100),
    }
}

fn camera<T: Float>() -> CameraIntrinsics<T> {
    CameraIntrinsics {
        width: 3,
        height: 2,
        focal: [untidy(50.0), untidy(40.0)],
        centre: [untidy(1.0), untidy(0.5)],
    }
}

fn image<T: Float>() -> DepthImage<T> {
    DepthImage {
        camera: camera(),
        depths: scan().ranges,
    }
}

#[test]
fn ranges_come_back() {
    fn check<T: Float>() {
        comes_back(&scan::<T>());
        comes_back(&camera::<T>());
        comes_back(&image::<T>());
    }
    check::<f32>();
    check::<f64>();
    assert_casts!(scan(), LaserScan);
    assert_casts!(camera(), CameraIntrinsics);
    assert_casts!(image(), DepthImage);
}

#[test]
fn a_range_that_is_no_distance_is_a_text_that_people_can_read() {
    fn check<T: Float>() {
        let ranges = "ranges = [1.0, \"Infinity\", \"-Infinity\", \"NaN\"]";
        let mut stored = scan::<T>();
        stored.min_range = T::zero();
        stored.ranges.truncate(4);
        stored.ranges[0] = T::one();
        let text = comes_back(&stored);
        assert!(text.contains(ranges), "{text}");
        let json = serde_json::to_string(&stored).unwrap();
        let wanted = "\"ranges\":[1.0,\"Infinity\",\"-Infinity\",\"NaN\"]";
        assert!(json.contains(wanted), "{json}");
        let same = |found: LaserScan<T>| assert_eq!(format!("{found:?}"), format!("{stored:?}"));
        // TOML's own words, and a whole number, are understood as well.
        same(read(&text.replace(ranges, "ranges = [1, inf, -inf, nan]")).unwrap());
        same(read(&text.replace(ranges, "ranges = [1, +inf, \"-Infinity\", -nan]")).unwrap());
        // A binary file holds the numbers themselves, each in its own size.
        let mut empty = stored.clone();
        empty.ranges.clear();
        let size = |scan: &LaserScan<T>| postcard::to_allocvec(scan).unwrap().len();
        assert_eq!(size(&stored) - size(&empty), 4 * size_of::<T>());

        // What `serde_json` makes of the three by itself says nothing.
        let bad = json.replace("\"NaN\"", "null");
        let found = serde_json::from_str::<LaserScan<T>>(&bad).expect_err("it says nothing");
        let wanted = "expected a number, \"Infinity\", \"-Infinity\" or \"NaN\"";
        assert!(found.to_string().contains(wanted), "{found}");
        let found = refused::<LaserScan<T>>(&text.replace("\"NaN\"", "\"lost\""));
        assert!(
            found.contains(wanted) && found.contains("\"lost\""),
            "{found}"
        );
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn ranges_are_checked_as_they_are_read() {
    fn check<T: Float>() {
        let file = |more| {
            format!("start_angle = 0\nangle_step = 0.1\nmin_range = 0.5\nmax_range = 9\n{more}")
        };
        // The beams of a scan that says no more were all taken at once.
        let found: LaserScan<T> = read(&file("ranges = [0.5, 9]")).unwrap();
        assert_eq!(found.sweep, Duration::ZERO);
        assert_eq!(found.ranges, [T::lit(0.5), T::lit(9.0)]);
        let found = refused::<LaserScan<T>>(&file("ranges = [1, 0]"));
        let wanted = "number 2 of `ranges` is 0, and must be from `min_range` to `max_range`, \
                      or infinity, minus infinity or NaN";
        assert_eq!(found, wanted);
        let found = refused::<LaserScan<T>>(&file("ranges = []\nsweeps = 0.1"));
        assert!(found.starts_with("unknown field `sweeps`"), "{found}");
        let found = refused::<LaserScan<T>>(&file("ranges = []\nsweep = -0.1"));
        assert!(found.starts_with("number 1 of `sweep` is -0.1,"), "{found}");

        let file = |focal, depths| {
            format!(
                "depths = [{depths}]\n[camera]\nwidth = 2\nheight = 1\n\
                 focal = [{focal}, 50]\ncentre = [0.5, 0]"
            )
        };
        assert!(read::<DepthImage<T>>(&file("50", "1, inf")).is_ok());
        let found = refused::<DepthImage<T>>(&file("50", "1"));
        assert_eq!(
            found,
            "`depths` holds 1 and must hold 2, one for each pixel"
        );
        let found = refused::<DepthImage<T>>(&file("0", "1, 1"));
        assert_eq!(found, "number 1 of `focal` is 0, and must be above zero");
    }
    check::<f32>();
    check::<f64>();
}

/// One reading of every kind.
fn readings<T: Float>() -> [Reading<T>; 5] {
    [
        odometry().into(),
        imu().into(),
        fix().into(),
        scan().into(),
        vec![untidy(0.1), T::lit(-0.0), untidy(-3.0)].into(),
    ]
}

#[test]
fn readings_of_any_sensor_come_back() {
    fn check<T: Float>() {
        for reading in readings::<T>() {
            comes_back(&reading);
        }
        comes_back(&Reading::<T>::Numbers(Vec::new()));
        // A list of them, as a log holds it.
        let bytes = postcard::to_allocvec(&readings::<T>()[..]).expect("it can be written");
        let back: Vec<Reading<T>> = postcard::from_bytes(&bytes).expect("it can be read");
        assert_eq!(format!("{back:?}"), format!("{:?}", readings::<T>()));
    }
    check::<f32>();
    check::<f64>();
    for mut reading in readings() {
        // Level, for a cast can change the last digit of a turn.
        if let Reading::Odometry(odometry) = &mut reading {
            odometry.pose = Transform3::from_translation(untidy(1.0), untidy(-2.0), -0.0);
        }
        assert_casts!(reading.clone(), Reading);
    }
}

#[test]
fn a_reading_comes_back_as_the_type_it_was_and_as_no_other() {
    fn check<T: Float>() {
        /// Which of the readings are of this type, and what they then are.
        fn of<M: Measurement<T> + Debug, T: Float>() -> Vec<(usize, String)> {
            let readings = readings::<T>();
            let found = readings.iter().enumerate();
            let found = found.filter_map(|(i, reading)| Some((i, M::from_reading(reading)?)));
            found
                .map(|(i, reading)| (i, format!("{reading:?}")))
                .collect()
        }
        assert_eq!(
            of::<Odometry<T>, T>(),
            [(0, format!("{:?}", odometry::<T>()))]
        );
        assert_eq!(of::<ImuSample<T>, T>(), [(1, format!("{:?}", imu::<T>()))]);
        assert_eq!(
            of::<PositionFix<T>, T>(),
            [(2, format!("{:?}", fix::<T>()))]
        );
        assert_eq!(of::<LaserScan<T>, T>(), [(3, format!("{:?}", scan::<T>()))]);
        let numbers = [untidy::<T>(0.1), T::lit(-0.0), untidy(-3.0)];
        assert_eq!(of::<Vec<T>, T>(), [(4, format!("{numbers:?}"))]);
        let all = readings::<T>().map(|reading| format!("{reading:?}"));
        assert!(
            of::<Reading<T>, T>()
                .into_iter()
                .eq(all.into_iter().enumerate())
        );
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_log_of_readings_keeps_the_place_of_each_kind() {
    // As with the commands: a kind that is put before another would change
    // what every stored log says.
    for (place, reading) in (0..).zip(readings::<f32>()) {
        let inside = match &reading {
            Reading::Odometry(reading) => postcard::to_allocvec(reading),
            Reading::Imu(reading) => postcard::to_allocvec(reading),
            Reading::Position(reading) => postcard::to_allocvec(reading),
            Reading::Scan(reading) => postcard::to_allocvec(reading),
            Reading::Numbers(numbers) => postcard::to_allocvec(numbers),
            other => panic!("{other:?} has no place here yet"),
        };
        let wanted = [vec![place], inside.expect("it can be written")].concat();
        assert_eq!(postcard::to_allocvec(&reading), Ok(wanted));
    }
}

#[test]
fn readings_are_checked_as_they_are_read_and_when_asked() {
    fn check<T: Float>() {
        for reading in readings::<T>() {
            assert_eq!(reading.validate(), Ok(()));
        }
        let found: Reading<T> = read("numbers = [1, -0.5]").unwrap();
        assert_eq!(found, Reading::Numbers(vec![T::one(), T::lit(-0.5)]));
        for (text, wanted) in [
            (
                "numbers = [1.0, nan]",
                "number 2 of `numbers` is NaN, and must be finite",
            ),
            (
                "imu = { angular_velocity = [0.0, 0.0, inf], acceleration = [0.0, 0.0, 0.0] }",
                "number 3 of `angular_velocity` is inf, and must be finite",
            ),
            (
                "sonar = [1.0]",
                "unknown variant `sonar`, expected one of `odometry`, `imu`, `position`, `scan`, \
                 `numbers`",
            ),
        ] {
            let found = refused::<Reading<T>>(text);
            assert!(found.starts_with(wanted), "{found}");
        }

        // Each kind, with a number that is not valid in it.
        let (nan, [odometry, imu, fix, scan, _]) = (T::lit(f64::NAN), readings::<T>());
        let mut wrong = [odometry, imu, fix, scan, vec![T::zero(), nan].into()];
        for reading in &mut wrong {
            match reading {
                Reading::Odometry(reading) => reading.twist.linear.x = nan,
                Reading::Imu(reading) => reading.acceleration.y = nan,
                Reading::Position(reading) => reading.position.z = nan,
                Reading::Scan(reading) => reading.max_range = nan,
                _ => {}
            }
            assert!(reading.validate().is_err(), "{reading:?}");
        }
    }
    check::<f32>();
    check::<f64>();
}

fn cloud<T: Float>() -> PointCloud<T> {
    let point = |x: f64| Point3::new(untidy(x), untidy(-0.5), untidy(0.2));
    PointCloud {
        points: vec![point(1.0), point(2.0)],
        normals: Some(vec![pose().rotation * Vector3::x(), Vector3::zeros()]),
        intensity: Some(vec![untidy(200.0), T::zero()]),
        ages: Some(vec![untidy(0.0), T::zero()]),
        seen_from: point(0.0),
    }
}

fn joints<T: Float>() -> JointState<T> {
    JointState {
        positions: vec![untidy(0.0), untidy(-7.0)],
        velocities: vec![untidy(3.0), T::zero()],
        efforts: vec![untidy(-20.0), untidy(0.1)],
    }
}

fn targets<T: Float>() -> JointCommand<T> {
    JointCommand::Targets {
        positions: joints().positions,
        feed_forward: Some(joints().efforts),
    }
}

#[test]
fn clouds_and_joints_come_back() {
    fn check<T: Float>() {
        comes_back(&cloud::<T>());
        comes_back(&PointCloud::new(cloud::<T>().points));
        comes_back(&PointCloud::<T>::default());
        comes_back(&joints::<T>());
        let mut bare = joints::<T>();
        bare.velocities.clear();
        bare.efforts.clear();
        comes_back(&bare);
        comes_back(&targets::<T>());
        let positions = vec![T::one(), T::zero()];
        let feed_forward = None;
        let text = comes_back(&JointCommand::Targets {
            positions,
            feed_forward,
        });
        assert_eq!(text, "[targets]\npositions = [1.0, 0.0]\n");
        let text = comes_back(&JointCommand::Torques(vec![T::one(), T::zero()]));
        assert_eq!(text, "torques = [1.0, 0.0]\n");
    }
    check::<f32>();
    check::<f64>();
    assert_casts!(cloud(), PointCloud);
    assert_casts!(joints(), JointState);
    assert_casts!(targets(), JointCommand);
    assert_casts!(JointCommand::Torques(vec![0.1, -0.3]), JointCommand);
}

#[test]
fn clouds_and_joints_are_checked_as_they_are_read() {
    fn check<T: Float>() {
        let found: PointCloud<T> = read("points = [[1, 2, 3]]").unwrap();
        let [one, two, three] = [1.0, 2.0, 3.0].map(T::lit);
        assert_eq!(found, PointCloud::new(vec![Point3::new(one, two, three)]));
        for (text, wanted) in [
            (
                "ages = []",
                "`ages` holds 0 and must hold 1, one for each point",
            ),
            (
                "normals = [[0, 0, 2]]",
                "number 1 of `normals` is 2, and must be 1 or 0 long",
            ),
            ("intensities = [1]", "unknown field `intensities`"),
        ] {
            let found = refused::<PointCloud<T>>(&format!("points = [[1, 2, 3]]\n{text}"));
            assert!(found.starts_with(wanted), "{found}");
        }

        let found: JointState<T> = read("positions = [1]\nefforts = [2]").unwrap();
        assert_eq!((found.velocities, found.efforts), (vec![], vec![two]));
        let found = refused::<JointState<T>>("positions = [1]\nefforts = [1, 2]");
        assert_eq!(
            found,
            "`efforts` holds 2 and must hold 1, one for each joint"
        );
        let found = refused::<JointState<T>>("positions = [1]\neffort = [1]");
        assert!(found.starts_with("unknown field `effort`"), "{found}");

        let found = refused::<JointCommand<T>>("torques = [1, nan]");
        assert!(
            found.starts_with("number 2 of `torques` is NaN,"),
            "{found}"
        );
        // TOML finds this one by itself.
        let json = r#"{"targets": {"positions": [1], "feedforward": [1]}}"#;
        let found = serde_json::from_str::<JointCommand<T>>(json).expect_err("it is misspelt");
        assert!(
            found.to_string().contains("unknown field `feedforward`"),
            "{found}"
        );
        let found = refused::<JointCommand<T>>("targets = { positions = [1], feed_forward = [] }");
        assert!(
            found.contains("`feed_forward` holds 0 and must hold 1,"),
            "{found}"
        );
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_command_says_only_what_is_not_zero() {
    fn check<T: Float>() {
        let found: VelocityCommand<T> = read("forward = 0.5\nturn = 1").unwrap();
        let wanted = VelocityCommand {
            forward: T::lit(0.5),
            turn: T::one(),
            ..Default::default()
        };
        assert_eq!(found, wanted);
        assert_eq!(read(""), Ok(VelocityCommand::<T>::default()));
        let found = refused::<VelocityCommand<T>>("foward = 0.5");
        assert!(found.starts_with("unknown field `foward`"), "{found}");
        let found = refused::<VelocityCommand<T>>("up = nan");
        assert!(found.starts_with("number 1 of `up` is NaN,"), "{found}");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn motion_is_checked_as_it_is_read() {
    fn check<T: Float>() {
        let at = |x| format!("{{ rotation = [0, 0, 0, 1], translation = [{x}, 0, 0] }}");
        let file = |more| format!("poses = [{}, {}]\n{more}", at("0"), at("2.5"));
        let found: Path<T> = read(&file("speeds = [1, 0.5]")).unwrap();
        assert_eq!(found.poses[1].translation.x, T::lit(2.5));
        assert_eq!(found.speeds, Some(vec![T::one(), T::lit(0.5)]));
        assert_eq!(read::<Path<T>>(&file("")).unwrap().speeds, None);
        let found = refused::<Path<T>>(&file("speeds = [1]"));
        assert_eq!(found, "`speeds` holds 1 and must hold 2, one for each pose");
        let found = refused::<Path<T>>(&file("speed = [1, 0.5]"));
        assert!(found.starts_with("unknown field `speed`"), "{found}");
        let found = refused::<Path<T>>(&format!("poses = [{}]", at("inf")));
        assert!(found.contains("of `translation` is inf"), "{found}");

        let text = toml::to_string(&odometry::<T>()).unwrap();
        let start = text.find("twist_covariance = [").unwrap();
        let end = start + text[start..].find(']').unwrap() + 1;
        let zeros = format!("twist_covariance = [-1, {}0]", "0, ".repeat(34));
        let bad = text.replace(&text[start..end], &zeros);
        let found = refused::<Odometry<T>>(&bad);
        assert!(
            found.contains("which -1 at row 1, column 1 breaks"),
            "{found}"
        );
    }
    check::<f32>();
    check::<f64>();
}

/// A solid of each shape, turned and not at the origin.
fn solids<T: Float>() -> [Solid<T>; 4] {
    let (radius, height) = (untidy(0.2), untidy(1.5));
    let size = Vector3::new(untidy(4.0), untidy(0.1), untidy(1.0));
    let shapes = [
        Shape::Box { size },
        Shape::Sphere { radius },
        Shape::Cylinder { radius, height },
        Shape::Capsule { radius, height },
    ];
    shapes.map(|shape| Solid { shape, at: pose() })
}

#[test]
fn solids_come_back() {
    fn check<T: Float>() {
        let names = ["box", "sphere", "cylinder", "capsule"];
        for (solid, name) in solids::<T>().iter().zip(names) {
            let text = comes_back(solid);
            assert!(text.starts_with(&format!("[shape.{name}]\n")), "{text}");
        }
    }
    check::<f32>();
    check::<f64>();
    for mut solid in solids() {
        assert_casts!(solid.shape, Shape);
        solid.at.rotation = Rotation::identity();
        assert_casts!(solid, Solid);
    }

    let states = [CellState::Free, CellState::Occupied, CellState::Unknown];
    let text = serde_json::to_string(&states).unwrap();
    assert_eq!(text, r#"["free","occupied","unknown"]"#);
    assert_eq!(
        serde_json::from_str::<[CellState; 3]>(&text).unwrap(),
        states
    );
}

#[test]
fn solids_are_checked_as_they_are_read() {
    fn check<T: Float>() {
        let at = "at = { rotation = [0, 0, 0, 1], translation = [2, 1.5, 0.5] }";
        let wall = format!("shape = {{ box = {{ size = [4, 0.5, 1] }} }}\n{at}");
        let [zero, one, two] = [0.0, 1.0, 2.0].map(T::lit);
        let size = [T::lit(4.0), T::lit(0.5), one];
        let wanted = Solid::block(size, two, T::lit(1.5), zero);
        assert_eq!(read(&wall), Ok(wanted));
        for (shape, wanted) in [
            (
                "box = { size = [4, 0, 1] }",
                "number 2 of `size` is 0, and must be above zero",
            ),
            ("sphere = { radius = nan }", "number 1 of `radius` is NaN,"),
            (
                "capsule = { radius = 1, height = 1.5 }",
                "number 1 of `height` is 1.5, and must be twice the radius or more",
            ),
            (
                "sphere = { radius = 1, height = 1 }",
                "unexpected keys in table: height",
            ),
            ("cone = { radius = 1 }", "unknown variant `cone`"),
        ] {
            let found = refused::<Solid<T>>(&format!("shape = {{ {shape} }}\n{at}"));
            assert!(found.starts_with(wanted), "{found}");
        }
        let found = refused::<Solid<T>>(&format!("{wall}\ncolour = 3"));
        assert!(found.starts_with("unknown field `colour`"), "{found}");
        let json = r#"{"sphere": {"radius": 1, "height": 1}}"#;
        let found = serde_json::from_str::<Shape<T>>(json).expect_err("a ball has no height");
        assert!(
            found.to_string().starts_with("unknown field `height`"),
            "{found}"
        );
    }
    check::<f32>();
    check::<f64>();
}
