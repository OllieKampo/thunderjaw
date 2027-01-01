//! What a world answers, where robots go in it and what their sensors read is
//! the same on every platform, to the last bit. CI runs this on Linux, macOS and Windows, on
//! Intel and on ARM.
//!
//! The bits of a question's answers are folded into one number, which is
//! compared with the one stored here.

mod common;

use common::{between, some_world};
use thunderjaw_core::{
    Action, Duration, Float, Occupancy, Point, Reading, Rng, RobotId, Rotation, Shape, Solid,
    Transform2, Transform3, Vector3, VelocityCommand,
};
use thunderjaw_sim::{
    Ackermann, DiffDrive, Drive, Error, Faults, Gps, Imu, Kinematic, Lidar2, Omni, Simulation,
    WheelOdometry,
};

/// What each question gave when it was stored, in `f32` and in `f64`.
#[rustfmt::skip]
const STORED: &[(&str, u64, u64)] = &[
    ("ray range", 0x6383709853604205, 0x8857c048c477930b),
    ("ray normal", 0x68902edfabd778fa, 0xed7aa189f8e89910),
    ("space clearance", 0xff12a1fffe84f928, 0x2cbe9386b48b30b2),
    ("space first hit", 0x17206a42a0cdb060, 0x4a0bf568e37e3355),
    ("space width", 0x96579cb68c0b1eba, 0xe16ba696b2608e5a),
    ("plane clearance", 0x670386780f092a8d, 0x5541782c1c3b6d32),
    ("plane first hit", 0xafac49df61b9bb1a, 0x60f733958397fbe9),
    ("plane width", 0xcc65f6e0c629f89e, 0x1c453d1a06bd7e91),
    ("run", 0x8b0106e039fc2d21, 0x4ebc134c788a2697),
    ("collisions", 0xd090d19a81af6e26, 0x9022706d20bd2e69),
    ("wheels", 0x58f3a250749d8ec4, 0x704dbb9d6712acc4),
    ("imu", 0x5ca639003a8a189e, 0xa2126c4a6693ccd2),
    ("gps", 0x8ffb03153e306a38, 0xbb912360944b7239),
    ("lidar", 0x1c68404569a4d779, 0x0c870397d768c055),
    ("late", 0x828b401fdb523bb5, 0xf1b784b2fd1bed46),
];

const HELP: &str = "\
If every system shows the same new numbers, a change here or in a dependency
changed what a world answers, how robots move or what sensors read. Store the
new ones, and say in the changelog that runs no longer match those of the
release before.
If only this system shows them, it breaks the promise that a run is the same
everywhere. Look for a function that does not come from the libm crate, and
do not store the numbers.";

/// Folds the bits of every answer into one number. No step loses anything,
/// so one bit that differs in one answer always shows.
fn fold<T: Float>(answers: &[T]) -> u64 {
    fold_bits(answers.iter().map(|answer| {
        // The bits of a NaN may differ, so none may take part.
        assert!(!answer.to_f64().is_nan());
        answer.to_f64().to_bits()
    }))
}

fn fold_bits(answers: impl Iterator<Item = u64>) -> u64 {
    answers.fold(0, |so_far, bits| {
        // The multiplication spreads a bit upwards, and the shift back down.
        let mixed = (so_far ^ bits).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        mixed ^ (mixed >> 32)
    })
}

/// A place over the floor of the world below, or on it.
fn some_place<const D: usize, T: Float>(rng: &mut Rng) -> Point<T, D> {
    let size = [20.0, 20.0, 3.0];
    Point::from(std::array::from_fn(|axis| {
        T::lit(between(rng, 0.0, size[axis]))
    }))
}

/// The radius of the widest robot that fits, which shows every bit of how
/// near a way comes to something.
fn widest<const D: usize, T: Float>(
    world: &impl Occupancy<D, T>,
    from: &Point<T, D>,
    to: &Point<T, D>,
) -> T {
    let (mut fits, mut fits_not) = (T::zero(), T::lit(8.0));
    // Until no number is left between the two.
    loop {
        let middle = (fits + fits_not) * T::lit(0.5);
        if middle <= fits || middle >= fits_not {
            return fits;
        }
        match world.is_sweep_free(from, to, middle) {
            true => fits = middle,
            false => fits_not = middle,
        }
    }
}

/// What a map says of a thousand places and ways, by the name of each
/// question.
fn questions<const D: usize, T: Float>(
    world: &impl Occupancy<D, T>,
    names: [&'static str; 3],
) -> Vec<(&'static str, u64)> {
    let mut rng = Rng::new(1).named("places");
    let (mut clearances, mut hits, mut widths) = (vec![], vec![], vec![]);
    for i in 0..1000 {
        let (from, to) = (some_place(&mut rng), some_place(&mut rng));
        clearances.extend(world.clearance(&from));
        let hit = world.first_hit(&from, &to);
        hits.extend(hit.iter().flat_map(|hit| hit.iter().copied()));
        // These take far longer, so they get fewer ways, and short ones.
        if i % 10 == 0 {
            widths.push(widest(world, &from, &from.lerp(&to, T::lit(0.2))));
        }
    }
    assert!(clearances.len() == 1000 && hits.len() > 200 * D);
    assert!(widths.iter().filter(|width| **width > T::zero()).count() > 50);
    let answers = [clearances, hits, widths];
    let all = names.into_iter().zip(answers);
    all.map(|(name, answers)| (name, fold(&answers))).collect()
}

fn answers<T: Float>() -> Vec<(&'static str, u64)> {
    let world = some_world::<T>(1, 40, 20.0);
    let mut rng = Rng::new(1).named("rays");
    let (mut ranges, mut normals) = (vec![], vec![]);
    for _ in 0..1000 {
        let from = some_place(&mut rng);
        let along = Vector3::from_fn(|_, _| T::lit(between(&mut rng, -1.0, 1.0)));
        let hit = world.cast_ray(&from, &along, T::lit(30.0));
        if let Some(hit) = hit.expect("it makes sense") {
            ranges.extend([hit.range, T::lit(f64::from(hit.solid.as_u32()))]);
            normals.extend(hit.normal.iter().copied());
        }
    }
    assert!(ranges.len() > 1000);
    let mut all = vec![("ray range", fold(&ranges)), ("ray normal", fold(&normals))];
    let space = ["space clearance", "space first hit", "space width"];
    all.extend(questions::<3, T>(&world, space));
    let plane = ["plane clearance", "plane first hit", "plane width"];
    all.extend(questions::<2, T>(&world, plane));
    all.extend(a_run::<T>());
    all
}

/// Puts a robot where there is room for it.
fn place_one<D: Drive<T> + Copy + 'static, T: Float>(
    simulation: &mut Simulation<T>,
    rng: &mut Rng,
    name: &str,
    drive: D,
) where
    D::State: 'static,
{
    let round = Solid {
        shape: Shape::Cylinder {
            radius: 0.2,
            height: 0.3,
        },
        at: Transform3::from_translation(0.1, 0.0, 0.17),
    };
    let body = [round, Solid::block([0.5, 0.3, 0.3], 0.0, 0.0, 0.0)][rng.below(2) as usize];
    for _ in 0..1000 {
        let (x, y) = (between(rng, 0.0, 12.0), between(rng, 0.0, 12.0));
        let start = Transform2::new(between(rng, -3.0, 3.0), x, y).cast();
        let robot = Kinematic::new(drive, body.cast(), start).expect("it makes sense");
        match simulation.add_robot(name, robot) {
            Ok(_) => return,
            Err(error) => assert!(matches!(error, Error::StartsInside { .. }), "{error}"),
        }
    }
    panic!("there is no room");
}

/// The sensors that the first three robots carry, one of each kind, and a
/// second GPS whose fixes come late or never.
const SENSORS: [&str; 5] = ["wheels", "imu", "gps", "lidar", "late"];

/// Puts all five on a robot, in the order of their names.
fn mount_all<T: Float>(simulation: &mut Simulation<T>, robot: RobotId) {
    let [wheels, imu, gps, lidar, late] = SENSORS;
    let odometry = WheelOdometry::<T> {
        radius_error: T::lit(0.01),
        base_error: T::lit(-0.02),
        ..WheelOdometry::default()
    };
    let here = Transform3::identity();
    // Askew, so that no axis of a sensor is one of the robot's.
    let askew = Rotation::from_euler_angles(0.02, -0.03, 0.5);
    let askew = Transform3::new(askew, Vector3::new(0.1, 0.05, 0.4)).cast();
    let some = Lidar2::<T> {
        beams: 90,
        ..Lidar2::default()
    };
    let mounted = [
        simulation.mount(robot, wheels, here, 50.0, odometry).err(),
        simulation
            .mount(robot, imu, askew, 100.0, Imu::<T>::default())
            .err(),
        simulation
            .mount(robot, gps, askew, 10.0, Gps::<T>::default())
            .err(),
        simulation.mount(robot, lidar, askew, 10.0, some).err(),
    ];
    assert_eq!(mounted, [const { None }; 4]);
    let late = simulation.mount(robot, late, askew, 50.0, Gps::<T>::default());
    let faults = Faults {
        delay: Duration::from_millis(30),
        // So long that some wait for the one before.
        jitter: Duration::from_millis(50),
        loss: T::lit(0.1),
    };
    let set = simulation.set_faults(late.expect("it can be mounted"), faults);
    set.expect("they make sense");
}

/// Every number in a reading.
fn numbers<T: Float>(reading: &Reading<T>) -> Vec<T> {
    match reading {
        Reading::Odometry(moved) => {
            let pose = moved
                .pose
                .rotation
                .coords
                .iter()
                .chain(moved.pose.translation.iter());
            let twist = moved.twist.angular.iter().chain(moved.twist.linear.iter());
            let covariance = moved.twist_covariance.iter();
            pose.chain(twist).chain(covariance).copied().collect()
        }
        Reading::Imu(sample) => {
            let turn = sample.angular_velocity.iter();
            turn.chain(sample.acceleration.iter()).copied().collect()
        }
        Reading::Position(fix) => {
            let place = fix.position.iter();
            place.chain(fix.covariance.iter()).copied().collect()
        }
        Reading::Scan(scan) => {
            let mut all = vec![scan.start_angle, scan.angle_step];
            all.extend(&scan.ranges);
            all
        }
        other => panic!("no sensor here gives {other:?}"),
    }
}

/// Twelve robots among eighty solids, for 6 s, with an order at random for
/// one of them every 40 ms. Three of them have sensors.
fn a_run<T: Float>() -> Vec<(&'static str, u64)> {
    let world = some_world::<T>(1, 80, 12.0);
    let mut simulation = Simulation::new(world, Duration::from_millis(2), 1).expect("it is a step");
    let mut rng = Rng::new(1).named("robots");
    for i in 0..4 {
        let names = ["wheels", "car", "omni"].map(|name| format!("{name} {i}"));
        place_one(&mut simulation, &mut rng, &names[0], DiffDrive::default());
        place_one(&mut simulation, &mut rng, &names[1], Ackermann::default());
        place_one(&mut simulation, &mut rng, &names[2], Omni::default());
    }
    for robot in 0..3 {
        mount_all(&mut simulation, RobotId(robot));
    }
    let (mut runs, mut touches, mut met) = (vec![], vec![], 0);
    let mut heard = [const { vec![] }; SENSORS.len()];
    for i in 0..3000 {
        if i % 20 == 0 {
            let robot = rng.below(12) as u16;
            let mut some = |most: f64| T::lit(between(&mut rng, -most, most));
            let action = Action::Velocity(VelocityCommand {
                forward: some(1.0) + T::lit(0.5),
                sideways: if robot % 3 == 2 { some(1.5) } else { T::zero() },
                up: T::zero(),
                turn: some(1.0),
            });
            (simulation.send(RobotId(robot), action)).expect("it can do so");
        }
        let report = simulation.step().expect("nothing is wrong");
        met += report.collisions.len();
        for collision in &report.collisions {
            let touch = &collision.touch;
            touches.extend(touch.point.iter().chain(touch.normal.iter()).copied());
            touches.extend([touch.speed, T::lit(f64::from(touch.solid.as_u32()))]);
        }
        for (sensor, reading) in &report.readings {
            let of_its_kind = &mut heard[usize::from(*sensor) % SENSORS.len()];
            of_its_kind.extend(numbers(&reading.value));
            if report.time != reading.time {
                of_its_kind.push((report.time - reading.time).as_secs());
            }
        }
        runs.push(simulation.fingerprint());
    }
    assert!(met > 10, "{met} collisions");
    // Three robots, for 6 s each.
    let counts = heard.each_ref().map(Vec::len);
    assert_eq!(counts[..4], [900 * 49, 1800 * 6, 180 * 12, 180 * 92]);
    // Of 900 a tenth is lost, and each has one number more.
    assert!(
        (770 * 13..850 * 13).contains(&counts[4]),
        "{} numbers",
        counts[4]
    );
    let hits = heard[3].iter().filter(|range| range.is_finite()).count();
    assert!(hits > 180 * 45, "{hits} beams met something");
    let runs = fold_bits(runs.into_iter());
    let mut all = vec![("run", runs), ("collisions", fold(&touches))];
    all.extend(SENSORS.into_iter().zip(heard.iter().map(|all| fold(all))));
    all
}

#[test]
fn a_world_and_a_run_give_the_stored_answers() {
    let found: Vec<_> = answers::<f32>()
        .into_iter()
        .zip(answers::<f64>())
        .map(|((name, single), (_, double))| (name, single, double))
        .collect();
    if found == STORED {
        return;
    }
    let mut table = String::new();
    for row in &found {
        let mark = if STORED.contains(row) {
            ""
        } else {
            " // differs"
        };
        let (name, single, double) = row;
        table += &format!("    ({name:?}, {single:#018x}, {double:#018x}),{mark}\n");
    }
    panic!("the answers differ from the stored ones. {HELP}\n{table}");
}
