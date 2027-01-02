//! The conventions page, row by row: `docs/conventions.md` says it in words
//! and this file as a test. A row that this crate cannot break has the
//! release whose crate can, and that crate tests it then.
#![cfg(feature = "serde")]

use std::collections::BTreeSet;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI};
use thunderjaw_core::*;

/// Gives each row of the page its test, which runs in `f32` and in `f64`, or
/// the release that brings one.
macro_rules! rows {
    (
        tested here: $($row:literal => $test:ident,)*
        tested later: $($later:literal in $release:literal,)*
    ) => {
        $(
            #[test]
            fn $test() {
                rows::$test::<f32>();
                rows::$test::<f64>();
            }
        )*

        const HERE: &[&str] = &[$($row),*];
        const LATER: &[(&str, &str)] = &[$(($later, $release)),*];
    };
}

rows! {
    tested here:
    "Axes" => axes,
    "World" => world,
    "Names" => names,
    "Transforms" => transforms,
    "Readings" => readings,
    "Shapes" => shapes,
    "Everything" => everything,
    "Time" => time,
    "Gravity" => gravity,
    "Pixels" => pixels,
    "Depth" => depth,
    "Angles" => angles,
    "Yaw, pitch, roll" => yaw_pitch_roll,
    "Quaternions" => quaternions,
    "Velocities" => velocities,
    "Six numbers of a motion" => six_numbers_of_a_motion,
    "Small changes to a pose" => small_changes_to_a_pose,
    "Uncertainty of a pose" => uncertainty_of_a_pose,
    "Type" => number_type,
    "Not finite" => not_finite,
    "Ranges" => ranges,
    "Spread" => spread,
    "Beams" => beams,

    tested later:
    // The simulator's first robots, and its IMU.
    "Body, on wheels" in "0.2.0",
    "Accelerometer" in "0.2.0",
    // The grids of the planners, and the first robots with joints.
    "Grids" in "0.4.0",
    "Joints" in "0.4.0",
    // The quadrotor, and the robots that are read from a model file.
    "Body, flying" in "0.5.0",
    "Body, on legs" in "0.5.0",
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "it has no folder for files")]
fn every_row_of_the_page_is_tested_or_waits_for_its_release() {
    /// The names, none of which may be there twice.
    fn once<'a>(names: impl Iterator<Item = &'a str>) -> BTreeSet<&'a str> {
        let mut all = BTreeSet::new();
        for name in names {
            assert!(all.insert(name), "`{name}` is there twice");
        }
        all
    }
    let page = concat!(env!("CARGO_MANIFEST_DIR"), "/../../docs/conventions.md");
    let page = std::fs::read_to_string(page).expect("the page is in the repository");
    let on_the_page = once(page.lines().filter_map(|line| {
        let (first, _) = line.strip_prefix("| ")?.split_once(" |")?;
        (first != "What" && first != "---").then_some(first)
    }));
    let later = LATER.iter().map(|(row, _)| *row);
    let here = once(HERE.iter().copied().chain(later));
    let only_there: Vec<_> = on_the_page.difference(&here).collect();
    let only_here: Vec<_> = here.difference(&on_the_page).collect();
    assert!(
        only_there.is_empty() && only_here.is_empty(),
        "these rows have no test: {only_there:?}, and these are not on the page: {only_here:?}"
    );
}

/// Fails unless the numbers are those, to within rounding.
fn assert_near<T: Float>(found: &[T], wanted: &[f64]) {
    assert_eq!(found.len(), wanted.len());
    let largest = wanted
        .iter()
        .fold(1.0, |most: f64, value| value.abs().larger(most));
    let limit = 8.0 * largest * T::default_epsilon().to_f64();
    for (value, wanted) in found.iter().zip(wanted) {
        let off = (value.to_f64() - wanted).abs();
        assert!(off <= limit, "{found:?} should be {wanted:?}");
    }
}

/// A turn by the three angles, as the page puts them.
fn turn<T: Float>(yaw: f64, pitch: f64, roll: f64) -> Rotation<T> {
    Rotation::from_euler_angles(T::lit(roll), T::lit(pitch), T::lit(yaw))
}

/// A robot 2 m along x that faces left, which is along y.
fn facing_left<T: Float>() -> Transform3<T> {
    let place = Vector3::new(T::lit(2.0), T::zero(), T::zero());
    Transform3::new(turn(FRAC_PI_2, 0.0, 0.0), place)
}

/// A camera with a picture of 5 columns and 3 rows.
fn camera<T: Float>() -> CameraIntrinsics<T> {
    CameraIntrinsics {
        width: 5,
        height: 3,
        focal: [T::lit(4.0); 2],
        centre: [T::lit(2.0), T::one()],
    }
}

fn scan<T: Float>(ranges: Vec<T>) -> LaserScan<T> {
    LaserScan {
        start_angle: T::lit(-FRAC_PI_2),
        angle_step: T::lit(FRAC_PI_2),
        min_range: T::lit(0.1),
        max_range: T::lit(9.0),
        ranges,
        sweep: Duration::from_millis(60),
    }
}

mod rows {
    use super::*;

    /// Right-handed: x forward, y left, z up. A camera looks along x.
    pub fn axes<T: Float>() {
        let [forward, left, up] = [Vector3::<T>::x(), Vector3::y(), Vector3::z()];
        // A quarter turn about each axis takes the next to the one after.
        assert_near(
            (turn(FRAC_PI_2, 0.0, 0.0) * forward).as_slice(),
            &[0.0, 1.0, 0.0],
        );
        assert_near(
            (turn(0.0, FRAC_PI_2, 0.0) * up).as_slice(),
            &[1.0, 0.0, 0.0],
        );
        assert_near(
            (turn(0.0, 0.0, FRAC_PI_2) * left).as_slice(),
            &[0.0, 0.0, 1.0],
        );
        let turned = Transform2::new(T::lit(FRAC_PI_2), T::zero(), T::zero());
        let ahead = turned.direction_to_parent(Vector2::x());
        assert_near(ahead.as_slice(), &[0.0, 1.0]);

        let camera = camera::<T>();
        assert_eq!(camera.ray(T::lit(2.0), T::one()), forward);
        let top_left = camera.ray(T::zero(), T::zero());
        assert!(top_left.y > T::zero() && top_left.z > T::zero());
    }

    /// `world` has z up and the floor at z = 0.
    pub fn world<T: Float>() {
        let size = [T::one(), T::one(), T::lit(0.7)];
        let block = Solid::block(size, T::lit(3.0), T::one(), T::lit(0.4));
        let lowest = block.at.translation.z - block.extent(&Vector3::z());
        assert_near(&[lowest], &[0.0]);
        // On the plane that planners work in, the floor is all there is.
        let on_the_floor = Transform2::new(T::one(), T::lit(3.0), T::one());
        assert_eq!(on_the_floor.to_spatial(T::zero()).translation.z, T::zero());
    }

    /// `world`, then the robot's name, then `robot/sensor`.
    pub fn names<T: Float>() {
        assert_eq!(FrameId::WORLD, FrameId::named("world"));
        let mut frames = FrameTree::<T>::new();
        let rover = frames.add(FrameId::WORLD, "rover", facing_left()).unwrap();
        let mount = Transform3::from_translation(T::one(), T::zero(), T::zero());
        frames.add(rover, "rover/lidar", mount).unwrap();
        let names: Vec<_> = frames
            .iter()
            .map(|(parent, child, _)| [parent, child])
            .collect();
        assert_eq!(names, [["world", "rover"], ["rover", "rover/lidar"]]);
    }

    /// `a_to_b` is the pose of b in a, and chains read left to right.
    pub fn transforms<T: Float>() {
        let world_to_body = facing_left::<T>();
        let body_to_lidar = Transform3::from_translation(T::lit(0.5), T::zero(), T::lit(0.3));
        let world_to_lidar = world_to_body * body_to_lidar;
        // The lidar is ahead of a robot that faces left.
        assert_near(world_to_lidar.translation.as_slice(), &[2.0, 0.5, 0.3]);
        let seen = Point3::new(T::lit(4.0), T::zero(), T::zero());
        let in_the_world = world_to_lidar.to_parent(seen);
        assert_near(in_the_world.coords.as_slice(), &[2.0, 4.5, 0.3]);
    }

    /// In the sensor's own frame.
    pub fn readings<T: Float>() {
        // What is straight ahead is along the sensor's x, wherever it looks.
        assert_near(&[scan(vec![T::one(); 3]).angle(1)], &[0.0]);
        let position = Point3::new(T::lit(4.0), T::zero(), T::zero());
        let covariance = Matrix::identity();
        let seen = Detection {
            position,
            covariance,
        };
        let in_the_world = seen.to_parent(&facing_left());
        assert_near(in_the_world.position.coords.as_slice(), &[2.0, 4.0, 0.0]);
        // A new cloud was seen from its own origin.
        assert_eq!(
            PointCloud::<T>::new(vec![position]).seen_from,
            Point3::origin()
        );
    }

    /// Centred on their own origin and upright along z, with whole sizes.
    pub fn shapes<T: Float>() {
        let (radius, height) = (T::lit(0.25), T::lit(2.0));
        let size = Vector3::new(T::one(), T::lit(3.0), height);
        for (shape, wide) in [
            (Shape::Box { size }, 0.5),
            (Shape::Cylinder { radius, height }, 0.25),
            (Shape::Capsule { radius, height }, 0.25),
        ] {
            let solid = Solid {
                shape,
                at: Transform3::identity(),
            };
            assert_near(&[solid.extent(&Vector3::x())], &[wide]);
            assert_near(&[solid.extent(&Vector3::z())], &[1.0]);
        }
    }

    /// SI, in files as well: an angle in one is in radians.
    pub fn everything<T: Float>() {
        let text = format!("angle = {FRAC_PI_2}\ntranslation = [2.0, 0.0]");
        let pose: Transform2<T> = toml::from_str(&text).unwrap();
        let ahead = pose.to_parent(Point2::new(T::one(), T::zero()));
        assert_near(ahead.coords.as_slice(), &[2.0, 1.0]);
        // A radian of turning in a second is one radian after it.
        let motion = Twist3::planar(T::zero(), T::zero(), T::one());
        assert_near(&[Transform3::exp(&motion).rotation.angle()], &[1.0]);
    }

    /// Whole nanoseconds inside, and seconds in text files.
    pub fn time<T: Float>() {
        let step = Duration::from_secs(0.002);
        assert_eq!(step.as_nanos(), 2_000_000);
        assert_near(&[step.as_secs::<T>()], &[0.002]);
        let text = toml::to_string(&scan::<T>(vec![])).unwrap();
        assert!(text.contains("sweep = 0.06\n"), "{text}");
    }

    /// 9.81 m/s².
    pub fn gravity<T: Float>() {
        assert_eq!(T::lit(GRAVITY), T::lit(9.81));
    }

    /// Row 0 is the top row, and a whole number is the middle of a pixel.
    pub fn pixels<T: Float>() {
        let camera = camera::<T>();
        let rows = [0.0, 1.0, 2.0].map(|row| camera.ray(T::lit(2.0), T::lit(row)).z);
        assert_near(&rows, &[0.25, 0.0, -0.25]);
        // The middle one of five columns is as far from the first as from
        // the last.
        let columns = [0.0, 2.0, 4.0].map(|column| camera.ray(T::lit(column), T::one()).y);
        assert_near(&columns, &[0.5, 0.0, -0.5]);
    }

    /// Along x, and not along the pixel's ray.
    pub fn depth<T: Float>() {
        let camera = camera::<T>();
        // A wall 3 m ahead has one depth in every pixel.
        for (column, row) in [(0.0, 0.0), (2.0, 1.0), (4.0, 2.0)] {
            let seen = camera.ray(T::lit(column), T::lit(row)) * T::lit(3.0);
            assert_eq!(seen.x, T::lit(3.0));
        }
    }

    /// Anticlockwise seen from above, and wrapped to (-π, π].
    pub fn angles<T: Float>() {
        let pi = T::lit(PI);
        assert_eq!(wrap_angle(pi), pi);
        assert_eq!(wrap_angle(-pi), pi);
        assert_near(&[wrap_angle(T::lit(1.5 * PI))], &[-FRAC_PI_2]);
        let left = facing_left::<T>().to_planar();
        assert_near(&[left.angle], &[FRAC_PI_2]);
        // Beams go the same way round.
        let scan = scan(vec![T::one(); 3]);
        assert!(scan.angle(2) > scan.angle(1));
    }

    /// About z, then the new y, then the new x.
    pub fn yaw_pitch_roll<T: Float>() {
        let about = |axis: Vector3<T>, angle: f64| Rotation::from_scaled_axis(axis * T::lit(angle));
        let (yaw, pitch, roll) = (0.7, -0.4, 1.1);
        let chained =
            about(Vector3::z(), yaw) * about(Vector3::y(), pitch) * about(Vector3::x(), roll);
        let turned = turn::<T>(yaw, pitch, roll);
        let way = Vector3::new(T::one(), T::lit(2.0), T::lit(3.0));
        let wanted = (chained * way).map(T::to_f64);
        assert_near((turned * way).as_slice(), wanted.as_slice());
        // With a positive pitch it looks down.
        assert!((turn::<T>(0.0, 0.3, 0.0) * Vector3::x()).z < T::zero());
    }

    /// As bare numbers they are x, y, z, w.
    pub fn quaternions<T: Float>() {
        let text =
            format!("rotation = [0, 0, {FRAC_1_SQRT_2}, {FRAC_1_SQRT_2}]\ntranslation = [2, 0, 0]");
        let read: Transform3<T> = toml::from_str(&text).unwrap();
        let same = read.rotation.angle_to(&facing_left().rotation);
        assert!(same < T::lit(1e-3), "{same}");
    }

    /// In the body's own axes.
    pub fn velocities<T: Float>() {
        // Half a second at 2 m/s forward takes a robot that faces left along
        // y.
        let forward = Twist3::planar(T::lit(2.0), T::zero(), T::zero());
        let there = facing_left::<T>().plus(&(forward * T::lit(0.5)));
        assert_near(there.translation.as_slice(), &[2.0, 1.0, 0.0]);
        let command = VelocityCommand {
            forward: T::one(),
            ..Default::default()
        };
        assert_eq!([command.sideways, command.up, command.turn], [T::zero(); 3]);
    }

    /// The straight part first, then the turn.
    pub fn six_numbers_of_a_motion<T: Float>() {
        let motion = Twist3 {
            linear: Vector3::new(T::one(), T::lit(2.0), T::lit(3.0)),
            angular: Vector3::new(T::lit(4.0), T::lit(5.0), T::lit(6.0)),
        };
        assert_near(
            motion.to_vector().as_slice(),
            &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
        );
        let flat = Twist2 {
            linear: Vector2::new(T::one(), T::lit(2.0)),
            angular: T::lit(3.0),
        };
        assert_near(flat.to_vector().as_slice(), &[1.0, 2.0, 3.0]);
        // Turning about an axis 1 m ahead moves the robot itself sideways.
        // Covariances use the same order, through the same matrix.
        let ahead = Transform3::from_translation(T::one(), T::zero(), T::zero());
        let turning = ahead.adjoint().column(5).into_owned();
        assert_near(turning.as_slice(), &[0.0, -1.0, 0.0, 0.0, 0.0, 1.0]);
    }

    /// In the pose's own frame.
    pub fn small_changes_to_a_pose<T: Float>() {
        let pose = facing_left::<T>();
        let step = Twist3::planar(T::lit(0.3), T::lit(0.1), T::lit(0.2));
        let next = pose.plus(&step);
        assert_near(
            next.minus(&pose).to_vector().as_slice(),
            &[0.3, 0.1, 0.0, 0.0, 0.0, 0.2],
        );
        let same = pose * Transform3::exp(&step);
        let wanted = same.translation.map(T::to_f64);
        assert_near(next.translation.as_slice(), wanted.as_slice());
        // Forward is along y for it, and to the left is back along x.
        let moved = next.translation - pose.translation;
        assert!(moved.y > T::lit(0.2) && moved.x < T::lit(-0.05));
        let flat = pose.to_planar().plus(&Twist2 {
            linear: Vector2::new(T::one(), T::zero()),
            angular: T::zero(),
        });
        assert_near(flat.translation.as_slice(), &[2.0, 1.0]);
    }

    /// Along the pose's own axes.
    pub fn uncertainty_of_a_pose<T: Float>() {
        // Not sure how far it drove, but sure of all else.
        let pose = facing_left::<T>();
        let mut covariance = Matrix::<T, 6, 6>::zeros();
        covariance[(0, 0)] = T::lit(0.04);
        let error = Gaussian {
            mean: Vector::zeros(),
            covariance,
        };
        let mut rng = Rng::new(1);
        for _ in 0..100 {
            let error = Twist3::from_vector(&error.sample(&mut rng).unwrap());
            let maybe = pose.plus(&error).translation;
            assert_near(&[maybe.x, maybe.z], &[2.0, 0.0]);
            assert!(maybe.y != T::zero());
        }
        // Turned by the heading, it lies along y on the map.
        let turn = Transform3::new(pose.rotation, Vector3::zeros()).adjoint();
        let on_the_map = turn * covariance * turn.transpose();
        assert_near(&[on_the_map[(0, 0)], on_the_map[(1, 1)]], &[0.0, 0.04]);
    }

    /// `f64` unless a caller picks `f32`.
    pub fn number_type<T: Float>() {
        let picked = VelocityCommand::<T>::default();
        assert_eq!(size_of_val(&picked), 4 * size_of::<T>());
        macro_rules! are_f64 {
            ($($name:ident)*) => {$( let _: fn($name) -> $name<f64> = |value| value; )*};
        }
        are_f64! {
            Transform2 Transform3 Twist2 Twist3 FrameTree Odometry VelocityCommand Path
            ImuSample ImuNoise PositionFix Detection TrackedObject LaserScan CameraIntrinsics
            DepthImage PointCloud JointState JointCommand Shape Solid
        }
        let _: fn(Gaussian<3>) -> Gaussian<3, f64> = |value| value;
        let _: fn(&dyn Occupancy<2>) -> &dyn Occupancy<2, f64> = |value| value;
    }

    /// Refused, and the state stays as it was.
    pub fn not_finite<T: Float>() {
        for bad in [T::lit(f64::NAN), T::INFINITY] {
            let mut frames = FrameTree::<T>::new();
            let rover = frames.add(FrameId::WORLD, "rover", facing_left()).unwrap();
            let before = frames.clone();
            let nowhere = Transform3::from_translation(bad, T::zero(), T::zero());
            assert!(frames.set(rover, nowhere).is_err());
            assert!(frames.add(rover, "rover/lidar", nowhere).is_err());
            assert_eq!(frames, before);

            let belief = Gaussian {
                mean: Vector::from([bad]),
                covariance: Matrix::identity(),
            };
            let mut rng = Rng::new(1);
            assert!(belief.sample(&mut rng).is_err());
            assert_eq!(rng.uniform::<T>(), Rng::new(1).uniform());

            let command = VelocityCommand {
                turn: bad,
                ..Default::default()
            };
            assert!(command.validate().is_err());
        }
    }

    /// Infinity where nothing was hit, minus infinity where it was too near,
    /// and NaN where the reading was lost.
    pub fn ranges<T: Float>() {
        let lost = T::lit(f64::NAN);
        let scan = scan(vec![T::INFINITY, -T::INFINITY, lost]);
        assert_eq!(scan.validate(), Ok(()));
        let text = toml::to_string(&scan).unwrap();
        let wanted = r#"ranges = ["Infinity", "-Infinity", "NaN"]"#;
        assert!(text.contains(wanted), "{text}");
    }

    /// `deviation` is a standard deviation, and `covariance` holds variances.
    pub fn spread<T: Float>() {
        let mut rng = Rng::new(1);
        let belief = Gaussian::<1, T> {
            mean: Vector::zeros(),
            covariance: Matrix::from([[T::lit(9.0)]]),
        };
        let mut squares = [0.0; 2];
        for _ in 0..10_000 {
            let draws = [
                rng.gaussian(T::zero(), T::lit(3.0)),
                belief.sample(&mut rng).unwrap()[0],
            ];
            for (sum, draw) in squares.iter_mut().zip(draws) {
                *sum += (draw * draw).to_f64();
            }
        }
        // The mean of 10,000 squares is within 5 in 100 but once in 2,000
        // times.
        for squares in squares {
            assert!((squares / 10_000.0 - 9.0).abs() < 0.45, "{squares}");
        }
    }

    /// In the order they were taken, the last at the scan's own time.
    pub fn beams<T: Float>() {
        let scan = scan(vec![T::one(); 4]);
        let ages = [0, 1, 2, 3].map(|beam| scan.age(beam));
        assert_near(&ages, &[0.06, 0.04, 0.02, 0.0]);
    }
}
