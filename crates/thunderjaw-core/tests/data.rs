//! The shared data, stored and read back in the formats that hold it: TOML
//! as in the scenario files, postcard as in the logs and the messages of
//! `link`, and JSON as other programs like it.
#![cfg(feature = "serde")]

use serde::{Serialize, de::DeserializeOwned};
use std::fmt::Debug;
use thunderjaw_core::{Detection, ImuNoise, ImuSample, PositionFix, TrackId, TrackedObject};
use thunderjaw_core::{Float, Matrix, Odometry, Path, Rotation, Transform3, Twist3, Vector3};
use thunderjaw_core::{Point3, VelocityCommand};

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

/// Fails unless a cast from `f32` to `f64` and back changes nothing, and
/// gives a value that is valid.
macro_rules! assert_casts {
    ($value:expr, $name:ident) => {
        let single: $name<f32> = $value;
        let double: $name<f64> = single.cast();
        assert_eq!(double.validate(), Ok(()));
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
