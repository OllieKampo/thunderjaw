//! Types written to TOML and read back, with the `serde` feature on. TOML
//! is the format of the scenario files, and it can hold NaN and infinity.
#![cfg(feature = "serde")]

use serde::{Serialize, de::DeserializeOwned};
use thunderjaw_core::{Float, Rotation, Transform2, Transform3, Twist2, Twist3, Vector3};

fn read<V: DeserializeOwned>(text: &str) -> Result<V, String> {
    toml::from_str(text).map_err(|error| error.message().to_owned())
}

/// Writes a value, reads it back and gives the text it was.
fn comes_back<V: Serialize + DeserializeOwned + std::fmt::Debug>(value: V) -> String {
    let text = toml::to_string(&value).expect("it can be written");
    let back: V = read(&text).expect("it can be read");
    // Not with `==`, for which a quaternion equals its negative and zero
    // equals minus zero. Printed, no two numbers look the same.
    assert_eq!(format!("{back:?}"), format!("{value:?}"));
    text
}

#[test]
fn what_is_written_comes_back_to_the_last_bit() {
    fn check<T: Float>() {
        let l = T::lit;
        // The numbers of a long drive, which are as untidy as they get.
        let step = Twist3 {
            linear: Vector3::new(l(0.1), l(-0.01), l(0.003)),
            angular: Vector3::new(l(0.02), l(-0.05), l(0.3)),
        };
        let mut pose = Transform3::from_translation(l(1e-9), l(0.0), l(-0.0));
        comes_back(pose);
        for _ in 0..500 {
            pose = pose.plus(&step);
            comes_back(pose);
            let other = Rotation::new_unchecked(-pose.rotation.into_inner());
            comes_back(Transform3::new(other, pose.translation));
            comes_back(pose.inverse());
            comes_back(pose.to_planar());
            comes_back(pose.log());
            comes_back(pose.to_planar().log());
        }
        // An f32 is not quite one long in f64, so it is made so.
        let double: Transform3<f64> = pose.cast();
        comes_back(double);
        comes_back(double.cast::<f32>());
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_text_is_in_the_order_of_the_conventions() {
    // An eighth of a turn about x: the quaternion is x, y, z, w.
    let rotation = Rotation::from_axis_angle(&Vector3::x_axis(), std::f64::consts::FRAC_PI_4);
    let pose = Transform3::new(rotation, Vector3::new(1.0, 2.5, -3.0));
    let text = comes_back(pose);
    let (sin, cos) = (rotation.i, rotation.w);
    let wanted = format!("rotation = [{sin}, 0.0, 0.0, {cos}]\ntranslation = [1.0, 2.5, -3.0]\n");
    assert!(cos > 0.9);
    assert_eq!(text, wanted);

    let pose = Transform2::new(0.5, 1.0, 2.0);
    assert_eq!(comes_back(pose), "angle = 0.5\ntranslation = [1.0, 2.0]\n");
    let twist = Twist3::planar(1.0, 2.0, 0.5);
    let wanted = "linear = [1.0, 2.0, 0.0]\nangular = [0.0, 0.0, 0.5]\n";
    assert_eq!(comes_back(twist), wanted);
    let twist = Twist2::from_vector(&Vector3::new(1.0, 2.0, 0.5));
    assert_eq!(comes_back(twist), "linear = [1.0, 2.0]\nangular = 0.5\n");
}

#[test]
fn numbers_written_by_hand_are_brought_into_form() {
    fn check<T: Float>() {
        let read = |text: &str| read::<Transform3<T>>(text).expect("it is close enough");
        for hand in [
            "0.0, 0.0, 0.71, 0.71",
            "0, 0, 0.7, 0.7",
            "0.0, 0.0, -0.7071, -0.7071",
        ] {
            let pose = read(&format!("rotation = [{hand}]\ntranslation = [1, 2, 3]"));
            let length = pose.rotation.coords.norm();
            assert!((length - T::one()).abs() <= T::lit(2.0) * T::default_epsilon());
            let off = pose.to_planar().angle - T::frac_pi_2();
            assert!(off.abs() < T::lit(1e-6));
        }
        // The least and the most that is still taken for a rotation.
        for hand in ["0.0, 0.0, 0.0, 0.985", "0.0, 0.0, 0.0, 1.015"] {
            let pose = read(&format!("rotation = [{hand}]\ntranslation = [1, 2, 3]"));
            assert_eq!(pose.rotation, Rotation::identity());
        }
        // An angle past half a turn means the same as the one inside.
        let text = "angle = 4.0\ntranslation = [0.0, 0.0]";
        let pose: Transform2<T> = crate::read(text).expect("any angle will do");
        assert_eq!(pose, Transform2::new(T::lit(4.0), T::zero(), T::zero()));
        assert!(pose.angle < T::zero());
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_rotation_that_is_none_is_refused() {
    fn check<T: Float>() {
        for (numbers, length) in [
            ("0.0, 0.0, 0.0, 0.0", "length 0,"),
            ("0.0, 0.0, 0.0, 2.0", "length 2,"),
            ("0.0, 0.0, 0.0, 0.97", "length 0.97"),
            ("0.0, 0.0, 0.0, 1.03", "length 1.0"),
        ] {
            let text = format!("rotation = [{numbers}]\ntranslation = [1.0, 2.0, 3.0]");
            let refused = read::<Transform3<T>>(&text).expect_err("it is no rotation");
            assert!(
                refused.contains(length) && refused.contains("within 0.02 of 1"),
                "{refused}"
            );
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_number_that_is_not_finite_is_refused_wherever_it_is() {
    /// Puts each bad number in each place, and expects an error that says so.
    fn refuses<V: DeserializeOwned + std::fmt::Debug>(parts: &[(&str, usize)]) {
        for bad in ["nan", "inf", "-inf"] {
            for (part, count) in parts {
                for place in 0..*count {
                    let text: String = parts
                        .iter()
                        .map(|(name, count)| {
                            let mut numbers = vec!["0.0"; *count];
                            if let Some(last) = numbers.last_mut().filter(|_| *name == "rotation") {
                                *last = "1.0";
                            }
                            if name == part {
                                numbers[place] = bad;
                            }
                            match numbers[..] {
                                [number] => format!("{name} = {number}\n"),
                                _ => format!("{name} = [{}]\n", numbers.join(", ")),
                            }
                        })
                        .collect();
                    let refused = read::<V>(&text).expect_err("it is not finite");
                    let value = bad.replace("nan", "NaN");
                    let wanted = format!("number {} of `{part}` is {value},", place + 1);
                    assert!(refused.starts_with(&wanted), "{text}: {refused}");
                }
            }
        }
    }
    fn check<T: Float>() {
        refuses::<Transform2<T>>(&[("angle", 1), ("translation", 2)]);
        refuses::<Transform3<T>>(&[("rotation", 4), ("translation", 3)]);
        refuses::<Twist2<T>>(&[("linear", 2), ("angular", 1)]);
        refuses::<Twist3<T>>(&[("linear", 3), ("angular", 3)]);
    }
    check::<f32>();
    check::<f64>();
    // A number too large for the type is infinite once it is read.
    let text = "linear = [1e300, 0.0]\nangular = 0.0";
    assert!(read::<Twist2<f64>>(text).is_ok());
    let refused = read::<Twist2<f32>>(text).expect_err("f32 cannot hold it");
    assert!(refused.contains("is inf"), "{refused}");
}
