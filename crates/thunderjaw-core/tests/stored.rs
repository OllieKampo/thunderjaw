//! Types written to TOML and read back, with the `serde` feature on. TOML
//! is the format of the scenario files, and it can hold NaN and infinity.
#![cfg(feature = "serde")]

use serde::{Deserialize, Serialize, de::DeserializeOwned};
use serde_test::{Configure, Token, assert_tokens};
use thunderjaw_core::{Duration, Float, Rotation, Time, Transform2, Transform3, Twist2, Twist3};
use thunderjaw_core::{FrameId, FrameTree, Framed, Stamped};
use thunderjaw_core::{Gaussian, Matrix, Vector, Vector2, Vector3};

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
            ("0.0, 0.0, 0.0, 0.0", "is 0"),
            ("0.0, 0.0, 0.0, 2.0", "is 2"),
            ("0.0, 0.0, 0.0, 0.97", "is 0.97"),
            ("0.0, 0.0, 0.0, 1.03", "is 1.0"),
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

/// Times as a scenario file has them. TOML has no number on its own.
#[derive(Debug, PartialEq, Serialize, Deserialize)]
struct Times {
    at: Time,
    every: Duration,
}

#[test]
fn times_are_seconds_in_text_and_nanoseconds_in_a_binary_file() {
    let (at, every) = (Time::from_nanos(1_250_000_001), Duration::from_millis(-2));
    let text = comes_back(Times { at, every });
    assert_eq!(text, "at = 1.250000001\nevery = -0.002\n");
    assert_tokens(&at.readable(), &[Token::F64(1.250_000_001)]);
    assert_tokens(&every.readable(), &[Token::F64(-0.002)]);
    // Past 97 days only the binary form still holds every nanosecond.
    for nanos in [1_250_000_001, i64::MIN, i64::MAX] {
        assert_tokens(&Time::from_nanos(nanos).compact(), &[Token::I64(nanos)]);
        let length = Duration::from_nanos(nanos);
        assert_tokens(&length.compact(), &[Token::I64(nanos)]);
    }
    // Even the last instant there is, which is how to say never.
    for nanos in [i64::MIN, i64::MIN + 1, i64::MAX - 1, i64::MAX] {
        let (at, every) = (Time::from_nanos(nanos), Duration::from_nanos(nanos));
        let text = toml::to_string(&Times { at, every }).expect("it can be written");
        // So far out, a number of seconds is a microsecond from the next.
        let end = if nanos > 0 { i64::MAX } else { i64::MIN };
        let (at, every) = (Time::from_nanos(end), Duration::from_nanos(end));
        assert_eq!(read(&text), Ok(Times { at, every }));
    }
    // Whole seconds need no point when they are written by hand.
    let hand: Times = read("at = 3\nevery = 0.1").expect("both are times");
    assert_eq!(hand.at - Time::ZERO, Duration::from_millis(3000));
    assert_eq!(hand.every, Duration::from_hz(10));
}

#[test]
fn a_number_of_seconds_that_is_no_time_is_refused() {
    for bad in ["nan", "inf", "-inf", "1e10", "-1e10"] {
        for text in [
            format!("at = {bad}\nevery = 0.1"),
            format!("at = 0.0\nevery = {bad}"),
        ] {
            let refused = read::<Times>(&text).expect_err("it is no time");
            assert!(
                refused.starts_with("a time is a finite number"),
                "{refused}"
            );
        }
    }
}

#[test]
fn a_gaussian_is_two_lists_and_is_checked() {
    fn check<T: Float>() {
        let l = T::lit;
        let belief = Gaussian {
            mean: Vector2::new(l(1.0), l(-2.0)),
            covariance: Matrix::<T, 2, 2>::new(l(0.25), l(0.125), l(0.125), l(1.0)),
        };
        let text = comes_back(belief);
        assert_eq!(
            text,
            "mean = [1.0, -2.0]\ncovariance = [0.25, 0.125, 0.125, 1.0]\n"
        );
        // In a direction without variance too, and where a number is none.
        let part = Vector::<T, 3>::new(l(0.1), l(-0.3), l(0.0));
        let covariance = part * part.transpose();
        let belief = Gaussian {
            mean: part,
            covariance,
        };
        let text = comes_back(belief);
        // What was written in one type can be read in the other.
        assert!(read::<Gaussian<3, f32>>(&text).is_ok());
        assert!(read::<Gaussian<3, f64>>(&text).is_ok());

        let refused = |mean, covariance| {
            let text = format!("mean = [{mean}]\ncovariance = [{covariance}]");
            read::<Gaussian<2, T>>(&text).expect_err("it is no belief")
        };
        let found = refused("0.0, nan", "1.0, 0.0, 0.0, 1.0");
        assert!(found.starts_with("number 2 of `mean` is NaN,"), "{found}");
        let found = refused("0.0, 0.0", "1.0, 0.0, 0.0, inf");
        assert!(
            found.starts_with("number 4 of `covariance` is inf,"),
            "{found}"
        );
        let found = refused("0.0, 0.0", "1.0, 0.0, 0.0, -2.0");
        assert!(
            found.contains("which -2 at row 2, column 2 breaks"),
            "{found}"
        );
        // The list is column after column.
        let found = refused("0.0, 0.0", "1.0, 0.5, 0.25, 1.0");
        assert!(
            found.contains("which 0.25 at row 1, column 2 breaks"),
            "{found}"
        );
    }
    check::<f32>();
    check::<f64>();
}

/// A file with a tree in it, for a TOML file is never a bare list.
#[derive(Debug, Serialize, Deserialize)]
#[serde(bound = "")]
struct Robots<T: Float> {
    frames: FrameTree<T>,
}

#[test]
fn a_frame_tree_is_a_list_of_names_and_is_checked() {
    fn check<T: Float>() {
        let l = T::lit;
        let mut frames = FrameTree::<T>::new();
        comes_back(Robots {
            frames: frames.clone(),
        });
        let turn = Rotation::from_euler_angles(l(0.1), l(-0.2), l(0.3));
        let at = Transform3::new(turn, Vector3::new(l(0.1), l(0.0), l(-0.4)));
        let rover = frames.add(FrameId::WORLD, "rover", at).unwrap();
        let mast = frames.add(rover, "rover/mast", at.inverse()).unwrap();
        frames.add(rover, "rover/lidar", at * at).unwrap();
        frames.add(mast, "rover/camera", at).unwrap();
        comes_back(Robots { frames });

        // As a person would write it.
        let level = "rotation = [0.0, 0.0, 0.0, 1.0]";
        let file = |frames: &[(&str, &str, &str)]| {
            let frames = frames.iter().map(|(parent, name, height)| {
                format!(
                    "[[frames]]\nparent = \"{parent}\"\nname = \"{name}\"\n\
                     parent_to_child = {{ {level}, translation = [2.0, 0.0, {height}] }}\n"
                )
            });
            frames.collect::<String>()
        };
        let good = file(&[("world", "rover", "0.0"), ("rover", "rover/lidar", "0.5")]);
        let read_back = read::<Robots<T>>(&good).unwrap().frames;
        let lidar = FrameId::named("rover/lidar");
        let world_to_lidar = read_back.between(FrameId::WORLD, lidar).unwrap();
        let wanted = Transform3::from_translation(l(4.0), l(0.0), l(0.5));
        assert_eq!(world_to_lidar, wanted);

        for (frames, starts, contains) in [
            (
                &[("rovr", "rover/lidar", "0.0")][..],
                "frame `rover/lidar`, which hangs from `rovr`: ",
                "added to the tree before it is used",
            ),
            (
                &[("world", "rover", "0.0"), ("world", "rover", "1.0")],
                "frame `rover`, which hangs from `world`: ",
                "is there already",
            ),
            // Two that hang from each other, and one from itself.
            (
                &[("b", "a", "0.0"), ("a", "b", "0.0")],
                "frame `a`, which hangs from `b`: ",
                "added to the tree before it is used",
            ),
            (
                &[("a", "a", "0.0")],
                "frame `a`, which hangs from `a`: ",
                "added to the tree before it is used",
            ),
            (
                &[("world", "world", "0.0")],
                "frame `world`, which hangs from `world`: ",
                "is there already",
            ),
            // The parent is missing, and another frame has its number.
            (
                &[
                    ("world", "rover17/front_right_foot", "0.0"),
                    ("rover1116/rear_right_calf", "claw", "0.0"),
                ],
                "frame `claw`, which hangs from `rover1116/rear_right_calf`: ",
                "two names here have the same one, 383784447",
            ),
            (
                &[("world", "rover", "nan")],
                "frame `rover`, which hangs from `world`: ",
                "number 3 of `translation` is NaN",
            ),
        ] {
            let found = read::<Robots<T>>(&file(frames)).expect_err("it is no tree");
            assert!(
                found.starts_with(starts) && found.contains(contains),
                "{found}"
            );
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_stamp_and_two_frames_come_back() {
    let frame = FrameId::named("rover/lidar");
    let transform = Transform3::<f64>::from_translation(1.0, 2.0, 0.5);
    let text = comes_back(Stamped {
        time: Time::ZERO + Duration::from_millis(1500),
        frame,
        value: transform,
    });
    let number = frame.as_u32();
    let head = format!("time = 1.5\nframe = {number}\n");
    assert!(text.starts_with(&head), "{text}");
    comes_back(Framed {
        parent: FrameId::WORLD,
        child: frame,
        transform,
    });
    comes_back(Framed {
        parent: FrameId::WORLD,
        child: frame,
        transform: Transform2::new(0.5_f32, 1.0, 2.0),
    });
}

#[test]
fn a_binary_format_is_told_how_many_frames_come() {
    let mut frames = FrameTree::<f64>::new();
    assert_tokens(&frames, &[Token::Seq { len: Some(0) }, Token::SeqEnd]);

    let at = Transform3::from_translation(1.0, 2.0, 3.0);
    frames.add(FrameId::WORLD, "rover", at).unwrap();
    let tuple = |numbers: &[f64]| {
        let len = numbers.len();
        let mut tokens = vec![Token::Tuple { len }];
        tokens.extend(numbers.iter().map(|&number| Token::F64(number)));
        tokens.push(Token::TupleEnd);
        tokens
    };
    let field = Token::Str;
    let start = |name, len| Token::Struct { name, len };
    let tokens = [
        vec![Token::Seq { len: Some(1) }, start("Frame", 3)],
        vec![field("parent"), field("world")],
        vec![field("name"), field("rover")],
        vec![field("parent_to_child"), start("Transform3", 2)],
        vec![field("rotation")],
        tuple(&[0.0, 0.0, 0.0, 1.0]),
        vec![field("translation")],
        tuple(&[1.0, 2.0, 3.0]),
        vec![Token::StructEnd, Token::StructEnd, Token::SeqEnd],
    ];
    assert_tokens(&frames, &tokens.concat());
}
