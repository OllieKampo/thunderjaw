//! The bytes of a frame, held to a stored one that the front end reads in a
//! test of its own (`apps/ui/src/frame.test.ts`).

use std::f32::consts::FRAC_1_SQRT_2;
use std::f64::consts::FRAC_PI_2;
use std::path::PathBuf;

use serde_json::{Value, json};
use thunderjaw_core::{
    Action, Duration, Point3, Rotation, Time, Transform2, Transform3, Vector3, VelocityCommand,
};
use thunderjaw_shell::{Frame, Live};
use thunderjaw_sim::{At, DiffDrive, Scenario};

/// A frame that has something of everything, with no number twice. It is far
/// out, so that it also shows how the origin is used.
fn example() -> Frame<'static> {
    let tilted = Transform3::new(
        Rotation::from_euler_angles(0.1, -0.2, 0.3),
        Vector3::new(1_000_003.25, -2_002.5, 0.125),
    );
    Frame {
        number: 41,
        step: 6_200,
        time: Time::from_nanos(12_400_000_001),
        step_length: Duration::from_millis(2),
        paused: true,
        origin: Point3::new(1_000_000.0, -2_000.0, 0.0),
        markers: vec![
            Transform2::new(0.5, 1_000_001.1, -1_992.7).to_spatial(0.0),
            tilted,
        ],
        points: const {
            &[
                Point3::new(999_999.9, -1_999.3, 0.3),
                Point3::new(1_000_012.0, -2_003.1, 2.2),
            ]
        },
    }
}

/// The same numbers by name, as the front end should find them.
fn named(frame: &Frame) -> Value {
    let drawn = |places: Vec<f64>| -> Vec<f64> {
        places
            .iter()
            .map(|number| f64::from(*number as f32))
            .collect()
    };
    let marker = |marker: &Transform3| {
        let place = marker.translation - frame.origin.coords;
        let turn = marker.rotation.quaternion();
        drawn(vec![
            place.x, place.y, place.z, turn.i, turn.j, turn.k, turn.w,
        ])
    };
    let point = |point: &Point3<f64>| drawn((point - frame.origin).iter().copied().collect());
    json!({
        "number": frame.number,
        "step": frame.step,
        "time": frame.time.as_nanos() as f64 / 1e9,
        "stepLength": frame.step_length.as_nanos() as f64 / 1e9,
        "paused": frame.paused,
        "origin": frame.origin.coords.as_slice(),
        "markers": frame.markers.iter().flat_map(marker).collect::<Vec<_>>(),
        "points": frame.points.iter().flat_map(point).collect::<Vec<_>>(),
    })
}

fn stored(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/stored")
        .join(name)
}

#[test]
fn a_frame_packs_into_the_stored_bytes() {
    let frame = example();
    assert_eq!(
        frame.pack(),
        std::fs::read(stored("frame.bin")).unwrap(),
        "the layout changed: give Frame::VERSION the next number, here and in \
         apps/ui/src/frame.ts, and store the frame again with \
         `cargo test -p thunderjaw-shell -- --ignored`"
    );
    let numbers = std::fs::read_to_string(stored("frame.json")).unwrap();
    assert_eq!(
        serde_json::from_str::<Value>(&numbers).unwrap(),
        named(&frame)
    );
}

#[test]
#[ignore = "writes the stored frame, which a change of the layout needs"]
fn store() {
    let numbers = serde_json::to_string_pretty(&named(&example())).unwrap();
    std::fs::write(stored("frame.json"), numbers + "\n").unwrap();
    std::fs::write(stored("frame.bin"), example().pack()).unwrap();
}

/// The `f32` at this byte.
fn drawn(bytes: &[u8], at: usize) -> f64 {
    f64::from(f32::from_le_bytes(bytes[at..at + 4].try_into().unwrap()))
}

#[test]
fn a_robot_far_from_the_origin_is_drawn_in_its_place() {
    for middle in [0.0, 499.0, 1e6, -1e6 + 499.0] {
        let mut scenario = Scenario::default();
        let start = At {
            x: middle,
            y: -middle,
            ..At::default()
        };
        scenario.add_robot("rover", DiffDrive::default(), start);
        let velocity = VelocityCommand {
            forward: 0.5,
            turn: 0.3,
            ..VelocityCommand::default()
        };
        scenario.cue(Duration::ZERO, "rover", Action::Velocity(velocity));
        let mut live = Live::new("far", scenario).unwrap();
        for number in 1..=250 {
            live.pass(Duration::from_millis(40));
            let frame = live.frame(number);
            let bytes = frame.pack();
            for (axis, truth) in frame.markers[0].translation.iter().enumerate() {
                let origin = f64::from_le_bytes(bytes[48 + 8 * axis..][..8].try_into().unwrap());
                let off = (origin + drawn(&bytes, 72 + 4 * axis) - truth).abs();
                assert!(off < 1e-4, "off by {off} m around {middle} m");
            }
        }
    }
    // What the origin is for: by itself an f32 would be off by centimetres.
    let alone = f64::from((1e6 + 0.03) as f32) - (1e6 + 0.03);
    assert!(alone.abs() > 0.02);
}

#[test]
fn a_heading_turns_anticlockwise_about_the_way_up() {
    let mut frame = example();
    frame.origin = Point3::origin();
    frame.markers = vec![Transform2::new(FRAC_PI_2, 1.0, 2.0).to_spatial(0.0)];
    let bytes = frame.pack();
    let numbers: Vec<f64> = (0..7)
        .map(|number| drawn(&bytes, 72 + 4 * number))
        .collect();
    let half = f64::from(FRAC_1_SQRT_2);
    assert_eq!(numbers, [1.0, 2.0, 0.0, 0.0, 0.0, half, half]);
}
