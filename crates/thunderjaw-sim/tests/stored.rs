//! What rays, bodies and robots met, and more, written and read back with the `serde` feature
//! on.
#![cfg(feature = "serde")]

use serde::Serialize;
use serde::de::DeserializeOwned;
use std::fmt::Debug;
use thunderjaw_core::{Duration, Point3, RobotId, Solid, Time, Transform3, Twist3, Vector3};
use thunderjaw_sim::{
    Ackermann, BodyState, Collision, DiffDrive, Faults, Gps, Imu, Lidar2, Limits, Omni, Outage,
    RayHit, SolidId, Touch, WheelOdometry, World,
};

/// Writes a value and reads it again, which gives the same one.
fn comes_back<V: Serialize + DeserializeOwned + PartialEq + Debug>(value: &V) {
    let text = serde_json::to_string(value).expect("it can be written");
    let back: V = serde_json::from_str(&text).expect("it can be read");
    assert_eq!(back, *value, "{text}");
}

#[test]
fn what_a_ray_met_comes_back_as_it_was() {
    let mut world = World::new();
    let wall = Solid::block([0.2, 4.0, 1.0], 3.0, 0.0, 0.1);
    world.add(wall).expect("it makes sense");
    for along in [Vector3::new(1.0, 0.1, 0.0), -Vector3::z()] {
        let hit = world.cast_ray(&Point3::new(0.0, 0.0, 0.3), &along, 10.0);
        let hit: RayHit = hit.expect("the ray is fine").expect("it meets something");
        comes_back(&hit);
    }
    let number = serde_json::to_string(&SolidId::GROUND).expect("it can be written");
    assert_eq!(number, "4294967295");
}

#[test]
fn what_a_body_ran_into_comes_back_as_it_was() {
    let mut world = World::new();
    let wall = Solid::block([0.2, 4.0, 1.0], 3.0, 0.0, 0.1);
    world.add(wall).expect("it makes sense");
    let body = Solid::block([0.4, 0.4, 0.4], 0.0, 0.0, 0.0);
    let ahead = Twist3::planar(5.0, 0.3, 0.1);
    let mut touches = Vec::new();
    let end = world.travel(
        &body,
        &Transform3::identity(),
        &ahead,
        Duration::from_secs(1.0),
        &mut touches,
    );
    assert!(end.is_ok() && touches.len() == 1);
    let touch: Touch = touches[0];
    comes_back(&touch);
    comes_back(&Collision {
        time: Time::from_nanos(123_456_789),
        robot: RobotId(3),
        touch,
    });
}

#[test]
fn a_drives_settings_and_a_state_come_back_as_they_were() {
    let limits = Limits {
        speed: 0.1,
        acceleration: 0.2,
        turn: 0.3,
        turn_acceleration: 0.7,
    };
    let wheels = DiffDrive {
        wheel_base: 0.31,
        limits,
    };
    comes_back(&wheels);
    comes_back(&Omni { limits });
    comes_back(&Ackermann::<f64>::default());
    comes_back(&Ackermann::<f32>::default());
    let mut state = BodyState::at_rest(Transform3::from_translation(0.1, 0.2, 0.3));
    state.twist = Twist3::planar(0.1, 0.0, 0.7);
    state.acceleration = Vector3::new(0.1, 0.2, 0.0);
    comes_back(&state);

    // A name that is misspelt counts as none.
    let text = serde_json::to_string(&wheels).expect("it can be written");
    let misspelt = text.replace("turn_acc", "turn_ack");
    assert!(
        serde_json::from_str::<DiffDrive>(&misspelt).is_err(),
        "{misspelt}"
    );
}

#[test]
fn a_sensors_settings_come_back_as_they_were() {
    let gps = Gps {
        level_noise: 0.1,
        height_noise: 0.3,
        outages: vec![
            Outage::During {
                from: Time::from_nanos(1_500_000_000),
                to: Time::from_nanos(2_000_000_001),
            },
            Outage::Inside {
                low: Point3::new(0.1, 0.2, 0.0),
                high: Point3::new(5.7, 9.3, 3.0),
            },
        ],
    };
    comes_back(&gps);
    comes_back(&Gps::<f32>::default());
    let wheels = WheelOdometry {
        radius_error: 0.01,
        base_error: -0.03,
        ..WheelOdometry::default()
    };
    comes_back(&wheels);
    comes_back(&WheelOdometry::<f32>::default());
    comes_back(&Imu::<f64>::default());
    comes_back(&Imu::<f32>::default());
    comes_back(&Lidar2::<f64>::default());
    comes_back(&Lidar2::<f32>::default());
    let text = serde_json::to_string(&gps).expect("it can be written");
    let misspelt = text.replace("level_noise", "levle_noise");
    assert!(serde_json::from_str::<Gps>(&misspelt).is_err());

    let faults = Faults {
        delay: Duration::from_millis(30),
        jitter: Duration::from_nanos(20_000_001),
        loss: 0.05,
    };
    comes_back(&faults);
    comes_back(&Faults::<f32>::default());
    let text = serde_json::to_string(&faults).expect("it can be written");
    assert_eq!(text, r#"{"delay":0.03,"jitter":0.020000001,"loss":0.05}"#);
    let misspelt = text.replace("loss", "lost");
    assert!(serde_json::from_str::<Faults>(&misspelt).is_err());
}
