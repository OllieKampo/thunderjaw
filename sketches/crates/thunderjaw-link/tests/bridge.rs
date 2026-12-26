//! A ground station that speaks MAVLink and nothing else.
use mavlink::dialects::common::*;
use mavlink::{MavHeader, MavlinkReader, write_v2_msg};
use std::net::UdpSocket;
use std::thread;
use std::time::{Duration as Wait, Instant};
use thunderjaw_core::*;
use thunderjaw_link::{Error, *};

const NOTHING: u16 = 0b1111_1111_1111 & !512; // of what a target holds

fn target(robot: u8, uses: u16, frame: MavFrame) -> SET_POSITION_TARGET_LOCAL_NED_DATA {
    SET_POSITION_TARGET_LOCAL_NED_DATA {
        time_boot_ms: 0, x: 0.0, y: 0.0, z: 0.0, vx: 0.0, vy: 0.0, vz: 0.0, afx: 0.0, afy: 0.0, afz: 0.0, yaw: 0.0, yaw_rate: 0.0,
        type_mask: PositionTargetTypemask::from_bits_truncate(NOTHING & !uses), target_system: robot, target_component: 1, coordinate_frame: frame,
    }
}

#[test]
fn a_ground_station_sees_and_commands_the_robots() {
    let mut host = Host::listen("127.0.0.1:0", Rules::default(), Welcome { robots: vec!["red".into(), "blue".into()], ..Default::default() }).unwrap();
    let station = UdpSocket::bind("127.0.0.1:0").unwrap();
    station.set_read_timeout(Some(Wait::from_secs(5))).unwrap();
    let (at, listens) = (host.address().unwrap(), station.local_addr().unwrap());
    let bridge = thread::spawn(move || {
        let session = Session::connect(at, "mavlink", Wants::default()).unwrap();
        let mut bridge = Bridge::new(session, listens).unwrap();
        loop { if let Err(error) = bridge.step(Duration::from_millis(5)) { break error } }
    });
    assert!(matches!(host.hear(Wait::from_secs(5)), Some(Heard::Joined(..))));
    let hear = || {
        let mut bytes = [0; 512];
        let (size, from) = station.recv_from(&mut bytes).unwrap();
        let (header, message) = MavlinkReader::new(&bytes[..size]).read_any_message::<MavMessage>().unwrap();
        (header.system_id, message, from)
    };
    let (first, second) = (hear(), hear());
    assert!((first.0, second.0) == (1, 2) && matches!(first.1, MavMessage::HEARTBEAT(_)));
    let say = |message: MavMessage| {
        let mut bytes = vec![];
        write_v2_msg(&mut bytes, MavHeader { system_id: 255, component_id: 190, sequence: 0 }, &message).unwrap();
        station.send_to(&bytes, first.2).unwrap();
    };

    // Blue faces along our y, which is west for a ground station, and climbs a slope.
    let pose = Transform3::new(Rotation::from_euler_angles(0.1, -0.2, 1.5), Vector3::new(1.0, 2.0, 3.0));
    let telemetry = |activity| Telemetry { robot: RobotId(1), time: Time::ZERO + Duration::from_millis(1500), pose, velocity: VelocityCommand { forward: 0.5, turn: 0.25, ..Default::default() }, activity };
    host.tell_all(telemetry(Activity::Steered));
    let mut told = vec![];
    while told.len() < 2 { let (robot, message, _) = hear(); if !matches!(message, MavMessage::HEARTBEAT(_)) { assert_eq!(robot, 2); told.push(message) } }
    let [MavMessage::LOCAL_POSITION_NED(place), MavMessage::ATTITUDE(lies)] = &told[..] else { panic!("{told:?}") };
    let ahead = pose.direction_to_parent(Vector3::new(0.5, 0.0, 0.0));
    assert_eq!((place.time_boot_ms, place.x, place.y, place.z), (1500, 1.0, -2.0, -3.0));
    assert!((f64::from(place.vx) - ahead.x).abs() + (f64::from(place.vy) + ahead.y).abs() + (f64::from(place.vz) + ahead.z).abs() < 1e-6);
    // Nose up is a pitch below zero with z up, and above zero with z down. The compass turns the other way.
    assert!((lies.roll - 0.1).abs() < 1e-6 && (lies.pitch - 0.2).abs() < 1e-6 && (lies.yaw + 1.5).abs() < 1e-6 && lies.yawspeed == -0.25, "{lies:?}");

    let mut asked = || loop { if let Some(Heard::Asked(_, Ask::Command(Command::Robot { robot, action }))) = host.hear(Wait::from_secs(5)) { return (robot.0, action) } };
    // To the right and turning right, as seen from the robot: both are below zero for us.
    say(MavMessage::SET_POSITION_TARGET_LOCAL_NED(SET_POSITION_TARGET_LOCAL_NED_DATA { vx: 0.5, vy: 0.25, yaw_rate: 0.125, ..target(1, 0b1000_0001_1000, MavFrame::MAV_FRAME_BODY_FRD) }));
    assert_eq!(asked(), (0, Action::Velocity(VelocityCommand { forward: 0.5, sideways: -0.25, up: 0.0, turn: -0.125 })));
    // North, for a robot that faces nearly west, is to its right.
    say(MavMessage::SET_POSITION_TARGET_LOCAL_NED(SET_POSITION_TARGET_LOCAL_NED_DATA { vx: 1.0, ..target(2, 0b11_1000, MavFrame::MAV_FRAME_LOCAL_NED) }));
    let (1, Action::Velocity(speed)) = asked() else { panic!() };
    assert!((speed.forward - 1.5_f64.cos()).abs() < 1e-9 && (speed.sideways + 1.5_f64.sin()).abs() < 1e-9, "{speed:?}");
    say(MavMessage::SET_POSITION_TARGET_LOCAL_NED(SET_POSITION_TARGET_LOCAL_NED_DATA { x: 4.0, y: 5.0, z: 6.0, ..target(1, 0b11, MavFrame::MAV_FRAME_LOCAL_NED) }));
    assert_eq!(asked(), (0, Action::Waypoint(Point3::new(4.0, -5.0, 0.0))));
    say(MavMessage::SET_POSITION_TARGET_LOCAL_NED(SET_POSITION_TARGET_LOCAL_NED_DATA { x: 4.0, y: 5.0, yaw: -0.5, ..target(1, 0b100_0000_0011, MavFrame::MAV_FRAME_LOCAL_NED) }));
    let (0, Action::Goal(goal)) = asked() else { panic!() };
    assert!(goal.translation == Vector3::new(4.0, -5.0, 0.0) && (goal.rotation.euler_angles().2 - 0.5).abs() < 1e-7);

    let command = |command, param1| MavMessage::COMMAND_LONG(COMMAND_LONG_DATA { param1, param2: 0.0, param3: 0.0, param4: 0.0, param5: 0.0, param6: 0.0, param7: 0.0, command, target_system: 1, target_component: 1, confirmation: 0 });
    let answer = || loop { if let (_, MavMessage::COMMAND_ACK(answer), _) = hear() { return (answer.command, answer.result) } };
    say(command(MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, 0.0));
    assert_eq!((asked(), answer()), ((0, Action::Stop), (MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, MavResult::MAV_RESULT_ACCEPTED)));
    say(command(MavCmd::MAV_CMD_NAV_TAKEOFF, 0.0));
    assert_eq!(answer(), (MavCmd::MAV_CMD_NAV_TAKEOFF, MavResult::MAV_RESULT_UNSUPPORTED));
    // What makes no sense, or is for others, goes no further. Neither does a stranger's word.
    let text = || loop { if let (_, MavMessage::STATUSTEXT(line), _) = hear() { return String::from_utf8(<[u8; 50]>::from(line.text).to_vec()).unwrap().trim_end_matches('\0').to_owned() } };
    say(MavMessage::SET_POSITION_TARGET_LOCAL_NED(SET_POSITION_TARGET_LOCAL_NED_DATA { x: f32::NAN, ..target(1, 0b11, MavFrame::MAV_FRAME_LOCAL_NED) }));
    assert_eq!(text(), "the message holds NaN, infinity, or a rotation tha");
    say(MavMessage::SET_POSITION_TARGET_LOCAL_NED(target(1, 0b11, MavFrame::MAV_FRAME_GLOBAL)));
    assert_eq!(text(), "neither a position nor a velocity in a known frame");
    say(MavMessage::SET_POSITION_TARGET_LOCAL_NED(target(7, 0b11, MavFrame::MAV_FRAME_LOCAL_NED)));
    station.send_to(&[0xfd; 300], first.2).unwrap();
    UdpSocket::bind("127.0.0.1:0").unwrap().send_to(&[1, 2, 3], first.2).unwrap();
    say(command(MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, 0.0));
    assert_eq!(asked(), (0, Action::Stop));

    host.tell_all(telemetry(Activity::Failed("no way there: the goal is blocked".into())));
    assert_eq!(text(), "no way there: the goal is blocked");
    let begin = Instant::now();
    loop { if let (2, MavMessage::HEARTBEAT(beat), _) = hear() { assert_eq!(beat.system_status, MavState::MAV_STATE_CRITICAL); break } }
    assert!(begin.elapsed() < Wait::from_millis(1500));
    drop(host);
    assert!(matches!(bridge.join().unwrap(), Error::Over));
}
