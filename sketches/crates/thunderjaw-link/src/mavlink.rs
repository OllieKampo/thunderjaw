use crate::{Error, Result, Session, Tell};
use mavlink::dialects::common::{
    ATTITUDE_DATA, COMMAND_ACK_DATA, HEARTBEAT_DATA, LOCAL_POSITION_NED_DATA, MavAutopilot, MavCmd, MavFrame, MavMessage, MavModeFlag, MavResult,
    MavSeverity, MavState, MavType, PositionTargetTypemask as Mask, SET_POSITION_TARGET_LOCAL_NED_DATA, STATUSTEXT_DATA,
};
use mavlink::{MavHeader, MavlinkReader, error::MessageReadError, write_v2_msg};
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::time::{Duration as Wait, Instant};
use thunderjaw_core::{Action, Activity, Duration, Point3, RobotId, Rotation, Telemetry, Transform3, Vector3, VelocityCommand};

/// Lets a ground station or a script that speaks MAVLink 2 command the robots. It is an ordinary
/// session on the one side, so it needs nothing from the server, and UDP on the other.
///
/// Each robot is a system of its own, numbered from 1. MAVLink's x points north, y east and z down.
/// Ours points along x, y to its left and z up, so its north is our x and its east is our minus y.
///
/// Carried over: heartbeats, position, velocity and attitude, and failures as text, one way; and
/// speeds, goals, stop and disarm the other. MAVLink has no words for exploring, joints, shared
/// maps, the clock and the truth, so these need the link itself.
pub struct Bridge {
    session: Session,
    socket: UdpSocket,
    station: SocketAddr,
    robots: Vec<Told>,
    beaten: Option<Instant>,
}

/// What was last told of a robot.
#[derive(Clone)]
struct Told { sequence: u8, yaw: f64, moves: bool, failed: Option<String> }

/// So long is a line of text in MAVLink.
const LINE: usize = 50;

impl Bridge {
    /// `station` is where a ground station listens, usually port 14550.
    pub fn new(session: Session, station: impl ToSocketAddrs) -> Result<Self> {
        let count = session.welcome().robots.len();
        if count > 250 { return Err(Error::Refused("MAVLink numbers no more than 250 robots".into())) }
        let station = station.to_socket_addrs()?.next().ok_or(Error::NotALink)?;
        let socket = UdpSocket::bind(if station.ip().is_loopback() { "127.0.0.1:0" } else { "0.0.0.0:0" })?;
        socket.set_nonblocking(true)?;
        Ok(Self { session, socket, station, robots: vec![Told { sequence: 0, yaw: 0.0, moves: false, failed: None }; count], beaten: None })
    }

    /// Carries over whatever there is either way, and waits up to so long for the robots to say something.
    pub fn step(&mut self, wait: Duration) -> Result<()> {
        if self.beaten.is_none_or(|beaten| beaten.elapsed() >= Wait::from_secs(1)) {
            self.beaten = Some(Instant::now());
            for robot in 0..self.robots.len() { self.beat(robot) }
        }
        let mut datagram = [0; 2048];
        while let Ok((size, from)) = self.socket.recv_from(&mut datagram) {
            // Anyone may send us something, but only the station is listened to.
            if from != self.station { continue }
            let mut reader = MavlinkReader::new(&datagram[..size]);
            loop {
                match reader.read_any_message::<MavMessage>() {
                    Ok((_, message)) => self.obey(&message)?,
                    Err(MessageReadError::Io(_)) => break,
                    Err(MessageReadError::Parse(_)) => {} // a message that we do not know
                }
            }
        }
        let first = self.session.next(wait)?;
        for tell in first.into_iter().chain(self.session.news()?) {
            match tell {
                Tell::Telemetry(telemetry) => self.tell(&telemetry),
                Tell::Refused(why) => self.say(0, &why),
                _ => {}
            }
        }
        Ok(())
    }

    fn obey(&mut self, message: &MavMessage) -> Result<()> {
        let robot = |system: u8| RobotId(u16::from(system).wrapping_sub(1));
        match message {
            MavMessage::SET_POSITION_TARGET_LOCAL_NED(target) if self.is_ours(target.target_system) => {
                let robot = robot(target.target_system);
                match order(target, self.robots[usize::from(robot.0)].yaw) {
                    Some(order) => self.give(robot, order).map(|_| ())?,
                    None => self.say(usize::from(robot.0), "neither a position nor a velocity in a known frame"),
                }
            }
            MavMessage::COMMAND_LONG(command) if self.is_ours(command.target_system) => {
                let robot = robot(command.target_system);
                let result = match command.command {
                    // Pause, and disarm.
                    MavCmd::MAV_CMD_DO_PAUSE_CONTINUE | MavCmd::MAV_CMD_COMPONENT_ARM_DISARM if command.param1 == 0.0 => self.give(robot, Action::Stop)?,
                    MavCmd::MAV_CMD_COMPONENT_ARM_DISARM => MavResult::MAV_RESULT_ACCEPTED, // ours are always armed
                    _ => MavResult::MAV_RESULT_UNSUPPORTED,
                };
                self.send(usize::from(robot.0), &MavMessage::COMMAND_ACK(COMMAND_ACK_DATA { command: command.command, result }));
            }
            _ => {}
        }
        Ok(())
    }

    fn is_ours(&self, system: u8) -> bool { (1..=self.robots.len()).contains(&usize::from(system)) }

    /// An order that makes no sense is refused, and does not end the session.
    fn give(&mut self, robot: RobotId, action: Action) -> Result<MavResult> {
        match self.session.send(robot, action) {
            Ok(()) => Ok(MavResult::MAV_RESULT_ACCEPTED),
            Err(error @ Error::NotFinite) => { self.say(usize::from(robot.0), &error.to_string()); Ok(MavResult::MAV_RESULT_DENIED) }
            Err(error) => Err(error),
        }
    }

    fn beat(&mut self, robot: usize) {
        let told = &self.robots[robot];
        let system_status = if told.failed.is_some() { MavState::MAV_STATE_CRITICAL } else if told.moves { MavState::MAV_STATE_ACTIVE } else { MavState::MAV_STATE_STANDBY };
        self.send(robot, &MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 0,
            mavtype: MavType::MAV_TYPE_GENERIC,
            autopilot: MavAutopilot::MAV_AUTOPILOT_GENERIC,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED | MavModeFlag::MAV_MODE_FLAG_GUIDED_ENABLED,
            system_status,
            mavlink_version: 3,
        }));
    }

    fn tell(&mut self, telemetry: &Telemetry) {
        let robot = usize::from(telemetry.robot.0);
        let (time_boot_ms, at, v) = ((telemetry.time.as_nanos() / 1_000_000) as u32, telemetry.pose.translation, &telemetry.velocity);
        let speed = telemetry.pose.direction_to_parent(Vector3::new(v.forward, v.sideways, v.up));
        let (roll, pitch, yaw) = telemetry.pose.rotation.euler_angles();
        let [[x, y, z], [vx, vy, vz], [roll, pitch, yaw_ned]] = [[at.x, at.y, at.z], [speed.x, speed.y, speed.z], [roll, pitch, yaw]].map(turned);
        self.send(robot, &MavMessage::LOCAL_POSITION_NED(LOCAL_POSITION_NED_DATA { time_boot_ms, x, y, z, vx, vy, vz }));
        self.send(robot, &MavMessage::ATTITUDE(ATTITUDE_DATA { time_boot_ms, roll, pitch, yaw: yaw_ned, rollspeed: 0.0, pitchspeed: 0.0, yawspeed: -v.turn as f32 }));
        let failed = if let Activity::Failed(why) = &telemetry.activity { Some(why.clone()) } else { None };
        if let Some(why) = failed.as_ref().filter(|_| self.robots[robot].failed != failed) { self.say(robot, why) }
        let told = &mut self.robots[robot];
        (told.yaw, told.moves, told.failed) = (yaw, speed.norm() + v.turn.abs() > 0.0, failed);
    }

    fn say(&mut self, robot: usize, text: &str) {
        let text: String = text.chars().map(|c| if c.is_ascii() { c } else { '?' }).take(LINE).collect();
        self.send(robot, &MavMessage::STATUSTEXT(STATUSTEXT_DATA { severity: MavSeverity::MAV_SEVERITY_WARNING, text: text.as_str().into() }));
    }

    /// UDP says nothing if nobody listens, and that is no reason to stop.
    fn send(&mut self, robot: usize, message: &MavMessage) {
        let sequence = self.robots[robot].sequence;
        self.robots[robot].sequence = sequence.wrapping_add(1);
        let mut bytes = Vec::with_capacity(64);
        let header = MavHeader { system_id: robot as u32 + 1, component_id: 1, sequence };
        if write_v2_msg(&mut bytes, header, message).is_ok() { let _ = self.socket.send_to(&bytes, self.station); }
    }
}

/// From north, east, down to ours or back: half a turn about x.
fn turned([x, y, z]: [f64; 3]) -> [f32; 3] { [x as f32, -y as f32, -z as f32] }

/// What a target asks for. Its mask says which of its numbers to leave out.
#[allow(deprecated)] // two of the frames, which scripts go on sending
fn order(target: &SET_POSITION_TARGET_LOCAL_NED_DATA, yaw: f64) -> Option<Action> {
    let has = |ignored: Mask| !target.type_mask.intersects(ignored);
    let [x, y, z] = [f64::from(target.x), -f64::from(target.y), -f64::from(target.z)];
    if has(Mask::POSITION_TARGET_TYPEMASK_X_IGNORE | Mask::POSITION_TARGET_TYPEMASK_Y_IGNORE) {
        if target.coordinate_frame != MavFrame::MAV_FRAME_LOCAL_NED { return None }
        let z = if has(Mask::POSITION_TARGET_TYPEMASK_Z_IGNORE) { z } else { 0.0 };
        return Some(if has(Mask::POSITION_TARGET_TYPEMASK_YAW_IGNORE) {
            Action::Goal(Transform3::new(Rotation::from_euler_angles(0.0, 0.0, -f64::from(target.yaw)), Vector3::new(x, y, z)))
        } else {
            Action::Waypoint(Point3::new(x, y, z))
        });
    }
    if !has(Mask::POSITION_TARGET_TYPEMASK_VX_IGNORE | Mask::POSITION_TARGET_TYPEMASK_VY_IGNORE) { return None }
    let (sin, cos) = match target.coordinate_frame {
        MavFrame::MAV_FRAME_LOCAL_NED => (-yaw).sin_cos(),
        MavFrame::MAV_FRAME_BODY_NED | MavFrame::MAV_FRAME_BODY_OFFSET_NED | MavFrame::MAV_FRAME_BODY_FRD => (0.0, 1.0),
        _ => return None,
    };
    let (vx, vy) = (f64::from(target.vx), -f64::from(target.vy));
    Some(Action::Velocity(VelocityCommand {
        forward: cos * vx - sin * vy,
        sideways: sin * vx + cos * vy,
        up: if has(Mask::POSITION_TARGET_TYPEMASK_VZ_IGNORE) { -f64::from(target.vz) } else { 0.0 },
        turn: if has(Mask::POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE) { -f64::from(target.yaw_rate) } else { 0.0 },
    }))
}
