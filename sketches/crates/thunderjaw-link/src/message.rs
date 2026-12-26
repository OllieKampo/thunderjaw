use crate::{Error, Result};
use serde::{Deserialize, Serialize};
use thunderjaw_core::{Command, Duration, GroundTruth, Post, Reading, RobotId, SensorInfo, SolidId, Stamped, Telemetry, Time, Transform3};

/// The version of everything in this file, and of the types of core that it carries. It goes up
/// with any change to them, and the two ends talk only if they have the same. A test holds the
/// bytes of every message, and fails if one changes and this does not.
pub const SCHEMA: u16 = 1;

/// What a program says to the one that has the robots.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum Ask {
    /// First, and once.
    Hello(Hello),
    Command(Command),
    /// The clock may run up to this time. Only for one that holds it.
    Allow(Time),
    /// What a robot that is driven from here tells the others that explore with it.
    Post(Post),
}

/// What the program that has the robots says.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[non_exhaustive]
pub enum Tell {
    /// The answer to `Hello`.
    Welcome(Welcome),
    /// The order, or the whole session, is not taken, and why.
    Refused(String),
    Telemetry(Telemetry),
    /// From the sensor of this number in the welcome.
    Reading(u16, Stamped<Reading>),
    Truth(GroundTruth),
    /// A robot has run into something. It goes to those that are told the truth.
    Bump(Time, RobotId, SolidId),
    Post(Post),
    /// The clock has come to where this session allowed it to, and all that happened up to there has been told.
    Reached(Time),
    /// So many readings and the like were left out, because this session does not read fast enough.
    LeftOut(u32),
    /// The run has ended.
    Over,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Hello {
    /// For people. Orders of sessions that hold the clock are taken in the order of their names.
    pub name: String,
    pub wants: Wants,
}

/// What a session wants to be told, and whether it holds the clock. Telemetry, posts and refusals
/// come to everyone.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Wants {
    pub readings: Readings,
    /// Where everything really is, this often. A server may refuse it.
    pub truth: Option<Duration>,
    /// The simulation then waits for this session: it runs up to the time that it allows, and as
    /// fast as it can. Such a run is the same every time, and the same as one in a single program.
    pub clock: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum Readings {
    #[default]
    None,
    All,
    /// A sensor by its full name, as in `rover/lidar`, or a robot for all that is on it.
    Of(Vec<String>),
}

impl Readings {
    pub fn take(&self, sensor: &str) -> bool {
        let robot = sensor.split_once('/').map_or(sensor, |(robot, _)| robot);
        match self { Self::None => false, Self::All => true, Self::Of(names) => names.iter().any(|name| name == sensor || name == robot) }
    }
}

/// What there is.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Welcome {
    pub time: Time,
    pub step: Duration, // of a simulation, and zero for real robots
    pub robots: Vec<String>, // in the order of their numbers
    pub sensors: Vec<SensorInfo>, // the same
}

/// Whether numbers from outside can be let in.
pub(crate) fn sound(ask: &Ask) -> Result<()> {
    let place = |pose: &Transform3| pose.translation.iter().all(|v| v.is_finite()) && (pose.rotation.quaternion().norm() - 1.0).abs() < 1e-6;
    let good = match ask {
        Ask::Command(Command::Robot { action, .. }) => action.is_finite() && if let thunderjaw_core::Action::Goal(pose) = action { place(pose) } else { true },
        Ask::Command(Command::Clock(thunderjaw_core::ClockCommand::Speed(speed))) => speed.is_finite() && *speed > 0.0,
        Ask::Command(Command::Clock(thunderjaw_core::ClockCommand::Advance(by))) => *by >= Duration::ZERO,
        Ask::Post(post) => place(&post.pose) && post.velocity.iter().chain([&post.radius]).all(|v| v.is_finite())
            && post.way.iter().all(|place| place.iter().all(|v| v.is_finite()))
            && post.claim.is_none_or(|claim| claim.place.iter().chain([&claim.away]).all(|v| v.is_finite())),
        _ => true,
    };
    if good { Ok(()) } else { Err(Error::NotFinite) }
}
