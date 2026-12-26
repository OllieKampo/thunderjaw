use crate::{Duration, Float, JointCommand, Point3, RobotId, Transform3, VelocityCommand};

/// Everything the app's controls, scenario scripts and `link` can say. Arrives in 0.2.0.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
#[non_exhaustive]
pub enum Command<T: Float = f64> {
    Robot { robot: RobotId, action: Action<T> },
    Clock(ClockCommand),
}

#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
#[non_exhaustive]
pub enum Action<T: Float = f64> {
    Velocity(VelocityCommand<T>),
    Joints(JointCommand<T>), // 0.6.0
    Thrusts([T; 4]),         // newtons, one per rotor of a quadrotor; 0.5.0
    Waypoint(Point3<T>),  // go straight there
    Goal(Transform3<T>),  // plan a way there
    Explore,              // 0.11.0
    Stop,
}

impl<T: Float> Action<T> {
    /// Whether every number in it is one.
    pub fn is_finite(&self) -> bool {
        let all = |values: &[T]| values.iter().all(|v| v.is_finite());
        match self {
            Self::Velocity(v) => all(&[v.forward, v.sideways, v.up, v.turn]),
            Self::Joints(JointCommand::Torques(torques)) => all(torques),
            Self::Joints(JointCommand::Targets { positions, feed_forward }) => all(positions) && feed_forward.as_deref().is_none_or(all),
            Self::Thrusts(thrusts) => all(thrusts),
            Self::Waypoint(place) => all(place.coords.as_slice()),
            Self::Goal(pose) => all(pose.translation.as_slice()) && all(pose.rotation.coords.as_slice()),
            Self::Explore | Self::Stop => true,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ClockCommand {
    Pause,
    Resume,
    Advance(Duration),
    Speed(f32), // times real time
}
