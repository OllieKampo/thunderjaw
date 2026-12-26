use crate::{Duration, Float, JointState, Point3, RobotId, SolidId, Time, Transform3, Twist3, Vector3, VelocityCommand};
use alloc::{string::String, vec::Vec};

/// What a robot says of itself, for whoever watches it or commands it. Arrives in 0.11.0.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Telemetry<T: Float = f64> {
    pub robot: RobotId,
    pub time: Time,
    pub pose: Transform3<T>, // where it thinks it is
    pub velocity: VelocityCommand<T>, // as it was last told to move
    pub activity: Activity<T>,
}

/// What a robot is doing.
#[derive(Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
#[non_exhaustive]
pub enum Activity<T: Float = f64> {
    #[default]
    Idle,
    /// Moving as somebody tells it to, with no goal of its own.
    Steered,
    /// On its way to a goal.
    Driving { left: T, time: Option<Duration> },
    /// On its way, and waiting for something to get out of it.
    Blocked { left: T },
    Arrived,
    /// Looking for the end of its map, with so many places left that it knows of.
    Exploring { places: u32 },
    /// Nothing is left to see that it can get to.
    Explored,
    Failed(String),
}

/// A sensor on a robot, for whoever reads it from afar.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct SensorInfo<T: Float = f64> {
    pub name: String, // with the robot's, as in `rover/lidar`
    pub robot: RobotId,
    pub body_to_sensor: Transform3<T>,
    pub every: Duration, // between two readings
}

/// Everything that moves, as it truly is. Only a simulator can say this, and it goes its own way
/// so that no robot takes it for a reading.
#[derive(Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct GroundTruth<T: Float = f64> {
    pub time: Time,
    pub robots: Vec<(Transform3<T>, Twist3<T>)>, // in the order of their numbers. The twist is in the body frame
    pub movers: Vec<(SolidId, Transform3<T>)>,
    pub targets: Vec<(Point3<T>, Vector3<T>)>,
    pub joints: Vec<(RobotId, JointState<T>)>, // of the robots that have them
    /// One number for the whole state, the same on every machine.
    pub fingerprint: u64,
}
