use serde::{Deserialize, Serialize};
use crate::{BodyState, Mover, Result, Robot, Target, World};
use thunderjaw_core::{Duration, Float, Measurement, Point3, Rng, Time, Transform3, Vector3};

mod beacon;
mod depth;
mod detector;
mod fault;
mod gps;
mod imu;
mod joints;
mod lidar;
mod odometry;
pub use beacon::BeaconReceiver;
pub use depth::DepthCamera;
pub use detector::Detector;
pub use fault::Faults;
pub(crate) use fault::{Mounted, Post, Running, arrived};
pub use gps::{Gps, GpsDrift, Outage};
pub use imu::{Imu, ImuState};
pub use thunderjaw_core::ImuNoise;
pub use joints::{FootSwitches, JointEncoders};
pub use lidar::{Beam, Lidar2, Lidar3};
pub use odometry::{OdometryNoise, OdometryState, Slip, WheelOdometry};

/// Anything that measures. The type holds the settings and nothing else, so it can be copied,
/// written in a scenario file and mounted on any number of robots.
pub trait Sensor<T: Float = f64>: Send {
    /// What it gives, as a type, so a reading comes back as one.
    type Output: Measurement<T>;
    /// What it remembers from one reading to the next: a bias, a running pose, or nothing.
    type State: Default + Send;

    fn frame(&self) -> SensorFrame { SensorFrame::Mount }

    /// Called once, as the sensor is mounted. It may note where things begin, or refuse.
    fn start(&self, _scene: &Scene<'_, T>, _noise: &mut Rng) -> Result<Self::State> {
        Ok(Self::State::default())
    }

    /// One reading, or `None` when there is nothing to report. Called only when one is due.
    /// `faults` is missing when faults are switched off, and is a stream of its own, so
    /// switching them never changes the ordinary noise.
    fn sense(
        &self,
        state: &mut Self::State,
        scene: &Scene<'_, T>,
        noise: &mut Rng,
        faults: Option<&mut Rng>,
    ) -> Result<Option<Self::Output>>;
}

/// The frame a sensor's readings are given in. The simulation stamps them with it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorFrame {
    /// The sensor itself, which moves with the robot: a lidar, an IMU.
    Mount,
    /// Where the robot's body was when the sensor was mounted: odometry.
    Start,
    World,
}

/// What a sensor may look at: the truth, and its own place in it.
pub struct Scene<'a, T: Float = f64> {
    pub world: &'a World,
    pub robot: &'a dyn Robot<T>,
    pub targets: &'a [Target<T>],
    pub movers: &'a [Mover<T>],
    pub landmarks: &'a [Point3<T>],
    pub body_to_sensor: Transform3<T>,
    pub time: Time,
    pub interval: Duration, // since this sensor's last reading
}

impl<T: Float> Scene<'_, T> {
    pub fn body(&self) -> &BodyState<T> { self.robot.state() }

    /// Where the sensor is in the world.
    pub fn pose(&self) -> Transform3<T> { self.body().pose * self.body_to_sensor }

    /// Where it was a moment ago, for a sensor that takes time over one reading.
    pub fn pose_before(&self, ago: T) -> Transform3<T> {
        self.body().pose.plus(&(self.body().twist * -ago)) * self.body_to_sensor
    }

    /// How fast the sensor itself moves, in the world frame. Off the middle of a turning robot
    /// this is not how fast the robot moves.
    pub fn velocity(&self) -> Vector3<T> {
        let Self { body_to_sensor: mount, .. } = self;
        let (pose, twist) = (&self.body().pose, &self.body().twist);
        pose.direction_to_parent(twist.linear + twist.angular.cross(&mount.translation))
    }

    /// A point of the world in the sensor's own frame, if it is in view and nothing solid
    /// stands in between.
    pub fn look(&self, view: &View<T>, point: &Point3<T>) -> Option<Point3<T>> {
        let pose = self.pose();
        let seen = Some(pose.to_child(*point)).filter(|p| view.holds(p))?;
        let eye = Point3::from(pose.translation);
        let distance = (point - eye).norm();
        // One centimetre short, so that a beacon fixed to a wall is not hidden by that wall.
        let reach = distance - T::lit(0.01);
        let clear = reach <= T::zero()
            || self.world.cast_ray(&eye, &((point - eye) / distance), reach).is_none();
        clear.then_some(seen)
    }
}

/// How far a sensor sees and how wide, measured in its own level plane.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct View<T: Float = f64> {
    pub range: T, // m
    pub width: T, // rad, 2π for all the way round
}

impl<T: Float> View<T> {
    pub fn holds(&self, point: &Point3<T>) -> bool {
        point.coords.xy().norm() <= self.range
            && point.y.atan2(point.x).abs() <= self.width * T::lit(0.5)
    }

    pub fn area(&self) -> T { self.range * self.range * self.width * T::lit(0.5) }
}
