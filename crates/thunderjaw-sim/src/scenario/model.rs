//! The kinds of robots and of sensors that a file can name.

use super::{At, SolidSpec};
use crate::{
    Ackermann, DiffDrive, Faults, Gps, Imu, Kinematic, Lidar2, Omni, Result, Simulation,
    WheelOdometry,
};
use serde::{Deserialize, Serialize};
use thunderjaw_core::{Float, RobotId, Shape, Solid, Transform2, Transform3, Vector3};

/// The kinds of robots that a file can name, each with its settings:
/// `model = { diff_drive = { wheel_base = 0.4 } }`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", rename_all = "snake_case")]
#[non_exhaustive]
pub enum RobotModel<T: Float = f64> {
    /// One on two wheels.
    DiffDrive(DiffDrive<T>),
    /// A car.
    Ackermann(Ackermann<T>),
    /// One that goes any way.
    Omni(Omni<T>),
}

/// The kinds of sensors that a file can name, each with its settings:
/// `sensor = { lidar2 = { beams = 181 } }`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", rename_all = "snake_case")]
#[non_exhaustive]
pub enum SensorModel<T: Float = f64> {
    /// Wheels that count.
    WheelOdometry(WheelOdometry<T>),
    /// A gyroscope and an accelerometer.
    Imu(Imu<T>),
    /// A GPS receiver.
    Gps(Gps<T>),
    /// A flat lidar.
    Lidar2(Lidar2<T>),
}

/// So that whoever adds one in code gives the settings alone.
macro_rules! from_its_settings {
    ($model:ident: $($kind:ident)*) => {
        $(impl<T: Float> From<$kind<T>> for $model<T> {
            fn from(settings: $kind<T>) -> Self {
                Self::$kind(settings)
            }
        })*
    };
}

from_its_settings!(RobotModel: DiffDrive Ackermann Omni);
from_its_settings!(SensorModel: WheelOdometry Imu Gps Lidar2);

impl<T: Float> RobotModel<T> {
    /// A body that fits this kind of robot, for one that is given none. It
    /// stands on the floor.
    ///
    /// - One on two wheels is round, with its middle over theirs. It is as high
    ///   as the wheels are apart, and 1.4 times as wide.
    /// - A car is a box over both axles. It is 1.4 times as long as these are
    ///   apart, and 0.6 times as wide and as high.
    /// - One that goes any way has no size in its settings. It is round, 42 cm
    ///   wide and 30 cm high, like the first with its default.
    pub fn usual_body(&self) -> SolidSpec<T> {
        let times = |length: T, factor: f64| length * T::lit(factor);
        let (shape, height, x) = match self {
            Self::DiffDrive(DiffDrive { wheel_base, .. }) => {
                let (radius, height) = (times(*wheel_base, 0.7), *wheel_base);
                (Shape::Cylinder { radius, height }, height, T::zero())
            }
            Self::Ackermann(Ackermann { wheel_base, .. }) => {
                let [length, side] = [1.4, 0.6].map(|factor| times(*wheel_base, factor));
                let size = Vector3::new(length, side, side);
                (Shape::Box { size }, side, times(*wheel_base, 0.5))
            }
            Self::Omni(_) => {
                let [radius, height] = [0.21, 0.3].map(T::lit);
                (Shape::Cylinder { radius, height }, height, T::zero())
            }
        };
        let at = At {
            x,
            z: times(height, 0.5),
            ..At::default()
        };
        SolidSpec { shape, at }
    }

    pub(super) fn add_to(
        &self,
        simulation: &mut Simulation<T>,
        name: &str,
        body: Solid<T>,
        start: Transform2<T>,
    ) -> Result<RobotId> {
        match *self {
            Self::DiffDrive(drive) => {
                simulation.add_robot(name, Kinematic::new(drive, body, start)?)
            }
            Self::Ackermann(drive) => {
                simulation.add_robot(name, Kinematic::new(drive, body, start)?)
            }
            Self::Omni(drive) => simulation.add_robot(name, Kinematic::new(drive, body, start)?),
        }
    }
}

impl<T: Float> SensorModel<T> {
    pub(super) fn mount_on(
        &self,
        simulation: &mut Simulation<T>,
        robot: RobotId,
        name: &str,
        at: Transform3<T>,
        hz: f64,
        faults: Faults<T>,
    ) -> Result<()> {
        // The type of a sensor's id goes by what the sensor gives.
        macro_rules! mount {
            ($($kind:ident)*) => {
                match self {
                    $(Self::$kind(sensor) => {
                        let id = simulation.mount(robot, name, at, hz, sensor.clone())?;
                        simulation.set_faults(id, faults)
                    })*
                }
            };
        }
        mount!(WheelOdometry Imu Gps Lidar2)
    }
}
