//! The parts of a scenario: what stands where, and what each robot has.

use super::{RobotModel, SensorModel};
use crate::{Error, Faults, Result, Simulation};
use serde::{Deserialize, Serialize};
use thunderjaw_core::{
    Action, Duration, Float, RobotId, Rotation, Shape, Solid, Transform2, Transform3, Vector3,
};

/// Where something is and which way it is turned, in six numbers that a
/// person can read. What is left out is zero.
///
/// It is turned by the yaw about z first, then by the pitch about the y that
/// this gives, and then by the roll about the new x.
///
/// A scenario keeps these six and works out the transform from them each time.
/// So no rounding gets in by saving and loading it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct At<T: Float = f64> {
    /// In metres, as `y` and `z`.
    #[serde(skip_serializing_if = "is_nothing")]
    pub x: T,
    /// To the left of x.
    #[serde(skip_serializing_if = "is_nothing")]
    pub y: T,
    /// Up.
    #[serde(skip_serializing_if = "is_nothing")]
    pub z: T,
    /// The turn about z, in radians, and to the left if it is above zero.
    #[serde(skip_serializing_if = "is_nothing")]
    pub yaw: T,
    /// The turn about y, in radians. What faces along x then faces down if it
    /// is above zero.
    #[serde(skip_serializing_if = "is_nothing")]
    pub pitch: T,
    /// The turn about x, in radians.
    #[serde(skip_serializing_if = "is_nothing")]
    pub roll: T,
}

/// What a file can leave out without a loss. A zero with a minus is not that.
fn is_nothing<T: Float>(number: &T) -> bool {
    number.to_f64().to_bits() == 0
}

impl<T: Float> At<T> {
    /// The same as a transform, from what is placed to what it is placed in.
    pub fn transform(&self) -> Transform3<T> {
        let rotation = Rotation::from_euler_angles(self.roll, self.pitch, self.yaw);
        Transform3::new(rotation, Vector3::new(self.x, self.y, self.z))
    }

    /// Whether a file can leave it out.
    fn is_origin(&self) -> bool {
        let Self {
            x,
            y,
            z,
            yaw,
            pitch,
            roll,
        } = self;
        [x, y, z, yaw, pitch, roll].into_iter().all(is_nothing)
    }
}

/// What stands on the floor of a scenario, and above it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct WorldSpec<T: Float = f64> {
    /// The solids. A [`SolidId`](crate::SolidId) is the place in this list,
    /// from 0 on.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub solids: Vec<SolidSpec<T>>,
}

impl<T: Float> WorldSpec<T> {
    /// Adds a solid. Its place is that of its middle, so one that stands on
    /// the floor is half its height up.
    pub fn add(&mut self, shape: Shape<T>, at: At<T>) {
        self.solids.push(SolidSpec { shape, at });
    }
}

/// A shape and where its middle is.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct SolidSpec<T: Float = f64> {
    /// What it is.
    pub shape: Shape<T>,
    /// Where it is: in the world, or for a body in the frame of its robot.
    #[serde(default, skip_serializing_if = "At::is_origin")]
    pub at: At<T>,
}

impl<T: Float> SolidSpec<T> {
    /// The same with a transform.
    pub fn solid(&self) -> Solid<T> {
        Solid {
            shape: self.shape,
            at: self.at.transform(),
        }
    }
}

/// A robot, where it starts, and what is on it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", from = "ReadRobot<T>")]
pub struct RobotSpec<T: Float = f64> {
    /// What it is called in the scenario, and what its frame is called.
    pub name: String,
    /// What kind it is, with its settings.
    pub model: RobotModel<T>,
    /// Where it starts. A robot on wheels stands on the floor, so its height,
    /// its pitch and its roll are zero.
    #[serde(skip_serializing_if = "At::is_origin")]
    pub start: At<T>,
    /// What of it runs into things, in its own frame. A file that leaves it
    /// out gets the [usual one](RobotModel::usual_body) for this kind.
    pub body: SolidSpec<T>,
    /// The sensors on it.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub sensors: Vec<SensorSpec<T>>,
}

/// A robot as it is read, for its usual body depends on its kind.
#[derive(Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
struct ReadRobot<T: Float> {
    name: String,
    model: RobotModel<T>,
    #[serde(default)]
    start: At<T>,
    body: Option<SolidSpec<T>>,
    #[serde(default)]
    sensors: Vec<SensorSpec<T>>,
}

impl<T: Float> From<ReadRobot<T>> for RobotSpec<T> {
    fn from(read: ReadRobot<T>) -> Self {
        Self {
            name: read.name,
            body: read.body.unwrap_or_else(|| read.model.usual_body()),
            model: read.model,
            start: read.start,
            sensors: read.sensors,
        }
    }
}

/// A sensor on a robot, how often it reads, and what goes wrong with its
/// readings on their way.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct SensorSpec<T: Float = f64> {
    /// What it is called. Its full name has that of the robot in front, such
    /// as `rover/lidar`.
    pub name: String,
    /// How many times a second it reads. That becomes the nearest rate that
    /// fits the step, as [`Simulation::mount`] says.
    pub hz: f64,
    /// Where it is on the robot.
    #[serde(default, skip_serializing_if = "At::is_origin")]
    pub at: At<T>,
    /// What kind it is, with its settings.
    pub sensor: SensorModel<T>,
    /// How late its readings come, and how many never do. If this is left
    /// out, all come at once.
    #[serde(default)]
    pub faults: Faults<T>,
}

/// One order of the script: at this time, this robot is told that.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct Cue<T: Float = f64> {
    /// When, from the start of the run. It acts on the first step that begins
    /// then or later, and holds until the robot is told something else.
    pub time: Duration,
    /// The name of the robot.
    pub robot: String,
    /// What it is told.
    pub order: Action<T>,
}

impl<T: Float> Cue<T> {
    /// How many steps of this length are made before the one it acts on.
    ///
    /// # Panics
    ///
    /// If `step` is not longer than zero.
    pub fn steps_before(&self, step: Duration) -> i64 {
        let begun = self.time.div_steps(step);
        // One that began earlier is no longer to be had.
        begun + i64::from(step * begun < self.time)
    }
}

impl<T: Float> RobotSpec<T> {
    /// Puts a sensor on it, without faults, and gives it back for more.
    pub fn mount(
        &mut self,
        name: &str,
        sensor: impl Into<SensorModel<T>>,
        hz: f64,
        at: At<T>,
    ) -> &mut SensorSpec<T> {
        self.sensors.push(SensorSpec {
            name: name.to_owned(),
            hz,
            at,
            sensor: sensor.into(),
            faults: Faults::default(),
        });
        self.sensors.last_mut().expect("it was just added")
    }

    /// Adds it to a simulation, with its sensors.
    pub(super) fn add_to(&self, simulation: &mut Simulation<T>) -> Result<()> {
        let robot = (self.on_the_floor())
            .and_then(|start| (self.model).add_to(simulation, &self.name, self.body.solid(), start))
            .map_err(|error| error.within(format!("robot `{}`", self.name)))?;
        for sensor in &self.sensors {
            (sensor.mount_on(simulation, robot))
                .map_err(|error| error.within(format!("sensor `{}/{}`", self.name, sensor.name)))?;
        }
        Ok(())
    }

    /// Where it starts. Only a robot that flies could start anywhere else than
    /// on the floor.
    fn on_the_floor(&self) -> Result<Transform2<T>> {
        let At {
            x,
            y,
            z,
            yaw,
            pitch,
            roll,
        } = self.start;
        for (part, number) in [("z", z), ("pitch", pitch), ("roll", roll)] {
            if number != T::zero() {
                let value = number.to_f64();
                return Err(Error::NotOnTheFloor { part, value });
            }
        }
        Ok(Transform2::new(yaw, x, y))
    }
}

impl<T: Float> SensorSpec<T> {
    fn mount_on(&self, simulation: &mut Simulation<T>, robot: RobotId) -> Result<()> {
        let (name, at) = (&self.name, self.at.transform());
        (self.sensor).mount_on(simulation, robot, name, at, self.hz, self.faults)
    }
}
