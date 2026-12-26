use crate::{
    Ackermann, BeaconReceiver, CartPole, Check, DepthCamera, Detector, DiffDrive, Error, Faults, Figure, Flying,
    FootSwitches, Gps, Imu, JointEncoders, Kinematic, Lidar2, Lidar3, Omni, Patch, Pendulum, Quadrotor, Result, Route,
    Shape, Shove, Simulation, Solid, Standing, TargetMotion, Terrain, WheelOdometry, World, WorldGen,
};
use serde::{Deserialize, Serialize};
use std::path::Path;
use thunderjaw_core::{Action, Duration, Float, Point3, RobotId, Rotation, Transform3, Vector, Vector3, VelocityCommand};

const FORMAT: u32 = 1;

/// Everything a run starts from, as plain data. One read from a file and one put together in
/// code are the same value, so they give the same run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Scenario<T: Float = f64> {
    pub format: u32, // of the file. Leave it as it comes
    pub seed: u64,
    pub step: Duration,
    pub duration: Duration,
    pub world: WorldSpec<T>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub landmarks: Vec<Point3<T>>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub robots: Vec<RobotSpec<T>>, // moved in this order
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub targets: Vec<TargetSpec<T>>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub movers: Vec<MoverSpec<T>>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub script: Vec<Cue<T>>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub pass: Vec<Check<T>>,
    /// For the program that drives the robots: its name, and under that its settings. Nothing in
    /// this crate reads it.
    #[serde(skip_serializing_if = "toml::Table::is_empty")]
    pub program: toml::Table,
}

/// Where something stands, as six numbers that a person can read. The numbers are what is kept,
/// and the transform is worked out from them, so saving and loading never changes a run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct At<T: Float = f64> {
    #[serde(skip_serializing_if = "nothing")]
    pub x: T,
    #[serde(skip_serializing_if = "nothing")]
    pub y: T,
    #[serde(skip_serializing_if = "nothing")]
    pub z: T,
    #[serde(skip_serializing_if = "nothing")]
    pub yaw: T, // rad, as everywhere else
    #[serde(skip_serializing_if = "nothing")]
    pub pitch: T,
    #[serde(skip_serializing_if = "nothing")]
    pub roll: T,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct WorldSpec<T: Float = f64> {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub generate: Option<WorldGen>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub solids: Vec<SolidSpec<T>>, // on top of what is generated
    /// Uneven ground, in place of any that is generated.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub terrain: Option<Terrain>,
    /// How well everything here grips. If left out, that is up to the parts of each robot.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub friction: Option<f64>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub patches: Vec<Patch>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct SolidSpec<T: Float = f64> {
    pub shape: Shape<T>,
    #[serde(default)]
    pub at: At<T>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct RobotSpec<T: Float = f64> {
    pub name: String,
    pub model: RobotModel<T>,
    #[serde(default)]
    pub start: At<T>,
    /// What bumps into things, for a robot on wheels. A small upright cylinder if left out.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body: Option<SolidSpec<T>>,
    /// Where each joint begins, for a robot that has joints. All at zero if left out.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub joints: Vec<T>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sensors: Vec<SensorSpec<T>>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct SensorSpec<T: Float = f64> {
    pub name: String,
    pub hz: f64,
    #[serde(default)]
    pub at: At<T>,
    pub sensor: SensorModel<T>,
    #[serde(default)]
    pub faults: Faults<T>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct TargetSpec<T: Float = f64> {
    pub position: Point3<T>,
    pub velocity: Vector3<T>,
    pub motion: TargetMotion<T>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct MoverSpec<T: Float = f64> {
    pub figure: FigureSpec<T>,
    pub route: Route<T>,
    #[serde(default)]
    pub reactivity: T,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", rename_all = "snake_case", deny_unknown_fields)]
pub enum FigureSpec<T: Float = f64> {
    Solid(SolidSpec<T>),
    Person { height: T },
}

/// One line of the script: at this time, tell this robot that.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct Cue<T: Float = f64> {
    pub time: Duration, // from the start. It acts on the first step that begins at or after it
    pub robot: String,
    pub order: Order<T>,
}

/// What a script can say: the actions that make sense once, with a goal written as a person
/// would, and a push from outside.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", rename_all = "snake_case")]
#[non_exhaustive]
pub enum Order<T: Float = f64> {
    Velocity(VelocityCommand<T>),
    Waypoint(Point3<T>),
    Goal(At<T>),
    Explore,
    Stop,
    /// Not an order at all, but it has a time and a robot too.
    Push(Shove<T>),
}

impl<T: Float> Order<T> {
    /// What the robot is told, or what pushes it.
    pub(crate) fn split(self) -> Result<Action<T>, Shove<T>> {
        Ok(match self {
            Self::Velocity(velocity) => Action::Velocity(velocity),
            Self::Waypoint(point) => Action::Waypoint(point),
            Self::Goal(at) => Action::Goal(at.transform()),
            Self::Explore => Action::Explore,
            Self::Stop => Action::Stop,
            Self::Push(shove) => return Err(shove),
        })
    }
}

/// The kinds a file can name. Settings are plain data, so the file holds the settings themselves.
macro_rules! models {
    ($name:ident { $($kind:ident),* $(,)? } $($(#[$when:meta])* $plain:ident)?) => {
        #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
        #[serde(bound = "", rename_all = "snake_case")]
        #[non_exhaustive]
        pub enum $name<T: Float = f64> { $($kind($kind<T>),)* $($(#[$when])* $plain(crate::$plain),)? }
        $(impl<T: Float> From<$kind<T>> for $name<T> {
            fn from(settings: $kind<T>) -> Self { Self::$kind(settings) }
        })*
        $($(#[$when])* impl<T: Float> From<crate::$plain> for $name<T> {
            fn from(settings: crate::$plain) -> Self { Self::$plain(settings) }
        })?
    };
}
models!(RobotModel { DiffDrive, Ackermann, Omni, Quadrotor, Pendulum, CartPole } #[cfg(feature = "dynamics")] Dynamic);
models!(SensorModel {
    WheelOdometry, Imu, Gps, Lidar2, Lidar3, DepthCamera, Detector, BeaconReceiver, JointEncoders,
    FootSwitches,
});

impl<T: Float> Default for Scenario<T> {
    fn default() -> Self {
        Self {
            format: FORMAT,
            seed: 0,
            step: Duration::from_millis(2),
            duration: Duration::from_millis(10_000),
            world: WorldSpec::default(),
            landmarks: vec![],
            robots: vec![],
            targets: vec![],
            movers: vec![],
            script: vec![],
            pass: vec![],
            program: toml::Table::new(),
        }
    }
}

impl<T: Float> Scenario<T> {
    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let unread = |error| Error::Scenario(format!("{}: {error}", path.display()));
        #[allow(unused_mut)]
        let mut scenario = Self::from_toml(&std::fs::read_to_string(path).map_err(unread)?)?;
        // A robot's own file lies beside the scenario's, and becomes part of it.
        #[cfg(feature = "dynamics")]
        for robot in &mut scenario.robots {
            if let RobotModel::Dynamic(model) = &mut robot.model { model.fetch(path.parent().unwrap_or(Path::new("")))? }
        }
        Ok(scenario)
    }

    pub fn save(&self, path: impl AsRef<Path>) -> Result<()> {
        Ok(std::fs::write(path, self.to_toml()?)?)
    }

    /// The same from text, which is all a browser has.
    pub fn from_toml(text: &str) -> Result<Self> {
        #[derive(Deserialize)]
        struct Version {
            format: u32,
        }
        let told = |error: toml::de::Error| Error::Scenario(error.to_string());
        // Asked first, because a later version may hold words that this one does not know.
        let Version { format } = toml::from_str(text).map_err(told)?;
        if format > FORMAT {
            return Err(Error::TooNew { found: format, known: FORMAT });
        }
        // An older version is brought up to date here, before it is read.
        toml::from_str(text).map_err(told)
    }

    /// Writes every setting out, those left at their default too, so that a default which changes
    /// in a later release cannot change a saved scenario.
    pub fn to_toml(&self) -> Result<String> {
        toml::to_string(self).map_err(|error| Error::Scenario(error.to_string()))
    }

    /// The program's settings, as a type of its own. An enum with one kind for each program can
    /// tell them apart.
    pub fn program<P: serde::de::DeserializeOwned>(&self) -> Result<P> {
        P::deserialize(self.program.clone()).map_err(|error| Error::Scenario(format!("program: {error}")))
    }
    pub fn set_program(&mut self, program: &impl Serialize) -> Result<()> {
        self.program = toml::Table::try_from(program).map_err(|error| Error::Scenario(format!("program: {error}")))?;
        Ok(())
    }

    pub fn add_robot(&mut self, name: &str, model: impl Into<RobotModel<T>>, start: At<T>) -> &mut RobotSpec<T> {
        let (name, model) = (name.to_owned(), model.into());
        self.robots.push(RobotSpec { name, model, start, body: None, joints: vec![], sensors: vec![] });
        self.robots.last_mut().expect("just added")
    }

    pub fn cue(&mut self, time: Duration, robot: &str, order: Order<T>) {
        self.script.push(Cue { time, robot: robot.to_owned(), order });
    }

    /// Puts it all in place, ready for the first step.
    pub fn build(&self) -> Result<Simulation<T>> {
        let mut s = Simulation::new(self.world.build()?, self.step, self.seed);
        for &landmark in &self.landmarks {
            s.add_landmark(landmark);
        }
        for robot in &self.robots {
            let id = robot.add_to(&mut s)?;
            for sensor in &robot.sensors {
                sensor.mount_on(&mut s, id)?;
            }
        }
        for target in &self.targets {
            s.add_target(target.position, target.velocity, target.motion.clone());
        }
        for mover in &self.movers {
            let figure = match mover.figure {
                FigureSpec::Solid(solid) => Figure::Solid(solid.build()),
                FigureSpec::Person { height } => Figure::Person { height },
            };
            s.add_mover(figure, mover.route.clone(), mover.reactivity);
        }
        Ok(s)
    }
}

impl<T: Float> WorldSpec<T> {
    pub fn add(&mut self, shape: Shape<T>, at: At<T>) { self.solids.push(SolidSpec { shape, at }); }

    pub fn build(&self) -> Result<World> {
        let mut world = match &self.generate {
            Some(generate) => generate.build()?.world,
            None => World::new(),
        };
        self.solids.iter().for_each(|solid| { world.add(solid.build()); });
        if let Some(terrain) = &self.terrain { world.set_terrain(terrain.clone())? }
        (world.friction, world.patches) = (self.friction, self.patches.clone());
        Ok(world)
    }
}

impl<T: Float> SolidSpec<T> {
    fn build(&self) -> Solid<T> { Solid::new(self.shape, self.at.transform()) }
}

impl<T: Float> RobotSpec<T> {
    pub fn mount(&mut self, name: &str, sensor: impl Into<SensorModel<T>>, hz: f64, at: At<T>) -> &mut SensorSpec<T> {
        let (name, sensor) = (name.to_owned(), sensor.into());
        self.sensors.push(SensorSpec { name, hz, at, sensor, faults: Faults::default() });
        self.sensors.last_mut().expect("just added")
    }

    fn add_to(&self, s: &mut Simulation<T>) -> Result<RobotId> {
        let start = self.start.transform();
        macro_rules! wheels {
            ($drive:expr) => {{
                let robot = Kinematic::new($drive, start);
                s.add_robot(&self.name, match &self.body {
                    Some(body) => robot.with_body(body.build()),
                    None => robot,
                })
            }};
        }
        match self.model {
            #[cfg(feature = "dynamics")]
            RobotModel::Dynamic(ref model) => s.add_robot(&self.name, model.robot(start, &self.joints)?),
            RobotModel::DiffDrive(drive) => wheels!(drive),
            RobotModel::Ackermann(drive) => wheels!(drive),
            RobotModel::Omni(drive) => wheels!(drive),
            RobotModel::Quadrotor(craft) => s.add_robot(&self.name, Flying::new(craft, start)),
            RobotModel::Pendulum(rod) => s.add_robot(&self.name, Standing::new(rod, start, self.at_rest()?)),
            RobotModel::CartPole(cart) => s.add_robot(&self.name, Standing::new(cart, start, self.at_rest()?)),
        }
    }
}

impl<T: Float> RobotSpec<T> {
    /// The joints where the file says, and still.
    fn at_rest<const N: usize>(&self) -> Result<Vector<T, N>> {
        let mut state = Vector::<T, N>::zeros();
        if !self.joints.is_empty() {
            if self.joints.len() != N / 2 { return Err(Error::Scenario(format!("{} has {} joints, not {}", self.name, N / 2, self.joints.len()))) }
            state.as_mut_slice()[..N / 2].copy_from_slice(&self.joints);
        }
        Ok(state)
    }
}

impl<T: Float> SensorSpec<T> {
    fn mount_on(&self, s: &mut Simulation<T>, robot: RobotId) -> Result<()> {
        macro_rules! each {
            ($($kind:ident)*) => {
                match &self.sensor {
                    $(SensorModel::$kind(sensor) => {
                        let at = self.at.transform();
                        let id = s.mount(robot, &self.name, at, self.hz, sensor.clone())?;
                        s.set_faults(id, self.faults);
                    })*
                }
            };
        }
        each!(WheelOdometry Imu Gps Lidar2 Lidar3 DepthCamera Detector BeaconReceiver JointEncoders FootSwitches);
        Ok(())
    }
}

/// Plus zero exactly. Minus zero is another number to a fingerprint.
fn nothing<T: Float>(value: &T) -> bool { value.to_f64().to_bits() == 0 }

impl<T: Float> At<T> {
    /// On the floor, facing `yaw`.
    pub fn new(x: T, y: T, yaw: T) -> Self { Self { x, y, yaw, ..Self::default() } }
    pub fn raised(self, z: T) -> Self { Self { z, ..self } }

    pub fn transform(&self) -> Transform3<T> {
        let rotation = Rotation::from_euler_angles(self.roll, self.pitch, self.yaw);
        Transform3::new(rotation, Vector3::new(self.x, self.y, self.z))
    }
}

impl<T: Float> From<Transform3<T>> for At<T> {
    fn from(pose: Transform3<T>) -> Self {
        let (roll, pitch, yaw) = pose.rotation.euler_angles();
        let Vector3 { data, .. } = pose.translation;
        let [[x, y, z]] = data.0;
        Self { x, y, z, yaw, pitch, roll }
    }
}
