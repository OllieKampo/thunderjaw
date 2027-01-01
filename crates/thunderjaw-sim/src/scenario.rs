//! Everything that a run starts from, in one value and in one file.

mod model;
mod part;
mod text;

use crate::{Check, Error, Result, Simulation, World};
pub use model::{RobotModel, SensorModel};
pub use part::{At, Cue, RobotSpec, SensorSpec, SolidSpec, WorldSpec};
use serde::{Deserialize, Serialize};
use std::path::Path;
pub(crate) use text::mistake;
use text::mistake_at;
use thunderjaw_core::{Action, Duration, Float};
use toml::Spanned;
use toml::de::{DeTable, DeValue};

/// The number of the file's format. It goes up with a change that would make
/// an older file mean something else.
const FORMAT: u32 = 1;

/// Everything that a run starts from: the world, the robots with their
/// sensors, the length of a step and the seed. It also says what the robots
/// are told, and what has to be true in the end.
///
/// It is plain data. One that is read from a file and one that is put together
/// in code are the same value, and give the same run.
///
/// ```
/// use thunderjaw_core::Shape;
/// use thunderjaw_sim::{At, DiffDrive, Lidar2, Scenario};
///
/// let text = r#"
///     format = 1
///     seed = 7
///
///     [world]
///     solids = [
///         { shape = { box = { size = [0.2, 4.0, 1.0] } }, at = { x = 3.0, z = 0.5 } },
///     ]
///
///     [[robots]]
///     name = "rover"
///     model = { diff_drive = { wheel_base = 0.4 } }
///
///     [[robots.sensors]]
///     name = "lidar"
///     hz = 10.0
///     at = { x = 0.1, z = 0.3 }
///     sensor = { lidar2 = { beams = 181 } }
/// "#;
/// let read = Scenario::from_toml(text)?;
///
/// // The same one in code.
/// let mut built = Scenario { seed: 7, ..Scenario::default() };
/// let wall = Shape::Box { size: [0.2, 4.0, 1.0].into() };
/// built.world.add(wall, At { x: 3.0, z: 0.5, ..At::default() });
/// let wheels = DiffDrive { wheel_base: 0.4, ..DiffDrive::default() };
/// let rover = built.add_robot("rover", wheels, At::default());
/// let lidar = Lidar2 { beams: 181, ..Lidar2::default() };
/// rover.mount("lidar", lidar, 10.0, At { x: 0.1, z: 0.3, ..At::default() });
/// assert_eq!(read, built);
///
/// // Saved, it has every setting, and reads as the same one again.
/// let saved = built.to_toml()?;
/// assert!(saved.contains("max_range = 12.0"));
/// assert_eq!(Scenario::from_toml(&saved)?, built);
///
/// let mut simulation = built.build()?;
/// simulation.step()?;
/// // With a script and with checks it can be played, as `Run` shows.
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
///
/// What a file leaves out has its default. A word in it that means nothing is
/// refused with its line, so a misspelt setting is never passed over. A saved
/// file has every setting, so that a default that changes later changes no
/// older scenario.
///
/// Only what this crate knows can be in a file. A robot or a sensor of your
/// own is added to what [`build`](Self::build) gives.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Scenario<T: Float = f64> {
    /// What all that is random comes from.
    pub seed: u64,
    /// How long a step is. 2 ms if it is left out.
    pub step: Duration,
    /// How long the run is. 10 s if it is left out.
    pub duration: Duration,
    /// What stands around.
    pub world: WorldSpec<T>,
    /// The robots, which move in this order.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub robots: Vec<RobotSpec<T>>,
    /// What the robots are told, and when. The entries can be in any order,
    /// and those of the same time act in the order of this list.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub script: Vec<Cue<T>>,
    /// What has to be true for a run to pass.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub pass: Vec<Check<T>>,
}

/// A scenario with the number of its format, which the type does not have.
#[derive(Serialize)]
#[serde(bound = "")]
pub(crate) struct Written<'a, T: Float> {
    format: u32,
    #[serde(flatten)]
    scenario: &'a Scenario<T>,
}

impl<T: Float> Default for Scenario<T> {
    /// Ten seconds on an empty floor, in steps of 2 ms and with the seed 0.
    fn default() -> Self {
        Self {
            seed: 0,
            step: Duration::from_millis(2),
            duration: Duration::from_millis(10_000),
            world: WorldSpec::default(),
            robots: Vec::new(),
            script: Vec::new(),
            pass: Vec::new(),
        }
    }
}

impl<T: Float> Scenario<T> {
    /// Reads a file. What is wrong with it is told with its path.
    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path).map_err(|error| cannot_use(path, &error))?;
        Self::from_toml(&text).map_err(|error| error.within(path.display().to_string()))
    }

    /// Writes a file, over one that is there.
    pub fn save(&self, path: impl AsRef<Path>) -> Result<()> {
        let path = path.as_ref();
        std::fs::write(path, self.to_toml()?).map_err(|error| cannot_use(path, &error))
    }

    /// Reads what a file holds. In a browser, that is all there is of it.
    ///
    /// Only the words and the numbers are looked at here. Whether they make a
    /// run, [`build`](Self::build) says.
    pub fn from_toml(text: &str) -> Result<Self> {
        let table = DeTable::parse(text).map_err(|error| mistake(text, &error))?;
        Self::from_table(text, table)
    }

    /// Reads a table of this text, or all of it.
    pub(crate) fn from_table(text: &str, mut table: Spanned<DeTable<'_>>) -> Result<Self> {
        // Before all the rest, for another format may have words that this
        // one does not know.
        let Some(format) = table.get_mut().remove("format") else {
            return Err(Error::NotAScenario {
                line: None,
                reason: format!("a scenario says `format = {FORMAT}`, and this text has no format"),
            });
        };
        let is_known = match format.get_ref() {
            DeValue::Integer(number) => {
                number.radix() == 10 && number.as_str() == FORMAT.to_string()
            }
            _ => false,
        };
        if !is_known {
            let found = &text[format.span()];
            let what = format!("the format is {found}, and this version reads {FORMAT}");
            return Err(mistake_at(text, format.span(), &what));
        }
        Self::deserialize(toml::de::Deserializer::from(table))
            .map_err(|error| mistake(text, &error))
    }

    /// The text of a file with every setting in it, those at their default
    /// too. Left out are only the zeros of a place, and lists without an
    /// entry.
    pub fn to_toml(&self) -> Result<String> {
        toml::to_string(&self.written()).map_err(|error| cannot_write(&error))
    }

    /// As it stands in a file or in a log, with the number of the format.
    pub(crate) fn written(&self) -> Written<'_, T> {
        Written {
            format: FORMAT,
            scenario: self,
        }
    }

    /// Adds a robot with the [usual body](RobotModel::usual_body) for its
    /// kind and without sensors, and gives it back for more.
    pub fn add_robot(
        &mut self,
        name: &str,
        model: impl Into<RobotModel<T>>,
        start: At<T>,
    ) -> &mut RobotSpec<T> {
        let model = model.into();
        self.robots.push(RobotSpec {
            name: name.to_owned(),
            body: model.usual_body(),
            model,
            start,
            sensors: Vec::new(),
        });
        self.robots.last_mut().expect("it was just added")
    }

    /// Adds an order to the script.
    pub fn cue(&mut self, time: Duration, robot: &str, order: Action<T>) {
        self.script.push(Cue {
            time,
            robot: robot.to_owned(),
            order,
        });
    }

    /// Puts the world, the robots and the sensors in place, ready for the
    /// first step. A [`Run`](crate::Run) does that too, and then follows the
    /// script and checks what has to pass.
    ///
    /// What makes no sense is refused, and the error says which solid, robot
    /// or sensor it is: a size, a setting, a rate or a fault that cannot be, a
    /// name that is there twice, and a robot that starts in something or not
    /// on the floor.
    pub fn build(&self) -> Result<Simulation<T>> {
        let mut simulation = Simulation::new(self.world.build()?, self.step, self.seed)?;
        for robot in &self.robots {
            robot.add_to(&mut simulation)?;
        }
        Ok(simulation)
    }
}

impl<T: Float> WorldSpec<T> {
    /// The world itself. A solid that makes no sense is refused with its
    /// place in the list.
    pub fn build(&self) -> Result<World> {
        let mut world = World::new();
        for (place, solid) in (1..).zip(&self.solids) {
            (world.add(solid.solid()))
                .map_err(|error| error.within(format!("solid {place} of the world")))?;
        }
        Ok(world)
    }
}

pub(crate) fn cannot_write(error: &toml::ser::Error) -> Error {
    Error::NotAScenario {
        line: None,
        reason: error.to_string(),
    }
}

fn cannot_use(path: &Path, error: &std::io::Error) -> Error {
    Error::File {
        path: path.to_owned(),
        kind: error.kind(),
        reason: error.to_string(),
    }
}
