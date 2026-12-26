//! The headline demos: for each one a scenario file, and the program that drives the robots in it.
//! The app, the headless runner, the lab, Python and CI all play a demo through here, so all of
//! them see the same run.
//!
//! ```no_run
//! # use thunderjaw_demos::{Play, play};
//! # use thunderjaw::sim::Scenario;
//! let verdict = play(Scenario::load("scenarios/planner_race.toml")?, &Play::default())?;
//! println!("{verdict}");
//! # Ok::<(), thunderjaw_demos::Problem>(())
//! ```
#[cfg(feature = "errand")]
mod errand;
#[cfg(feature = "fleet")]
mod fleet;
mod race;

#[cfg(feature = "errand")]
pub use errand::{Errand, Fetching, Handover};
#[cfg(feature = "fleet")]
pub use fleet::{Exploring, Fleet, Link, Rover};
pub use race::{Lane, PlannerRace, Race, Racer, Wall};
pub use thunderjaw::lab::Problem;

use serde::{Deserialize, Serialize};
use std::fs::File;
use std::path::{Path, PathBuf};
use thunderjaw::lab::{Error, InScenario, Objective, Scores, Setting};
use thunderjaw::sim::{Keep, Run, Scenario, Verdict};

pub type Result<T, E = Problem> = std::result::Result<T, E>;

/// What a scenario file says under `program`: which of these drives it, and how.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum Program {
    PlannerRace(PlannerRace),
    #[cfg(feature = "errand")]
    Errand(Errand),
    #[cfg(feature = "fleet")]
    Fleet(Fleet),
}

/// A demo that is being played. The app calls `step` as often as its clock says, and draws what the
/// demo shows. Everything else calls it until it is over.
pub trait Demo: Send {
    /// One tick of the program: what the robots sense, what they are told, and what is written
    /// down about it. `false` once there is nothing left to do.
    fn step(&mut self) -> Result<bool>;
    fn run(&self) -> &Run;
    fn run_mut(&mut self) -> &mut Run;
}

/// Puts a demo in place, with everything as `how` has it before the first step is taken.
pub fn start(mut scenario: Scenario, how: &Play) -> Result<Box<dyn Demo>> {
    if let Some(seed) = how.seed { scenario = InScenario::new(&scenario)?.scenario(&Setting::new(), seed)? }
    let mut run = Run::new(scenario.clone())?;
    run.simulation_mut().switch_faults(how.faults);
    if let Some(log) = &how.log { run.record(std::io::BufWriter::new(File::create(log)?), Keep::default())? }
    Ok(match scenario.program()? {
        Program::PlannerRace(race) => Box::new(race.start(&scenario, run)?),
        #[cfg(feature = "errand")]
        Program::Errand(errand) => Box::new(errand.start(&scenario, run)?),
        #[cfg(feature = "fleet")]
        Program::Fleet(fleet) => Box::new(fleet.start(&scenario, run)?),
    })
}

/// How a demo is played. As it comes: with the file's own seed, and with nothing wrong with the sensors.
#[derive(Clone, Debug, Default)]
pub struct Play {
    /// Another seed, and with it another place of the same kind.
    pub seed: Option<u64>,
    /// Whether the faults that the scenario gives its sensors count.
    pub faults: bool,
    pub log: Option<PathBuf>,
}

/// From the scenario to the verdict in one call.
pub fn play(scenario: Scenario, how: &Play) -> Result<Verdict> {
    let mut demo = start(scenario, how)?;
    while !demo.run().done() && demo.step()? {}
    Ok(demo.run_mut().verdict()?)
}

/// A demo for the lab, which tunes it and checks it on fresh seeds. A parameter is a place in the
/// file, such as `scenario.program.planner_race.planners.3.rrt.step`.
pub struct Trials { file: InScenario, faults: bool }

impl Trials {
    pub fn new(scenario: &Scenario, faults: bool) -> Result<Self, Error> { Ok(Self { file: InScenario::new(scenario)?, faults }) }
    pub fn load(file: impl AsRef<Path>, faults: bool) -> Result<Self, Error> { Ok(Self { file: InScenario::load(file)?, faults }) }
}

impl Objective for Trials {
    fn run(&self, setting: &Setting, seed: u64) -> Result<Scores> {
        play(self.file.scenario(setting, seed)?, &Play { faults: self.faults, ..Play::default() }).map(Scores::from)
    }
}
