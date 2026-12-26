use crate::convert;
use crate::scenario::{Scenario, Verdict};
use crate::sim::{lock, raise};
use pyo3::prelude::*;
use std::path::PathBuf;
use thunderjaw_demos::{Play, play as play_demo};
use thunderjaw_sim as sim;

/// What Python finds in this area.
#[pymodule(name = "demos")]
pub mod area {
    #[pymodule_export]
    use super::{play};
}

#[derive(FromPyObject)]
enum From<'py> { Scenario(Bound<'py, Scenario>), File(PathBuf) }

/// Plays a scenario by the program that it names, and judges it. Without holding the interpreter,
/// so a program in another thread can talk to the robots over the link meanwhile.
#[pyfunction]
#[pyo3(signature = (scenario, *, seed = None, faults = false, log = None))]
fn play(py: Python<'_>, scenario: From<'_>, seed: Option<u64>, faults: bool, log: Option<PathBuf>) -> PyResult<Verdict> {
    let scenario = match scenario {
        From::Scenario(scenario) => lock(&scenario.get().0).clone(),
        From::File(file) => sim::Scenario::load(file).map_err(raise)?,
    };
    py.detach(|| play_demo(scenario, &Play { seed, faults, log })).map(Verdict).map_err(convert::outside)
}
