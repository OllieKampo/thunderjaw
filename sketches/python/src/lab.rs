use crate::convert;
use crate::scenario::Scenario;
use crate::sim::lock;
use numpy::{IntoPyArray, PyArray1};
use pyo3::exceptions::{PyTypeError, PyValueError};
use pyo3::types::{PyBool, PyDict, PyFloat, PyInt, PyList, PyString};
use pyo3::{IntoPyObjectExt, exceptions::PyException, prelude::*, types::PyTuple};
use std::collections::{BTreeMap, BTreeSet};
use std::ops::ControlFlow;
use std::path::PathBuf;
use thunderjaw_lab::{self as tl, Error, Objective, Problem, Scores, Setting, Value};

crate::convert::exception! {
    /// Raised by an objective for a run that did not work out.
    Failed, PyException, "thunderjaw.lab"
}

/// What Python finds in this area.
#[pymodule(name = "lab")]
pub mod area {
    #[pymodule_export]
    use super::{Acceptance, Comparison, Experiment, Failed, Goal, Limit, Param, Results, Rule, Search, Summary, Training, least, limit, log, most, real, whole};
}

/// What the objective raised comes back out as it was, wherever it ran.
fn raise(error: Error) -> PyErr {
    match error {
        Error::Objective { problem, .. } => convert::outside(problem),
        other => PyValueError::new_err(other.to_string()),
    }
}

// --- settings are dicts

fn value(from: &Bound<'_, PyAny>) -> PyResult<Value> {
    // A bool is an int in Python, so it has to be asked first.
    if from.is_instance_of::<PyBool>() {
        Ok(Value::Flag(from.extract()?))
    } else if from.is_instance_of::<PyInt>() {
        Ok(Value::Whole(from.extract()?))
    } else if from.is_instance_of::<PyFloat>() {
        Ok(Value::Real(from.extract()?))
    } else if from.is_instance_of::<PyString>() {
        Ok(Value::Word(from.extract()?))
    } else {
        Err(PyTypeError::new_err(format!("a setting holds numbers, words and flags, not {from}")))
    }
}
fn python<'py>(py: Python<'py>, value: &Value) -> PyResult<Bound<'py, PyAny>> {
    match value {
        Value::Flag(value) => value.into_bound_py_any(py),
        Value::Whole(value) => value.into_bound_py_any(py),
        Value::Real(value) => value.into_bound_py_any(py),
        Value::Word(value) => value.into_bound_py_any(py),
    }
}
fn setting(from: &Bound<'_, PyDict>) -> PyResult<Setting> {
    from.iter().try_fold(Setting::new(), |setting, (name, given)| Ok(setting.with(name.extract::<String>()?, value(&given)?)))
}
fn dict<'py>(py: Python<'py>, setting: &Setting) -> PyResult<Bound<'py, PyDict>> {
    let dict = PyDict::new(py);
    for (name, value) in setting.iter() {
        dict.set_item(name, python(py, value)?)?;
    }
    Ok(dict)
}

// --- the space, the goals and the limits

#[pyclass(frozen, module = "thunderjaw.lab")]
pub struct Param(tl::Param);
#[pyfunction]
fn real(low: f64, high: f64) -> Param { Param(tl::Param::Real([low, high])) }
#[pyfunction]
fn log(low: f64, high: f64) -> Param { Param(tl::Param::Log([low, high])) }
#[pyfunction]
fn whole(low: i64, high: i64) -> Param { Param(tl::Param::Whole([low, high])) }

fn space(from: &Bound<'_, PyDict>) -> PyResult<tl::Space> {
    from.iter().try_fold(tl::Space::new(), |space, (name, given)| {
        let param = match given.cast::<Param>() {
            Ok(param) => param.get().0.clone(),
            Err(_) if given.is_instance_of::<PyString>() => return Err(PyTypeError::new_err("a choice is a list of words")),
            Err(_) => tl::Param::OneOf(given.try_iter()?.map(|item| value(&item?)).collect::<PyResult<_>>()?),
        };
        Ok(space.with(name.extract::<String>()?, param))
    })
}

#[pyclass(frozen, from_py_object, module = "thunderjaw.lab")]
#[derive(Clone)]
pub struct Goal(tl::Goal);
#[pyclass(frozen, from_py_object, module = "thunderjaw.lab")]
#[derive(Clone)]
pub struct Limit(tl::Limit);

/// `"mean"`, `"worst"`, or the share of runs that keep to it.
fn over(from: &Bound<'_, PyAny>) -> PyResult<tl::Over> {
    match from.extract::<&str>() {
        Ok("mean") => Ok(tl::Over::Mean),
        Ok("worst") => Ok(tl::Over::Worst),
        Ok(other) => Err(PyValueError::new_err(format!("over is mean, worst or a share, not {other:?}"))),
        Err(_) => Ok(tl::Over::Share(from.extract()?)),
    }
}
#[pyfunction]
#[pyo3(signature = (score, over = None))]
fn least(score: &str, over: Option<&Bound<'_, PyAny>>) -> PyResult<Goal> {
    Ok(Goal(tl::Goal::least(score).over(over.map_or(Ok(tl::Over::Mean), self::over)?)))
}
#[pyfunction]
#[pyo3(signature = (score, over = None))]
fn most(score: &str, over: Option<&Bound<'_, PyAny>>) -> PyResult<Goal> {
    Ok(Goal(tl::Goal::most(score).over(over.map_or(Ok(tl::Over::Mean), self::over)?)))
}
#[pyfunction]
#[pyo3(signature = (score, *, at_most = None, at_least = None, over = None))]
fn limit(score: String, at_most: Option<f64>, at_least: Option<f64>, over: Option<&Bound<'_, PyAny>>) -> PyResult<Limit> {
    Ok(Limit(tl::Limit { score, at_most, at_least, over: over.map_or(Ok(tl::Over::Worst), self::over)? }))
}

#[derive(FromPyObject)]
enum Goals { One(Goal), Many(Vec<Goal>) }

/// One type for all six, made by `lab.Bayes()` and the others.
#[pyclass(frozen, from_py_object, module = "thunderjaw.lab")]
#[derive(Clone)]
pub struct Search(tl::Method);
#[pymethods]
impl Search {
    #[staticmethod]
    fn random() -> Self { Self(tl::Random {}.into()) }
    #[staticmethod]
    fn grid(steps: u32) -> Self { Self(tl::Grid { steps }.into()) }
    #[staticmethod]
    fn halving(first: u32, cut: u32) -> Self { Self(tl::Halving { first, cut }.into()) }
    #[staticmethod]
    fn cma_es(width: f64, size: Option<u32>, new_seeds: bool) -> Self { Self(tl::CmaEs { width, size, new_seeds }.into()) }
    #[staticmethod]
    fn bayes(first: Option<u32>, batch: u32) -> Self { Self(tl::Bayes { first, batch }.into()) }
    #[staticmethod]
    fn pareto(batch: u32) -> Self { Self(tl::Pareto { batch }.into()) }
}

// --- the objective

/// A Python function of a setting and a seed. It gives a dict of scores, or one number.
struct Function(Py<PyAny>);
impl Objective for Function {
    fn run(&self, setting: &Setting, seed: u64) -> Result<Scores, Problem> {
        Python::attach(|py| {
            match self.0.call1(py, (dict(py, setting)?, seed)) {
                Ok(given) => scores(given.bind(py)),
                Err(error) if error.is_instance_of::<Failed>(py) => Ok(Scores::failed(error.value(py).to_string())),
                Err(error) => Err(error),
            }
        })
        .map_err(Into::into)
    }
}
fn scores(given: &Bound<'_, PyAny>) -> PyResult<Scores> {
    if let Ok(number) = given.extract::<f64>() {
        return Ok(number.into());
    }
    let scores: BTreeMap<String, f64> = given.extract().map_err(|_| {
        PyTypeError::new_err(format!("an objective gives a number, or a dict of numbers by name, not {given}"))
    })?;
    Ok(Scores { scores, failed: None })
}

/// A scenario that names a program is played by that program.
enum Subject { Python(Function), Scenario(tl::InScenario), Demo(thunderjaw_demos::Trials) }
impl Subject {
    fn new(from: &Bound<'_, PyAny>) -> PyResult<Self> {
        if let Ok(scenario) = from.cast::<Scenario>() {
            if !lock(&scenario.get().0).program.is_empty() { return thunderjaw_demos::Trials::new(&lock(&scenario.get().0), false).map(Self::Demo).map_err(raise) }
            return Ok(Self::Scenario(tl::InScenario::new(&lock(&scenario.get().0)).map_err(raise)?));
        }
        if from.is_callable() { Ok(Self::Python(Function(from.clone().unbind()))) } else { Err(PyTypeError::new_err("an objective is a function or a sim.Scenario")) }
    }
    /// A function in Python gets one thread unless it asks for more. A scenario gets every core.
    fn threads(&self, asked: Option<usize>) -> usize { asked.unwrap_or(if matches!(self, Self::Python(_)) { 1 } else { 0 }) }
}
impl Objective for Subject {
    fn run(&self, setting: &Setting, seed: u64) -> Result<Scores, Problem> {
        match self {
            Self::Python(function) => function.run(setting, seed),
            Self::Scenario(scenario) => scenario.run(setting, seed),
            Self::Demo(demo) => demo.run(setting, seed),
        }
    }
}

// --- experiments

#[pyclass(frozen, eq, module = "thunderjaw.lab")]
#[derive(PartialEq)]
pub struct Experiment(tl::Experiment);
#[pymethods]
impl Experiment {
    #[new]
    #[pyo3(signature = (name, space, goals, *, limits = vec![], start = None, search = None, seeds = 20, budget = 2000, fresh = 50, seed = 0, version = String::new()))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        name: String, space: &Bound<'_, PyDict>, goals: Goals, limits: Vec<Limit>, start: Option<&Bound<'_, PyDict>>,
        search: Option<Search>, seeds: u32, budget: u64, fresh: u32, seed: u64, version: String,
    ) -> PyResult<Self> {
        let goals = match goals {
            Goals::One(goal) => vec![goal.0],
            Goals::Many(goals) => goals.into_iter().map(|goal| goal.0).collect(),
        };
        let limits = limits.into_iter().map(|limit| limit.0).collect();
        let start = start.map(setting).transpose()?;
        let search = search.map(|search| search.0).unwrap_or_default();
        Ok(Self(tl::Experiment { name, version, seed, seeds, budget, fresh, goals, limits, space: self::space(space)?, start, search }))
    }
    #[staticmethod]
    fn load(path: PathBuf) -> PyResult<Self> { tl::Experiment::load(path).map(Self).map_err(raise) }
    fn save(&self, path: PathBuf) -> PyResult<()> { self.0.save(path).map_err(raise) }

    /// `objective` is a function of a setting and a seed, or a `sim.Scenario`. `watch` is called
    /// after every run with the runs done and the budget, and stops the search by giving `False`.
    #[pyo3(signature = (objective, *, threads = None, record = None, watch = None))]
    fn run(&self, py: Python<'_>, objective: &Bound<'_, PyAny>, threads: Option<usize>, record: Option<PathBuf>, watch: Option<Py<PyAny>>) -> PyResult<Results> {
        let objective = Subject::new(objective)?;
        let runner = tl::Runner { threads: objective.threads(threads), record };
        let mut raised = None;
        let results = py.detach(|| {
            runner.run_watched(&self.0, &self.0.search, &objective, &mut |run| {
                // Ctrl-C is seen here, between two runs.
                let looked = Python::attach(|py| {
                    py.check_signals()?;
                    let Some(watch) = &watch else { return Ok(true) };
                    let answer = watch.call1(py, (run.done, run.budget))?;
                    Ok(answer.extract::<bool>(py).unwrap_or(true))
                });
                match looked {
                    Ok(true) => ControlFlow::Continue(()),
                    Ok(false) => ControlFlow::Break(()),
                    Err(error) => { raised = Some(error); ControlFlow::Break(()) }
                }
            })
        });
        match raised {
            Some(error) => Err(error),
            None => results.map(Results).map_err(raise),
        }
    }

    /// Settings of your own on the same seeds, without a search.
    #[pyo3(signature = (objective, settings, *, seeds = None, threads = None))]
    fn try_out(&self, py: Python<'_>, objective: &Bound<'_, PyAny>, settings: Vec<Bound<'_, PyDict>>, seeds: Option<u32>, threads: Option<usize>) -> PyResult<Results> {
        let objective = Subject::new(objective)?;
        let runner = tl::Runner { threads: objective.threads(threads), record: None };
        let settings = settings.iter().map(setting).collect::<PyResult<Vec<_>>>()?;
        let runs = 0..seeds.unwrap_or(self.0.seeds);
        let trials = py.detach(|| runner.try_out(&self.0, &objective, &settings, runs.clone())).map_err(raise)?;
        Ok(Results(tl::Results { experiment: tl::Experiment { seeds: runs.end, ..self.0.clone() }, trials, stopped: false }))
    }
}

#[pyclass(frozen, module = "thunderjaw.lab")]
pub struct Results(tl::Results);
#[pymethods]
impl Results {
    #[staticmethod]
    fn load(path: PathBuf) -> PyResult<Self> { tl::Results::load(path).map(Self).map_err(raise) }

    #[getter]
    fn best<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        self.0.best().map_err(raise)?.map(|trial| dict(py, &trial.setting)).transpose()
    }
    #[getter]
    fn gain(&self) -> PyResult<Option<Comparison>> { self.0.gain().map(|gain| gain.map(Comparison)).map_err(raise) }
    #[getter]
    fn at_the_edge(&self) -> PyResult<Vec<String>> { Ok(self.0.at_the_edge().map_err(raise)?.into_iter().map(Into::into).collect()) }
    #[getter]
    fn stopped(&self) -> bool { self.0.stopped }
    fn __len__(&self) -> usize { self.0.trials.len() }

    /// Each setting that no other beats in every goal, with the mean of each goal's score.
    #[getter]
    fn front<'py>(&self, py: Python<'py>) -> PyResult<Vec<(Bound<'py, PyDict>, BTreeMap<String, f64>)>> {
        let scores = |trial: &tl::Trial| self.0.experiment.goals.iter().map(|goal| (goal.score.clone(), self.0.summary(trial, &goal.score).mean)).collect();
        self.0.front().map_err(raise)?.into_iter().map(|trial| Ok((dict(py, &trial.setting)?, scores(trial)))).collect()
    }

    /// One score of a setting that was tried, over the seeds of the search.
    fn summary(&self, setting: &Bound<'_, PyDict>, score: &str) -> PyResult<Summary> {
        Ok(Summary(self.0.summary(self.trial(setting)?, score)))
    }

    /// How a score changes from one setting to another, both of them tried.
    fn compare(&self, before: &Bound<'_, PyDict>, after: &Bound<'_, PyDict>, score: &str) -> PyResult<Comparison> {
        let seeds = 0..self.0.experiment.seeds;
        let found = tl::Comparison::of(self.trial(before)?, self.trial(after)?, score, seeds);
        found.map(Comparison).ok_or_else(|| PyValueError::new_err(format!("no seed gave both of them a score called {score:?}")))
    }

    /// Every run as a row and everything known about it as a column, which is what a data frame
    /// is made from. A score that a run did not give is NaN.
    fn table<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let e = &self.0.experiment;
        let runs: Vec<_> = self.0.trials.iter().enumerate().flat_map(|(i, trial)| trial.runs.iter().map(move |(run, scores)| (i, trial, *run, scores))).collect();
        let table = PyDict::new(py);
        table.set_item("trial", runs.iter().map(|run| run.0 as i64).collect::<Vec<_>>().into_pyarray(py))?;
        table.set_item("seed", runs.iter().map(|run| e.seed_of(run.2) as i64).collect::<Vec<_>>().into_pyarray(py))?;
        for (name, _) in e.space.iter() {
            let column = runs.iter().map(|run| run.1.setting.get(name).map(|value| python(py, value)).transpose()).collect::<PyResult<Vec<_>>>()?;
            table.set_item(name, py.import("numpy")?.call_method1("asarray", (PyList::new(py, column)?,))?)?;
        }
        let names: BTreeSet<&String> = runs.iter().flat_map(|run| run.3.scores.keys()).collect();
        for name in names {
            let column: Vec<f64> = runs.iter().map(|run| run.3.scores.get(name).copied().unwrap_or(f64::NAN)).collect();
            table.set_item(name, column.into_pyarray(py))?;
        }
        let failed: Bound<'py, PyArray1<bool>> = runs.iter().map(|run| run.3.failed.is_some()).collect::<Vec<_>>().into_pyarray(py);
        table.set_item("failed", failed)?;
        Ok(table)
    }
}
impl Results {
    fn trial(&self, wanted: &Bound<'_, PyDict>) -> PyResult<&tl::Trial> {
        let wanted = setting(wanted)?;
        self.0.trials.iter().find(|trial| trial.setting == wanted).ok_or_else(|| PyValueError::new_err(format!("no trial has {wanted}")))
    }
}

// --- how sure that is

#[pyclass(frozen, module = "thunderjaw.lab")]
pub struct Summary(tl::Summary);
#[pymethods]
impl Summary {
    #[new]
    fn new(values: Vec<f64>) -> Self { Self(tl::Summary::of(&values)) }
    #[getter]
    fn runs(&self) -> usize { self.0.runs }
    #[getter]
    fn mean(&self) -> f64 { self.0.mean }
    /// Where the true mean is, 95% sure.
    #[getter]
    fn range(&self) -> (f64, f64) { (self.0.low, self.0.high) }
    #[getter]
    fn deviation(&self) -> f64 { self.0.deviation }
    #[getter]
    fn least(&self) -> f64 { self.0.least }
    #[getter]
    fn most(&self) -> f64 { self.0.most }
}

#[pyclass(frozen, module = "thunderjaw.lab")]
pub struct Comparison(tl::Comparison);
#[pymethods]
impl Comparison {
    #[new]
    fn new(before: Vec<f64>, after: Vec<f64>) -> PyResult<Self> {
        if before.len() != after.len() || before.is_empty() {
            return Err(PyValueError::new_err("a comparison needs two lists of the same length, seed by seed"));
        }
        Ok(Self(tl::Comparison::paired(&before.into_iter().zip(after).collect::<Vec<_>>())))
    }
    #[getter]
    fn before(&self) -> f64 { self.0.before }
    #[getter]
    fn after(&self) -> f64 { self.0.after }
    #[getter]
    fn change(&self) -> Summary { Summary(self.0.change) }
    #[getter]
    fn sure(&self) -> bool { self.0.sure() }
    fn __str__(&self) -> String { self.0.to_string() }
}

#[pyclass(frozen, module = "thunderjaw.lab")]
pub struct Rule(tl::Rule);
#[pymethods]
impl Rule {
    #[new]
    #[pyo3(signature = (*, at_most, of))]
    fn new(at_most: u32, of: u32) -> Self { Self(tl::Rule { at_most, of }) }
    fn lets_through(&self, chance: f64) -> f64 { self.0.lets_through(chance) }

    /// A scenario fails if any of its checks does. A function fails by raising `Failed`, or by
    /// breaking a limit.
    #[pyo3(signature = (objective, setting = None, *, limits = None, first = 0, threads = None))]
    fn check(&self, py: Python<'_>, objective: &Bound<'_, PyAny>, setting: Option<&Bound<'_, PyDict>>, limits: Option<Vec<Limit>>, first: u64, threads: Option<usize>) -> PyResult<Acceptance> {
        let objective = Subject::new(objective)?;
        let limits: Vec<tl::Limit> = match (limits, &objective) {
            (Some(limits), _) => limits.into_iter().map(|limit| limit.0).collect(),
            (None, Subject::Scenario(_) | Subject::Demo(_)) => vec![tl::Limit::at_most("failures", 0.0)],
            (None, Subject::Python(_)) => vec![],
        };
        let setting = setting.map(self::setting).transpose()?.unwrap_or_default();
        let runner = tl::Runner { threads: objective.threads(threads), record: None };
        py.detach(|| self.0.check(&runner, &objective, &setting, &limits, first)).map(Acceptance).map_err(raise)
    }
}

#[pyclass(frozen, module = "thunderjaw.lab")]
pub struct Acceptance(tl::Acceptance);
#[pymethods]
impl Acceptance {
    #[getter]
    fn passed(&self) -> bool { self.0.passed }
    #[getter]
    fn failures(&self) -> BTreeMap<u64, String> { self.0.failures.iter().cloned().collect() }
    #[getter]
    fn runs(&self) -> u32 { self.0.runs }
    /// How often it fails, 95% sure.
    #[getter]
    fn chance(&self) -> (f64, f64) { self.0.chance() }
}

/// How a network's training went, round by round, out of the record that `gym.rsl_rl` keeps.
#[pyclass(frozen, module = "thunderjaw.lab")]
struct Training(tl::Training);

impl Training {
    /// A column for every name, with nan where a round has none.
    fn columns<'py>(&self, py: Python<'py>, of: fn(&tl::Round) -> &BTreeMap<String, f64>) -> PyResult<Bound<'py, PyDict>> {
        let names: BTreeSet<_> = self.0.rounds.iter().flat_map(|round| of(round).keys()).collect();
        let all = PyDict::new(py);
        for name in names {
            let column: Vec<_> = self.0.rounds.iter().map(|round| of(round).get(name).copied().unwrap_or(f64::NAN)).collect();
            all.set_item(name, column.into_pyarray(py))?;
        }
        Ok(all)
    }
}

#[pymethods]
impl Training {
    /// One that is still going can be looked at too.
    #[staticmethod]
    fn load(path: PathBuf) -> PyResult<Self> { tl::Training::load(path).map(Self).map_err(raise) }
    fn __len__(&self) -> usize { self.0.rounds.len() }

    /// How many steps had been taken by the end of each round.
    #[getter]
    fn steps<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<i64>> { self.0.rounds.iter().map(|round| round.steps as i64).collect::<Vec<_>>().into_pyarray(py) }
    /// The averages of the attempts that ended in each round: `reward`, `length` and `failed`.
    #[getter]
    fn scores<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> { self.columns(py, |round| &round.scores) }
    /// What each part of the reward gave.
    #[getter]
    fn terms<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> { self.columns(py, |round| &round.terms) }
    #[getter]
    fn losses<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> { self.columns(py, |round| &round.losses) }
}
