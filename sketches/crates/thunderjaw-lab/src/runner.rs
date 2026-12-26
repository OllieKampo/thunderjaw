use crate::record::Record;
use crate::search::{Ask, Search, Task, Told};
use crate::{Comparison, Error, Experiment, Mark, Objective, Param, Result, Scores, Setting, Summary};
use std::collections::BTreeMap;
use std::ops::{ControlFlow, Range};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering::Relaxed};
use std::sync::mpsc;
use thunderjaw_core::Rng;

/// How an experiment is run on this machine. Nothing in here changes what comes out.
#[derive(Clone, Debug, Default)]
pub struct Runner {
    /// Zero for one on each core.
    pub threads: usize,
    /// Where every run is written down as it finishes. An experiment that was stopped goes on
    /// from its record.
    pub record: Option<PathBuf>,
}

/// One setting and all its runs, by their number.
#[derive(Clone, Debug, PartialEq)]
pub struct Trial {
    pub setting: Setting,
    pub runs: BTreeMap<u32, Scores>,
}

/// One run that has just finished.
#[derive(Clone, Copy, Debug)]
pub struct Finished<'a> {
    pub trial: usize,
    pub setting: &'a Setting,
    pub seed: u64,
    pub scores: &'a Scores,
    /// How many are done, of how many at most.
    pub done: u64,
    pub budget: u64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Results {
    pub experiment: Experiment,
    /// In the order they were first tried.
    pub trials: Vec<Trial>,
    /// Whether it was stopped from outside before the end.
    pub stopped: bool,
}

type Watch<'a> = dyn FnMut(Finished<'_>) -> ControlFlow<()> + 'a;

impl Runner {
    pub fn run(&self, experiment: &Experiment, objective: &(impl Objective + ?Sized)) -> Result<Results> {
        self.run_watched(experiment, &experiment.search, objective, &mut |_| ControlFlow::Continue(()))
    }

    /// With a search of your own, and a look at every run as it finishes: always in the same
    /// order, and with the chance to stop.
    pub fn run_watched(
        &self, experiment: &Experiment, search: &(impl Search + ?Sized), objective: &(impl Objective + ?Sized),
        watch: &mut Watch<'_>,
    ) -> Result<Results> {
        experiment.check()?;
        let record = self.record.as_deref().map(|path| Record::open(path, experiment)).transpose()?;
        let mut bench = Bench { runner: self, experiment, objective, watch, record, trials: vec![], known: BTreeMap::new(), done: 0 };
        let stopped = bench.search(search)?.is_break();
        Ok(Results { experiment: experiment.clone(), trials: bench.trials, stopped })
    }

    /// Tries settings of your own on any runs, without a search: to compare two of them, say.
    pub fn try_out(
        &self, experiment: &Experiment, objective: &(impl Objective + ?Sized), settings: &[Setting], runs: Range<u32>,
    ) -> Result<Vec<Trial>> {
        let watch = &mut |_: Finished<'_>| ControlFlow::Continue(());
        let asks: Vec<_> = settings.iter().map(|setting| Ask { setting: setting.clone(), runs: runs.clone() }).collect();
        let mut bench = Bench { runner: self, experiment, objective, watch, record: None, trials: vec![], known: BTreeMap::new(), done: 0 };
        let _ = bench.run(&asks)?;
        Ok(settings.iter().map(|setting| bench.trials[bench.known[setting]].clone()).collect())
    }
}

/// An experiment on its way.
struct Bench<'a, O: ?Sized> {
    runner: &'a Runner,
    experiment: &'a Experiment,
    objective: &'a O,
    watch: &'a mut Watch<'a>,
    record: Option<Record>,
    trials: Vec<Trial>,
    known: BTreeMap<Setting, usize>,
    done: u64,
}

impl<O: Objective + ?Sized> Bench<'_, O> {
    fn search(&mut self, search: &(impl Search + ?Sized)) -> Result<ControlFlow<()>> {
        let Experiment { space, start, seeds, budget, goals, seed, .. } = self.experiment;
        let task = Task { space, start: start.as_ref(), seeds: *seeds, budget: *budget, goals: goals.len(), rng: Rng::new(*seed) };
        let mut hunt = search.start(&task)?;
        let first = start.iter().map(|setting| Ask { setting: setting.clone(), runs: 0..*seeds });
        let mut asks: Vec<_> = first.collect();
        loop {
            if self.run(&asks)?.is_break() {
                return Ok(ControlFlow::Break(()));
            }
            let told = asks.iter().map(|ask| self.told(ask)).collect::<Result<Vec<_>>>()?;
            asks = hunt.next(&told)?;
            // A batch that does not fit in the budget is not started.
            if asks.is_empty() || self.done + self.missing(&asks).len() as u64 > *budget {
                break;
            }
        }
        if let (1, Some(best), 1..) = (goals.len(), self.best()?, self.experiment.fresh) {
            let fresh = self.experiment.fresh_runs();
            let settings = [start.clone(), Some(best)].into_iter().flatten();
            return self.run(&settings.map(|setting| Ask { setting, runs: fresh.clone() }).collect::<Vec<_>>());
        }
        Ok(ControlFlow::Continue(()))
    }

    fn told(&self, ask: &Ask) -> Result<Told> {
        let trial = &self.trials[self.known[&ask.setting]];
        let runs: Vec<_> = ask.runs.clone().map(|run| &trial.runs[&run]).collect();
        Ok(Told { setting: ask.setting.clone(), mark: self.experiment.mark(&runs)? })
    }

    fn best(&self) -> Result<Option<Setting>> {
        Ok(best(self.experiment, &self.trials)?.map(|index| self.trials[index].setting.clone()))
    }

    /// The runs that a batch still needs. A setting that comes up again costs nothing, since the
    /// same seeds would give the same scores.
    fn missing(&self, asks: &[Ask]) -> Vec<(usize, u32)> {
        let mut missing = vec![];
        let mut new = std::collections::BTreeSet::new();
        for (index, ask) in asks.iter().enumerate() {
            let trial = self.known.get(&ask.setting).map(|index| &self.trials[*index]);
            for run in ask.runs.clone().filter(|run| trial.is_none_or(|trial| !trial.runs.contains_key(run))) {
                if new.insert((&ask.setting, run)) {
                    missing.push((index, run));
                }
            }
        }
        missing
    }

    fn run(&mut self, asks: &[Ask]) -> Result<ControlFlow<()>> {
        let jobs = self.missing(asks);
        for ask in asks {
            self.known.entry(ask.setting.clone()).or_insert_with(|| {
                self.trials.push(Trial { setting: ask.setting.clone(), runs: BTreeMap::new() });
                self.trials.len() - 1
            });
        }
        let (experiment, objective) = (self.experiment, self.objective);
        // What the record holds is taken from there.
        let old: Vec<Option<Scores>> = match &mut self.record {
            Some(record) => jobs.iter().map(|(ask, run)| record.take(&asks[*ask].setting, experiment.seed_of(*run))).collect(),
            None => vec![None; jobs.len()],
        };
        let work = |job: usize| {
            let (ask, run) = jobs[job];
            let (setting, seed) = (&asks[ask].setting, experiment.seed_of(run));
            if let Some(scores) = &old[job] {
                return Ok(scores.clone());
            }
            objective.run(setting, seed).map(Scores::checked).map_err(|problem| Error::Objective {
                setting: Box::new(setting.clone()),
                seed,
                problem,
            })
        };
        let mut finish = |job: usize, scores: Result<Scores>| -> Result<ControlFlow<()>> {
            let scores = scores?;
            let (ask, run) = jobs[job];
            let (trial, seed) = (self.known[&asks[ask].setting], experiment.seed_of(run));
            if let (Some(record), None) = (&mut self.record, &old[job]) {
                record.add(trial, seed, &asks[ask].setting, &scores)?;
            }
            self.done += 1;
            let Self { done, trials, watch, .. } = self;
            let trial_of = &mut trials[trial];
            let kept = trial_of.runs.entry(run).or_insert(scores);
            Ok(watch(Finished { trial, setting: &trial_of.setting, seed, scores: kept, done: *done, budget: experiment.budget }))
        };
        in_order(self.runner.threads, jobs.len(), &work, &mut finish)
    }
}

/// Does `count` pieces of work on several threads, and hands each result over in the order of
/// the work, here, on the thread that asked.
pub(crate) fn in_order<R: Send>(
    threads: usize, count: usize, work: &(impl Fn(usize) -> R + Sync),
    finish: &mut impl FnMut(usize, R) -> Result<ControlFlow<()>>,
) -> Result<ControlFlow<()>> {
    let cores = || std::thread::available_parallelism().map_or(1, usize::from);
    let threads = if threads == 0 { cores() } else { threads }.min(count);
    if threads <= 1 {
        for index in 0..count {
            if finish(index, work(index))?.is_break() {
                return Ok(ControlFlow::Break(()));
            }
        }
        return Ok(ControlFlow::Continue(()));
    }
    let (next, stop) = (AtomicUsize::new(0), AtomicBool::new(false));
    std::thread::scope(|scope| {
        let (give, take) = mpsc::channel();
        for _ in 0..threads {
            let (give, next, stop) = (give.clone(), &next, &stop);
            scope.spawn(move || {
                while !stop.load(Relaxed) {
                    let index = next.fetch_add(1, Relaxed);
                    if index >= count || give.send((index, work(index))).is_err() {
                        break;
                    }
                }
            });
        }
        drop(give);
        let mut early = BTreeMap::new();
        let mut wanted = 0;
        for (index, result) in take {
            early.insert(index, result);
            while let Some(result) = early.remove(&wanted) {
                let answer = finish(wanted, result);
                if !matches!(answer, Ok(ControlFlow::Continue(()))) {
                    stop.store(true, Relaxed);
                    return answer;
                }
                wanted += 1;
            }
        }
        Ok(ControlFlow::Continue(()))
    })
}

/// The best of the trials that had every seed, by index.
fn best(experiment: &Experiment, trials: &[Trial]) -> Result<Option<usize>> {
    let mut best: Option<(usize, Mark)> = None;
    for (index, trial) in trials.iter().enumerate() {
        let Some(mark) = trial.mark(experiment, 0..experiment.seeds)? else { continue };
        if best.as_ref().is_none_or(|(_, other)| mark.order(other).is_lt()) {
            best = Some((index, mark));
        }
    }
    Ok(best.map(|(index, _)| index))
}

impl Trial {
    /// How good the setting is over these runs, or nothing if it did not have them all.
    pub fn mark(&self, experiment: &Experiment, runs: Range<u32>) -> Result<Option<Mark>> {
        let scores: Option<Vec<_>> = runs.map(|run| self.runs.get(&run)).collect();
        scores.map(|scores| experiment.mark(&scores)).transpose()
    }

    /// One score over some of the runs, leaving out the ones that failed.
    pub fn scores(&self, name: &str, runs: Range<u32>) -> Vec<f64> {
        let sound = self.runs.range(runs).filter(|(_, run)| run.failed.is_none());
        sound.filter_map(|(_, run)| run.scores.get(name).copied()).collect()
    }
}

impl Results {
    /// The ones that a record holds. An experiment that is still running can be looked at too.
    pub fn load(path: impl AsRef<Path>) -> Result<Self> { crate::record::load(path.as_ref()) }

    /// The best setting on the seeds of the search.
    pub fn best(&self) -> Result<Option<&Trial>> {
        Ok(best(&self.experiment, &self.trials)?.map(|index| &self.trials[index]))
    }

    /// The parameters whose best value lies at an end of their range, so that a better one may lie
    /// outside it.
    pub fn at_the_edge(&self) -> Result<Vec<&str>> {
        let Some(best) = self.best()? else { return Ok(vec![]) };
        let place = self.experiment.space.place(&best.setting)?;
        let near = |((_, param), u): &((&str, &Param), f64)| {
            let edge = match param {
                Param::Real(_) | Param::Log(_) => 0.01,
                Param::Whole([from, to]) => 1.0 / (from.abs_diff(*to) + 1) as f64,
                Param::OneOf(_) => return false,
            };
            *u < edge || *u > 1.0 - edge
        };
        Ok(self.experiment.space.iter().zip(place).filter(near).map(|((name, _), _)| name).collect())
    }

    /// The settings that no other beats in every goal at once, best in the first goal first.
    pub fn front(&self) -> Result<Vec<&Trial>> {
        let mut all = vec![];
        for trial in &self.trials {
            all.extend(trial.mark(&self.experiment, 0..self.experiment.seeds)?.map(|mark| (trial, mark)));
        }
        let mut front: Vec<_> = all.iter().filter(|(_, mark)| !all.iter().any(|(_, other)| other.beats(mark))).collect();
        front.sort_by(|(_, a), (_, b)| a.order(b));
        Ok(front.into_iter().map(|(trial, _)| *trial).collect())
    }

    /// What one score came to for a trial, over the seeds of the search.
    pub fn summary(&self, trial: &Trial, score: &str) -> Summary { Summary::of(&trial.scores(score, 0..self.experiment.seeds)) }

    /// The best setting against `start` on the fresh seeds, in the first goal's score.
    pub fn gain(&self) -> Result<Option<Comparison>> {
        let (Some(start), Some(best)) = (&self.experiment.start, self.best()?) else { return Ok(None) };
        let Some(start) = self.trials.iter().find(|trial| trial.setting == *start) else { return Ok(None) };
        Ok(Comparison::of(start, best, &self.experiment.goals[0].score, self.experiment.fresh_runs()))
    }
}
