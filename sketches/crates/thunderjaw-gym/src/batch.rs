use crate::error::fits;
use crate::{Env, Error, Result, Sizes, StepResult};
use rayon::prelude::*;
use thunderjaw_core::Rng;

/// Many environments that take their steps together, on every core. None of them ever looks at
/// another, and each has its own random numbers, so the number of threads changes nothing.
///
/// It uses the thread pool it is called in: `pool.install(|| batch.step(..))` picks another one.
pub struct BatchEnv<E> {
    places: Vec<Place<E>>,
    sizes: Sizes,
    tally: Tally,
    troubles: Vec<Trouble>,
}

struct Place<E> {
    env: E,
    draws: Rng,
    attempt: u64,
    seed: u64,
    age: u32,
    reward: f32,
    /// Set by the step in which an attempt ended, until everyone has made that step.
    over: Option<Over>,
}

struct Over { length: u32, reward: f32, failed: bool, terms: Vec<f32>, error: Option<(u64, Error)> }

/// One row for each environment, and all of it the caller's.
pub struct Each<'a> {
    /// What each one sees next. After an attempt that ended, that is the first of the next one.
    pub observations: &'a mut [f32],
    pub rewards: &'a mut [f32],
    pub failed: &'a mut [bool],
    /// Ended only because the time was up. What would have come after still counts.
    pub timed_out: &'a mut [bool],
    /// What was seen at the very end of the attempts that ended. Other rows are left alone.
    pub last: &'a mut [f32],
}

/// The same arrays, for a caller that has none.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Rows {
    pub observations: Vec<f32>,
    pub rewards: Vec<f32>,
    pub failed: Vec<bool>,
    pub timed_out: Vec<bool>,
    pub last: Vec<f32>,
}

impl Rows {
    pub fn new(count: usize, sizes: Sizes) -> Self {
        let size = sizes.observation();
        Self { observations: vec![0.0; count * size], rewards: vec![0.0; count], failed: vec![false; count], timed_out: vec![false; count], last: vec![0.0; count * size] }
    }

    pub fn each(&mut self) -> Each<'_> {
        Each { observations: &mut self.observations, rewards: &mut self.rewards, failed: &mut self.failed, timed_out: &mut self.timed_out, last: &mut self.last }
    }
}

/// How the attempts went that have ended since the last tally, on average.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tally {
    pub episodes: u64,
    pub failed: u64,
    pub length: f64, // steps
    pub reward: f64, // in all
    /// What each part of the reward gave.
    pub terms: Vec<(&'static str, f64)>,
}

/// An attempt that the physics could not carry on with. It counted as failed. `reset` with the same
/// seed, on a single environment of the same kind, begins it again.
#[derive(Debug)]
pub struct Trouble { pub env: usize, pub seed: u64, pub error: Error }

impl<E: Env> BatchEnv<E> {
    /// Makes the environments. `make` gets the number of each, for a batch in which they differ.
    pub fn new(count: usize, seed: u64, make: impl Fn(usize) -> Result<E> + Sync) -> Result<Self> {
        let draws = Rng::new(seed);
        let place = |i: usize| Ok(Place { env: make(i)?, draws: draws.child(i as u64), attempt: 0, seed: 0, age: 0, reward: 0.0, over: None });
        let places: Vec<_> = (0..count).into_par_iter().map(place).collect::<Result<_>>()?;
        let sizes = places.first().ok_or_else(|| Error::Settings("a batch needs at least one environment".to_owned()))?.env.sizes();
        for place in &places {
            fits("numbers in every observation", place.env.sizes().observation(), sizes.observation())?;
            fits("numbers in every action", place.env.sizes().action, sizes.action)?;
        }
        Ok(Self { places, sizes, tally: Tally::default(), troubles: vec![] })
    }

    pub fn len(&self) -> usize { self.places.len() }
    pub fn is_empty(&self) -> bool { false }
    pub fn sizes(&self) -> Sizes { self.sizes }
    pub fn limit(&self) -> u32 { self.places[0].env.limit() }
    pub fn envs(&self) -> impl Iterator<Item = &E> { self.places.iter().map(|place| &place.env) }

    /// Arrays of the right sizes.
    pub fn rows(&self) -> Rows { Rows::new(self.len(), self.sizes) }

    /// Begins a new attempt everywhere.
    pub fn reset(&mut self, observations: &mut [f32]) -> Result<()> { self.restart(None, observations) }

    /// Begins a new attempt in the marked environments, for a task that decides for itself when one
    /// is over. The other rows are left alone.
    pub fn reset_where(&mut self, which: &[bool], observations: &mut [f32]) -> Result<()> {
        fits("marks", which.len(), self.len())?;
        self.restart(Some(which), observations)
    }

    fn restart(&mut self, which: Option<&[bool]>, observations: &mut [f32]) -> Result<()> {
        let size = self.sizes.observation();
        fits("numbers in the observations", observations.len(), self.len() * size)?;
        self.places.par_iter_mut().zip(observations.par_chunks_exact_mut(size)).enumerate()
            .filter(|(i, _)| which.is_none_or(|which| which[*i]))
            .try_for_each(|(_, (place, row))| place.begin(row))
    }

    /// Lets every environment think that its attempt has gone on for this long, so that they do not
    /// all run out of time in the same step.
    pub fn set_ages(&mut self, ages: &[u32]) -> Result<()> {
        fits("ages", ages.len(), self.len())?;
        self.places.iter_mut().zip(ages).for_each(|(place, &age)| place.age = age);
        Ok(())
    }
    pub fn ages(&self) -> impl Iterator<Item = u32> { self.places.iter().map(|place| place.age) }

    /// One step everywhere. An environment whose attempt ends begins the next one at once. An
    /// error means that the arrays were wrong, and that nothing has moved.
    pub fn step(&mut self, actions: &[f32], rows: Each<'_>) -> Result<()> {
        let (count, size, action) = (self.len(), self.sizes.observation(), self.sizes.action);
        fits("numbers in the actions", actions.len(), count * action)?;
        fits("numbers in the observations", rows.observations.len(), count * size)?;
        fits("numbers in the last observations", rows.last.len(), count * size)?;
        for (what, given) in [("rewards", rows.rewards.len()), ("failed", rows.failed.len()), ("timed_out", rows.timed_out.len())] { fits(what, given, count)? }
        if let Some(bad) = actions.iter().position(|v| !v.is_finite()) { return Err(Error::BadAction { env: bad / action }) }

        let ends = (rows.rewards.par_iter_mut(), rows.failed.par_iter_mut(), rows.timed_out.par_iter_mut());
        let seen = (rows.observations.par_chunks_exact_mut(size), rows.last.par_chunks_exact_mut(size));
        (self.places.par_iter_mut(), actions.par_chunks_exact(action), ends.into_par_iter(), seen.into_par_iter()).into_par_iter()
            .for_each(|(place, action, (reward, failed, timed_out), (next, last))| {
                (*reward, *failed, *timed_out) = place.step(action, next, last);
            });

        // One after the other, so that the sums do not depend on who came first.
        for (env, place) in self.places.iter_mut().enumerate() {
            let Some(over) = place.over.take() else { continue };
            self.tally.add(&over, place.env.terms().0);
            if let Some((seed, error)) = over.error { self.troubles.push(Trouble { env, seed, error }) }
        }
        Ok(())
    }

    /// How the attempts went that have ended since this was last asked.
    pub fn take_tally(&mut self) -> Tally {
        let mut tally = std::mem::take(&mut self.tally);
        let count = tally.episodes.max(1) as f64;
        (tally.length /= count, tally.reward /= count);
        tally.terms.iter_mut().for_each(|(_, sum)| *sum /= count);
        tally
    }

    /// What went wrong in the physics since this was last asked. Usually nothing.
    pub fn take_troubles(&mut self) -> Vec<Trouble> { std::mem::take(&mut self.troubles) }
}

impl Tally {
    fn add(&mut self, over: &Over, names: &[&'static str]) {
        self.episodes += 1;
        self.failed += u64::from(over.failed);
        self.length += f64::from(over.length);
        self.reward += f64::from(over.reward);
        if self.terms.is_empty() { self.terms = names.iter().map(|&name| (name, 0.0)).collect() }
        self.terms.iter_mut().zip(&over.terms).for_each(|((_, sum), &term)| *sum += f64::from(term));
    }
}

impl<E: Env> Place<E> {
    fn begin(&mut self, observation: &mut [f32]) -> Result<()> {
        self.seed = self.draws.child(self.attempt).below(u64::MAX);
        self.attempt += 1;
        (self.age, self.reward) = (0, 0.0);
        self.env.reset(self.seed, observation)
    }

    fn step(&mut self, action: &[f32], next: &mut [f32], last: &mut [f32]) -> (f32, bool, bool) {
        let (StepResult { reward, failed }, mut error) = match self.env.step(action, next) {
            Ok(result) => (result, None),
            Err(error) => { next.fill(0.0); (StepResult { reward: 0.0, failed: true }, Some((self.seed, error))) }
        };
        self.age += 1;
        self.reward += reward;
        let timed_out = !failed && self.age >= self.env.limit();
        if failed || timed_out {
            last.copy_from_slice(next);
            let mut over = Over { length: self.age, reward: self.reward, failed, terms: self.env.terms().1.to_vec(), error: None };
            // What cannot even begin is tried again in the next step.
            if let Err(why) = self.begin(next) { next.fill(0.0); error = error.or(Some((self.seed, why))) }
            over.error = error;
            self.over = Some(over);
        }
        (reward, failed, timed_out)
    }
}
