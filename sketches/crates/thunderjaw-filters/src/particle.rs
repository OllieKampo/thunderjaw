use crate::{Angles, Error, Filter, Innovation, MeasurementModel, MotionModel, Result, equations};
use alloc::vec::Vec;
use thunderjaw_core::{Duration, Float, Gaussian, Rng, Vector};

/// Keeps many guesses at the state, each with a weight. It needs no slope and no single best
/// guess, so it can hold two answers at once until a reading tells them apart.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct ParticleFilter<T: Float = f64> {
    pub count: usize,
    pub seed: u64,
    /// When less than this share of the particles still carry weight, the heavy ones are copied
    /// and the light ones dropped.
    pub resample_below: T,
    pub resampling: Resampling,
}

impl<T: Float> Default for ParticleFilter<T> {
    fn default() -> Self {
        Self { count: 1000, seed: 0, resample_below: T::lit(0.5), resampling: Resampling::Systematic }
    }
}

/// How the copies are drawn. Every one of them gives a particle its fair share on average, and
/// they differ in how much luck is left in it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum Resampling {
    /// One draw, and even steps from there. The least luck, and the quickest.
    #[default]
    Systematic,
    /// One draw in each of the even parts.
    Stratified,
    /// Every copy drawn on its own.
    Multinomial,
}

/// The belief: a crowd of states of type S.
#[derive(Clone, Debug)]
pub struct Particles<S, T: Float = f64> {
    pub states: Vec<S>,
    /// They add up to 1.
    pub weights: Vec<T>,
    pub(crate) angles: Angles,
    pub(crate) rng: Rng,
}

impl<S: Clone, T: Float> Particles<S, T> {
    /// All equally likely, such as spread over a whole map when nothing is known.
    pub fn new(states: Vec<S>, angles: Angles, seed: u64) -> Result<Self> {
        if states.is_empty() {
            return Err(Error::Lost);
        }
        let weights = alloc::vec![T::one() / T::lit(states.len() as f64); states.len()];
        Ok(Self { states, weights, angles, rng: Rng::new(seed) })
    }

    /// How many equally heavy particles would be worth as much as these.
    pub fn effective(&self) -> T {
        T::one() / self.weights.iter().fold(T::zero(), |sum, w| sum + *w * *w)
    }

    /// The heaviest.
    pub fn best(&self) -> &S {
        let heavier = |best: usize, i: usize| if self.weights[i] > self.weights[best] { i } else { best };
        &self.states[(0..self.states.len()).fold(0, heavier)]
    }

    /// Weighs every state by how likely it makes a reading, given as a logarithm. For a sensor
    /// that no measurement model fits, such as a whole scan held against a map. Gives back the
    /// logarithm of how likely the reading was altogether.
    pub fn weigh(&mut self, log_likelihood: impl FnMut(&S) -> T) -> Result<T> {
        let logs: Vec<T> = self.states.iter().map(log_likelihood).collect();
        self.weigh_by(&logs)
    }

    pub(crate) fn weigh_by(&mut self, logs: &[T]) -> Result<T> {
        // Only NaN has no order. Minus infinity is a fair answer: this one is impossible.
        if logs.iter().any(|log| log.partial_cmp(log).is_none()) {
            return Err(Error::NotFinite);
        }
        // Measured from the likeliest that still counts, or all of them round to zero.
        let alive = |(log, weight): (&T, &T)| (*weight > T::zero()).then_some(*log);
        let top = logs.iter().zip(&self.weights).filter_map(alive).fold(-T::INFINITY, |a, b| a.max(b));
        if !top.is_finite() {
            return Err(Error::Lost);
        }
        let share = |(log, weight): (&T, &T)| *weight * (*log - top).exp();
        let sum = logs.iter().zip(&self.weights).fold(T::zero(), |sum, pair| sum + share(pair));
        for (weight, log) in self.weights.iter_mut().zip(logs) {
            *weight = share((log, weight)) / sum;
        }
        Ok(top + sum.ln())
    }

    /// Copies the heavy ones and drops the light ones, so that all weigh the same again.
    pub fn resample(&mut self, how: Resampling) {
        let count = self.states.len();
        let even = T::one() / T::lit(count as f64);
        let first = self.rng.uniform::<T>();
        let mut points: Vec<T> = match how {
            Resampling::Systematic => (0..count).map(|i| (T::lit(i as f64) + first) * even).collect(),
            Resampling::Stratified => (0..count).map(|i| (T::lit(i as f64) + self.rng.uniform()) * even).collect(),
            Resampling::Multinomial => (0..count).map(|_| self.rng.uniform()).collect(),
        };
        if how == Resampling::Multinomial {
            points.sort_by(|a, b| a.partial_cmp(b).expect("never NaN"));
        }
        let (mut at, mut reached) = (0, self.weights[0]);
        let mut pick = |point: T| {
            while point >= reached && at + 1 < count {
                at += 1;
                reached += self.weights[at];
            }
            self.states[at].clone()
        };
        let states = points.into_iter().map(&mut pick).collect();
        self.states = states;
        self.weights.fill(even);
    }
}

impl<T: Float> ParticleFilter<T> {
    /// Resamples if it is due. `predict` does this by itself.
    pub fn refresh<S: Clone>(&self, belief: &mut Particles<S, T>) {
        if belief.effective() < self.resample_below * T::lit(belief.states.len() as f64) {
            belief.resample(self.resampling);
        }
    }
}

impl<const N: usize, T: Float> Filter<N, T> for ParticleFilter<T> {
    type Belief = Particles<Vector<T, N>, T>;

    fn start(&self, guess: &Gaussian<N, T>, angles: Angles) -> Result<Self::Belief> {
        let mut rng = Rng::new(self.seed);
        let mut draw = |_| {
            let mut state = guess.sample(&mut rng).map_err(|_| Error::NotPositiveDefinite)?;
            angles.wrap(state.as_mut_slice());
            Ok(state)
        };
        let states = (0..self.count).map(&mut draw).collect::<Result<Vec<_>>>()?;
        Ok(Particles { rng, ..Particles::new(states, angles, self.seed)? })
    }

    /// Resamples first when it is due, because the noise that follows tells the copies apart.
    fn predict<P: MotionModel<N, T>>(
        &self,
        belief: &mut Self::Belief,
        model: &P,
        control: &P::Control,
        dt: Duration,
    ) -> Result<()> {
        if dt < Duration::ZERO {
            return Err(Error::Backwards);
        }
        let mut next = belief.clone();
        self.refresh(&mut next);
        for state in &mut next.states {
            let covariance = model.process_noise(state, control, dt);
            let mean = model.predict(state, control, dt);
            equations::finite(mean.as_slice())?;
            let drawn = Gaussian { mean, covariance }.sample(&mut next.rng);
            *state = drawn.map_err(|_| Error::NotPositiveDefinite)?;
            model.angles().wrap(state.as_mut_slice());
        }
        *belief = next;
        Ok(())
    }

    fn expect<const M: usize, S: MeasurementModel<N, M, T>>(
        &self,
        belief: &Self::Belief,
        sensor: &S,
    ) -> Result<Gaussian<M, T>> {
        let readings: Vec<_> = belief.states.iter().map(|state| sensor.predict(state)).collect();
        let (mean, covariance) = equations::spread(&readings, &belief.weights, sensor.angles());
        Ok(Gaussian { mean, covariance: covariance + sensor.noise() })
    }

    /// The likelihood it gives is the particles' own. The rest treats them as one Gaussian.
    fn update<const M: usize, S: MeasurementModel<N, M, T>>(
        &self,
        belief: &mut Self::Belief,
        sensor: &S,
        reading: &Vector<T, M>,
    ) -> Result<Innovation<M, T>> {
        let mut told = Innovation::new(&self.expect(belief, sensor)?, reading, sensor.angles())?;
        let fit = equations::Fit::new(sensor.noise())?;
        told.log_likelihood = belief.weigh(|state| {
            let mut off = reading - sensor.predict(state);
            sensor.angles().wrap(off.as_mut_slice());
            fit.log_likelihood(&off)
        })?;
        Ok(told)
    }

    fn summary(&self, belief: &Self::Belief) -> Gaussian<N, T> {
        let (mean, covariance) = equations::spread(&belief.states, &belief.weights, belief.angles);
        Gaussian { mean, covariance }
    }
}
