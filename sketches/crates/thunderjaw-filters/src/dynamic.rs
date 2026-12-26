//! The same filters for a state whose size is known only when the program runs, as in Python.
//! `KalmanFilter`, `Ekf`, `Ukf` and `ParticleFilter` are the same types here, with the same sums inside. Only the
//! belief and the models change. Lands in 0.6.0.
use crate::{Angles, Ekf, Error, KalmanFilter, ParticleFilter, Particles, Result, Ukf, equations, ukf};
use alloc::vec::Vec;
use nalgebra::{DMatrix, DVector};
use thunderjaw_core::{Duration, Float, Matrix, Rng, Vector, square_root};

#[derive(Clone, Debug, PartialEq)]
pub struct Gaussian<T: Float = f64> {
    pub mean: DVector<T>,
    pub covariance: DMatrix<T>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Innovation<T: Float = f64> {
    pub difference: DVector<T>,
    pub covariance: DMatrix<T>,
    pub distance_squared: T,
    pub log_likelihood: T,
}

/// As `thunderjaw_filters::MotionModel`, and every answer can fail, because a model written in
/// Python can.
pub trait MotionModel<T: Float = f64> {
    type Control: ?Sized;

    fn predict(&self, state: &DVector<T>, control: &Self::Control, dt: Duration) -> Result<DVector<T>>;
    fn process_noise(&self, state: &DVector<T>, control: &Self::Control, dt: Duration) -> Result<DMatrix<T>>;
    fn linear(&self) -> bool { false }
    fn angles(&self) -> Angles { Angles::NONE }
    fn jacobian(&self, state: &DVector<T>, control: &Self::Control, dt: Duration) -> Result<DMatrix<T>> {
        slope(state, self.angles(), |x| self.predict(x, control, dt))
    }
}

pub trait MeasurementModel<T: Float = f64> {
    fn predict(&self, state: &DVector<T>) -> Result<DVector<T>>;
    fn noise(&self) -> Result<DMatrix<T>>;
    fn linear(&self) -> bool { false }
    fn angles(&self) -> Angles { Angles::NONE }
    fn jacobian(&self, state: &DVector<T>) -> Result<DMatrix<T>> {
        slope(state, self.angles(), |x| self.predict(x))
    }
}

pub trait Filter<T: Float = f64> {
    type Belief: Clone;

    fn start(&self, guess: &Gaussian<T>, angles: Angles) -> Result<Self::Belief>;
    fn predict<P: MotionModel<T> + ?Sized>(&self, belief: &mut Self::Belief, model: &P, control: &P::Control, dt: Duration) -> Result<()>;
    fn expect<S: MeasurementModel<T> + ?Sized>(&self, belief: &Self::Belief, sensor: &S) -> Result<Gaussian<T>>;
    fn update<S: MeasurementModel<T> + ?Sized>(&self, belief: &mut Self::Belief, sensor: &S, reading: &DVector<T>) -> Result<Innovation<T>>;
    fn summary(&self, belief: &Self::Belief) -> Gaussian<T>;
}

macro_rules! gaussian_belief {
    () => {
        type Belief = Gaussian<T>;

        fn start(&self, guess: &Gaussian<T>, angles: Angles) -> Result<Gaussian<T>> {
            let mut belief = Gaussian::new(guess.mean.clone(), guess.covariance.clone())?;
            angles.wrap(belief.mean.as_mut_slice());
            Ok(belief)
        }

        fn summary(&self, belief: &Gaussian<T>) -> Gaussian<T> { belief.clone() }
    };
}

/// The slope of `f`, from one small step each way in every direction. A model that sometimes
/// knows its own slope falls back on this one.
pub fn slope<T: Float>(at: &DVector<T>, angles: Angles, f: impl FnMut(&DVector<T>) -> Result<DVector<T>>) -> Result<DMatrix<T>> {
    equations::slope(at, angles, f)
}

/// nalgebra stops the program when sizes do not match, so they are checked first.
fn sized<T: Float>(what: &'static str, matrix: DMatrix<T>, rows: usize, columns: usize) -> Result<DMatrix<T>> {
    match matrix.shape() {
        (r, c) if (r, c) == (rows, columns) => Ok(matrix),
        (r, c) => Err(Error::WrongSize { what, expected: rows * columns, found: r * c }),
    }
}

fn long<T: Float>(what: &'static str, vector: DVector<T>, expected: usize) -> Result<DVector<T>> {
    let found = vector.len();
    if found == expected { Ok(vector) } else { Err(Error::WrongSize { what, expected, found }) }
}

impl<T: Float> Gaussian<T> {
    pub fn new(mean: DVector<T>, covariance: DMatrix<T>) -> Result<Self> {
        let count = mean.len();
        Ok(Self { mean, covariance: sized("the covariance", covariance, count, count)? })
    }

    fn take(&mut self, by: equations::Correction<T, nalgebra::Dyn, nalgebra::Dyn>, difference: DVector<T>) -> Innovation<T> {
        self.mean += by.change;
        self.covariance = by.covariance;
        let equations::Compared { spread, distance_squared, log_likelihood } = by.compared;
        Innovation { difference, covariance: spread, distance_squared, log_likelihood }
    }
}

impl<T: Float> Innovation<T> {
    pub fn new(expected: &Gaussian<T>, reading: &DVector<T>, angles: Angles) -> Result<Self> {
        let mut difference = long("the reading", reading.clone(), expected.mean.len())? - &expected.mean;
        angles.wrap(difference.as_mut_slice());
        let compared = equations::compare(expected.covariance.clone(), &difference)?;
        let equations::Compared { spread, distance_squared, log_likelihood } = compared;
        Ok(Self { difference, covariance: spread, distance_squared, log_likelihood })
    }
}

impl<const N: usize, T: Float> From<thunderjaw_core::Gaussian<N, T>> for Gaussian<T> {
    fn from(fixed: thunderjaw_core::Gaussian<N, T>) -> Self {
        Self {
            mean: DVector::from_column_slice(fixed.mean.as_slice()),
            covariance: loose(fixed.covariance),
        }
    }
}

impl<const M: usize, T: Float> From<crate::Innovation<M, T>> for Innovation<T> {
    fn from(fixed: crate::Innovation<M, T>) -> Self {
        let difference = DVector::from_column_slice(fixed.difference.as_slice());
        let (distance_squared, log_likelihood) = (fixed.distance_squared, fixed.log_likelihood);
        Self { difference, covariance: loose(fixed.covariance), distance_squared, log_likelihood }
    }
}

impl<T: Float> Filter<T> for Ekf {
    gaussian_belief!();

    fn predict<P: MotionModel<T> + ?Sized>(&self, belief: &mut Gaussian<T>, model: &P, control: &P::Control, dt: Duration) -> Result<()> {
        if dt < Duration::ZERO {
            return Err(Error::Backwards);
        }
        let count = belief.mean.len();
        let mut mean = long("the new state", model.predict(&belief.mean, control, dt)?, count)?;
        equations::finite(mean.as_slice())?;
        model.angles().wrap(mean.as_mut_slice());
        let f = sized("the slope", model.jacobian(&belief.mean, control, dt)?, count, count)?;
        let noise = sized("the noise", model.process_noise(&belief.mean, control, dt)?, count, count)?;
        belief.covariance = equations::propagate(&belief.covariance, &f, noise);
        belief.mean = mean;
        Ok(())
    }

    fn expect<S: MeasurementModel<T> + ?Sized>(&self, belief: &Gaussian<T>, sensor: &S) -> Result<Gaussian<T>> {
        let mean = sensor.predict(&belief.mean)?;
        let h = sized("the slope", sensor.jacobian(&belief.mean)?, mean.len(), belief.mean.len())?;
        let noise = sized("the noise", sensor.noise()?, mean.len(), mean.len())?;
        let covariance = equations::symmetric(&h * &belief.covariance * h.transpose() + noise);
        Ok(Gaussian { mean, covariance })
    }

    fn update<S: MeasurementModel<T> + ?Sized>(&self, belief: &mut Gaussian<T>, sensor: &S, reading: &DVector<T>) -> Result<Innovation<T>> {
        let expected = sensor.predict(&belief.mean)?;
        let count = expected.len();
        let mut difference = long("the reading", reading.clone(), count)? - expected;
        sensor.angles().wrap(difference.as_mut_slice());
        let h = sized("the slope", sensor.jacobian(&belief.mean)?, count, belief.mean.len())?;
        let noise = sized("the noise", sensor.noise()?, count, count)?;
        let correction = equations::correct(&belief.covariance, &h, &noise, &difference)?;
        Ok(belief.take(correction, difference))
    }
}

/// Here a model that bends is found out when the program runs.
impl<T: Float> Filter<T> for KalmanFilter {
    gaussian_belief!();

    fn predict<P: MotionModel<T> + ?Sized>(&self, belief: &mut Gaussian<T>, model: &P, control: &P::Control, dt: Duration) -> Result<()> {
        if !model.linear() {
            return Err(Error::NotLinear);
        }
        Ekf.predict(belief, model, control, dt)
    }

    fn expect<S: MeasurementModel<T> + ?Sized>(&self, belief: &Gaussian<T>, sensor: &S) -> Result<Gaussian<T>> {
        if !sensor.linear() {
            return Err(Error::NotLinear);
        }
        Ekf.expect(belief, sensor)
    }

    fn update<S: MeasurementModel<T> + ?Sized>(&self, belief: &mut Gaussian<T>, sensor: &S, reading: &DVector<T>) -> Result<Innovation<T>> {
        if !sensor.linear() {
            return Err(Error::NotLinear);
        }
        Ekf.update(belief, sensor, reading)
    }
}

impl<T: Float> Filter<T> for Ukf<T> {
    gaussian_belief!();

    fn predict<P: MotionModel<T> + ?Sized>(&self, belief: &mut Gaussian<T>, model: &P, control: &P::Control, dt: Duration) -> Result<()> {
        if dt < Duration::ZERO {
            return Err(Error::Backwards);
        }
        let count = belief.mean.len();
        let steps = self.steps(&belief.covariance)?;
        let landed = ukf::send(&belief.mean, &steps, model.angles(), |x| long("the new state", model.predict(x, control, dt)?, count))?;
        let (mut mean, covariance) = self.gather(&landed);
        model.angles().wrap(mean.as_mut_slice());
        let noise = sized("the noise", model.process_noise(&belief.mean, control, dt)?, count, count)?;
        *belief = Gaussian { mean, covariance: covariance + noise };
        Ok(())
    }

    fn expect<S: MeasurementModel<T> + ?Sized>(&self, belief: &Gaussian<T>, sensor: &S) -> Result<Gaussian<T>> {
        let steps = self.steps(&belief.covariance)?;
        let noise = sensor.noise()?;
        let count = noise.nrows();
        let landed = ukf::send(&belief.mean, &steps, sensor.angles(), |x| long("the expected reading", sensor.predict(x)?, count))?;
        let (mean, covariance) = self.gather(&landed);
        Ok(Gaussian { mean, covariance: covariance + sized("the noise", noise, count, count)? })
    }

    fn update<S: MeasurementModel<T> + ?Sized>(&self, belief: &mut Gaussian<T>, sensor: &S, reading: &DVector<T>) -> Result<Innovation<T>> {
        let noise = sensor.noise()?;
        let count = noise.nrows();
        let steps = self.steps(&belief.covariance)?;
        let landed = ukf::send(&belief.mean, &steps, sensor.angles(), |x| long("the expected reading", sensor.predict(x)?, count))?;
        let (expected, spread) = self.gather(&landed);
        let mut difference = long("the reading", reading.clone(), count)? - expected;
        sensor.angles().wrap(difference.as_mut_slice());
        let (h, bend) = ukf::fit(&landed, &steps, &belief.covariance, &spread)?;
        let noise = sized("the noise", noise, count, count)? + bend;
        let correction = equations::correct(&belief.covariance, &h, &noise, &difference)?;
        Ok(belief.take(correction, difference))
    }
}

impl<T: Float> Gaussian<T> {
    pub fn sample(&self, rng: &mut Rng) -> Result<DVector<T>> {
        let count = self.mean.len();
        let mut root = DMatrix::zeros(count, count);
        square_root(self.covariance.as_slice(), root.as_mut_slice(), count).map_err(|_| Error::NotPositiveDefinite)?;
        let unit = DVector::from_fn(count, |_, _| rng.gaussian(T::zero(), T::one()));
        Ok(&self.mean + root * unit)
    }
}

impl<T: Float> Filter<T> for ParticleFilter<T> {
    type Belief = Particles<DVector<T>, T>;

    fn start(&self, guess: &Gaussian<T>, angles: Angles) -> Result<Self::Belief> {
        let guess = Gaussian::new(guess.mean.clone(), guess.covariance.clone())?;
        let mut rng = Rng::new(self.seed);
        let mut states = (0..self.count).map(|_| guess.sample(&mut rng)).collect::<Result<Vec<_>>>()?;
        states.iter_mut().for_each(|state| angles.wrap(state.as_mut_slice()));
        Ok(Particles { rng, ..Particles::new(states, angles, self.seed)? })
    }

    fn predict<P: MotionModel<T> + ?Sized>(&self, belief: &mut Self::Belief, model: &P, control: &P::Control, dt: Duration) -> Result<()> {
        if dt < Duration::ZERO {
            return Err(Error::Backwards);
        }
        let mut next = belief.clone();
        self.refresh(&mut next);
        for state in &mut next.states {
            let count = state.len();
            let covariance = sized("the noise", model.process_noise(state, control, dt)?, count, count)?;
            let mean = long("the new state", model.predict(state, control, dt)?, count)?;
            equations::finite(mean.as_slice())?;
            *state = Gaussian { mean, covariance }.sample(&mut next.rng)?;
            model.angles().wrap(state.as_mut_slice());
        }
        *belief = next;
        Ok(())
    }

    fn expect<S: MeasurementModel<T> + ?Sized>(&self, belief: &Self::Belief, sensor: &S) -> Result<Gaussian<T>> {
        let (readings, noise) = readings(belief, sensor)?;
        let (mean, covariance) = equations::spread(&readings, &belief.weights, sensor.angles());
        Ok(Gaussian { mean, covariance: covariance + noise })
    }

    fn update<S: MeasurementModel<T> + ?Sized>(&self, belief: &mut Self::Belief, sensor: &S, reading: &DVector<T>) -> Result<Innovation<T>> {
        // Every particle is asked once, because the model may be slow.
        let (readings, noise) = readings(belief, sensor)?;
        let (mean, covariance) = equations::spread(&readings, &belief.weights, sensor.angles());
        let expected = Gaussian { mean, covariance: covariance + &noise };
        let mut told = Innovation::new(&expected, reading, sensor.angles())?;
        let fit = equations::Fit::new(noise)?;
        let logs: Vec<T> = readings.iter().map(|expected| {
            let mut off = reading - expected;
            sensor.angles().wrap(off.as_mut_slice());
            fit.log_likelihood(&off)
        }).collect();
        told.log_likelihood = belief.weigh_by(&logs)?;
        Ok(told)
    }

    fn summary(&self, belief: &Self::Belief) -> Gaussian<T> {
        let (mean, covariance) = equations::spread(&belief.states, &belief.weights, belief.angles);
        Gaussian { mean, covariance }
    }
}

/// What each particle expects the sensor to read, and the sensor's noise.
fn readings<T: Float, S: MeasurementModel<T> + ?Sized>(belief: &Particles<DVector<T>, T>, sensor: &S) -> Result<(Vec<DVector<T>>, DMatrix<T>)> {
    let noise = sensor.noise()?;
    let count = noise.nrows();
    let ask = |state| long("the expected reading", sensor.predict(state)?, count);
    Ok((belief.states.iter().map(ask).collect::<Result<_>>()?, sized("the noise", noise, count, count)?))
}

/// A motion model of fixed size for a belief sized at run time, which is how Python uses the
/// ready-made ones.
#[derive(Clone, Copy, Debug)]
pub struct FixedMotion<P, const N: usize>(pub P);

/// And a measurement model. It reads the first N numbers of the state, and a longer state is fine.
#[derive(Clone, Copy, Debug)]
pub struct FixedSensor<S, const N: usize, const M: usize>(pub S);

fn fixed<const N: usize, T: Float>(vector: &DVector<T>) -> Result<Vector<T, N>> {
    let wrong = |_| Error::WrongSize { what: "the state", expected: N, found: vector.len() };
    <[T; N]>::try_from(vector.as_slice()).map(Vector::from).map_err(wrong)
}

fn loose<const R: usize, const C: usize, T: Float>(matrix: Matrix<T, R, C>) -> DMatrix<T> {
    DMatrix::from_column_slice(R, C, matrix.as_slice())
}

impl<const N: usize, T: Float, P: crate::MotionModel<N, T>> MotionModel<T> for FixedMotion<P, N> {
    type Control = P::Control;

    fn predict(&self, state: &DVector<T>, control: &P::Control, dt: Duration) -> Result<DVector<T>> {
        Ok(DVector::from_column_slice(self.0.predict(&fixed(state)?, control, dt).as_slice()))
    }
    fn process_noise(&self, state: &DVector<T>, control: &P::Control, dt: Duration) -> Result<DMatrix<T>> {
        Ok(loose(self.0.process_noise(&fixed(state)?, control, dt)))
    }
    fn linear(&self) -> bool { P::LINEAR }
    fn angles(&self) -> Angles { self.0.angles() }
    fn jacobian(&self, state: &DVector<T>, control: &P::Control, dt: Duration) -> Result<DMatrix<T>> {
        Ok(loose(self.0.jacobian(&fixed(state)?, control, dt)))
    }
}

/// The start of a state, as far as a sensor reads it.
fn start<const N: usize, T: Float>(state: &DVector<T>) -> Result<Vector<T, N>> {
    let short = || Error::WrongSize { what: "the state", expected: N, found: state.len() };
    state.as_slice().first_chunk::<N>().map(|first| Vector::from(*first)).ok_or_else(short)
}

impl<const N: usize, const M: usize, T: Float, S: crate::MeasurementModel<N, M, T>> MeasurementModel<T> for FixedSensor<S, N, M> {
    fn predict(&self, state: &DVector<T>) -> Result<DVector<T>> {
        Ok(DVector::from_column_slice(self.0.predict(&start(state)?).as_slice()))
    }
    fn noise(&self) -> Result<DMatrix<T>> { Ok(loose(self.0.noise())) }
    fn linear(&self) -> bool { S::LINEAR }
    fn angles(&self) -> Angles { self.0.angles() }
    fn jacobian(&self, state: &DVector<T>) -> Result<DMatrix<T>> {
        let first = loose(self.0.jacobian(&start(state)?));
        Ok(first.resize_horizontally(state.len(), T::zero())) // the rest does not matter to it
    }
}
