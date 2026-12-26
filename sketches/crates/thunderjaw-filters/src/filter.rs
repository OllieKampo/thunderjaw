use crate::{Angles, MeasurementModel, MotionModel, Result, equations};
use thunderjaw_core::{Duration, Float, Gaussian, Matrix, Vector};

/// A way to keep a belief about a state of N numbers. The filter holds settings and nothing else,
/// and the belief is a value beside it, so one filter can look after any number of beliefs.
pub trait Filter<const N: usize, T: Float = f64> {
    type Belief: Clone;

    /// A belief to begin with. The motion model's `angles` tells which numbers are angles.
    fn start(&self, guess: &Gaussian<N, T>, angles: Angles) -> Result<Self::Belief>;

    /// Moves the belief forward by one step, and makes it less sure.
    fn predict<P: MotionModel<N, T>>(
        &self,
        belief: &mut Self::Belief,
        model: &P,
        control: &P::Control,
        dt: Duration,
    ) -> Result<()>;

    /// What a sensor should read now, and how far off a reading could reasonably be.
    fn expect<const M: usize, S: MeasurementModel<N, M, T>>(
        &self,
        belief: &Self::Belief,
        sensor: &S,
    ) -> Result<Gaussian<M, T>>;

    /// Takes a reading in, and says how it compared.
    fn update<const M: usize, S: MeasurementModel<N, M, T>>(
        &self,
        belief: &mut Self::Belief,
        sensor: &S,
        reading: &Vector<T, M>,
    ) -> Result<Innovation<M, T>>;

    /// The belief as one best guess and how sure it is, whatever the filter keeps inside.
    fn summary(&self, belief: &Self::Belief) -> Gaussian<N, T>;
}

/// `start` and `summary` of a filter whose belief is a Gaussian already.
macro_rules! gaussian_belief {
    () => {
        type Belief = Gaussian<N, T>;

        fn start(&self, guess: &Gaussian<N, T>, angles: crate::Angles) -> Result<Gaussian<N, T>> {
            let mut belief = *guess;
            angles.wrap(belief.mean.as_mut_slice());
            Ok(belief)
        }

        fn summary(&self, belief: &Gaussian<N, T>) -> Gaussian<N, T> { *belief }
    };
}
pub(crate) use gaussian_belief;

/// How a reading compared with what was expected of it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Innovation<const M: usize, T: Float = f64> {
    pub difference: Vector<T, M>,
    pub covariance: Matrix<T, M, M>,
    /// How surprising it was, in squared deviations. About M on average if the filter is honest.
    pub distance_squared: T,
    pub log_likelihood: T,
}

impl<const M: usize, T: Float> Innovation<M, T> {
    /// Without taking the reading in, which is how a tracker tries every pair.
    pub fn new(expected: &Gaussian<M, T>, reading: &Vector<T, M>, angles: Angles) -> Result<Self> {
        let mut difference = reading - expected.mean;
        angles.wrap(difference.as_mut_slice());
        let compared = equations::compare(expected.covariance, &difference)?;
        Ok(Self::from_parts(difference, compared))
    }

    pub(crate) fn from_parts(difference: Vector<T, M>, compared: equations::Compared<T, nalgebra::Const<M>>) -> Self {
        let equations::Compared { spread, distance_squared, log_likelihood } = compared;
        Self { difference, covariance: spread, distance_squared, log_likelihood }
    }
}
