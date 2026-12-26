use crate::{Angles, equations};
use thunderjaw_core::{Duration, Float, Matrix, Vector};

/// How a state of N numbers changes with time.
pub trait MotionModel<const N: usize, T: Float = f64> {
    /// What drives it: an order, a reading of the wheels, or `()` if nothing does.
    type Control;
    /// Whether `predict` only ever scales the state's numbers and adds them up. `KalmanFilter`
    /// takes nothing else.
    const LINEAR: bool = false;

    fn predict(&self, state: &Vector<T, N>, control: &Self::Control, dt: Duration) -> Vector<T, N>;

    /// How far the truth may stray from `predict` over this step, as a covariance.
    fn process_noise(&self, state: &Vector<T, N>, control: &Self::Control, dt: Duration) -> Matrix<T, N, N>;

    fn angles(&self) -> Angles { Angles::NONE }

    /// How the prediction answers to each number of the state. Found by trying a small step each
    /// way unless a model writes it out, which is faster and exact.
    fn jacobian(&self, state: &Vector<T, N>, control: &Self::Control, dt: Duration) -> Matrix<T, N, N> {
        let slope = equations::slope(state, self.angles(), |x| Ok(self.predict(x, control, dt)));
        slope.expect("predict cannot fail")
    }
}

/// What a sensor should read in a given state, as M numbers.
pub trait MeasurementModel<const N: usize, const M: usize, T: Float = f64> {
    const LINEAR: bool = false;

    fn predict(&self, state: &Vector<T, N>) -> Vector<T, M>;

    /// How far a reading may be off, as a covariance.
    fn noise(&self) -> Matrix<T, M, M>;

    /// Which numbers of the reading are angles, not of the state.
    fn angles(&self) -> Angles { Angles::NONE }

    fn jacobian(&self, state: &Vector<T, N>) -> Matrix<T, M, N> {
        let slope = equations::slope(state, self.angles(), |x| Ok(self.predict(x)));
        slope.expect("predict cannot fail")
    }
}
