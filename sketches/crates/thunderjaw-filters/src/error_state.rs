//! The Kalman filter for a state that holds a rotation in space. Solà (2017).
//!
//! No three numbers describe every rotation without a seam, so such a state cannot be a plain
//! vector. The filter keeps it whole, and its belief is about the small error that is left.
//!
//! ```
//! # use thunderjaw_core::*;
//! use thunderjaw_filters::{Antenna, ErrorStateEkf, Heading, Inertial};
//! # fn main() -> thunderjaw_filters::Result<()> {
//! # let still = ImuSample { angular_velocity: Vector3::zeros(), acceleration: Vector3::new(0.0, 0.0, 9.81) };
//! # let first = PositionFix { position: Point3::<f64>::origin(), covariance: Matrix::identity() };
//! # let imu = [still; 100];
//! # let gps = |i: usize| (i % 20 == 0).then_some(first);
//! # let compass = |i: usize| (i % 20 == 0).then_some(0.1);
//! # let mast = Vector3::new(0.0, 0.0, 0.2);
//!
//! let filter = ErrorStateEkf;
//! let model = Inertial::default();
//! // The heading is about 0.1 rad, give or take 0.2. The rest of the rotation comes from gravity.
//! let mut belief = model.at_rest(&still, &first, 0.1, 0.2);
//!
//! for (i, sample) in imu.iter().enumerate() {
//!     filter.predict(&mut belief, &model, sample, Duration::from_millis(10))?;
//!     if let Some(fix) = gps(i) {
//!         let (sensor, place) = Antenna::of(&fix, mast);
//!         filter.update(&mut belief, &sensor, &place)?;
//!     }
//!     if let Some(heading) = compass(i) {
//!         filter.update(&mut belief, &Heading { deviation: 0.05 }, &[heading].into())?;
//!     }
//! }
//! let (pose, velocity) = (belief.state.pose, belief.state.velocity);
//! # assert!(pose.translation.norm() < 0.5 && velocity.norm() < 0.5);
//! # Ok(())
//! # }
//! ```
use crate::{Angles, Error, Innovation, Result, equations};
use thunderjaw_core::{Duration, Float, Gaussian, Matrix, Vector};

/// A state that is no plain list of numbers. N numbers are still enough to say how one such
/// state differs from another nearby, and that is all a filter needs.
pub trait State<const N: usize, T: Float = f64>: Clone {
    /// This state after a small change.
    fn plus(&self, change: &Vector<T, N>) -> Self;
    /// The change that takes `from` to this state, so `from.plus(&to.minus(&from))` is `to`.
    fn minus(&self, from: &Self) -> Vector<T, N>;
}

/// The state itself, and how far off it may be.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Belief<S, const N: usize, T: Float = f64> {
    pub state: S,
    /// Of the change that would take `state` to the truth.
    pub covariance: Matrix<T, N, N>,
}

/// As `thunderjaw_filters::MotionModel`, for a state of type S.
pub trait MotionModel<S: State<N, T>, const N: usize, T: Float = f64> {
    type Control;

    fn predict(&self, state: &S, control: &Self::Control, dt: Duration) -> S;
    fn process_noise(&self, state: &S, control: &Self::Control, dt: Duration) -> Matrix<T, N, N>;

    /// How a small error in the state comes out as an error in the prediction.
    fn jacobian(&self, state: &S, control: &Self::Control, dt: Duration) -> Matrix<T, N, N> {
        let next = self.predict(state, control, dt);
        slope(state, |x| self.predict(x, control, dt).minus(&next))
    }
}

/// As `thunderjaw_filters::MeasurementModel`. The reading is still a plain list of M numbers.
pub trait MeasurementModel<S: State<N, T>, const N: usize, const M: usize, T: Float = f64> {
    fn predict(&self, state: &S) -> Vector<T, M>;
    fn noise(&self) -> Matrix<T, M, M>;
    fn angles(&self) -> Angles { Angles::NONE }

    fn jacobian(&self, state: &S) -> Matrix<T, M, N> {
        let here = self.predict(state);
        slope(state, |x| {
            let mut off = self.predict(x) - here;
            self.angles().wrap(off.as_mut_slice());
            off
        })
    }
}

/// How `f` answers to a small change of the state, from one small step each way.
fn slope<S: State<N, T>, const N: usize, const M: usize, T: Float>(at: &S, f: impl Fn(&S) -> Vector<T, M>) -> Matrix<T, M, N> {
    let step = T::default_epsilon().cbrt();
    let mut slope = Matrix::<T, M, N>::zeros();
    for i in 0..N {
        let mut change = Vector::<T, N>::zeros();
        change[i] = step;
        let rise = f(&at.plus(&change)) - f(&at.plus(&-change));
        slope.set_column(i, &(rise / (step + step)));
    }
    slope
}

/// The error-state filter. It has no settings.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ErrorStateEkf;

impl ErrorStateEkf {
    /// Moves the belief forward by one step, and makes it less sure.
    pub fn predict<S: State<N, T>, const N: usize, T: Float, P: MotionModel<S, N, T>>(
        &self,
        belief: &mut Belief<S, N, T>,
        model: &P,
        control: &P::Control,
        dt: Duration,
    ) -> Result<()> {
        if dt < Duration::ZERO {
            return Err(Error::Backwards);
        }
        let state = model.predict(&belief.state, control, dt);
        equations::finite(state.minus(&belief.state).as_slice())?;
        let f = model.jacobian(&belief.state, control, dt);
        let noise = model.process_noise(&belief.state, control, dt);
        let covariance = equations::propagate(&belief.covariance, &f, noise);
        *belief = Belief { state, covariance };
        Ok(())
    }

    /// What a sensor should read now, and how far off a reading could reasonably be.
    pub fn expect<S: State<N, T>, const N: usize, const M: usize, T: Float, Z: MeasurementModel<S, N, M, T>>(
        &self,
        belief: &Belief<S, N, T>,
        sensor: &Z,
    ) -> Gaussian<M, T> {
        let h = sensor.jacobian(&belief.state);
        let covariance = equations::symmetric(h * belief.covariance * h.transpose() + sensor.noise());
        Gaussian { mean: sensor.predict(&belief.state), covariance }
    }

    /// Takes a reading in, and says how it compared.
    pub fn update<S: State<N, T>, const N: usize, const M: usize, T: Float, Z: MeasurementModel<S, N, M, T>>(
        &self,
        belief: &mut Belief<S, N, T>,
        sensor: &Z,
        reading: &Vector<T, M>,
    ) -> Result<Innovation<M, T>> {
        let mut difference = reading - sensor.predict(&belief.state);
        sensor.angles().wrap(difference.as_mut_slice());
        let h = sensor.jacobian(&belief.state);
        let correction = equations::correct(&belief.covariance, &h, &sensor.noise(), &difference)?;
        // The error found goes into the state, and what is left is again an error around zero.
        *belief = Belief { state: belief.state.plus(&correction.change), covariance: correction.covariance };
        Ok(Innovation::from_parts(difference, correction.compared))
    }
}
