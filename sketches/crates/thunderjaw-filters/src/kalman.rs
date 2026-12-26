use crate::{Ekf, Filter, Innovation, MeasurementModel, MotionModel, Result};
use thunderjaw_core::{Duration, Float, Gaussian, Vector};

/// The Kalman filter. For a linear model with Gaussian noise its answer is the best there is, and
/// a model that bends does not compile. On a straight line the slope is the line itself, so the
/// sums are those of `Ekf`.
///
/// ```compile_fail,E0080
/// use thunderjaw_core::{Duration, Gaussian, Matrix, Vector};
/// use thunderjaw_filters::{Filter, KalmanFilter, Unicycle};
/// let mut belief = Gaussian { mean: Vector::<f64, 5>::zeros(), covariance: Matrix::identity() };
/// KalmanFilter.predict(&mut belief, &Unicycle::default(), &(), Duration::from_millis(10));
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct KalmanFilter;

impl<const N: usize, T: Float> Filter<N, T> for KalmanFilter {
    crate::filter::gaussian_belief!();

    fn predict<P: MotionModel<N, T>>(
        &self,
        belief: &mut Gaussian<N, T>,
        model: &P,
        control: &P::Control,
        dt: Duration,
    ) -> Result<()> {
        const { assert!(P::LINEAR, "a Kalman filter needs a linear motion model: use Ekf or Ukf") }
        Ekf.predict(belief, model, control, dt)
    }

    fn expect<const M: usize, S: MeasurementModel<N, M, T>>(
        &self,
        belief: &Gaussian<N, T>,
        sensor: &S,
    ) -> Result<Gaussian<M, T>> {
        const { assert!(S::LINEAR, "a Kalman filter needs a linear measurement model: use Ekf or Ukf") }
        Ekf.expect(belief, sensor)
    }

    fn update<const M: usize, S: MeasurementModel<N, M, T>>(
        &self,
        belief: &mut Gaussian<N, T>,
        sensor: &S,
        reading: &Vector<T, M>,
    ) -> Result<Innovation<M, T>> {
        const { assert!(S::LINEAR, "a Kalman filter needs a linear measurement model: use Ekf or Ukf") }
        Ekf.update(belief, sensor, reading)
    }
}
