use crate::{Error, Filter, Innovation, MeasurementModel, MotionModel, Result, equations};
use thunderjaw_core::{Duration, Float, Gaussian, Vector};

/// The extended Kalman filter: the state goes through the model itself, and the covariance
/// through the model's slope at that state. It has no settings.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Ekf;

impl<const N: usize, T: Float> Filter<N, T> for Ekf {
    crate::filter::gaussian_belief!();

    fn predict<P: MotionModel<N, T>>(
        &self,
        belief: &mut Gaussian<N, T>,
        model: &P,
        control: &P::Control,
        dt: Duration,
    ) -> Result<()> {
        if dt < Duration::ZERO {
            return Err(Error::Backwards);
        }
        let mut mean = model.predict(&belief.mean, control, dt);
        equations::finite(mean.as_slice())?;
        model.angles().wrap(mean.as_mut_slice());
        let f = model.jacobian(&belief.mean, control, dt);
        let noise = model.process_noise(&belief.mean, control, dt);
        let covariance = equations::propagate(&belief.covariance, &f, noise);
        *belief = Gaussian { mean, covariance };
        Ok(())
    }

    fn expect<const M: usize, S: MeasurementModel<N, M, T>>(
        &self,
        belief: &Gaussian<N, T>,
        sensor: &S,
    ) -> Result<Gaussian<M, T>> {
        let h = sensor.jacobian(&belief.mean);
        let covariance = equations::symmetric(h * belief.covariance * h.transpose() + sensor.noise());
        Ok(Gaussian { mean: sensor.predict(&belief.mean), covariance })
    }

    fn update<const M: usize, S: MeasurementModel<N, M, T>>(
        &self,
        belief: &mut Gaussian<N, T>,
        sensor: &S,
        reading: &Vector<T, M>,
    ) -> Result<Innovation<M, T>> {
        let mut difference = reading - sensor.predict(&belief.mean);
        sensor.angles().wrap(difference.as_mut_slice());
        let h = sensor.jacobian(&belief.mean);
        let correction = equations::correct(&belief.covariance, &h, &sensor.noise(), &difference)?;
        *belief = Gaussian { mean: belief.mean + correction.change, covariance: correction.covariance };
        Ok(Innovation::from_parts(difference, correction.compared))
    }
}
