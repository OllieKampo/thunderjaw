use crate::{Angles, Error, Filter, Innovation, MeasurementModel, MotionModel, Result, equations};
use equations::{Room, symmetric};
use nalgebra::{DefaultAllocator, Dim, OMatrix, OVector};
use thunderjaw_core::{Duration, Float, Gaussian, Vector};

/// The unscented Kalman filter: sends 2N + 1 points through the model and looks at where they
/// land, so it never asks for a slope.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Ukf<T: Float = f64> {
    /// How far from the mean the points stand, in standard deviations. The papers set it with
    /// three numbers, and it is their `alpha`·√(N + `kappa`).
    pub reach: T,
}

impl<T: Float> Default for Ukf<T> {
    fn default() -> Self { Self { reach: T::lit(2.0).sqrt() } }
}

/// Where the points landed. The middle one, and how far from it the pairs did, one column each.
/// N pairs and one more need no list whose length is 2N + 1, which stable Rust cannot name.
pub(crate) struct Landed<T: Float, M: Dim, D: Dim>
where
    DefaultAllocator: Room<D, M>,
{
    middle: OVector<T, M>,
    ahead: OMatrix<T, M, D>,
    behind: OMatrix<T, M, D>,
}

impl<T: Float> Ukf<T> {
    /// Steps from the mean to the points, one column each.
    pub(crate) fn steps<D: Dim>(&self, covariance: &OMatrix<T, D, D>) -> Result<OMatrix<T, D, D>>
    where
        DefaultAllocator: Room<D, D>,
    {
        let root = covariance.clone().cholesky().ok_or(Error::NotPositiveDefinite)?;
        Ok(root.unpack() * self.reach)
    }

    /// Mean and covariance of where they landed. The mean is found as a shift from the middle
    /// point, which works for angles too and loses no digits far from the origin.
    pub(crate) fn gather<M: Dim, D: Dim>(&self, landed: &Landed<T, M, D>) -> (OVector<T, M>, OMatrix<T, M, M>)
    where
        DefaultAllocator: Room<D, M> + Room<M, M>,
    {
        let count = landed.ahead.ncols();
        let square = self.reach * self.reach;
        let weight = T::lit(0.5) / square; // of each point but the middle one
        // The weights add up to 1, and to 3 - reach² more in the covariance, which is what makes
        // the square of a Gaussian number come out with the right spread at any reach.
        let middle = T::lit(4.0) - square - T::lit(count as f64) / square;
        let shift = (landed.ahead.column_sum() + landed.behind.column_sum()) * weight;
        let (size, _) = shift.shape_generic();
        let mut covariance = OMatrix::<T, M, M>::zeros_generic(size, size);
        covariance.ger(middle, &shift, &shift, T::one()); // adds middle · shift · shiftᵀ
        for i in 0..count {
            for side in [&landed.ahead, &landed.behind] {
                let off = side.column(i) - &shift;
                covariance.ger(weight, &off, &off, T::one());
            }
        }
        (&landed.middle + shift, symmetric(covariance))
    }
}

/// Sends the points through `f`.
pub(crate) fn send<T: Float, M: Dim, D: Dim>(
    mean: &OVector<T, D>,
    steps: &OMatrix<T, D, D>,
    angles: Angles,
    mut f: impl FnMut(&OVector<T, D>) -> Result<OVector<T, M>>,
) -> Result<Landed<T, M, D>>
where
    DefaultAllocator: Room<D, M> + Room<D, D>,
{
    let middle = f(mean)?;
    equations::finite(middle.as_slice())?;
    let empty = OMatrix::<T, M, D>::zeros_generic(middle.shape_generic().0, mean.shape_generic().0);
    let (mut ahead, mut behind) = (empty.clone(), empty);
    for i in 0..mean.len() {
        for (sign, side) in [(T::one(), &mut ahead), (-T::one(), &mut behind)] {
            let mut off = f(&(mean + steps.column(i) * sign))? - &middle;
            angles.wrap(off.as_mut_slice());
            side.set_column(i, &off);
        }
    }
    Ok(Landed { middle, ahead, behind })
}

/// The slope that fits the points best, and what is left of their spread once it is taken away.
/// With these two in place of H and R, the update is the Kalman filter's own.
pub(crate) fn fit<T: Float, M: Dim, D: Dim>(
    landed: &Landed<T, M, D>,
    steps: &OMatrix<T, D, D>,
    covariance: &OMatrix<T, D, D>,
    spread: &OMatrix<T, M, M>,
) -> Result<(OMatrix<T, M, D>, OMatrix<T, M, M>)>
where
    DefaultAllocator: Room<D, M> + Room<D, D>,
{
    let rise = (&landed.ahead - &landed.behind) * T::lit(0.5);
    let slope = steps.tr_solve_lower_triangular(&rise.transpose()).ok_or(Error::NotPositiveDefinite)?;
    let slope = slope.transpose();
    let bend = spread - &slope * covariance * slope.transpose();
    Ok((slope, symmetric(bend)))
}

impl<const N: usize, T: Float> Filter<N, T> for Ukf<T> {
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
        let steps = self.steps(&belief.covariance)?;
        let landed = send(&belief.mean, &steps, model.angles(), |x| Ok(model.predict(x, control, dt)))?;
        let (mut mean, covariance) = self.gather(&landed);
        model.angles().wrap(mean.as_mut_slice());
        let noise = model.process_noise(&belief.mean, control, dt);
        *belief = Gaussian { mean, covariance: covariance + noise };
        Ok(())
    }

    fn expect<const M: usize, S: MeasurementModel<N, M, T>>(
        &self,
        belief: &Gaussian<N, T>,
        sensor: &S,
    ) -> Result<Gaussian<M, T>> {
        let steps = self.steps(&belief.covariance)?;
        let (mean, covariance) = self.gather(&send(&belief.mean, &steps, sensor.angles(), |x| Ok(sensor.predict(x)))?);
        Ok(Gaussian { mean, covariance: covariance + sensor.noise() })
    }

    fn update<const M: usize, S: MeasurementModel<N, M, T>>(
        &self,
        belief: &mut Gaussian<N, T>,
        sensor: &S,
        reading: &Vector<T, M>,
    ) -> Result<Innovation<M, T>> {
        let steps = self.steps(&belief.covariance)?;
        let landed = send(&belief.mean, &steps, sensor.angles(), |x| Ok(sensor.predict(x)))?;
        let (expected, spread) = self.gather(&landed);
        let mut difference = reading - expected;
        sensor.angles().wrap(difference.as_mut_slice());
        let (h, bend) = fit(&landed, &steps, &belief.covariance, &spread)?;
        let noise = sensor.noise() + bend;
        let correction = equations::correct(&belief.covariance, &h, &noise, &difference)?;
        *belief = Gaussian { mean: belief.mean + correction.change, covariance: correction.covariance };
        Ok(Innovation::from_parts(difference, correction.compared))
    }
}
