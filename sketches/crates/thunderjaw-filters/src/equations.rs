//! The sums every filter shares, written once for both sizes: `Const<N>`, known when compiling,
//! and `Dyn`, known when running. Private, so nalgebra's bounds never reach a public signature.
use crate::{Angles, Error, Result};
use nalgebra::{DefaultAllocator, Dim, OMatrix, OVector, allocator::Allocator};
use thunderjaw_core::Float;

/// Room for every matrix made from a state of size D and a reading of size M.
pub trait Room<D: Dim, M: Dim>:
    Allocator<D> + Allocator<M> + Allocator<D, D> + Allocator<M, M> + Allocator<D, M> + Allocator<M, D>
{
}
impl<D: Dim, M: Dim, A> Room<D, M> for A where
    A: Allocator<D> + Allocator<M> + Allocator<D, D> + Allocator<M, M> + Allocator<D, M> + Allocator<M, D>
{
}

/// P ← FPFᵀ + Q
pub fn propagate<T: Float, D: Dim>(
    covariance: &OMatrix<T, D, D>,
    f: &OMatrix<T, D, D>,
    noise: OMatrix<T, D, D>,
) -> OMatrix<T, D, D>
where
    DefaultAllocator: Room<D, D>,
{
    symmetric(f * covariance * f.transpose() + noise)
}

pub struct Correction<T: Float, D: Dim, M: Dim>
where
    DefaultAllocator: Room<D, M>,
{
    pub change: OVector<T, D>,
    pub covariance: OMatrix<T, D, D>,
    pub compared: Compared<T, M>,
}

/// S, dᵀS⁻¹d and the log of how likely the difference d was.
pub struct Compared<T: Float, M: Dim>
where
    DefaultAllocator: Allocator<M, M>,
{
    pub spread: OMatrix<T, M, M>,
    pub distance_squared: T,
    pub log_likelihood: T,
}

/// The update of the Kalman filter, in Joseph's form, which stays symmetric and positive when
/// the numbers are rounded.
pub fn correct<T: Float, D: Dim, M: Dim>(
    covariance: &OMatrix<T, D, D>,
    h: &OMatrix<T, M, D>,
    noise: &OMatrix<T, M, M>,
    difference: &OVector<T, M>,
) -> Result<Correction<T, D, M>>
where
    DefaultAllocator: Room<D, M>,
{
    let shared = h * covariance; // HP
    let spread = symmetric(&shared * h.transpose() + noise);
    let root = spread.clone().cholesky().ok_or(Error::NotPositiveDefinite)?;
    let gain = root.solve(&shared).transpose(); // K = PHᵀS⁻¹, with no inverse taken
    let (rows, _) = covariance.shape_generic();
    let keep = OMatrix::<T, D, D>::identity_generic(rows, rows) - &gain * h;
    let covariance = &keep * covariance * keep.transpose() + &gain * noise * gain.transpose();
    let change = &gain * difference;
    let compared = compare(spread, difference)?;
    Ok(Correction { change, covariance: symmetric(covariance), compared })
}

pub fn compare<T: Float, M: Dim>(spread: OMatrix<T, M, M>, difference: &OVector<T, M>) -> Result<Compared<T, M>>
where
    DefaultAllocator: Allocator<M> + Allocator<M, M>,
{
    finite(difference.as_slice())?;
    let root = spread.clone().cholesky().ok_or(Error::NotPositiveDefinite)?;
    let distance_squared = difference.dot(&root.solve(difference));
    let count = T::lit(difference.len() as f64);
    let log_likelihood = -(distance_squared + root.ln_determinant() + count * T::two_pi().ln()) * T::lit(0.5);
    Ok(Compared { spread, distance_squared, log_likelihood })
}

/// How likely an error is under a fixed noise, with the slow part done once for many errors.
#[cfg(feature = "alloc")]
pub struct Fit<T: Float, M: Dim>
where
    DefaultAllocator: Allocator<M, M>,
{
    root: nalgebra::Cholesky<T, M>,
    top: T,
}

#[cfg(feature = "alloc")]
impl<T: Float, M: Dim> Fit<T, M>
where
    DefaultAllocator: Allocator<M> + Allocator<M, M>,
{
    pub fn new(noise: OMatrix<T, M, M>) -> Result<Self> {
        let count = T::lit(noise.nrows() as f64);
        let root = noise.cholesky().ok_or(Error::NotPositiveDefinite)?;
        let top = -(root.ln_determinant() + count * T::two_pi().ln()) * T::lit(0.5);
        Ok(Self { root, top })
    }

    pub fn log_likelihood(&self, off: &OVector<T, M>) -> T { self.top - off.dot(&self.root.solve(off)) * T::lit(0.5) }
}

/// Mean and covariance of a weighted crowd. The mean of angles is the direction of their sum.
#[cfg(feature = "alloc")]
pub fn spread<T: Float, D: Dim>(crowd: &[OVector<T, D>], weights: &[T], angles: Angles) -> (OVector<T, D>, OMatrix<T, D, D>)
where
    DefaultAllocator: Allocator<D> + Allocator<D, D>,
{
    let (size, _) = crowd[0].shape_generic();
    let mut mean = OVector::<T, D>::zeros_generic(size, nalgebra::Const::<1>);
    for (one, weight) in crowd.iter().zip(weights) {
        mean.axpy(*weight, one, T::one());
    }
    for i in angles.places().take_while(|i| *i < size.value()) {
        let add = |(y, x): (T, T), (one, weight): (&OVector<T, D>, &T)| (y + one[i].sin() * *weight, x + one[i].cos() * *weight);
        let (y, x) = crowd.iter().zip(weights).fold((T::zero(), T::zero()), add);
        mean[i] = y.atan2(x);
    }
    let mut covariance = OMatrix::<T, D, D>::zeros_generic(size, size);
    for (one, weight) in crowd.iter().zip(weights) {
        let mut off = one - &mean;
        angles.wrap(off.as_mut_slice());
        covariance.ger(*weight, &off, &off, T::one());
    }
    (mean, symmetric(covariance))
}

/// The slope of `f` in every direction, from one small step each way.
pub fn slope<T: Float, D: Dim, M: Dim>(
    at: &OVector<T, D>,
    angles: Angles,
    mut f: impl FnMut(&OVector<T, D>) -> Result<OVector<T, M>>,
) -> Result<OMatrix<T, M, D>>
where
    DefaultAllocator: Room<D, M>,
{
    let (columns, _) = at.shape_generic();
    let (rows, _) = f(at)?.shape_generic();
    let mut slope = OMatrix::<T, M, D>::zeros_generic(rows, columns);
    for i in 0..columns.value() {
        // Smaller steps drown in rounding, and larger ones feel the bend.
        let step = T::default_epsilon().cbrt() * at[i].abs().max(T::one());
        let (mut low, mut high) = (at.clone(), at.clone());
        low[i] -= step;
        high[i] += step;
        let mut rise = f(&high)? - f(&low)?;
        angles.wrap(rise.as_mut_slice());
        slope.set_column(i, &(rise / (high[i] - low[i])));
    }
    Ok(slope)
}

pub fn symmetric<T: Float, D: Dim>(mut matrix: OMatrix<T, D, D>) -> OMatrix<T, D, D>
where
    DefaultAllocator: Allocator<D, D>,
{
    for row in 0..matrix.nrows() {
        for column in 0..row {
            let middle = (matrix[(row, column)] + matrix[(column, row)]) * T::lit(0.5);
            matrix[(row, column)] = middle;
            matrix[(column, row)] = middle;
        }
    }
    matrix
}

pub fn finite<T: Float>(numbers: &[T]) -> Result<()> {
    if numbers.iter().all(|number| number.is_finite()) { Ok(()) } else { Err(Error::NotFinite) }
}
