//! `Lqr`, and the two ways to a `Linear` model, for a system whose size is known only when the program runs, as in Python. Lands in 0.6.0.
use crate::{Error, Result, linear, riccati};
use nalgebra::{DMatrix, DVector};
use thunderjaw_core::{Angles, Duration, Float};

#[derive(Clone, Debug, PartialEq)]
pub struct Lqr<T: Float = f64> {
    pub gain: DMatrix<T>,
    pub angles: Angles,
}

impl<T: Float> Lqr<T> {
    pub fn new(a: &DMatrix<T>, b: &DMatrix<T>, off: &DMatrix<T>, effort: &DMatrix<T>, angles: Angles) -> Result<Self> {
        let (n, m) = b.shape();
        if a.shape() != (n, n) || off.shape() != (n, n) || effort.shape() != (m, m) { return Err(Error::WrongSize) }
        Ok(Self { gain: riccati::gain(a, b, off, effort)?, angles })
    }

    pub fn push(&self, state: &DVector<T>, target: &DVector<T>) -> Result<DVector<T>> {
        if state.len() != self.gain.ncols() || target.len() != self.gain.ncols() { return Err(Error::WrongSize) }
        let mut off = target - state;
        self.angles.wrap(off.as_mut_slice());
        Ok(&self.gain * off)
    }
}

/// As `Linear::around`: the A and B of a model close to one state. What `next` raises comes back
/// out. It must give as many numbers as it was given.
pub fn around<T: Float, E>(
    next: impl FnMut(&DVector<T>, &DVector<T>) -> Result<DVector<T>, E>,
    state: &DVector<T>, push: &DVector<T>, angles: Angles,
) -> Result<(DMatrix<T>, DMatrix<T>), E> {
    linear::around(next, state, push, angles)
}

/// As `Linear::from_rates`.
pub fn from_rates<T: Float>(a: &DMatrix<T>, b: &DMatrix<T>, dt: Duration) -> Result<(DMatrix<T>, DMatrix<T>)> {
    if a.shape() != (b.nrows(), b.nrows()) { return Err(Error::WrongSize) }
    if !a.iter().chain(b.iter()).all(|v| v.is_finite()) { return Err(Error::NotFinite) }
    Ok(linear::held(a, b, dt.as_secs()))
}
