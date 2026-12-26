use crate::{Linear, Result, riccati};
use thunderjaw_core::{Angles, Float, Matrix, Vector};

/// Holds N numbers at once with M pushes, by the feedback that costs the least when being off and
/// pushing both have a price. Anderson and Moore (1990).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lqr<const N: usize, const M: usize, T: Float = f64> {
    pub gain: Matrix<T, M, N>,
    pub angles: Angles,
}

impl<const N: usize, const M: usize, T: Float> Lqr<N, M, T> {
    /// `off` prices the state and `effort` the push, as in `price`.
    pub fn new(model: &Linear<N, M, T>, off: &Matrix<T, N, N>, effort: &Matrix<T, M, M>) -> Result<Self> {
        Ok(Self { gain: riccati::gain(&model.a, &model.b, off, effort)?, angles: Angles::NONE })
    }

    pub fn with_angles(self, angles: Angles) -> Self { Self { angles, ..self } }

    /// The push that brings the state to the target, on top of whatever keeps it there.
    pub fn push(&self, state: &Vector<T, N>, target: &Vector<T, N>) -> Vector<T, M> {
        let mut off = target - state;
        self.angles.wrap(off.as_mut_slice());
        self.gain * off
    }
}

/// Prices that call it equally bad when each number is off by its own `much`. Bryson and Ho
/// (1975).
pub fn price<const N: usize, T: Float>(much: [T; N]) -> Matrix<T, N, N> {
    Matrix::from_diagonal(&Vector::from(much).map(|much| T::one() / (much * much)))
}
