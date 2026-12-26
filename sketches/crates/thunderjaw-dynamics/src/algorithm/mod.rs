//! The three algorithms of articulated bodies. Featherstone (2008), chapters 5 to 7.
mod aba;
mod crba;
mod factor;
mod rnea;

pub(crate) use aba::{Articulated, Given};
pub(crate) use factor::{half, rest, split};

use nalgebra::DMatrix;
use thunderjaw_core::Float;

/// Makes a matrix one of zeros of this size, in the memory that it has. `resize_mut` always takes new memory.
pub(crate) fn clear<T: Float>(matrix: &mut DMatrix<T>, rows: usize, columns: usize) {
    let mut all: Vec<T> = core::mem::replace(matrix, DMatrix::zeros(0, 0)).data.into();
    all.clear();
    all.resize(rows * columns, T::zero());
    *matrix = DMatrix::from_vec(rows, columns, all);
}
