use nalgebra::DMatrix;
use thunderjaw_core::Float;

/// Splits a mass matrix into `Lᵀ L`, in its own place. `before` names the freedom that each one
/// hangs on. Nothing is worked out where the tree leaves a zero. Featherstone (2008), chapter 8.
pub(crate) fn split<T: Float>(m: &mut DMatrix<T>, before: &[Option<usize>]) -> bool {
    for k in (0..before.len()).rev() {
        if !(m[(k, k)] > T::zero()) { return false }
        m[(k, k)] = m[(k, k)].sqrt();
        let size = m[(k, k)];
        let mut at = before[k];
        while let Some(i) = at { m[(k, i)] /= size; at = before[i] }
        let mut at = before[k];
        while let Some(i) = at {
            let load = m[(k, i)];
            let mut other = Some(i);
            while let Some(j) = other { let less = load * m[(k, j)]; m[(i, j)] -= less; other = before[j] }
            at = before[i];
        }
    }
    true
}

/// Half of the way from a push to an acceleration: `L⁻ᵀ`. The product of two of these is what one
/// push does along the other.
pub(crate) fn half<T: Float>(m: &DMatrix<T>, before: &[Option<usize>], x: &mut [T]) {
    for i in (0..before.len()).rev() {
        if x[i] == T::zero() { continue }
        x[i] /= m[(i, i)];
        let (load, mut at) = (x[i], before[i]);
        while let Some(j) = at { x[j] -= m[(i, j)] * load; at = before[j] }
    }
}

/// The other half: `L⁻¹`.
pub(crate) fn rest<T: Float>(m: &DMatrix<T>, before: &[Option<usize>], x: &mut [T]) {
    for i in 0..before.len() {
        let mut at = before[i];
        while let Some(j) = at { x[i] = x[i] - m[(i, j)] * x[j]; at = before[j] }
        x[i] /= m[(i, i)];
    }
}
