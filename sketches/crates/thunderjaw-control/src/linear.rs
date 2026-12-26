use crate::riccati::Room;
use core::convert::Infallible;
use nalgebra::{DefaultAllocator, Dim, OMatrix, OVector};
use thunderjaw_core::{Angles, Duration, Float, Matrix, Vector};

/// How a system of N numbers moves on by one step under M pushes, close to one state:
/// x ← Ax + Bu.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Linear<const N: usize, const M: usize, T: Float = f64> {
    pub a: Matrix<T, N, N>,
    pub b: Matrix<T, N, M>,
}

impl<const N: usize, const M: usize, T: Float> Linear<N, M, T> {
    /// What any model does close to a state and a push, found by small steps each way. `next`
    /// gives the state one step later, just as the simulator or a filter's model works it out.
    pub fn around(
        next: impl Fn(&Vector<T, N>, &Vector<T, M>) -> Vector<T, N>,
        state: &Vector<T, N>, push: &Vector<T, M>, angles: Angles,
    ) -> Self {
        let Ok((a, b)) = around::<_, _, _, Infallible>(|x, u| Ok(next(x, u)), state, push, angles);
        Self { a, b }
    }

    /// From the A and B of a textbook, which give the rate of change. The push is held over
    /// each step.
    pub fn from_rates(a: &Matrix<T, N, N>, b: &Matrix<T, N, M>, dt: Duration) -> Self {
        let (a, b) = held(a, b, dt.as_secs());
        Self { a, b }
    }
}

/// The A and B of a `Linear` of either size.
type Pair<T, D, M> = (OMatrix<T, D, D>, OMatrix<T, D, M>);

/// `Linear::around` for both sizes.
pub fn around<T: Float, D: Dim, M: Dim, E>(
    mut next: impl FnMut(&OVector<T, D>, &OVector<T, M>) -> Result<OVector<T, D>, E>,
    state: &OVector<T, D>, push: &OVector<T, M>, angles: Angles,
) -> Result<Pair<T, D, M>, E>
where DefaultAllocator: Room<D, M> + Room<D, D> {
    Ok((slope(state, state, angles, |x| next(x, push))?, slope(push, state, angles, |u| next(state, u))?))
}

fn slope<T: Float, D: Dim, C: Dim, E>(
    at: &OVector<T, C>, like: &OVector<T, D>, angles: Angles, mut f: impl FnMut(&OVector<T, C>) -> Result<OVector<T, D>, E>,
) -> Result<OMatrix<T, D, C>, E>
where DefaultAllocator: Room<D, C> {
    let mut slope = OMatrix::<T, D, C>::zeros_generic(like.shape_generic().0, at.shape_generic().0);
    for i in 0..at.len() {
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

/// `Linear::from_rates` for both sizes.
pub fn held<T: Float, D: Dim, M: Dim>(a: &OMatrix<T, D, D>, b: &OMatrix<T, D, M>, dt: T) -> Pair<T, D, M>
where DefaultAllocator: Room<D, M> {
    // A short step has a short series, and doubling it a few times gives the long one.
    let (mut h, mut doublings) = (dt, 0);
    while a.norm() * h > T::lit(0.1) { (h, doublings) = (h * T::lit(0.5), doublings + 1) }
    let (size, _) = a.shape_generic();
    let one = OMatrix::<T, D, D>::identity_generic(size, size);
    // The mean of eᴬᵗ over the step: I + Ah/2! + (Ah)²/3! + …
    let mut mean = one.clone();
    for k in (2..=8).rev() { mean = &one + a * mean * (h / T::lit(f64::from(k))) }
    let mut full = &one + a * &mean * h;
    for _ in 0..doublings {
        mean = mean * (&one + &full) * T::lit(0.5);
        full = &full * &full;
    }
    (full, mean * b * dt)
}
