//! The one sum that both sizes of `Lqr` share. Private, so nalgebra's bounds never reach a public
//! signature.
use crate::{Error, Result};
use nalgebra::{DefaultAllocator, Dim, OMatrix, allocator::Allocator};
use thunderjaw_core::Float;

pub trait Room<D: Dim, M: Dim>: Allocator<D, D> + Allocator<M, M> + Allocator<D, M> + Allocator<M, D> + Allocator<D> + Allocator<M> {}
impl<D: Dim, M: Dim, A> Room<D, M> for A where
    A: Allocator<D, D> + Allocator<M, M> + Allocator<D, M> + Allocator<M, D> + Allocator<D> + Allocator<M> {}

/// The gain K of u = −Kx that costs the least for ever after, when x costs xᵀQx and u costs uᵀRu
/// at every step.
pub fn gain<T: Float, D: Dim, M: Dim>(
    a: &OMatrix<T, D, D>, b: &OMatrix<T, D, M>, q: &OMatrix<T, D, D>, r: &OMatrix<T, M, M>,
) -> Result<OMatrix<T, M, D>>
where DefaultAllocator: Room<D, M> {
    if !a.iter().chain(b.iter()).chain(q.iter()).chain(r.iter()).all(|v| v.is_finite()) { return Err(Error::NotFinite) }
    let (size, _) = a.shape_generic();
    let one = OMatrix::<T, D, D>::identity_generic(size, size);
    let even = |m: &OMatrix<T, D, D>| (m - m.transpose()).norm() <= m.norm() * T::lit(1e-4);
    if !even(q) || (r - r.transpose()).norm() > r.norm() * T::lit(1e-4) { return Err(Error::BadPrice) }
    let effort = r.clone().cholesky().ok_or(Error::BadPrice)?;

    // The doubling algorithm: each round looks twice as many steps ahead as the one before.
    // Chu, Fan, Lin and Wang (2004).
    let (mut f, mut g, mut p) = (a.clone(), b * effort.solve(&b.transpose()), q.clone());
    let mut settled = false;
    for _ in 0..50 {
        let shrink = (&one + &g * &p).try_inverse().ok_or(Error::CannotHold)?;
        let ahead = &shrink * &f;
        let more = f.transpose() * &p * &ahead;
        g += &f * &shrink * &g * f.transpose();
        f = &f * &ahead;
        settled = more.norm() <= p.norm() * T::default_epsilon();
        p += more;
        p = (&p + p.transpose()) * T::lit(0.5);
        if settled { break }
    }
    if !settled { return Err(Error::CannotHold) }
    let shared = b.transpose() * &p; // BᵀP
    let gain = (r + &shared * b).cholesky().ok_or(Error::CannotHold)?.solve(&(shared * a));

    // Prices that leave a fall for free would give a gain that lets it fall.
    let mut left = a - b * &gain;
    for _ in 0..40 {
        if left.norm() < T::lit(0.1) { return Ok(gain) }
        left = &left * &left;
    }
    Err(Error::CannotHold)
}
