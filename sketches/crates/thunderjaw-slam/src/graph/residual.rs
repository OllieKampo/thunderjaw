use super::{Edge, Pose};
use thunderjaw_core::{Float, Matrix, Vector};

/// How far an edge is from what it measured, and how that changes when either pose moves a little
/// in its own frame.
pub(crate) struct Residual<const N: usize, T: Float> {
    pub off: Vector<T, N>,
    pub by_from: Matrix<T, N, N>,
    pub by_to: Matrix<T, N, N>,
}

impl<const N: usize, T: Float> Residual<N, T> {
    pub fn off<P: Pose<N, T>>(edge: &Edge<P, N, T>, from: &P, to: &P) -> Vector<T, N> {
        (edge.measured.inverse() * (from.inverse() * *to)).log()
    }

    pub fn new<P: Pose<N, T>>(edge: &Edge<P, N, T>, from: &P, to: &P) -> Self {
        let off = Self::off(edge, from, to);
        let by_to = unbend::<P, N, T>(&off);
        Self { off, by_to, by_from: -by_to * (to.inverse() * *from).adjoint() }
    }
}

/// How the logarithm of a motion changes when a little more is added at its end. Written as
/// x/(1 - exp(-x)) with x the matrix `ad`, which for a turn by θ comes down to two numbers.
/// Barfoot (2017), chapter 7. For the plane it is the same, with less in it.
fn unbend<P: Pose<N, T>, const N: usize, T: Float>(motion: &Vector<T, N>) -> Matrix<T, N, N> {
    let l = T::lit;
    let turn = motion.rows(if N == 3 { 2 } else { 3 }, N - if N == 3 { 2 } else { 3 }).norm();
    let s = -turn * turn;
    let (a, b) = if turn < l(0.1) {
        // The exact form divides nothing by nothing here.
        (l(1.0 / 12.0) - s * s * l(1.0 / 30240.0), l(-1.0 / 720.0) + s * l(1.0 / 15120.0))
    } else {
        let half = turn * l(0.5);
        let (sin, cos) = half.sin_cos();
        let q = half * cos / sin;
        let p = (half / (sin * sin) - cos / sin) / (turn * l(4.0));
        let a = (q - T::one()) * l(2.0) / s - p;
        (a, (a - p) / (-s * l(2.0)))
    };
    let ad = P::ad(motion);
    let square = ad * ad;
    Matrix::identity() + ad * l(0.5) + square * a + square * square * b
}
