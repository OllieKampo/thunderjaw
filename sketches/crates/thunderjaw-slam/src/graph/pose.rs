use core::ops::Mul;
use nalgebra::Matrix3;
use thunderjaw_core::{Float, Matrix, Transform2, Transform3, Twist2, Twist3, Vector, Vector3};

/// What a pose graph may hold: poses in the plane, whose small motions have 3 numbers, or poses in
/// space, whose small motions have 6. The solver is the same for both.
pub trait Pose<const N: usize, T: Float>: Copy + Mul<Output = Self> + Send + Sync {
    fn inverse(&self) -> Self;
    fn exp(motion: &Vector<T, N>) -> Self;
    fn log(&self) -> Vector<T, N>;
    fn adjoint(&self) -> Matrix<T, N, N>;
    /// The matrix of a small motion's Lie bracket: `exp(ad(a))` is the adjoint of `exp(a)`.
    fn ad(motion: &Vector<T, N>) -> Matrix<T, N, N>;
}

impl<T: Float> Pose<3, T> for Transform2<T> {
    fn inverse(&self) -> Self { self.inverse() }
    fn exp(motion: &Vector<T, 3>) -> Self { Self::exp(&Twist2::from_vector(motion)) }
    fn log(&self) -> Vector<T, 3> { self.log().to_vector() }
    fn adjoint(&self) -> Matrix<T, 3, 3> { self.adjoint() }
    fn ad(motion: &Vector<T, 3>) -> Matrix<T, 3, 3> {
        let (o, w) = (T::zero(), motion.z);
        Matrix3::new(o, -w, motion.y, w, o, -motion.x, o, o, o)
    }
}

impl<T: Float> Pose<6, T> for Transform3<T> {
    fn inverse(&self) -> Self { self.inverse() }
    fn exp(motion: &Vector<T, 6>) -> Self { Self::exp(&Twist3::from_vector(motion)) }
    fn log(&self) -> Vector<T, 6> { self.log().to_vector() }
    fn adjoint(&self) -> Matrix<T, 6, 6> { self.adjoint() }
    fn ad(motion: &Vector<T, 6>) -> Matrix<T, 6, 6> {
        let part = |first: usize| Vector3::from(motion.fixed_rows::<3>(first)).cross_matrix();
        let mut ad = Matrix::<T, 6, 6>::zeros();
        ad.fixed_view_mut::<3, 3>(0, 0).copy_from(&part(3));
        ad.fixed_view_mut::<3, 3>(3, 3).copy_from(&part(3));
        ad.fixed_view_mut::<3, 3>(0, 3).copy_from(&part(0));
        ad
    }
}
