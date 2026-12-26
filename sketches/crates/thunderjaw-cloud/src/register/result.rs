use crate::eigen::eigen;
use nalgebra::Matrix3;
use thunderjaw_core::{Float, Matrix, Transform3};

/// How one cloud lies on another. `Icp` makes it better step by step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Registration<T: Float = f64> {
    /// The pose of the moving cloud, as the fixed cloud sees it.
    pub fixed_to_moving: Transform3<T>,
    /// The share of the moving points that have a partner, from 0 to 1.
    pub overlap: T,
    /// m, how far the partners are apart, as a root mean square. With point-to-plane, how far the
    /// points are off the surfaces.
    pub error: T,
    /// How firmly the surfaces hold the pose, in the moving cloud's frame, linear part first. Divided
    /// by the variance of the points it is an information matrix, as an edge of a pose graph has.
    pub grip: Matrix<T, 6, 6>,
    /// How many directions nothing holds, such as along an empty corridor. The pose keeps what the
    /// first guess says about them, and in `grip` they are zero.
    pub loose: u32,
    pub steps: u32,
    /// Whether it has come to the last steps, which look for partners close by.
    pub close: bool,
    /// Whether the last step moved the cloud by less than the tolerance.
    pub settled: bool,
}

impl<T: Float> Registration<T> {
    pub fn new(guess: Transform3<T>) -> Self {
        let zero = T::zero();
        Self { fixed_to_moving: guess, overlap: zero, error: zero, grip: Matrix::zeros(), loose: 6, steps: 0, close: false, settled: false }
    }

    /// How uncertain the pose is if the points are off by this deviation, in m. Nothing if a
    /// direction is loose.
    pub fn covariance(&self, deviation: T) -> Option<Matrix<T, 6, 6>> {
        if self.loose > 0 { return None }
        Some(self.grip.cholesky()?.inverse() * (deviation * deviation))
    }
    /// The same for x, y and the turn alone, which are all that two flat scans tell.
    pub fn flat_covariance(&self, deviation: T) -> Option<Matrix3<T>> {
        let grip = Matrix3::from_fn(|row, column| self.grip[([0, 1, 5][row], [0, 1, 5][column])]);
        let (_, held) = eigen(grip);
        let most = held.into_iter().fold(T::zero(), T::max);
        if held.iter().any(|share| *share <= most * T::default_epsilon().sqrt()) { return None }
        Some(grip.cholesky()?.inverse() * (deviation * deviation))
    }
}
