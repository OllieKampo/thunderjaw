use thunderjaw_core::{Float, Gaussian, Matrix, Vector};
use thunderjaw_filters::{ConstantAcceleration, ConstantVelocity, CoordinatedTurn, MotionModel};

/// A motion model that a tracker can use, for a target in D dimensions. Its state begins with the
/// position and then the velocity.
pub trait TargetModel<const N: usize, const D: usize, T: Float = f64>: MotionModel<N, T, Control = ()> {
    /// What to believe about a target seen only once. Its place is known, and it may be going
    /// any way at up to about `speed`.
    fn first(&self, place: &Gaussian<D, T>, speed: T) -> Gaussian<N, T>;
}

/// The place as it was seen, and zero give or take a deviation for each number after it.
fn begin<const N: usize, const D: usize, T: Float>(place: &Gaussian<D, T>, unsure: impl Fn(usize) -> T) -> Gaussian<N, T> {
    let mean = Vector::from_fn(|i, _| if i < D { place.mean[i] } else { T::zero() });
    let covariance = Matrix::from_fn(|r, c| match (r < D, c < D) {
        (true, true) => place.covariance[(r, c)],
        (false, false) if r == c => unsure(r) * unsure(r),
        _ => T::zero(),
    });
    Gaussian { mean, covariance }
}

macro_rules! straight {
    ($($d:literal $velocity:literal $acceleration:literal),*) => {$(
        impl<T: Float> TargetModel<$velocity, $d, T> for ConstantVelocity<$d, T> {
            fn first(&self, place: &Gaussian<$d, T>, speed: T) -> Gaussian<$velocity, T> { begin(place, |_| speed) }
        }
        impl<T: Float> TargetModel<$acceleration, $d, T> for ConstantAcceleration<$d, T> {
            /// As if its acceleration had wandered for a second.
            fn first(&self, place: &Gaussian<$d, T>, speed: T) -> Gaussian<$acceleration, T> {
                begin(place, |i| if i < 2 * $d { speed } else { self.wander })
            }
        }
    )*};
}
straight!(2 4 6, 3 6 9);

impl<T: Float> TargetModel<5, 2, T> for CoordinatedTurn<T> {
    /// As if its turn rate had wandered for a second.
    fn first(&self, place: &Gaussian<2, T>, speed: T) -> Gaussian<5, T> {
        begin(place, |i| if i < 4 { speed } else { self.turn_wander })
    }
}
