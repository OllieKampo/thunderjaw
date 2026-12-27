//! A Gaussian over several numbers, and a draw from it.

use super::Rng;
use crate::error::finite;
use crate::{Error, Float, Matrix, Result, Vector};

/// A belief about `N` numbers: what they most likely are, and how sure that
/// is.
///
/// The filters keep their state in it, and the sensors draw their noise from
/// it. The covariance is symmetric. On its diagonal are the variances, each
/// the square of a deviation, and off it is how much two of the numbers go
/// up and down together. A direction may have no variance at all, as
/// sideways has for wheels that cannot slide.
///
/// ```
/// use thunderjaw_core::{Gaussian, Matrix, Rng, Vector, Vector2};
///
/// // A position fix: 0.5 m east and west, 0.2 m north and south.
/// let fix = Gaussian {
///     mean: Vector2::new(10.0, 20.0),
///     covariance: Matrix::from_diagonal(&Vector2::new(0.5_f64, 0.2).map(|d| d * d)),
/// };
/// let mut rng = Rng::new(1);
/// let seen = fix.sample(&mut rng)?;
/// assert!((seen - fix.mean).norm() < 3.0);
/// # Ok::<(), thunderjaw_core::Error>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(bound = "", try_from = "stored::Gaussian<N, T>")
)]
pub struct Gaussian<const N: usize, T: Float = f64> {
    /// The most likely value of each number.
    pub mean: Vector<T, N>,
    /// The variances, and how the numbers vary together. A file holds it as
    /// one list, column after column.
    pub covariance: Matrix<T, N, N>,
}

impl<const N: usize, T: Float> Gaussian<N, T> {
    /// One draw. A number without variance always comes out as its mean.
    ///
    /// Refuses numbers that are not finite, and a matrix that is no covariance
    /// by more than the rounding of an `f32`. It then draws nothing from the
    /// generator. A run in `f32` sees nearly the same samples as one in
    /// `f64`.
    pub fn sample(&self, rng: &mut Rng) -> Result<Vector<T, N>> {
        let root = self.root()?;
        let unit = Vector::<T, N>::from_fn(|_, _| rng.gaussian(T::zero(), T::one()));
        Ok(self.mean + root * unit)
    }

    /// The same belief in the other number type. A covariance stays one.
    pub fn cast<U: Float>(&self) -> Gaussian<N, U> {
        Gaussian {
            mean: self.mean.map(|value| U::lit(value.to_f64())),
            covariance: self.covariance.map(|value| U::lit(value.to_f64())),
        }
    }

    /// Whether every number is finite. It does not say whether the
    /// covariance is one.
    pub fn is_finite(&self) -> bool {
        let mut numbers = self.mean.iter().chain(self.covariance.iter());
        numbers.all(|value| value.is_finite())
    }

    /// A matrix that gives the covariance when it is multiplied by its own
    /// transpose, or why there is none.
    fn root(&self) -> Result<Matrix<T, N, N>> {
        finite("mean", self.mean.as_slice())?;
        finite("covariance", self.covariance.as_slice())?;
        root(&self.covariance)
    }
}

/// The root of a covariance, to within the rounding of its own type if it
/// has one, and otherwise to within that of `f32`.
///
/// A belief that was in `f32` has the rounding of one for good. In `f64` it
/// is far more than rounding, and would make a direction without variance
/// look as if it had a negative one.
fn root<const N: usize, T: Float>(covariance: &Matrix<T, N, N>) -> Result<Matrix<T, N, N>> {
    root_within(covariance, T::default_epsilon())
        .or_else(|_| root_within(covariance, T::lit(f64::from(f32::EPSILON))))
}

/// The root of a covariance whose numbers are rounded to one part in
/// `1 / epsilon`, by Cholesky's method.
///
/// Each step takes one of the numbers and explains with it what it can of
/// the others. A direction without variance is left over when only rounding
/// remains, and gets a column of zeros.
///
/// Rounding does no harm unless a step takes a number with little of its
/// variance left where others have much, which is why the step looks at the
/// largest share left. It takes the first number that comes near it, and not
/// the one that has it. Two numbers can be equal but for the last bit, and
/// if that bit chose between them, it would change all the noise. How near
/// is 1/π of it, for a share is hardly ever that: half or a third of another
/// is as common as one that is equal.
fn root_within<const N: usize, T: Float>(
    covariance: &Matrix<T, N, N>,
    epsilon: T,
) -> Result<Matrix<T, N, N>> {
    let zero = T::zero();
    let rounding = epsilon * T::lit(8.0 * N as f64);
    let deviation = covariance.map_diagonal(|variance| variance.larger(zero).sqrt());
    // Refuses what is more than rounding, beside the two deviations that a
    // place belongs to. A number without variance has nothing to round.
    let only_rounding = |off: &Matrix<T, N, N>| {
        let allowed = deviation * deviation.transpose() * (T::lit(4.0) * rounding);
        let mut places = (0..N).flat_map(|row| (0..N).map(move |column| (row, column)));
        match places.find(|&at| off[at].abs() > allowed[at]) {
            None => Ok(()),
            Some((row, column)) => Err(Error::NotACovariance {
                row: row + 1,
                column: column + 1,
                value: covariance[(row, column)].to_f64(),
            }),
        }
    };
    only_rounding(&(covariance - covariance.transpose()))?;

    let mut root = Matrix::<T, N, N>::zeros();
    // What the columns so far leave unexplained.
    let mut left = *covariance;
    for step in 0..N {
        let share = |i: usize| match covariance[(i, i)] {
            whole if whole > zero => left[(i, i)] / whole,
            _ => zero,
        };
        let most = (0..N).map(share).fold(zero, T::larger);
        let next = (0..N).find(|&i| share(i) > rounding && share(i) >= T::frac_1_pi() * most);
        let Some(next) = next else { break };
        let column = left.column(next) / left[(next, next)].sqrt();
        left -= column * column.transpose();
        root.set_column(step, &column);
    }
    only_rounding(&left)?;
    Ok(root)
}

/// A Gaussian as it is read, before anything can use it.
#[cfg(feature = "serde")]
mod stored {
    use crate::{Error, Float, Matrix, Result, Vector};

    #[derive(serde::Deserialize)]
    #[serde(bound = "")]
    pub struct Gaussian<const N: usize, T: Float> {
        mean: Vector<T, N>,
        covariance: Matrix<T, N, N>,
    }

    impl<const N: usize, T: Float> TryFrom<Gaussian<N, T>> for super::Gaussian<N, T> {
        type Error = Error;

        fn try_from(stored: Gaussian<N, T>) -> Result<Self> {
            let read = Self {
                mean: stored.mean,
                covariance: stored.covariance,
            };
            read.root().map(|_| read)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Rotation, Vector2, Vector3};
    use nalgebra::{Matrix2, Matrix3, Unit};

    /// The most that a root's square is off the covariance, in roundings of
    /// the type, each number beside the two deviations it belongs to.
    fn off<const N: usize, T: Float>(covariance: &Matrix<T, N, N>) -> f64 {
        let root = root(covariance).expect("it is a covariance");
        let left = root * root.transpose() - covariance;
        let mut most = 0.0;
        for row in 0..N {
            for column in 0..N {
                let deviation = |i| covariance[(i, i)].to_f64().sqrt();
                let share = left[(row, column)].to_f64() / (deviation(row) * deviation(column));
                most = share.abs().larger(most);
            }
        }
        2.0 * most / T::default_epsilon().to_f64()
    }

    #[test]
    fn the_root_of_every_covariance_gives_it_back() {
        fn check<const N: usize, T: Float>() {
            let mut rng = Rng::new(1);
            for i in 0..2000 {
                // From one direction with variance to all of them, and with
                // units up to a million times apart.
                let (ways, scale) = (1 + i % N, [1e-3, 1.0, 1e3]);
                let part = Matrix::<T, N, N>::from_fn(|row, column| match column < ways {
                    true => rng.gaussian(T::zero(), T::lit(scale[(row + i) % 3])),
                    false => T::zero(),
                });
                let most = off(&(part * part.transpose()));
                assert!(most <= 20.0 * N as f64, "{most} roundings off for {part}");
            }
        }
        check::<1, f32>();
        check::<3, f32>();
        check::<6, f32>();
        check::<15, f32>();
        check::<1, f64>();
        check::<3, f64>();
        check::<6, f64>();
        check::<15, f64>();
    }

    #[test]
    fn a_direction_may_have_no_variance() {
        fn check<T: Float>() {
            let l = T::lit;
            // Two numbers that always move together, one twice as far.
            let together = Matrix2::new(l(1.0), l(2.0), l(2.0), l(4.0));
            let found = root(&together).unwrap();
            assert_eq!(found, Matrix2::new(l(1.0), l(0.0), l(2.0), l(0.0)));
            // Wheels that cannot slide sideways, and a robot that is certain.
            let wheels = Matrix3::from_diagonal(&Vector3::new(l(0.04), l(0.0), l(0.01)));
            assert_eq!(off_or_zero(&wheels), l(0.0));
            assert_eq!(root(&Matrix3::<T>::zeros()), Ok(Matrix3::zeros()));
            // So little that the product of two variances is zero in f32.
            let little = Matrix2::from_diagonal_element(l(1e-30));
            assert!(root(&little).unwrap()[(0, 0)] > l(0.9e-15));
        }
        /// The variance that a number without any gets.
        fn off_or_zero<T: Float>(covariance: &Matrix3<T>) -> T {
            let root = root(covariance).unwrap();
            (root * root.transpose())[(1, 1)]
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn what_is_no_covariance_is_refused_and_draws_nothing() {
        fn check<T: Float>() {
            let l = T::lit;
            // The four numbers, and where the first that shows it is.
            for (numbers, at) in [
                // A variance below zero, by itself and beside a good one.
                ([-1.0, 0.0, 0.0, 1.0], (1, 1)),
                ([1.0, 0.0, 0.0, -1e-9], (2, 2)),
                // They go together more than each goes at all.
                ([1.0, 1.01, 1.01, 1.0], (2, 2)),
                ([1.0, 0.1, 0.1, 0.0], (2, 2)),
                ([0.0, 0.1, 0.1, 1.0], (1, 1)),
                // Not symmetric.
                ([1.0, 0.5, 0.4, 1.0], (1, 2)),
                ([1.0, 0.0, 0.001, 1.0], (1, 2)),
            ] {
                let [a, b, c, d] = numbers.map(l);
                let (mean, covariance) = (Vector2::zeros(), Matrix2::new(a, b, c, d));
                let mut rng = Rng::new(1);
                let refused = Gaussian { mean, covariance }.sample(&mut rng);
                let Err(Error::NotACovariance { row, column, value }) = refused else {
                    panic!("{covariance} gave {refused:?}");
                };
                assert_eq!((row, column), at, "of {covariance}");
                assert_eq!(value, covariance[(row - 1, column - 1)].to_f64());
                assert_eq!(rng.uniform::<T>(), Rng::new(1).uniform());
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn what_is_not_finite_is_refused() {
        fn check<T: Float>() {
            let mut good = Gaussian {
                mean: Vector2::<T>::zeros(),
                covariance: Matrix2::identity(),
            };
            assert!(good.is_finite() && good.sample(&mut Rng::new(1)).is_ok());
            good.mean.y = T::INFINITY;
            let part = |belief: Gaussian<2, T>| match belief.sample(&mut Rng::new(1)) {
                Err(Error::NotFinite { part, place, .. }) => (part, place),
                other => panic!("{other:?}"),
            };
            assert!(!good.is_finite());
            assert_eq!(part(good), ("mean", 2));
            good.mean.y = T::one();
            good.covariance[(1, 1)] = T::zero() / T::zero();
            assert!(!good.is_finite());
            assert_eq!(part(good), ("covariance", 4));
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_run_in_f32_draws_the_same_noise() {
        let check = |covariance: Matrix3<f64>, seed| {
            let mean = Vector3::new(1.0, 2.0, 3.0);
            let double = Gaussian { mean, covariance };
            let a = double.sample(&mut Rng::new(seed)).unwrap();
            let single = double.cast::<f32>();
            let b = single.sample(&mut Rng::new(seed)).unwrap();
            let off = (a - b.map(f64::from)).norm();
            assert!(off < 1e-5, "{a} and {b} of {covariance}");
        };
        // Flat round discs that face as much along y as along z. The two are
        // equal but for rounding, which differs between the types, and which
        // must not choose the one that a step takes.
        let axis = Unit::new_normalize(Vector3::new(0.0, -1.0, 1.0));
        for seed in 0..1000 {
            let turn = Rotation::from_axis_angle(&axis, 0.001 * seed as f64);
            let turn = turn.to_rotation_matrix();
            let disc = Matrix3::from_diagonal(&Vector3::new(0.01, 0.04, 0.04));
            check(turn * disc * turn.inverse(), seed);
        }
        // A number, the same one with noise of its own, and one apart. What
        // the second has left is a simple share of what the third has.
        for seed in 1..=1000 {
            let variance = 1e-6 * (seed * seed) as f64;
            for own in [1.0 / 3.0, 0.5, 1.0, 2.0] {
                let mut covariance = Matrix3::from_diagonal_element(variance);
                covariance[(0, 1)] = variance;
                covariance[(1, 0)] = variance;
                covariance[(1, 1)] = variance * (1.0 + own);
                check(covariance, seed);
            }
        }
    }

    #[test]
    fn a_covariance_stays_one_in_the_other_type() {
        let mut rng = Rng::new(3);
        for i in 0..1000 {
            let ways = 1 + i % 6;
            let part = Matrix::<f32, 6, 6>::from_fn(|_, column| match column < ways {
                true => rng.gaussian(0.0, 1.0),
                false => 0.0,
            });
            let single = Gaussian {
                mean: Vector::zeros(),
                covariance: part * part.transpose(),
            };
            let double: Gaussian<6> = single.cast();
            assert_eq!(double.cast::<f32>(), single);
            let a = single.sample(&mut Rng::new(i as u64)).unwrap();
            let b = double.sample(&mut Rng::new(i as u64)).unwrap();
            // Near enough for a matrix that is all but singular in `f32`.
            assert!((a.map(f64::from) - b).norm() < 0.05, "{a} and {b}");
        }
    }

    #[test]
    fn an_f64_keeps_a_variance_that_is_rounding_in_f32() {
        let little = 1e-9_f64;
        let covariance = Matrix2::new(1.0, 1.0, 1.0, 1.0 + little);
        let found: f64 = root(&covariance).unwrap()[(1, 1)];
        assert!((found - little.sqrt()).abs() < 1e-10, "{found}");
        // To an f32 the two always move together.
        let found = root(&covariance.map(|value| value as f32)).unwrap();
        assert_eq!(found, Matrix2::new(1.0, 0.0, 1.0, 0.0));
    }
}
