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
    /// One draw. A number without variance comes out as its mean, to within
    /// rounding.
    ///
    /// Refuses numbers that are not finite, and a matrix that is no covariance
    /// by more than the rounding of an `f32` beside its largest variance. It
    /// then draws nothing from the generator. A run in `f32` sees nearly the
    /// same samples as one in `f64`.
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

/// Refuses a matrix that is no covariance.
pub(crate) fn is_covariance<const N: usize, T: Float>(
    part: &'static str,
    matrix: &Matrix<T, N, N>,
) -> Result<()> {
    finite(part, matrix.as_slice())?;
    root(matrix).map(|_| ())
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
/// Each step takes one of the numbers, and its column of the root explains
/// what it can of the others. A direction without variance is what is left
/// over when only rounding remains.
///
/// Which number a step takes is chosen for two ends:
///
/// - A column is divided by the deviation that its number has left, so a
///   number with little left blows up the rounding of the others. The step
///   takes one that has nearly the most.
/// - The same belief in `f32` and in `f64` gives the same noise. So it takes
///   the first such number, and not the one that has the most. Two can be
///   equal but for the last bit, and that bit must not choose. How near is
///   1/π of the most, for a number hardly ever has that, where half or a
///   third of another's is as common as an equal variance.
///
/// A number whose column would explain more of another than there is has only
/// rounding left, or shows that this is no covariance. It explains nothing.
fn root_within<const N: usize, T: Float>(
    covariance: &Matrix<T, N, N>,
    epsilon: T,
) -> Result<Matrix<T, N, N>> {
    let zero = T::zero();
    let rounding = epsilon * T::lit(8.0 * N as f64);
    let largest = covariance.diagonal().fold(zero, T::larger);
    // The most that may be left over anywhere.
    let limit = T::lit(4.0) * rounding * largest;
    let places = || (0..N).flat_map(|row| (0..N).map(move |column| (row, column)));
    let refused = |(row, column)| Error::NotACovariance {
        row: row + 1,
        column: column + 1,
        value: covariance[(row, column)].to_f64(),
    };
    let lopsided = covariance - covariance.transpose();
    if let Some(at) = places().find(|&at| lopsided[at].abs() > limit) {
        return Err(refused(at));
    }

    let mut root = Matrix::<T, N, N>::zeros();
    // What the columns so far leave unexplained, and of which numbers.
    let mut left = *covariance;
    let mut waits = [true; N];
    for _ in 0..N {
        // The variance that a number has left, or zero if that is rounding.
        let has = |i: usize| match waits[i] && left[(i, i)] > rounding * covariance[(i, i)] {
            true => left[(i, i)],
            false => zero,
        };
        let most = (0..N).map(has).fold(zero, T::larger);
        let enough = T::frac_1_pi() * most;
        let Some(next) = (0..N).find(|&i| has(i) > zero && has(i) >= enough) else {
            break;
        };
        // Those taken before have nothing left to explain.
        let deviation = left[(next, next)].sqrt();
        let column = Vector::<T, N>::from_fn(|i, _| match waits[i] {
            true => left[(i, next)] / deviation,
            false => zero,
        });
        waits[next] = false;
        if (0..N).all(|i| column[i] * column[i] <= left[(i, i)] + limit) {
            left -= column * column.transpose();
            root.set_column(next, &column);
        }
    }

    let over = |at: &(usize, usize)| left[*at].abs() > limit;
    let Some(first) = places().find(over) else {
        return Ok(root);
    };
    // The first place that shows it: a variance below zero, or else two
    // numbers that go together more than each goes at all, by more than
    // rounding. Where it takes three numbers to see it, what is left over
    // shows it.
    let shows = |of: &Matrix<T, N, N>, (row, column): (usize, usize)| {
        let (one, other) = (of[(row, row)], of[(column, column)]);
        let less = one.smaller(other);
        let explains = of[(row, column)] / less.larger(zero).sqrt();
        explains * explains > one.larger(other) + limit
    };
    let variances_first = || (0..N).map(|i| (i, i)).chain(places());
    let at = [covariance, &left]
        .into_iter()
        .find_map(|of| variances_first().find(|&at| of[at].abs() > limit && shows(of, at)));
    Err(refused(at.unwrap_or(first)))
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
    use crate::{Rotation, Transform2, Transform3, Vector2, Vector3};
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
            // Units alike, and up to a million times apart.
            for scale in [[1.0; 3], [1e-3, 1.0, 1e3]] {
                with_units::<N, T>(scale);
            }
        }
        fn with_units<const N: usize, T: Float>(scale: [f64; 3]) {
            let mut rng = Rng::new(1);
            for i in 0..2000 {
                // From one direction with variance to all of them.
                let ways = 1 + i % N;
                let part = Matrix::<T, N, N>::from_fn(|row, column| match column < ways {
                    true => rng.gaussian(T::zero(), T::lit(scale[(row + i) % 3])),
                    false => T::zero(),
                });
                let covariance = part * part.transpose();
                let variances = covariance.diagonal().map(|value| value.to_f64());
                // The check lets this much pass. Numbers with next to nothing
                // beside the largest can lose a hundredth of their variance
                // in an `f32`.
                let largest = variances.fold(0.0, f64::larger);
                let limit = match variances.iter().all(|&value| value > 1e-4 * largest) {
                    true => 64.0 * N as f64,
                    false => 2e5,
                };
                let most = off(&covariance);
                assert!(most <= limit, "{most} roundings off for {part}");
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
            assert_eq!(found, Matrix2::new(l(0.0), l(1.0), l(0.0), l(2.0)));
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
                ([1.0, 0.0, 0.0, -1e-5], (2, 2)),
                ([1.0, 0.5, 0.5, -1.0], (2, 2)),
                // They go together more than each goes at all.
                ([3.0, 4.0, 4.0, 3.0], (1, 2)),
                ([1.0, 1.01, 1.01, 1.0], (1, 2)),
                ([1.0, 1.00001, 1.00001, 1.0], (1, 2)),
                ([1.0, 0.1, 0.1, 0.0], (1, 2)),
                ([0.0, 0.1, 0.1, 1.0], (1, 2)),
                // Not symmetric.
                ([1.0, 0.5, 0.4, 1.0], (1, 2)),
                ([1.0, 0.0, 0.001, 1.0], (1, 2)),
                ([1.0, 0.0, 0.00001, 1.0], (1, 2)),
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
            for (rows, at) in [
                // The first two go together fully, which is sound. The third
                // does not go with them.
                ([[3.0, 3.0, 4.0], [3.0, 3.0, 4.0], [4.0, 4.0, 3.0]], (1, 3)),
                // The first two are sound here as well, although one of them
                // explains nothing and the other all that it can.
                (
                    [[7.0, 5.0, 5.0], [5.0, 4.0, -3.0], [5.0, -3.0, 3.0]],
                    (1, 3),
                ),
                // Any two are sound, but not the three.
                (
                    [[1.0, 0.9, -0.9], [0.9, 1.0, 0.9], [-0.9, 0.9, 1.0]],
                    (2, 3),
                ),
                // The place is where it is not symmetric, although the second
                // number would also seem to have a negative variance.
                ([[1.0, 0.9, 0.0], [0.9, 1.0, 5.0], [0.0, 0.0, 1.0]], (2, 3)),
            ] {
                let covariance = Matrix3::from_fn(|row, column| l(rows[row][column]));
                let Err(Error::NotACovariance { row, column, .. }) = root(&covariance) else {
                    panic!("{covariance} is taken");
                };
                assert_eq!((row, column), at, "of {covariance}");
            }
        }
        check::<f32>();
        check::<f64>();
    }

    /// Takes a covariance to other frames and back, each frame given as the
    /// two adjoints, in both types. Fails if it is refused in either or after
    /// a cast, or if they do not draw the same noise.
    fn assert_survives<const N: usize>(
        deviations: [f64; N],
        double: [Matrix<f64, N, N>; 2],
        single: [Matrix<f32, N, N>; 2],
    ) {
        fn turned<const N: usize, T: Float>(
            deviations: [f64; N],
            [there, back]: [Matrix<T, N, N>; 2],
        ) -> Gaussian<N, T> {
            let variances = Vector::from(deviations).map(|value| T::lit(value * value));
            let covariance = Matrix::from_diagonal(&variances);
            let covariance = there * covariance * there.transpose();
            Gaussian {
                mean: Vector::zeros(),
                covariance: back * covariance * back.transpose(),
            }
        }
        let (double, single) = (turned(deviations, double), turned(deviations, single));
        let a = double.sample(&mut Rng::new(5)).unwrap();
        let b = single.sample(&mut Rng::new(5)).unwrap().map(f64::from);
        let c = single.cast::<f64>().sample(&mut Rng::new(5)).unwrap();
        let most = deviations.into_iter().fold(0.0, f64::larger);
        for off in [a - b, a - c] {
            assert!(off.norm() <= 0.02 * most, "{off} off, of {double:?}");
        }
    }

    #[test]
    fn a_covariance_may_go_to_another_frame_and_back() {
        let mut rng = Rng::new(7);
        for i in 0..4000 {
            // Every choice of the directions that have variance.
            let mut some = |bit: usize, deviation: f64| match i >> bit & 1 {
                0 => 0.0,
                _ => deviation * (0.5 + rng.uniform::<f64>()),
            };
            let [x, y, z, turn] = [some(0, 0.2), some(1, 0.01), some(2, 1.0), some(3, 0.03)];
            let mut any = || rng.gaussian(0.0, 2.0);
            let place = Vector3::new(any(), any(), any());

            let there = Transform2::new(any(), place.x, place.y);
            let adjoints = [there.adjoint(), there.inverse().adjoint()];
            let there = there.cast::<f32>();
            let single = [there.adjoint(), there.inverse().adjoint()];
            assert_survives([x, y, turn], adjoints, single);

            // About the upright, about any axis, and hardly at all.
            let axis = Vector3::new(any(), any(), any());
            let turned = [Vector3::z() * any(), axis, axis * 1e-7][i % 3];
            let there = Transform3::new(Rotation::from_scaled_axis(turned), place);
            let adjoints = [there.adjoint(), there.inverse().adjoint()];
            let there = there.cast::<f32>();
            let single = [there.adjoint(), there.inverse().adjoint()];
            assert_survives([x, y, z, 0.0, 0.0, turn], adjoints, single);
        }
    }

    #[test]
    fn a_covariance_may_be_turned() {
        /// Turns `N / 3` places about an axis, each with this many directions
        /// that have variance and deviations from 1 mm to 30 m.
        fn turned<const N: usize, T: Float>(rng: &mut Rng, ways: usize) -> Matrix<T, N, N> {
            let deviations = [(); N].map(|()| [1e-3, 1.0, 30.0][rng.below(3) as usize]);
            let part = Matrix::<T, N, N>::from_fn(|row, column| match column < ways {
                true => rng.gaussian(T::zero(), T::lit(deviations[row])),
                false => T::zero(),
            });
            let mut any = || rng.gaussian(T::zero(), T::lit(2.0));
            let turn = Rotation::from_scaled_axis(Vector3::new(any(), any(), any()));
            let turn = turn.to_rotation_matrix();
            let turn = Matrix::<T, N, N>::from_fn(|row, column| match row / 3 == column / 3 {
                true => turn[(row % 3, column % 3)],
                false => T::zero(),
            });
            turn * part * part.transpose() * turn.transpose()
        }
        fn check<const N: usize, T: Float>() {
            let mut rng = Rng::new(9);
            for i in 0..12_000 {
                // One direction is the hardest, for whatever a number has
                // left is then rounding.
                let ways = [1, 1 + i % N][i % 2];
                let covariance = turned::<N, T>(&mut rng, ways);
                let mean = Vector::zeros();
                let belief = Gaussian { mean, covariance };
                for refused in [belief.root().err(), belief.cast::<f64>().root().err()] {
                    assert_eq!(refused, None, "{covariance}");
                }
            }
        }
        check::<3, f32>();
        check::<6, f32>();
        check::<3, f64>();
        check::<6, f64>();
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
