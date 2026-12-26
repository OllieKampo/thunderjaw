use crate::{Error, Float, Matrix, Result, Vector};
use rand_chacha::ChaCha8Rng;
use rand_chacha::rand_core::{Rng as _, SeedableRng};

/// Every random draw in Thunderjaw. ChaCha8 inside, and no `rand` type in its signatures.
#[derive(Clone, Debug)]
pub struct Rng {
    seed: [u8; 32],
    source: ChaCha8Rng,
}

impl Rng {
    pub fn new(seed: u64) -> Self {
        let mut bytes = [0; 32];
        bytes[..8].copy_from_slice(&seed.to_le_bytes());
        Self::from_bytes(bytes)
    }

    fn from_bytes(seed: [u8; 32]) -> Self {
        Self { seed, source: ChaCha8Rng::from_seed(seed) }
    }

    /// The generator for one sensor, robot or environment. It depends only on this generator's
    /// seed and the index, never on how many numbers have been drawn, and children have
    /// children of their own.
    pub fn child(&self, index: u64) -> Self {
        let mut source = ChaCha8Rng::from_seed(self.seed);
        source.set_stream(index.wrapping_add(1)); // stream 0 is this generator's own
        let mut seed = [0; 32];
        source.fill_bytes(&mut seed);
        Self::from_bytes(seed)
    }

    /// Evenly spread over [0, 1).
    pub fn uniform<T: Float>(&mut self) -> T {
        // Only as many bits as the type holds, so an f32 never rounds up to 1.
        let bits = self.source.next_u64() >> (64 - T::BITS);
        T::lit(bits as f64 / (1u64 << T::BITS) as f64)
    }

    /// A whole number below `limit`, with no bias toward small ones.
    pub fn below(&mut self, limit: u64) -> u64 {
        // Lemire (2019), with the rejection step
        let threshold = limit.wrapping_neg() % limit;
        loop {
            let wide = u128::from(self.source.next_u64()) * u128::from(limit);
            if wide as u64 >= threshold {
                return (wide >> 64) as u64;
            }
        }
    }

    /// True with probability `chance`.
    pub fn happens<T: Float>(&mut self, chance: T) -> bool { self.uniform::<T>() < chance }

    /// How many times something happens when it happens `mean` times on average. Knuth (1969),
    /// in pieces of at most 16 so that `exp` never runs out of digits in f32.
    pub fn poisson<T: Float>(&mut self, mean: T) -> u32 {
        let (mut left, mut count) = (mean, 0);
        while left > T::zero() {
            let piece = left.min(T::lit(16.0));
            left -= piece;
            let limit = (-piece).exp();
            let mut product = self.uniform::<T>();
            while product > limit {
                count += 1;
                product *= self.uniform::<T>();
            }
        }
        count
    }

    /// Puts a list in a random order. Fisher and Yates.
    pub fn shuffle<V>(&mut self, list: &mut [V]) {
        for last in (1..list.len()).rev() {
            list.swap(last, self.below(last as u64 + 1) as usize);
        }
    }

    /// One draw from a normal distribution. Box and Muller (1958).
    pub fn gaussian<T: Float>(&mut self, mean: T, deviation: T) -> T {
        let radius = (T::lit(-2.0) * (T::one() - self.uniform::<T>()).ln()).sqrt();
        let angle = T::two_pi() * self.uniform::<T>();
        mean + deviation * radius * angle.cos()
    }
}

/// A belief about N numbers: what they probably are, and how sure we are.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gaussian<const N: usize, T: Float = f64> {
    pub mean: Vector<T, N>,
    pub covariance: Matrix<T, N, N>,
}

impl<const N: usize, T: Float> Gaussian<N, T> {
    /// One draw. A number whose covariance is zero always comes out as its mean.
    pub fn sample(&self, rng: &mut Rng) -> Result<Vector<T, N>> {
        let mut root = Matrix::<T, N, N>::zeros();
        square_root(self.covariance.as_slice(), root.as_mut_slice(), N)?;
        let unit = Vector::<T, N>::from_fn(|_, _| rng.gaussian(T::zero(), T::one()));
        Ok(self.mean + root * unit)
    }
}

/// Finds a matrix whose square, `root`·`root`ᵀ, is a covariance. Cholesky's recipe, taking the
/// number least explained so far each time, so that it also works for a covariance that is zero
/// in some direction, such as the noise of wheels that cannot slide. It takes slices, column by
/// column, so that it fits a matrix of any kind.
pub fn square_root<T: Float>(covariance: &[T], root: &mut [T], size: usize) -> Result<()> {
    let at = |row: usize, column: usize| column * size + row;
    let rounding = T::default_epsilon() * T::lit(8.0 * size as f64);
    root.fill(T::zero());
    // What the first columns of the root leave unexplained.
    let left = |root: &[T], done: usize, i: usize, j: usize| {
        (0..done).fold(covariance[at(i, j)], |sum, k| sum - root[at(i, k)] * root[at(j, k)])
    };
    for done in 0..size {
        let mut most = (rounding, None);
        for i in 0..size {
            let share = left(root, done, i, i) / covariance[at(i, i)];
            if share > most.0 {
                most = (share, Some(i));
            }
        }
        let Some(next) = most.1 else { break };
        let deviation = left(root, done, next, next).sqrt();
        for i in 0..size {
            root[at(i, done)] = left(root, done, i, next) / deviation;
        }
    }
    let sound = |i: usize, j: usize| {
        let whole = (covariance[at(i, i)] * covariance[at(j, j)]).sqrt();
        left(root, size, i, j).abs() <= rounding * whole * T::lit(4.0)
    };
    if (0..size * size).all(|k| sound(k % size, k / size)) { Ok(()) } else { Err(Error::NotPositiveDefinite) }
}
