//! The generator, and a draw of each kind of number.
//!
//! - A whole number below a limit follows Lemire, "Fast Random Integer
//!   Generation in an Interval" (2019), Algorithm 5.
//! - The normal draw follows Marsaglia and Tsang, "The Ziggurat Method for
//!   Generating Random Variables" (2000), sections 3 and 3.1. Its tail is
//!   that of Marsaglia, "Generating a variable from the tail of the normal
//!   distribution" (1964), as given there.
//! - A Poisson count and a random order follow Knuth, "The Art of Computer
//!   Programming", volume 2, sections 3.4.1 and 3.4.2.
//! - A name becomes a key by the cascade of Bellare, Canetti and Krawczyk,
//!   "Pseudorandom functions revisited: the cascade construction and its
//!   concrete security" (1996). It is sound where no input begins another,
//!   so the length of the name goes first.

use super::layers::{EDGES, HEIGHTS};
use crate::Float;
use nalgebra::ComplexField;
use rand_chacha::ChaCha8Rng;
use rand_chacha::rand_core::{Rng as _, SeedableRng};

/// Where a child's key is, in words of 32 bits: at block 2^63 of its stream,
/// half way round the counter. Its parent's own draws start at block 0 and
/// would take thousands of years to come this far.
const CHILD_KEY: u128 = 1 << 67;

/// Where the key is that a part of a name leads to: one block on, so that a
/// name and a number never lead to the same.
const NAME_KEY: u128 = CHILD_KEY + 16;

/// A key for another generator: 32 bytes of this key's stream, from this word
/// of 32 bits on.
fn key_at(key: [u8; 32], stream: u64, word: u128) -> [u8; 32] {
    let mut words = ChaCha8Rng::from_seed(key);
    words.set_stream(stream);
    words.set_word_pos(word);
    let mut key = [0; 32];
    words.fill_bytes(&mut key);
    key
}

/// The source of every random draw in Thunderjaw, started from a seed.
///
/// A seed gives the same draws on every platform and in every release that
/// does not say otherwise in its changelog. A clone gives the same draws as
/// the original from here on. For draws of its own, a sensor, a robot or an
/// environment gets a child, by its [name](Self::named) or by a
/// [number](Self::child).
///
/// ```
/// use thunderjaw_core::Rng;
///
/// let run = Rng::new(42);
/// let mut lidar = run.named("rover/lidar");
/// let mut wheels = run.named("rover/wheels");
///
/// // A range of 4 m that is measured with a deviation of 2 cm.
/// let range = lidar.gaussian(4.0, 0.02);
/// assert!((range - 4.0_f64).abs() < 0.1);
/// // The wheels slip one time in ten, whatever the lidar has drawn.
/// let slips = (0..1000).filter(|_| wheels.happens(0.1)).count();
/// assert!((70..130).contains(&slips));
/// ```
///
/// It is ChaCha8 inside. It is not for secrets, whose seed must not be
/// guessed.
#[derive(Clone, Debug)]
pub struct Rng {
    key: [u8; 32],
    words: ChaCha8Rng,
}

impl Rng {
    /// The generator that this seed stands for.
    pub fn new(seed: u64) -> Self {
        let mut key = [0; 32];
        key[..8].copy_from_slice(&seed.to_le_bytes());
        Self::from_key(key)
    }

    fn from_key(key: [u8; 32]) -> Self {
        let words = ChaCha8Rng::from_seed(key);
        Self { key, words }
    }

    /// The generator of one sensor, robot or environment.
    ///
    /// It depends on this one's seed and on the index, and never on how many
    /// numbers this one has drawn. So one more sensor changes the noise of no
    /// other, whatever the order in which they draw. A child has children of
    /// its own.
    pub fn child(&self, index: u64) -> Self {
        Self::from_key(key_at(self.key, index, CHILD_KEY))
    }

    /// The generator of one sensor, robot or environment, by its name.
    ///
    /// As with a [`child`](Self::child), it depends on this one's seed and on
    /// the name alone. A number says where something stands in a list, so
    /// taking the first sensor out gives every other one the noise of the
    /// one before it. With names, each keeps its own.
    ///
    /// ```
    /// use thunderjaw_core::Rng;
    ///
    /// let run = Rng::new(42);
    /// let mut before = run.named("rover/lidar");
    /// let _ = run.named("rover/gps").uniform::<f64>();
    /// let mut after = run.named("rover/lidar");
    /// assert_eq!(before.uniform::<f64>(), after.uniform::<f64>());
    /// ```
    ///
    /// Two names do not lead to the same generator, nor do a name and a
    /// number, or the name `ab` and the child `b` of a child `a`. Only chance
    /// could give two of them the same key, which has 256 bits.
    pub fn named(&self, name: &str) -> Self {
        let bytes = name.as_bytes();
        let step = |key, number| key_at(key, number, NAME_KEY);
        let key = bytes
            .chunks(8)
            .fold(step(self.key, bytes.len() as u64), |key, part| {
                let mut number = [0; 8];
                number[..part.len()].copy_from_slice(part);
                step(key, u64::from_le_bytes(number))
            });
        Self::from_key(key)
    }

    /// A number spread evenly from 0 to 1, which may be 0 and is never 1.
    pub fn uniform<T: Float>(&mut self) -> T {
        // Only as many bits as the type holds, or the largest would round up
        // to 1.
        let bits = self.words.next_u64() >> (64 - T::BITS);
        T::lit(bits as f64 / (1_u64 << T::BITS) as f64)
    }

    /// A whole number from 0 to just below `limit`, each as likely.
    ///
    /// # Panics
    ///
    /// If `limit` is zero, below which there is no number.
    pub fn below(&mut self, limit: u64) -> u64 {
        assert!(limit > 0, "no whole number is below a limit of 0");
        let mut draw = || u128::from(self.words.next_u64()) * u128::from(limit);
        let mut product = draw();
        // Some numbers would have one word too many. Finding which takes a
        // division, and the first comparison mostly saves it.
        if (product as u64) < limit {
            let extra = limit.wrapping_neg() % limit;
            while (product as u64) < extra {
                product = draw();
            }
        }
        (product >> 64) as u64
    }

    /// True with this chance: never for 0, and always for 1.
    ///
    /// # Panics
    ///
    /// If `chance` is NaN.
    pub fn happens<T: Float>(&mut self, chance: T) -> bool {
        let chance = chance.to_f64();
        assert!(!chance.is_nan(), "a chance must be a number, not NaN");
        // In `f64` for both types: an `f32` draw is never between 0 and
        // 6e-8, so it would be too often below a smaller chance than that.
        self.uniform::<f64>() < chance
    }

    /// How often something happens that happens `mean` times on average, at
    /// any moment as likely as at any other: a Poisson count. It takes about
    /// `mean` draws.
    ///
    /// # Panics
    ///
    /// If `mean` is below zero, above `u32::MAX` or NaN.
    pub fn poisson<T: Float>(&mut self, mean: T) -> u32 {
        let mut left = mean.to_f64();
        assert!(
            (0.0..=f64::from(u32::MAX)).contains(&left),
            "a mean count must be from 0 to {}, and this one is {left}",
            u32::MAX
        );
        let mut count = 0_u32;
        while left > 0.0 {
            // In pieces, for exp(-746) is zero in an `f64`.
            let piece = left.smaller(500.0);
            left -= piece;
            let limit = ComplexField::exp(-piece);
            let mut product = self.uniform::<f64>();
            while product > limit {
                count = count.saturating_add(1);
                product *= self.uniform::<f64>();
            }
        }
        count
    }

    /// Puts a list in a random order, each order as likely.
    pub fn shuffle<V>(&mut self, list: &mut [V]) {
        for last in (1..list.len()).rev() {
            list.swap(last, self.below(last as u64 + 1) as usize);
        }
    }

    /// A number from the normal distribution with this mean and standard
    /// deviation.
    ///
    /// It is drawn in `f64` and rounded to the type, so a run in `f32` sees
    /// the same noise as one in `f64`.
    pub fn gaussian<T: Float>(&mut self, mean: T, deviation: T) -> T {
        mean + deviation * T::lit(self.normal())
    }

    /// A number from the normal distribution with a mean of 0 and a
    /// deviation of 1.
    #[inline]
    fn normal(&mut self) -> f64 {
        loop {
            // Of one word, 8 bits choose the layer, one the sign, and 53 how
            // far along the layer the point is.
            let word = self.words.next_u64();
            let layer = (word & 0xff) as usize;
            // Looked up, for no processor can guess which way an `if` goes
            // that goes either way at random.
            let sign = [1.0, -1.0][(word >> 8 & 1) as usize];
            let x = (word >> 11) as f64 / (1_u64 << 53) as f64 * EDGES[layer];
            // Under the next layer's edge the whole layer is under the curve.
            if x < EDGES[layer + 1] {
                return sign * x;
            }
            if layer == 0 {
                return sign * self.tail();
            }
            let (low, high) = (HEIGHTS[layer], HEIGHTS[layer + 1]);
            let height = low + (high - low) * self.uniform::<f64>();
            if height < ComplexField::exp(-0.5 * x * x) {
                return sign * x;
            }
        }
    }

    /// A number from the part of the normal distribution that is beyond the
    /// lowest layer.
    #[cold]
    fn tail(&mut self) -> f64 {
        // 1 less the draw is never 0, which has no logarithm.
        let mut draw = || -ComplexField::ln(1.0 - self.uniform::<f64>());
        loop {
            let beyond = draw() / EDGES[1];
            if 2.0 * draw() > beyond * beyond {
                return EDGES[1] + beyond;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;
    use std::format;

    #[test]
    fn the_words_are_those_of_the_published_algorithm() {
        // Test vector TC1 of draft-strombergson-chacha-test-vectors-00, for 8
        // rounds and a key of 256 bits: a key and a stream of zeros.
        let mut rng = Rng::new(0);
        let first = [rng.words.next_u64(), rng.words.next_u64()].map(u64::to_le_bytes);
        assert_eq!(first[0], [0x3e, 0x00, 0xef, 0x2f, 0x89, 0x5f, 0x40, 0xd6]);
        assert_eq!(first[1], [0x7f, 0x5b, 0xb8, 0xe8, 0x1f, 0x09, 0xa5, 0xa1]);
    }

    #[test]
    fn a_child_never_repeats_its_parent_or_another_child() {
        let parent = Rng::new(7);
        let mut words = [0; 1200];
        let mut draws = words.chunks_mut(100);
        let mut draw = |mut rng: Rng| {
            let words = draws.next().expect("there is room for 12 generators");
            words.fill_with(|| rng.words.next_u64());
        };
        draw(parent.clone());
        draw(Rng::new(8));
        for index in [0, 1, 2, u64::MAX - 1, u64::MAX] {
            draw(parent.child(index));
            draw(parent.child(index).child(index));
        }
        assert!(draws.next().is_none());
        words.sort_unstable();
        assert!(words.windows(2).all(|w| w[0] != w[1]), "a word came twice");
    }

    #[test]
    fn no_two_names_or_numbers_lead_to_the_same_generator() {
        let run = Rng::new(7);
        let mut keys = BTreeSet::new();
        let mut add = |rng: Rng| assert!(keys.insert(rng.key), "{:?} came twice", rng.key);
        add(run.clone());
        for number in 0..100_000 {
            add(run.child(number));
            add(run.named(&format!("robot {number}/lidar")));
        }
        // One name begins another, or differs only by zeros at its end, or
        // is another with a child, or has the bytes of a number.
        let names = ["", "a", "ab", "a\0", "a\0\0\0\0\0\0\0", "\0", "\u{1}"];
        let longer = ["abcdefgh", "abcdefghijklmnop", "abcdefgh\0"];
        names
            .into_iter()
            .chain(longer)
            .for_each(|name| add(run.named(name)));
        add(run.named("").named(""));
        add(run.named("a").named("b"));
        add(run.named("abcdefgh").named("ijklmnop"));
        add(run.named("a").child(1));
        add(run.child(1).named("a"));
    }

    #[test]
    fn every_layer_has_the_same_area() {
        // The area that Marsaglia and Tsang give for 256 layers.
        let area = 4.928_673_233_974_657e-3;
        for (layer, edges) in EDGES.windows(2).enumerate() {
            let height = HEIGHTS[layer + 1] - HEIGHTS[layer];
            // The box of layer 0 reaches down to the axis.
            let found = match layer {
                0 => edges[0] * HEIGHTS[1],
                _ => edges[0] * height,
            };
            assert!((found - area).abs() < 1e-15, "layer {layer} has {found}");
            assert!(edges[0] > edges[1]);
        }
        for (edge, height) in EDGES.iter().zip(HEIGHTS) {
            let off = height - ComplexField::exp(-0.5 * edge * edge);
            assert!(off.abs() < 4.0 * f64::EPSILON);
        }
    }
}
