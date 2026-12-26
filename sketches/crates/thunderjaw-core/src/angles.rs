use crate::{Float, wrap_angle};

/// Which numbers of a vector are angles. Filters and controllers take the difference of two angles
/// the short way round, and a filter brings every angle of a state back within half a turn of zero
/// when it predicts.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Angles(u64);

impl Angles {
    pub const NONE: Self = Self(0);

    /// By place, counted from zero and below 64: `Angles::at(&[2])` for the heading in x, y, heading.
    pub const fn at(places: &[usize]) -> Self {
        let (mut mask, mut i) = (0, 0);
        while i < places.len() {
            assert!(places[i] < 64, "only the first 64 numbers can be angles");
            mask |= 1 << places[i];
            i += 1;
        }
        Self(mask)
    }

    pub fn places(self) -> impl Iterator<Item = usize> { (0..64).filter(move |i| self.0 >> i & 1 == 1) }

    pub fn wrap<T: Float>(self, vector: &mut [T]) {
        for (i, value) in vector.iter_mut().enumerate().take(64) {
            if self.0 >> i & 1 == 1 {
                *value = wrap_angle(*value);
            }
        }
    }
}
