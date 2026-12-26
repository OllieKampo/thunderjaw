use thunderjaw_core::Float;

/// The squared distance, in deviations, that a share of true readings stays within when each has
/// so many numbers: 9.21 for 0.99 of the readings of a place in the plane, 11.34 in space.
pub fn gate<T: Float>(share: T, numbers: usize) -> T {
    let (mut low, mut high) = (T::zero(), T::lit(200.0));
    for _ in 0..T::BITS {
        let middle = (low + high) * T::lit(0.5);
        if within(middle, numbers) < share { low = middle } else { high = middle }
    }
    high
}

/// The share of a chi-squared distribution that lies below `distance_squared`, as a series.
fn within<T: Float>(distance_squared: T, numbers: usize) -> T {
    let (half, a) = (distance_squared * T::lit(0.5), T::lit(numbers as f64 * 0.5));
    // halfᵃ e⁻ʰᵃˡᶠ / Γ(a + 1), from Γ(1) = 1 or Γ(1/2) = √π up.
    let mut term = (-half).exp() / if numbers.is_multiple_of(2) { T::one() } else { T::pi().sqrt() };
    if !numbers.is_multiple_of(2) {
        term *= half.sqrt() * T::lit(2.0);
    }
    let mut k = if numbers.is_multiple_of(2) { T::zero() } else { T::lit(0.5) };
    while k < a {
        k += T::one();
        term *= half / k;
    }
    let mut sum = T::zero();
    while term > sum * T::default_epsilon() {
        sum += term;
        k += T::one();
        term *= half / k;
    }
    sum
}
