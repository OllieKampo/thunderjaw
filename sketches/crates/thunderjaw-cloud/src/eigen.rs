use nalgebra::SMatrix;
use thunderjaw_core::Float;

/// The directions in which a symmetric matrix only stretches, one to a column, and by how much.
/// Jacobi's method, because nalgebra's gives NaN for some f32 matrices that are zero but for
/// rounding in a direction, and flat things have many of those.
pub(crate) fn eigen<T: Float, const D: usize>(mut m: SMatrix<T, D, D>) -> (SMatrix<T, D, D>, [T; D]) {
    let mut turned = SMatrix::identity();
    let enough = m.norm() * T::default_epsilon();
    for _ in 0..20 { // it takes about 5, as each round squares what is left
        if (m - SMatrix::from_diagonal(&m.diagonal())).norm() <= enough { break }
        for q in 1..D {
            for p in 0..q {
                if m[(p, q)] == T::zero() { continue }
                // Turns these two axes, by less than 45°, until nothing mixes them.
                let slope = (m[(q, q)] - m[(p, p)]) / (m[(p, q)] * T::lit(2.0));
                let tan = T::one().copysign(slope) / (slope.abs() + slope.hypot(T::one()));
                let cos = T::one() / tan.hypot(T::one());
                let sin = tan * cos;
                let turn = |a: T, b: T| (a * cos - b * sin, a * sin + b * cos);
                for k in 0..D { (m[(k, p)], m[(k, q)]) = turn(m[(k, p)], m[(k, q)]) }
                for k in 0..D { (m[(p, k)], m[(q, k)]) = turn(m[(p, k)], m[(q, k)]) }
                for k in 0..D { (turned[(k, p)], turned[(k, q)]) = turn(turned[(k, p)], turned[(k, q)]) }
                (m[(p, q)], m[(q, p)]) = (T::zero(), T::zero());
            }
        }
    }
    (turned, std::array::from_fn(|i| m[(i, i)]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use thunderjaw_core::Rng;

    fn round_trip<T: Float, const D: usize>() {
        let mut rng = Rng::new(1);
        for _ in 0..20_000 {
            // Of a few rows, in which some numbers are zero and some are next to nothing.
            let sizes: [f64; D] = std::array::from_fn(|_| match rng.uniform::<f64>() { u if u < 0.3 => 0.0, u if u < 0.6 => 10f64.powf(-60.0 * (u - 0.3)), _ => 1.0 });
            let mut m = SMatrix::<T, D, D>::zeros();
            for _ in 0..1 + (rng.uniform::<f64>() * 8.0) as u32 {
                let row = nalgebra::SVector::<T, D>::from_fn(|i, _| T::lit((rng.uniform::<f64>() - 0.5) * sizes[i]));
                m += row * row.transpose();
            }
            let (axes, sizes) = eigen(m);
            let back = axes * SMatrix::from_diagonal(&sizes.into()) * axes.transpose();
            let little = T::default_epsilon() * T::lit(50.0);
            assert!((back - m).norm() <= m.norm() * little && (axes.transpose() * axes - SMatrix::identity()).norm() < little, "{m}");
        }
    }
    #[test]
    fn it_can_be_put_together_again() { round_trip::<f32, 3>(); round_trip::<f64, 3>(); round_trip::<f32, 6>(); round_trip::<f64, 6>() }
}
