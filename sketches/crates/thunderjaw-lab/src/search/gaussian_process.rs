use crate::math::{exp, ln};
use nalgebra::{Cholesky, DMatrix, DVector, Dyn};
use thunderjaw_core::Rng;

/// A guess at a whole function from a few places where it was tried, with how unsure it is
/// everywhere else. Rasmussen and Williams (2006), with their Matérn 5/2 kernel.
#[derive(Clone)]
pub(super) struct Process {
    places: Vec<Vec<f64>>,
    values: DVector<f64>,
    pub shape: Shape,
    scales: Vec<f64>, // one over each length
    root: Cholesky<f64, Dyn>,
    weights: DVector<f64>,
}

/// What the function is thought to be like. All in logarithms.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Shape {
    /// How far one can go along each direction before the function is another one.
    pub lengths: Vec<f64>,
    pub height: f64,
    pub noise: f64,
}

impl Shape {
    fn new(size: usize) -> Self { Self { lengths: vec![usual_length(size); size], height: 0.0, noise: ln(1e-2) } }

    fn numbers(&self) -> Vec<f64> { self.lengths.iter().copied().chain([self.height, self.noise]).collect() }
    fn from_numbers(numbers: &[f64]) -> Self {
        let (lengths, rest) = numbers.split_at(numbers.len() - 2);
        Self { lengths: lengths.to_vec(), height: rest[0], noise: rest[1] }
    }

    /// What is likely before anything was tried. Longer lengths with more parameters, after
    /// Hvarfner, Hellsten and Nardi (2024), without which a space of ten is all corners.
    fn prior(&self) -> f64 {
        let usual = usual_length(self.lengths.len());
        let lengths: f64 = self.lengths.iter().map(|length| (length - usual) * (length - usual) / 3.0).sum();
        lengths + self.height * self.height / 2.0 + (self.noise - ln(1e-2)).powi(2) / 12.5
    }
}

/// How alike the function is at two places. One if they are the same place.
fn alike(scales: &[f64], a: &[f64], b: &[f64]) -> f64 {
    let far = a.iter().zip(b).zip(scales).fold(0.0, |sum, ((a, b), scale)| sum + ((a - b) * scale) * ((a - b) * scale));
    let r = (5.0 * far).sqrt();
    (1.0 + r + r * r / 3.0) * exp(-r)
}

fn usual_length(size: usize) -> f64 { ln(0.4) + 0.5 * ln(size as f64) }

impl Process {
    /// Finds the shape that fits best, starting from an earlier one if there is one.
    pub fn fit(places: Vec<Vec<f64>>, values: &[f64], before: Option<&Shape>, rng: &mut Rng) -> Self {
        let size = places[0].len();
        let values = DVector::from_column_slice(values);
        let new = Shape::new(size);
        let fits = |shape: &Shape| Self::new(places.clone(), values.clone(), shape.clone()).map_or(f64::INFINITY, |p| p.unlikely());
        let mut best = (fits(&new), new);
        if let Some(before) = before {
            let found = fits(before);
            if found < best.0 { best = (found, before.clone()) }
        }
        // Downhill in ever smaller random steps. It is a small problem, and good enough is enough.
        for reach in [1.0, 0.5, 0.25, 0.12, 0.06] {
            for _ in 0..6 * (size + 2) {
                let one = rng.below(size as u64 + 2) as usize;
                let mut numbers = best.1.numbers();
                numbers.iter_mut().for_each(|number| *number += rng.gaussian(0.0, 0.3 * reach));
                numbers[one] += rng.gaussian(0.0, reach);
                let shape = Shape::from_numbers(&numbers);
                let found = fits(&shape);
                if found < best.0 { best = (found, shape) }
            }
        }
        let shape = Shape { noise: best.1.noise.max(ln(1e-8)), ..best.1 };
        Self::new(places, values, shape).expect("it was tried a moment ago")
    }

    fn new(places: Vec<Vec<f64>>, values: DVector<f64>, shape: Shape) -> Option<Self> {
        if shape.noise < ln(1e-8) - 1e-9 { return None }
        let (height, noise) = (exp(shape.height), exp(shape.noise));
        let scales: Vec<_> = shape.lengths.iter().map(|length| exp(-length)).collect();
        let near = DMatrix::from_fn(places.len(), places.len(), |i, j| {
            if i == j { height + noise } else if i > j { height * alike(&scales, &places[i], &places[j]) } else { 0.0 }
        });
        let root = Cholesky::new(near)?; // it reads the lower half
        let weights = root.solve(&values);
        Some(Self { places, values, shape, scales, root, weights })
    }

    /// Minus the logarithm of how likely the values are, up to a constant, and of the shape.
    fn unlikely(&self) -> f64 {
        let spread: f64 = self.root.l_dirty().diagonal().iter().map(|v| ln(*v)).sum();
        0.5 * self.values.dot(&self.weights) + spread + self.shape.prior()
    }

    /// The function's likely value at a place, and its standard deviation.
    pub fn guess(&self, place: &[f64]) -> (f64, f64) {
        let height = exp(self.shape.height);
        let near = DVector::from_iterator(self.places.len(), self.places.iter().map(|p| height * alike(&self.scales, p, place)));
        let known = self.root.l_dirty().solve_lower_triangular(&near).expect("a sound root").norm_squared();
        (near.dot(&self.weights), (height - known).max(1e-12 * height).sqrt())
    }

    /// As if a place had been tried and gave what is expected of it.
    pub fn believe(&self, place: Vec<f64>) -> Self {
        let value = self.guess(&place).0;
        let values = self.values.clone().push(value);
        let places = self.places.iter().cloned().chain([place]).collect();
        Self::new(places, values, self.shape.clone()).unwrap_or_else(|| self.clone())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The same numbers as scikit-learn 1.10 gives for the same shape, with `Matern(nu=2.5)`.
    #[test]
    fn agrees_with_scikit_learn() {
        let places: Vec<Vec<f64>> = (0..12).map(|i| vec![(i as f64 * 0.37) % 1.0, (i as f64 * 0.61) % 1.0]).collect();
        let values = DVector::from_iterator(12, places.iter().map(|p| (5.0 * p[0]).sin() + p[1] * p[1]));
        let shape = Shape { lengths: vec![0.3f64.ln(), 0.7f64.ln()], height: 1.7f64.ln(), noise: 0.01f64.ln() };
        let map = Process::new(places, values, shape.clone()).unwrap();
        let constant = 6.0 * (2.0 * std::f64::consts::PI).ln();
        let fit = shape.prior() - map.unlikely() - constant;
        println!("{fit} {:?} {:?}", map.guess(&[0.2, 0.9]), map.guess(&[0.85, 0.05]));
        assert!((fit - LIKELY).abs() < 1e-8);
        for (place, (value, unsure)) in [([0.2, 0.9], GUESS[0]), ([0.85, 0.05], GUESS[1])] {
            let ours = map.guess(&place);
            assert!((ours.0 - value).abs() < 1e-8 && (ours.1 - unsure).abs() < 1e-8, "{ours:?}");
        }
    }
    const LIKELY: f64 = -6.479785762868;
    const GUESS: [(f64, f64); 2] = [(1.478877802791, 0.275748258131), (-0.884806595263, 0.098392549222)];
}
