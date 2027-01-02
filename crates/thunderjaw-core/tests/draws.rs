//! The random draws, held to those of a second program that was written from
//! the design page alone.

mod draw_table;

use draw_table::{DRAWS, Draws, NAMED};
use thunderjaw_core::nalgebra::{self, RealField};
use thunderjaw_core::{Float, Gaussian, Matrix, Rng, Vector};

/// The generator that a row is about.
fn generator(row: &Draws) -> Rng {
    row.children
        .iter()
        .fold(Rng::new(row.seed), |parent, &index| parent.child(index))
}

#[test]
fn numbers_and_counts_are_those_of_the_second_program() {
    for row in DRAWS {
        let mut rng = generator(row);
        for &wanted in row.uniform {
            assert_eq!(rng.uniform::<f64>(), wanted);
        }
        let mut rng = generator(row);
        for &(limit, wanted) in row.below {
            assert_eq!(rng.below(limit), wanted, "below {limit}");
        }
        let mut rng = generator(row);
        for &(chance, wanted) in row.happens {
            assert_eq!(rng.happens(chance), wanted, "with a chance of {chance}");
        }
        let mut rng = generator(row);
        for &(mean, wanted) in row.poisson {
            assert_eq!(rng.poisson(mean), wanted, "{mean} on average");
        }
        let mut list = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9];
        generator(row).shuffle(&mut list);
        assert_eq!(list, row.shuffled);
    }
}

#[test]
fn a_name_leads_where_the_second_program_goes() {
    for (seed, names, wanted) in NAMED {
        let run = Rng::new(*seed);
        let mut rng = names.iter().fold(run, |parent, name| parent.named(name));
        let found = [(); 4].map(|()| rng.uniform::<f64>());
        assert_eq!(found, *wanted, "{names:?} from {seed}");
    }
}

#[test]
fn normal_draws_are_those_of_the_second_program() {
    let mut in_the_tail = 0;
    for row in DRAWS {
        let mut rng = generator(row);
        let mut place = 0;
        for &(wanted_place, wanted) in row.normal {
            while place < wanted_place {
                rng.gaussian(0.0, 1.0);
                place += 1;
            }
            let found: f64 = rng.gaussian(0.0, 1.0);
            place += 1;
            // Only a draw in the tail is a logarithm, whose last bit is the
            // maths library's own.
            let tail = wanted.abs() > 3.654152885361009;
            let allowed = if tail {
                2.0 * f64::EPSILON * wanted.abs()
            } else {
                0.0
            };
            assert!(
                (found - wanted).abs() <= allowed,
                "draw {wanted_place}: {found}, not {wanted}"
            );
            in_the_tail += usize::from(tail);
        }
    }
    assert!(in_the_tail >= 20, "too few to say much: {in_the_tail}");
}

#[test]
fn samples_are_those_of_the_second_program() {
    for row in DRAWS {
        let mut rng = generator(row);
        for (covariance, wanted) in row.samples {
            let belief = Gaussian {
                mean: Vector::zeros(),
                covariance: Matrix::<f64, 3, 3>::from_column_slice(covariance),
            };
            let found = belief.sample(&mut rng).expect("it is a covariance");
            let off = (found - Vector::from(*wanted)).norm();
            assert!(off < 1e-14, "{found} and not {wanted:?} of {covariance:?}");
        }
    }
}

/// Four standard errors: what chance goes past one time in 16,000. The seeds
/// are fixed, so a test that passes once always does.
const ERRORS: f64 = 4.0;

/// Fails if this many draws fell into equally likely shares too unevenly, or
/// more evenly than chance allows, by Pearson's chi-squared.
fn assert_even(counts: &[u64]) {
    let expected = counts.iter().sum::<u64>() as f64 / counts.len() as f64;
    let off = counts.iter().map(|&count| count as f64 - expected);
    let found = off.map(|off| off * off).sum::<f64>() / expected;
    let freedom = counts.len() as f64 - 1.0;
    assert!(
        (found - freedom).abs() < ERRORS * (2.0 * freedom).sqrt(),
        "chi-squared is {found} where {freedom} is expected"
    );
}

/// Fails if the average of this many draws is further from the true one than
/// chance allows for numbers with this variance.
fn assert_average(what: &str, average: f64, wanted: f64, variance: f64, count: u64) {
    let error = (variance / count as f64).sqrt();
    let off = (average - wanted) / error;
    assert!(
        off.abs() < ERRORS,
        "the {what} is {average}, off by {off} standard errors"
    );
}

/// The share of a normal distribution that is below `x`: 1/2 + φ(x) (x +
/// x³/3 + x⁵/(3·5) + ...).
fn share_below(x: f64) -> f64 {
    let (mut term, mut sum, mut k) = (x, 0.0, 1.0);
    while sum + term != sum {
        sum += term;
        k += 2.0;
        term *= x * x / k;
    }
    0.5 + sum * nalgebra::ComplexField::exp(-0.5 * x * x) / f64::two_pi().sqrt()
}

/// Where the normal distribution is cut into this many equal shares.
fn cuts(shares: u32) -> Vec<f64> {
    let cut = |share: u32| {
        let wanted = f64::from(share) / f64::from(shares);
        let (mut low, mut high) = (-6.0, 6.0);
        for _ in 0..60 {
            let middle = 0.5 * (low + high);
            if share_below(middle) < wanted {
                low = middle;
            } else {
                high = middle;
            }
        }
        low
    };
    (1..shares).map(cut).collect()
}

/// Holds draws to the moments and the shape of a normal distribution.
fn assert_normal<T: Float>(rng: &mut Rng, count: u64, shares: u32) {
    let cuts = cuts(shares);
    let mut counts = vec![0; shares as usize];
    let (mut sums, mut together, mut before) = ([0.0; 4], 0.0, 0.0);
    for _ in 0..count {
        let x = rng.gaussian(T::zero(), T::one()).to_f64();
        let square = x * x;
        for (sum, power) in sums
            .iter_mut()
            .zip([x, square, square * x, square * square])
        {
            *sum += power;
        }
        together += before * x;
        before = x;
        counts[cuts.partition_point(|&cut| cut < x)] += 1;
    }
    let [mean, square, cube, fourth] = sums.map(|sum| sum / count as f64);
    // The variance of the k-th power is (2k - 1)!! less the square of the
    // k-th moment.
    assert_average("mean", mean, 0.0, 1.0, count);
    assert_average("variance", square, 1.0, 2.0, count);
    assert_average("skew", cube, 0.0, 15.0, count);
    assert_average("kurtosis", fourth, 3.0, 96.0, count);
    assert_average(
        "product of neighbours",
        together / count as f64,
        0.0,
        1.0,
        count,
    );
    assert_even(&counts);
}

#[test]
fn a_million_normal_draws_are_normal() {
    assert_normal::<f32>(&mut Rng::new(1), 1_000_000, 100);
    assert_normal::<f64>(&mut Rng::new(2), 1_000_000, 100);
}

/// Run it by hand after a change to the draw or its layers:
/// `cargo test --release -p thunderjaw-core --test draws -- --ignored`.
#[test]
#[ignore = "takes half a minute with --release and far longer without"]
fn a_billion_normal_draws_are_normal() {
    assert_normal::<f64>(&mut Rng::new(3), 1_000_000_000, 1000);
}

#[test]
fn a_mean_and_a_deviation_move_and_stretch_the_draws() {
    fn check<T: Float>() {
        let (mut rng, mut same) = (Rng::new(4), Rng::new(4));
        for _ in 0..1000 {
            let unit: T = same.gaussian(T::zero(), T::one());
            assert_eq!(
                rng.gaussian(T::lit(5.0), T::lit(0.5)),
                T::lit(5.0) + unit * T::lit(0.5)
            );
        }
        assert_eq!(rng.gaussian(T::lit(0.1), T::zero()), T::lit(0.1));
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_run_in_f32_sees_the_same_noise() {
    let (mut single, mut double) = (Rng::new(5), Rng::new(5));
    for _ in 0..100_000 {
        // Down and not to the nearest, which may be 1.
        let (a, b): (f32, f64) = (single.uniform(), double.uniform());
        assert_eq!(f64::from(a), (b * 16_777_216.0).floor() / 16_777_216.0);
        let (a, b): (f32, f64) = (single.gaussian(0.0, 1.0), double.gaussian(0.0, 1.0));
        assert_eq!(a, b as f32);
        assert_eq!(single.happens(0.25_f32), double.happens(0.25_f64));
        assert_eq!(single.poisson(1.5_f32), double.poisson(1.5_f64));
    }
}

#[test]
fn uniform_draws_are_even_and_never_1() {
    fn check<T: Float>() {
        let mut rng = Rng::new(6);
        let (mut counts, mut sum) = ([0; 100], 0.0);
        for _ in 0..1_000_000 {
            let x = rng.uniform::<T>().to_f64();
            assert!((0.0..1.0).contains(&x));
            counts[(x * 100.0) as usize] += 1;
            sum += x;
        }
        assert_even(&counts);
        assert_average("mean", sum / 1e6, 0.5, 1.0 / 12.0, 1_000_000);
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn whole_numbers_are_even_up_to_the_limit() {
    let mut rng = Rng::new(7);
    // Three quarters of all words are below the second limit. Without a
    // second try its lowest third would come twice as often as the rest.
    for (limit, shares) in [(10, 10), (3 << 62, 3), (u64::MAX, 7)] {
        let mut counts = vec![0; shares];
        for _ in 0..100_000 {
            let number = rng.below(limit);
            assert!(number < limit);
            counts[(u128::from(number) * shares as u128 / u128::from(limit)) as usize] += 1;
        }
        assert_even(&counts);
    }
    assert!((0..100).all(|_| rng.below(1) == 0));
}

#[test]
fn chances_are_kept() {
    fn check<T: Float>() {
        let mut rng = Rng::new(8);
        for chance in [0.001, 0.3, 0.999] {
            let chance: T = T::lit(chance);
            let count = (0..100_000).filter(|_| rng.happens(chance)).count();
            let p = chance.to_f64();
            assert_average("chance", count as f64 / 1e5, p, p * (1.0 - p), 100_000);
        }
        // An `f32` holds chances that lie between two of its own draws, so
        // the draw has to be finer than the type.
        for _ in 0..1000 {
            let draw = rng.clone().uniform::<f64>();
            let chance = T::lit(draw);
            assert_eq!(rng.happens(chance), draw < chance.to_f64());
        }
        assert!((0..100_000).all(|_| !rng.happens(T::zero()) && rng.happens(T::one())));
        assert!(!rng.happens(T::lit(-0.1)) && rng.happens(T::lit(1.1)));
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn counts_have_the_mean_and_the_variance_of_poisson() {
    fn check<T: Float>() {
        let mut rng = Rng::new(9);
        for (mean, count) in [(0.25, 50_000), (4.0, 50_000), (1200.0, 2000)] {
            let (mut sum, mut squares) = (0.0, 0.0);
            for _ in 0..count {
                let off = f64::from(rng.poisson(T::lit(mean))) - mean;
                sum += off;
                squares += off * off;
            }
            // Both are the mean, and the fourth moment is mean + 3 mean².
            assert_average("mean", sum / count as f64, 0.0, mean, count);
            let spread = mean + 2.0 * mean * mean;
            assert_average("variance", squares / count as f64, mean, spread, count);
        }
        assert_eq!(rng.poisson(T::zero()), 0);
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn every_order_is_as_likely() {
    let mut rng = Rng::new(10);
    let mut orders = std::collections::BTreeMap::new();
    for _ in 0..100_000 {
        let mut list = ['a', 'b', 'c', 'd'];
        rng.shuffle(&mut list);
        *orders.entry(list).or_insert(0) += 1;
    }
    assert_eq!(orders.len(), 24);
    assert_even(&orders.into_values().collect::<Vec<_>>());
    // Nothing to do, and nothing drawn.
    let mut before = rng.clone();
    rng.shuffle::<u8>(&mut []);
    rng.shuffle(&mut ['a']);
    assert_eq!(rng.uniform::<f64>(), before.uniform::<f64>());
}

#[test]
fn samples_have_the_mean_and_the_covariance_asked_for() {
    fn check<T: Float>() {
        let mut rng = Rng::new(12);
        // Two that go together, one that has no variance, and one that always
        // does the opposite of the first.
        #[rustfmt::skip]
        let covariance = Matrix::from_row_slice(&[
            0.04, 0.01, 0.0, -0.04,
            0.01, 0.09, 0.0, -0.01,
            0.0, 0.0, 0.0, 0.0,
            -0.04, -0.01, 0.0, 0.04,
        ]);
        let mean = Vector::<f64, 4>::new(1.0, -2.0, 0.1, 0.0);
        let belief = Gaussian { mean, covariance }.cast::<T>();
        let count = 100_000;
        let (mut sum, mut squares) = (Vector::zeros(), Matrix::<f64, 4, 4>::zeros());
        for _ in 0..count {
            let sample = belief.sample(&mut rng).expect("it is a covariance");
            assert_eq!(sample[2], T::lit(0.1));
            assert!((sample[3] - T::one() + sample[0]).abs() < T::lit(1e-6));
            let off = sample.map(T::to_f64) - mean;
            sum += off;
            squares += off * off.transpose();
        }
        for i in [0, 1, 3] {
            assert_average(
                "mean",
                sum[i] / count as f64,
                0.0,
                covariance[(i, i)],
                count,
            );
            for j in [0, 1, 3] {
                // The variance of a product of two of them.
                let both = covariance[(i, i)] * covariance[(j, j)];
                let spread = both + covariance[(i, j)] * covariance[(i, j)];
                let found = squares[(i, j)] / count as f64;
                assert_average("covariance", found, covariance[(i, j)], spread, count);
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_gaussian_takes_a_normal_draw_for_each_number() {
    // With a covariance whose root is plain to see.
    let root = Matrix::<f64, 2, 2>::new(1.0, 0.0, -0.25, 0.5);
    let mean = Vector::<f64, 2>::new(1.0, 2.0);
    let covariance = root * root.transpose();
    let (mut rng, mut same) = (Rng::new(13), Rng::new(13));
    for _ in 0..100 {
        let found = Gaussian { mean, covariance }.sample(&mut rng).unwrap();
        let (a, b) = (same.gaussian(0.0, 1.0), same.gaussian(0.0, 1.0));
        let wanted = Vector::<f64, 2>::new(1.0 + a, 2.0 - 0.25 * a + 0.5 * b);
        assert!((found - wanted).norm() < 1e-14);
    }
}

#[test]
fn a_child_is_the_same_whatever_its_parent_has_drawn() {
    let first = |mut rng: Rng| [(); 4].map(|()| rng.uniform::<f64>());
    let children = |parent: &Rng| {
        let numbered = [0, 1, u64::MAX].map(|index| first(parent.child(index)));
        let named = ["", "gps", "rover/lidar"].map(|name| first(parent.named(name)));
        (numbered, named)
    };
    let mut parent = Rng::new(11);
    let before = children(&parent);
    for _ in 0..10_000 {
        parent.gaussian(0.0, 1.0);
    }
    assert_eq!(children(&parent), before);
    // A clone goes on from where the original is.
    assert_eq!(first(parent.clone()), first(parent));
}

#[test]
#[should_panic = "below a limit of 0"]
fn nothing_is_below_zero() {
    Rng::new(0).below(0);
}

#[test]
#[should_panic = "not NaN"]
fn a_chance_must_be_a_number() {
    Rng::new(0).happens(f32::NAN);
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "a panic ends it")]
fn a_mean_count_must_be_one() {
    for mean in [-1.0, 4_294_967_296.0, f64::INFINITY, f64::NAN] {
        let refused = std::panic::catch_unwind(|| Rng::new(0).poisson(mean));
        let message = *refused
            .expect_err("it is none")
            .downcast::<String>()
            .unwrap();
        assert!(
            message.contains(&format!("this one is {mean}")),
            "{message}"
        );
    }
}
