//! The models for targets that speed up and turn.
use thunderjaw_core::*;
use thunderjaw_filters::*;

fn ms(ms: i64) -> Duration { Duration::from_millis(ms) }
fn off<const R: usize, const C: usize, T: Float>(a: &Matrix<T, R, C>, b: &Matrix<T, R, C>) -> f64 { (a - b).abs().max().to_f64() }

/// Hides a model's own slope, so the one found by small steps is used.
struct Stepped<M>(M);
impl<const N: usize, T: Float, M: MotionModel<N, T, Control = ()>> MotionModel<N, T> for Stepped<M> {
    type Control = ();
    fn predict(&self, s: &Vector<T, N>, c: &(), dt: Duration) -> Vector<T, N> { self.0.predict(s, c, dt) }
    fn process_noise(&self, s: &Vector<T, N>, c: &(), dt: Duration) -> Matrix<T, N, N> { self.0.process_noise(s, c, dt) }
}

fn slopes<T: Float>(within: f64) {
    let l = T::lit;
    let (mut rng, mut worst) = (Rng::new(4), 0.0_f64);
    for round in 0..3000 {
        let mut u = |m: f64| l(m * (2.0 * rng.uniform::<f64>() - 1.0));
        let dt = ms([2, 20, 100][round as usize % 3]);
        // From almost straight to a fast spin, on both sides of where the series ends.
        let turn = u(10f64.powi(round % 6 - 4));
        let (car, turning) = (Vector::<T, 5>::from([u(5.0), u(5.0), u(3.0), u(3.0), turn]), CoordinatedTurn::<T> { wander: l(0.5), turn_wander: l(0.5) });
        worst = worst.max(off(&turning.jacobian(&car, &(), dt), &Stepped(turning).jacobian(&car, &(), dt)));
        let (ball, thrown) = (Vector::<T, 9>::from_fn(|_, _| u(3.0)), ConstantAcceleration::<3, T> { wander: l(0.5) });
        worst = worst.max(off(&thrown.jacobian(&ball, &(), dt), &Stepped(thrown).jacobian(&ball, &(), dt)));
    }
    println!("worst slope error with {} bits: {worst:.1e}", T::BITS);
    assert!(worst < within);
}
#[test]
fn every_slope_is_right() { slopes::<f64>(1e-8); slopes::<f32>(2e-2); }

/// Predicts a second in steps of different lengths.
fn second<const N: usize, P: MotionModel<N, Control = ()>>(model: &P, start: Gaussian<N>, step: i64) -> Gaussian<N> {
    let mut belief = start;
    for _ in 0..1000 / step { Ekf.predict(&mut belief, model, &(), ms(step)).unwrap(); }
    belief
}
#[test]
fn one_long_step_is_many_short_ones() {
    let thrown = ConstantAcceleration::<2> { wander: 0.7 };
    let start = Gaussian { mean: [1.0, 2.0, 3.0, -1.0, 0.5, 0.2].into(), covariance: Matrix::<f64, 6, 6>::identity() * 0.1 };
    let (a, b) = (second(&thrown, start, 1000), second(&thrown, start, 10));
    println!("constant acceleration: mean {:.1e}, covariance {:.1e}", off(&a.mean, &b.mean), off(&a.covariance, &b.covariance));
    assert!(off(&a.mean, &b.mean) < 1e-12 && off(&a.covariance, &b.covariance) < 1e-12);

    let turning = CoordinatedTurn { wander: 0.3, turn_wander: 0.2 };
    let start = Gaussian { mean: [1.0, 2.0, 3.0, -1.0, 0.8].into(), covariance: Matrix::<f64, 5, 5>::identity() * 0.01 };
    let fine = second(&turning, start, 1);
    for step in [100, 200, 500] {
        let b = second(&turning, start, step);
        println!("coordinated turn, {step} ms: mean {:.1e}, covariance {:.1e} of {:.2}", off(&fine.mean, &b.mean), off(&fine.covariance, &b.covariance), fine.covariance.abs().max());
    }
    let tenth = second(&turning, start, 100);
    assert!(off(&fine.mean, &tenth.mean) < 1e-12 && off(&fine.covariance, &tenth.covariance) < 0.01);
}

/// The noise is what comes out when the wandering is played through in tiny steps.
#[test]
fn noise_is_what_wandering_does() {
    fn play<const N: usize, P: MotionModel<N, Control = ()>>(name: &str, model: &P, start: Vector<f64, N>, push: impl Fn(&mut Rng, &mut Vector<f64, N>, f64)) {
        let (steps, tries, dt) = (100, 20_000, 0.001);
        let mut rng = Rng::new(8);
        let end = model.predict(&start, &(), ms(100));
        let mut sum = Matrix::<f64, N, N>::zeros();
        for _ in 0..tries {
            let mut state = start;
            for _ in 0..steps { state = model.predict(&state, &(), ms(1)); push(&mut rng, &mut state, f64::sqrt(dt)); }
            let d = state - end;
            sum += d * d.transpose();
        }
        let (measured, q) = (sum / tries as f64, model.process_noise(&start, &(), ms(100)));
        // Each number in units of its own deviations, so that small and large ones count alike.
        let mut worst = 0.0_f64;
        for r in 0..N { for c in 0..N { worst = worst.max((measured[(r, c)] - q[(r, c)]).abs() / (q[(r, r)] * q[(c, c)]).sqrt()); } }
        println!("{name}: {worst:.3} of a deviation squared");
        assert!(worst < 0.06, "{measured}{q}");
    }
    let (a, w) = (0.7, 0.3);
    play("constant acceleration", &ConstantAcceleration::<2> { wander: a }, [0.0, 0.0, 2.0, 1.0, 0.3, 0.0].into(), |rng, s, root| for i in 4..6 { s[i] += rng.gaussian(0.0, a * root) });
    play("coordinated turn", &CoordinatedTurn { wander: w, turn_wander: a }, [0.0, 0.0, 2.0, 1.0, 0.2].into(), |rng, s, root| {
        for i in 2..4 { s[i] += rng.gaussian(0.0, w * root) }
        s[4] += rng.gaussian(0.0, a * root);
    });
}

/// Filters that use them know how wrong they are.
#[test]
fn surprise_is_honest() {
    let (dt, r) = (ms(100), 0.1);
    let sensor = Position::<2> { covariance: Matrix::identity() * r * r };
    let turning = CoordinatedTurn { wander: 0.3, turn_wander: 0.3 };
    let mut totals = [0.0; 3];
    let (runs, steps) = (200, 200);
    for run in 0..runs {
        let mut rng = Rng::new(run);
        let mut truth = Vector::<f64, 5>::from([0.0, 0.0, 3.0, 0.0, rng.gaussian(0.0, 0.3)]);
        let start = Gaussian::<5> { mean: [0.0, 0.0, 3.0, 0.0, 0.0].into(), covariance: Matrix::from_diagonal(&[0.01, 0.01, 0.01, 0.01, 0.09].into()) };
        truth += Vector::<f64, 5>::from([rng.gaussian(0.0, 0.1), rng.gaussian(0.0, 0.1), rng.gaussian(0.0, 0.1), rng.gaussian(0.0, 0.1), 0.0]);
        let (mut a, mut b) = (start, start);
        for _ in 0..steps {
            for _ in 0..10 {
                truth = turning.predict(&truth, &(), ms(10));
                for (i, w) in [(2, 0.3), (3, 0.3), (4, 0.3)] { truth[i] += rng.gaussian(0.0, w * 0.1); }
            }
            let z = [truth[0] + rng.gaussian(0.0, r), truth[1] + rng.gaussian(0.0, r)].into();
            Ekf.predict(&mut a, &turning, &(), dt).unwrap();
            Ekf.update(&mut a, &sensor, &z).unwrap();
            Ukf::default().predict(&mut b, &turning, &(), dt).unwrap();
            Ukf::default().update(&mut b, &sensor, &z).unwrap();
            for (total, belief) in totals.iter_mut().zip([a, b]) {
                let d = truth - belief.mean;
                *total += d.dot(&(belief.covariance.try_inverse().unwrap() * d));
            }
        }
    }
    let [ekf, ukf, _] = totals.map(|t| t / (runs * steps) as f64);
    println!("surprise of 5: Ekf {ekf:.2}, Ukf {ukf:.2}");
    assert!((4.7..5.4).contains(&ekf) && (4.7..5.4).contains(&ukf));
}
