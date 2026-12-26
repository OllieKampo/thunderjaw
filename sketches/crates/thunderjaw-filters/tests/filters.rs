use thunderjaw_core::*;
use thunderjaw_filters::{Error, *};

fn ms(ms: i64) -> Duration { Duration::from_millis(ms) }
fn near<T: Float>(a: T, b: T, by: f64) { assert!((a - b).abs().to_f64() <= by, "{a} is not within {by} of {b}"); }
fn close<const R: usize, const C: usize, T: Float>(a: &Matrix<T, R, C>, b: &Matrix<T, R, C>) -> f64 {
    (a - b).abs().max().to_f64()
}
fn unsure<const N: usize, T: Float>(mean: [f64; N], deviations: [f64; N]) -> Gaussian<N, T> {
    let covariance = Matrix::from_diagonal(&Vector::from(deviations).map(|d| T::lit(d * d)));
    Gaussian { mean: Vector::from(mean).map(T::lit), covariance }
}

/// A number that never changes, read again and again. Not a model of Thunderjaw's.
struct Still;
impl<T: Float> MotionModel<1, T> for Still {
    type Control = ();
    const LINEAR: bool = true;
    fn predict(&self, state: &Vector<T, 1>, _: &(), _: Duration) -> Vector<T, 1> { *state }
    fn process_noise(&self, _: &Vector<T, 1>, _: &(), _: Duration) -> Matrix<T, 1, 1> { Matrix::zeros() }
}

#[test]
fn a_constant_is_averaged() {
    let (prior, noise) = (100.0, 4.0);
    let mut belief = Gaussian { mean: Vector::from([5.0]), covariance: [prior].into() };
    let sensor = Position { covariance: [noise].into() };
    let mut rng = Rng::new(1);
    let mut sum = 0.0;
    for k in 1..=200 {
        let z = 7.0 + rng.gaussian(0.0, 2.0);
        sum += z;
        KalmanFilter.predict(&mut belief, &Still, &(), ms(10)).unwrap();
        KalmanFilter.update(&mut belief, &sensor, &[z].into()).unwrap();
        // The known answer: every reading counts by one over its variance.
        let weight = 1.0 / prior + k as f64 / noise;
        near(belief.covariance[0], 1.0 / weight, 1e-12);
        near(belief.mean[0], (5.0 / prior + sum / noise) / weight, 1e-12);
    }
}

/// Hides a model's own slope, so the one found by small steps is used.
struct Stepped<M>(M);
impl<const N: usize, T: Float, M: MotionModel<N, T>> MotionModel<N, T> for Stepped<M> {
    type Control = M::Control;
    fn predict(&self, s: &Vector<T, N>, c: &M::Control, dt: Duration) -> Vector<T, N> { self.0.predict(s, c, dt) }
    fn process_noise(&self, s: &Vector<T, N>, c: &M::Control, dt: Duration) -> Matrix<T, N, N> { self.0.process_noise(s, c, dt) }
    fn angles(&self) -> Angles { self.0.angles() }
}
impl<const N: usize, const M: usize, T: Float, S: MeasurementModel<N, M, T>> MeasurementModel<N, M, T> for Stepped<S> {
    fn predict(&self, s: &Vector<T, N>) -> Vector<T, M> { self.0.predict(s) }
    fn noise(&self) -> Matrix<T, M, M> { self.0.noise() }
    fn angles(&self) -> Angles { self.0.angles() }
}

fn slopes<T: Float>(within: f64) {
    let l = T::lit;
    let mut rng = Rng::new(3);
    let mut worst = 0.0_f64;
    for round in 0..2000 {
        let mut u = |m: f64| l(m * (2.0 * rng.uniform::<f64>() - 1.0));
        // Turn rates from nearly nothing to a fast spin, on both sides of where the series ends.
        let turn = u(10f64.powi(round % 6 - 4));
        let dt = Duration::from_millis([2, 20, 100][round as usize % 3]);
        let rover = Vector::<T, 5>::from([u(5.0), u(5.0), u(3.1), u(2.0), turn]);
        let unicycle = Unicycle::default();
        let exact = MotionModel::jacobian(&unicycle, &rover, &(), dt);
        worst = worst.max(close(&exact, &Stepped(unicycle).jacobian(&rover, &(), dt)));
        let pose = Vector::<T, 3>::from([u(5.0), u(5.0), u(3.1)]);
        let wheels = Odometry { pose: Transform3::identity(), twist: Twist3::planar(u(2.0), u(1.0), turn), twist_covariance: Matrix::identity() };
        let model = DeadReckoning::default();
        worst = worst.max(close(&model.jacobian(&pose, &wheels, dt), &Stepped(model).jacobian(&pose, &wheels, dt)));
        // Its noise uses the slope by the wheels' speeds. The same, with those as the state.
        let q = model.process_noise(&pose, &wheels, dt);
        let step = l(if T::BITS == 24 { 5e-3 } else { 1e-5 });
        let mut by = Matrix::<T, 3, 3>::zeros();
        for (column, axis) in [0, 1, 5].into_iter().enumerate() {
            let at = |sign: T| {
                let mut twist = wheels.twist.to_vector();
                twist[axis] += sign * step;
                model.predict(&pose, &Odometry { twist: Twist3::from_vector(&twist), ..wheels }, dt)
            };
            by.set_column(column, &((at(T::one()) - at(-T::one())) / (step + step)));
        }
        worst = worst.max(close(&q, &(by * by.transpose())));
        let landmark = Landmark { place: Point2::new(l(6.5), u(6.0)), body_to_sensor: Transform2::new(u(3.0), u(0.3), u(0.3)), range_deviation: l(0.1), bearing_deviation: l(0.03) };
        worst = worst.max(close(&landmark.jacobian(&rover), &Stepped(landmark).jacobian(&rover)));
        let moving = ConstantVelocity::<2, T> { wander: l(1.0) };
        let state = Vector::<T, 4>::from([u(5.0), u(5.0), u(2.0), u(2.0)]);
        worst = worst.max(close(&moving.jacobian(&state, &(), dt), &Stepped(moving).jacobian(&state, &(), dt)));
    }
    println!("worst slope error with {} bits: {worst:.1e}", T::BITS);
    assert!(worst < within);
}
#[test]
fn every_slope_is_right() { slopes::<f64>(1e-8); slopes::<f32>(2e-2); }

#[test]
fn all_three_agree_on_a_line() {
    let model = ConstantVelocity::<2> { wander: 0.5 };
    let sensor = Position { covariance: Matrix::<f64, 2, 2>::new(0.09, 0.02, 0.02, 0.04) };
    let start = unsure([0.0, 0.0, 0.0, 0.0], [3.0, 3.0, 1.0, 1.0]);
    let (mut a, mut b, mut c, mut d) = (start, start, start, start);
    let tight = Ukf { reach: 0.001 };
    let mut rng = Rng::new(5);
    for i in 0..1000 {
        let z = [i as f64 * 0.01 + rng.gaussian(0.0, 0.3), rng.gaussian(0.0, 0.2)].into();
        KalmanFilter.predict(&mut a, &model, &(), ms(20)).unwrap();
        Ekf.predict(&mut b, &Stepped(model), &(), ms(20)).unwrap();
        Ukf::default().predict(&mut c, &model, &(), ms(20)).unwrap();
        tight.predict(&mut d, &model, &(), ms(20)).unwrap();
        let ia = KalmanFilter.update(&mut a, &sensor, &z).unwrap();
        Ekf.update(&mut b, &Stepped(sensor), &z).unwrap();
        let ic = Ukf::default().update(&mut c, &sensor, &z).unwrap();
        tight.update(&mut d, &sensor, &z).unwrap();
        near(ia.log_likelihood, ic.log_likelihood, 1e-9);
    }
    let off = |x: &Gaussian<4>| close(&a.mean, &x.mean).max(close(&a.covariance, &x.covariance));
    println!("off the Kalman filter: Ekf {:.1e}, Ukf {:.1e}, Ukf with a reach of 0.001 {:.1e}", off(&b), off(&c), off(&d));
    assert!(off(&b) < 1e-9 && off(&c) < 1e-12 && off(&d) < 1e-6);
}

#[test]
fn one_long_step_is_many_short_ones() {
    let model = ConstantVelocity::<3> { wander: 0.7 };
    let start = unsure([1.0, 2.0, 3.0, 0.4, 0.5, 0.6], [0.1; 6]);
    let (mut one, mut many) = (start, start);
    KalmanFilter.predict(&mut one, &model, &(), ms(1000)).unwrap();
    for _ in 0..500 { KalmanFilter.predict(&mut many, &model, &(), ms(2)).unwrap(); }
    assert!(close(&one.covariance, &many.covariance) < 1e-12 && close(&one.mean, &many.mean) < 1e-12);
    // A unicycle bends, so there it only comes close.
    let model = Unicycle { speed_wander: 0.3, turn_wander: 0.3 };
    let start = unsure([0.0, 0.0, 3.0, 1.0, 0.8], [0.05, 0.05, 0.02, 0.05, 0.05]);
    let (mut one, mut many) = (start, start);
    Ekf.predict(&mut one, &model, &(), ms(100)).unwrap();
    for _ in 0..50 { Ekf.predict(&mut many, &model, &(), ms(2)).unwrap(); }
    println!("unicycle, 100 ms at once or in 50: {:.1e}", close(&one.covariance, &many.covariance));
    assert!(close(&one.covariance, &many.covariance) < 2e-5 && close(&one.mean, &many.mean) < 1e-12);
}

/// Facing backwards, with a landmark behind: both the heading and the bearing sit on the seam.
#[test]
fn half_a_turn_is_no_edge() {
    fn run<F: Filter<3, Belief = Gaussian<3>>>(filter: F) {
        let mut rng = Rng::new(9);
        for (heading, place) in [(3.14, [5.0, 0.0]), (-3.14, [-5.0, 0.0])] {
            let truth = Vector::from([0.0, 0.0, heading]);
            let mut belief = unsure([0.3, -0.2, -heading + 0.1], [0.5, 0.5, 0.2]);
            let standing = Odometry { pose: Transform3::identity(), twist: Twist3::zero(), twist_covariance: Matrix::identity() * 1e-6 };
            for _ in 0..200 {
                filter.predict(&mut belief, &DeadReckoning::default(), &standing, ms(100)).unwrap();
                for place in [place, [0.0, 4.0]] {
                    let model = Landmark { place: place.into(), body_to_sensor: Transform2::new(0.0, 0.1, 0.0), range_deviation: 0.1, bearing_deviation: 0.03 };
                    let mut z = MeasurementModel::<3, 2>::predict(&model, &truth);
                    z[0] += rng.gaussian(0.0, 0.1);
                    z[1] = wrap_angle(z[1] + rng.gaussian(0.0, 0.03));
                    filter.update(&mut belief, &model, &z).unwrap();
                }
            }
            println!("heading {heading}: {:.4} {:.4} {:.4}", belief.mean[0], belief.mean[1], angle_between(heading, belief.mean[2]));
            assert!(belief.mean.xy().norm() < 0.05 && angle_between(heading, belief.mean[2]).abs() < 0.02);
        }
    }
    run(Ekf);
    run(Ukf::default());
}

#[test]
fn a_failure_leaves_the_belief_alone() {
    let start = unsure([1.0, 2.0, 0.1, 0.5, 0.0], [0.5; 5]);
    let gps = Position { covariance: Matrix::<f64, 2, 2>::identity() };
    let mut belief = start;
    for reading in [[f64::NAN, 0.0], [0.0, f64::INFINITY]] {
        assert!(matches!(Ekf.update(&mut belief, &gps, &reading.into()), Err(Error::NotFinite)));
        assert!(matches!(Ukf::default().update(&mut belief, &gps, &reading.into()), Err(Error::NotFinite)));
    }
    assert!(matches!(Ekf.predict(&mut belief, &Unicycle::default(), &(), ms(-1)), Err(Error::Backwards)));
    let broken = Position { covariance: -Matrix::<f64, 2, 2>::identity() };
    assert!(matches!(Ekf.update(&mut belief, &broken, &[0.0, 0.0].into()), Err(Error::NotPositiveDefinite)));
    assert_eq!(belief, start);
}

/// A day of steps in f32 with a very good sensor and a very bad guess, which is where a
/// covariance goes bad first.
#[test]
fn f32_stays_a_covariance() {
    let gps = Position { covariance: Matrix::<f32, 2, 2>::identity() * 1e-6 };
    let mut belief = unsure::<5, f32>([0.0; 5], [1e3, 1e3, 3.0, 10.0, 10.0]);
    let model = Unicycle { speed_wander: 0.1, turn_wander: 0.1 };
    let mut rng = Rng::new(2);
    let wheels = BodySpeed { covariance: Matrix::<f32, 2, 2>::identity() * 1e-4 };
    for i in 0..1_000_000 {
        let angle = (i % 6283) as f32 * 1e-3;
        Ekf.predict(&mut belief, &model, &(), ms(10)).unwrap();
        Ekf.update(&mut belief, &wheels, &[1.0 + rng.gaussian(0.0, 0.01), 0.1 + rng.gaussian(0.0, 0.01)].into()).unwrap();
        if i % 20 == 0 {
            let z = [10.0 * angle.sin() + rng.gaussian(0.0, 1e-3), 10.0 - 10.0 * angle.cos() + rng.gaussian(0.0, 1e-3)];
            Ekf.update(&mut belief, &gps, &z.into()).unwrap();
        }
    }
    assert!(belief.covariance.cholesky().is_some());
    println!("deviations after a million steps in f32: {:?}", belief.covariance.diagonal().map(|v| v.sqrt()).as_slice());
}

/// How far away something close by is, with its place a metre unsure each way. The mean and the
/// variance to come near are from 400,000 samples. A reach of 2 gives a negative variance here.
#[test]
fn a_range_nearby_keeps_a_sound_variance() {
    struct Range;
    impl<const N: usize> MeasurementModel<N, 1> for Range {
        fn predict(&self, state: &Vector<f64, N>) -> Vector<f64, 1> { [state.fixed_rows::<3>(0).norm()].into() }
        fn noise(&self) -> Matrix<f64, 1, 1> { [0.0].into() }
    }
    let mut rng = Rng::new(1);
    for away in [0.5, 1.5, 3.0] {
        let near = Gaussian::<3> { mean: [away, 0.0, 0.0].into(), covariance: Matrix::identity() };
        let lengths: Vec<f64> = (0..400_000).map(|_| near.sample(&mut rng).unwrap().norm()).collect();
        let mean = lengths.iter().sum::<f64>() / lengths.len() as f64;
        let variance = lengths.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / lengths.len() as f64;
        println!("{away} m away: sampled {mean:.2}, variance {variance:.2}");
        for reach in [0.001, 1.0, Ukf::<f64>::default().reach, 3f64.sqrt(), 2.0] {
            let e = Ukf { reach }.expect(&near, &Range).unwrap();
            // The same with three more numbers in the state, which should change nothing.
            let mut mean6 = Vector::<f64, 6>::zeros();
            mean6[0] = away;
            let six = Ukf { reach }.expect(&Gaussian { mean: mean6, covariance: Matrix::identity() }, &Range).unwrap();
            println!("  reach {reach:.3}: {:.2}, variance {:.2}", e.mean[0], e.covariance[0]);
            assert!((six.covariance[0] - e.covariance[0]).abs() < 1e-6);
            if reach == Ukf::<f64>::default().reach { assert!(e.covariance[0] > variance && e.covariance[0] < 4.0 * variance); }
        }
        println!("  Ekf: {:.2}, variance {:.2}", Ekf.expect(&near, &Range).unwrap().mean[0], Ekf.expect(&near, &Range).unwrap().covariance[0]);
    }
}
