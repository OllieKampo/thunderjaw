use nalgebra::{DMatrix, DVector};
use thunderjaw_core::*;
use thunderjaw_filters::dynamic::{self, Filter as _, FixedMotion, FixedSensor};
use thunderjaw_filters::{Angles, Ekf, Error, KalmanFilter, Landmark, Position, Result, Ukf, Unicycle};

fn ms(ms: i64) -> Duration { Duration::from_millis(ms) }

/// Both sizes run the same sums, so they should give the same answers.
#[test]
fn both_sizes_agree() {
    fn run<F>(filter: F) -> f64
    where
        F: thunderjaw_filters::Filter<5, Belief = Gaussian<5>> + dynamic::Filter<Belief = dynamic::Gaussian>,
    {
        let model = Unicycle::default();
        let gps = Position { covariance: Matrix::<f64, 2, 2>::new(1.0, 0.2, 0.2, 0.8) };
        let tree = Landmark { place: Point2::new(8.0, 3.0), body_to_sensor: Transform2::new(0.1, 0.2, 0.0), range_deviation: 0.1, bearing_deviation: 0.03 };
        let mut a = Gaussian { mean: Vector::from([0.0, 0.0, 0.3, 0.8, 0.2]), covariance: Matrix::identity() * 0.2 };
        let mut b = dynamic::Gaussian::new(DVector::from_column_slice(a.mean.as_slice()), DMatrix::identity(5, 5) * 0.2).unwrap();
        let mut rng = Rng::new(8);
        let mut worst = 0.0_f64;
        for i in 0..500 {
            thunderjaw_filters::Filter::predict(&filter, &mut a, &model, &(), ms(20)).unwrap();
            dynamic::Filter::predict(&filter, &mut b, &FixedMotion(model), &(), ms(20)).unwrap();
            if i % 10 == 0 {
                let z = [rng.gaussian(1.0, 1.0), rng.gaussian(1.0, 1.0)];
                let one = thunderjaw_filters::Filter::update(&filter, &mut a, &gps, &z.into()).unwrap();
                let two = dynamic::Filter::update(&filter, &mut b, &FixedSensor::<_, 5, 2>(gps), &DVector::from_column_slice(&z)).unwrap();
                worst = worst.max((one.log_likelihood - two.log_likelihood).abs());
                let z = [rng.gaussian(7.0, 0.1), rng.gaussian(0.4, 0.03)];
                thunderjaw_filters::Filter::update(&filter, &mut a, &tree, &z.into()).unwrap();
                dynamic::Filter::update(&filter, &mut b, &FixedSensor::<_, 5, 2>(tree), &DVector::from_column_slice(&z)).unwrap();
            }
            worst = a.mean.iter().zip(&b.mean).chain(a.covariance.iter().zip(&b.covariance)).map(|(x, y)| (x - y).abs()).fold(worst, f64::max);
        }
        worst
    }
    let (ekf, ukf) = (run(Ekf), run(Ukf::default()));
    println!("largest difference between the two sizes: Ekf {ekf:.1e}, Ukf {ukf:.1e}");
    assert!(ekf < 1e-12 && ukf < 1e-12);
}

/// A row of masses on springs, as many as asked for: a size no compiler knows.
struct Springs { count: usize }
impl dynamic::MotionModel for Springs {
    type Control = ();
    fn predict(&self, state: &DVector<f64>, _: &(), dt: Duration) -> Result<DVector<f64>> {
        let (n, dt) = (self.count, dt.as_secs::<f64>());
        let mut next = state.clone();
        for i in 0..n {
            let left = if i > 0 { state[i - 1] } else { 0.0 };
            let right = if i + 1 < n { state[i + 1] } else { 0.0 };
            next[n + i] += (left + right - 2.0 * state[i]) * 10.0 * dt;
            next[i] += next[n + i] * dt;
        }
        Ok(next)
    }
    fn process_noise(&self, _: &DVector<f64>, _: &(), _: Duration) -> Result<DMatrix<f64>> {
        Ok(DMatrix::identity(2 * self.count, 2 * self.count) * 1e-6)
    }
    fn linear(&self) -> bool { true }
}
/// Sees every other mass.
struct Camera { count: usize }
impl dynamic::MeasurementModel for Camera {
    fn predict(&self, state: &DVector<f64>) -> Result<DVector<f64>> {
        Ok(DVector::from_iterator(self.count.div_ceil(2), (0..self.count).step_by(2).map(|i| state[i])))
    }
    fn noise(&self) -> Result<DMatrix<f64>> { let m = self.count.div_ceil(2); Ok(DMatrix::identity(m, m) * 1e-4) }
    fn linear(&self) -> bool { true }
}

#[test]
fn a_size_from_the_command_line() {
    for count in [1, 4, 12] {
        let (model, camera) = (Springs { count }, Camera { count });
        let mut rng = Rng::new(3);
        let mut truth = DVector::from_fn(2 * count, |i, _| if i < count { rng.gaussian(0.0, 0.5) } else { 0.0 });
        let mut belief = dynamic::Gaussian::new(DVector::zeros(2 * count), DMatrix::identity(2 * count, 2 * count)).unwrap();
        for _ in 0..500 {
            truth = dynamic::MotionModel::predict(&model, &truth, &(), ms(10)).unwrap();
            KalmanFilter.predict(&mut belief, &model, &(), ms(10)).unwrap();
            let mut z = dynamic::MeasurementModel::predict(&camera, &truth).unwrap();
            z.iter_mut().for_each(|z| *z += rng.gaussian(0.0, 0.01));
            KalmanFilter.update(&mut belief, &camera, &z).unwrap();
        }
        let worst = (&truth - &belief.mean).abs().max();
        println!("{count} masses: worst error {worst:.4}");
        assert!(worst < 0.05);
    }
}

/// Sizes that do not match give an error. nalgebra would stop the program.
#[test]
fn a_wrong_size_is_an_error() {
    let mut belief = dynamic::Gaussian::new(DVector::<f64>::zeros(4), DMatrix::identity(4, 4)).unwrap();
    assert!(dynamic::Gaussian::new(DVector::<f64>::zeros(4), DMatrix::identity(3, 3)).is_err());
    let wrong = Err(Error::WrongSize { what: "the state", expected: 5, found: 4 });
    let same = |r: Result<()>| assert_eq!(format!("{r:?}"), format!("{:?}", wrong as Result<()>));
    same(Ekf.predict(&mut belief, &FixedMotion(Unicycle::default()), &(), ms(10)));
    let small = Springs { count: 1 }; // its noise is 2 by 2, for a state of 4
    assert!(matches!(Ekf.predict(&mut belief, &small, &(), ms(10)), Err(Error::WrongSize { what: "the noise", expected: 16, found: 4 })));
    let gps = FixedSensor::<_, 4, 2>(Position { covariance: Matrix::<f64, 2, 2>::identity() });
    for filter in [0, 1] {
        let z = DVector::zeros(3);
        let r = if filter == 0 { Ekf.update(&mut belief, &gps, &z) } else { Ukf::default().update(&mut belief, &gps, &z) };
        assert!(matches!(r, Err(Error::WrongSize { what: "the reading", expected: 2, found: 3 })));
    }
    let bent = FixedMotion::<_, 5>(Unicycle::default());
    let mut five = dynamic::Gaussian::new(DVector::<f64>::zeros(5), DMatrix::identity(5, 5)).unwrap();
    assert!(matches!(KalmanFilter.predict(&mut five, &bent, &(), ms(10)), Err(Error::NotLinear)));
    assert_eq!(five.mean, DVector::<f64>::zeros(5));
    let _ = Angles::NONE;
}

/// A sensor that reads the start of a state does not mind how long the rest is.
#[test]
fn a_longer_state_is_fine() {
    let gps = FixedSensor::<_, 2, 2>(Position { covariance: Matrix::<f64, 2, 2>::identity() });
    for count in [2, 5, 12] {
        for bent in [false, true] {
            let mut belief = dynamic::Gaussian::new(DVector::zeros(count), DMatrix::identity(count, count)).unwrap();
            let z = DVector::from_vec(vec![1.0, -2.0]);
            let told = if bent { Ukf::default().update(&mut belief, &gps, &z) } else { KalmanFilter.update(&mut belief, &gps, &z) };
            assert!((told.unwrap().distance_squared - 2.5).abs() < 1e-12);
            assert!((belief.mean[0] - 0.5).abs() < 1e-12 && (belief.mean[1] + 1.0).abs() < 1e-12);
            assert!(belief.mean.iter().skip(2).all(|x| x.abs() < 1e-12));
            let expected = Ekf.expect(&belief, &gps).unwrap();
            let gate = dynamic::Innovation::new(&expected, &z, Angles::NONE).unwrap();
            assert!((gate.log_likelihood - Ekf.update(&mut belief, &gps, &z).unwrap().log_likelihood).abs() < 1e-12);
        }
    }
    let mut one = dynamic::Gaussian::new(DVector::zeros(1), DMatrix::identity(1, 1)).unwrap();
    assert!(matches!(Ekf.update(&mut one, &gps, &DVector::zeros(2)), Err(Error::WrongSize { what: "the state", expected: 2, found: 1 })));
}
