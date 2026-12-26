//! How long one step of each filter takes, sized when compiling and when running.
use nalgebra::{DMatrix, DVector};
use std::{hint::black_box, time::Instant};
use thunderjaw_core::*;
use thunderjaw_filters::dynamic::{self, FixedMotion, FixedSensor};
use thunderjaw_filters::*;

fn time(name: &str, mut step: impl FnMut()) {
    let mut best = f64::MAX;
    for _ in 0..20 {
        let start = Instant::now();
        for _ in 0..5_000 { step(); }
        best = best.min(start.elapsed().as_secs_f64() / 5_000.0 * 1e9);
    }
    println!("{name:<44} {best:7.0} ns");
}

fn both<const N: usize, F, P>(name: &str, filter: F, model: P, control: &P::Control)
where
    F: Filter<N, Belief = Gaussian<N>> + dynamic::Filter<Belief = dynamic::Gaussian>,
    P: MotionModel<N> + Copy,
    P::Control: Sized,
{
    let dt = Duration::from_millis(20);
    let gps = Position { covariance: Matrix::<f64, 2, 2>::identity() };
    let mut a = Gaussian::<N> { mean: Vector::zeros(), covariance: Matrix::identity() };
    time(&format!("{name}, {N} numbers"), || {
        Filter::predict(&filter, &mut a, black_box(&model), control, dt).unwrap();
        Filter::update(&filter, &mut a, &gps, black_box(&[0.0, 0.0].into())).unwrap();
    });
    let mut b = dynamic::Gaussian::new(DVector::zeros(N), DMatrix::identity(N, N)).unwrap();
    let zero = DVector::zeros(2);
    time(&format!("{name}, {N} numbers, sized at run time"), || {
        dynamic::Filter::predict(&filter, &mut b, black_box(&FixedMotion(model)), control, dt).unwrap();
        dynamic::Filter::update(&filter, &mut b, &FixedSensor::<_, N, 2>(gps), black_box(&zero)).unwrap();
    });
}

/// The same, with the slope left to small steps.
#[derive(Clone, Copy)]
struct Stepped(Unicycle);
impl MotionModel<5> for Stepped {
    type Control = ();
    fn predict(&self, s: &Vector<f64, 5>, c: &(), dt: Duration) -> Vector<f64, 5> { self.0.predict(s, c, dt) }
    fn process_noise(&self, s: &Vector<f64, 5>, c: &(), dt: Duration) -> Matrix<f64, 5, 5> { self.0.process_noise(s, c, dt) }
}

fn main() {
    println!("one predict and one update with a position");
    let wheels = Odometry { pose: Transform3::identity(), twist: Twist3::planar(0.5, 0.0, 0.2), twist_covariance: Matrix::identity() * 1e-3 };
    both::<4, _, _>("KalmanFilter, ConstantVelocity", KalmanFilter, ConstantVelocity::<2> { wander: 1.0 }, &());
    both::<3, _, _>("Ekf, DeadReckoning", Ekf, DeadReckoning::default(), &wheels);
    both::<3, _, _>("Ukf, DeadReckoning", Ukf::default(), DeadReckoning::default(), &wheels);
    both::<5, _, _>("Ekf, Unicycle", Ekf, Unicycle::default(), &());
    both::<5, _, _>("Ekf, Unicycle with no slope", Ekf, Stepped(Unicycle::default()), &());
    both::<5, _, _>("Ukf, Unicycle", Ukf::default(), Unicycle::default(), &());
}
