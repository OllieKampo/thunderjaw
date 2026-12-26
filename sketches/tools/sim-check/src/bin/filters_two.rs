//! How long the filters of chunk 6 take.
use std::{hint::black_box, time::Instant};
use thunderjaw_core::*;
use thunderjaw_filters::dynamic::{self, FixedMotion, FixedSensor};
use thunderjaw_filters::*;

fn time(name: &str, tries: usize, mut step: impl FnMut()) {
    let mut best = f64::MAX;
    for _ in 0..15 {
        let start = Instant::now();
        for _ in 0..tries { step(); }
        best = best.min(start.elapsed().as_secs_f64() / tries as f64 * 1e6);
    }
    println!("{name:<58} {best:9.3} us");
}

fn main() {
    let dt = Duration::from_millis(10);
    let still = ImuSample { angular_velocity: Vector3::new(0.1, 0.0, 0.2), acceleration: Vector3::z() * GRAVITY };
    let fix = PositionFix { position: Point3::origin(), covariance: Matrix::identity() };
    let model = Inertial::<f64>::default();
    let start = model.at_rest(&still, &fix, 0.0, 0.1);
    let mut b = start;
    time("ErrorStateEkf predict, 15 numbers", 5000, || ErrorStateEkf.predict(&mut b, black_box(&model), &still, dt).unwrap());
    let mut b = start;
    let (sensor, place) = Antenna::of(&fix, Vector3::x());
    time("ErrorStateEkf update, position", 5000, || { ErrorStateEkf.update(&mut b, black_box(&sensor), &place).unwrap(); });
    let mut b = start;
    time("ErrorStateEkf update, heading (slope by small steps)", 5000, || { ErrorStateEkf.update(&mut b, black_box(&Heading { deviation: 0.1 }), &[0.0].into()).unwrap(); });
    let (filter, mut a) = (ComplementaryAttitude::default(), Attitude::default());
    time("ComplementaryAttitude step", 5000, || filter.step(&mut a, black_box(&still), None, dt).unwrap());
    let mut smooth = None;
    time("LowPass step, three numbers", 5000, || { LowPass { cutoff: 5.0 }.step(&mut smooth, black_box(still.acceleration), dt).unwrap(); });

    let wheels = Odometry { pose: Transform3::identity(), twist: Twist3::planar(0.5, 0.0, 0.2), twist_covariance: Matrix::identity() * 1e-3 };
    let guess = Gaussian::<3> { mean: Vector::zeros(), covariance: Matrix::identity() * 0.1 };
    let loose = dynamic::Gaussian::new(nalgebra::DVector::zeros(3), nalgebra::DMatrix::identity(3, 3) * 0.1).unwrap();
    let filter = ParticleFilter { resample_below: 1.1, ..Default::default() }; // resamples every time
    let drive = DeadReckoning::default();
    let seen = Landmark { place: Point2::new(3.0, 1.0), body_to_sensor: Transform2::identity(), range_deviation: 0.3, bearing_deviation: 0.1 };
    let mut b = Filter::start(&filter, &guess, Angles::at(&[2])).unwrap();
    time("ParticleFilter predict, 1000 particles", 20, || Filter::predict(&filter, &mut b, &drive, black_box(&wheels), dt).unwrap());
    time("ParticleFilter update, 1000 particles", 20, || { Filter::update(&filter, &mut b, black_box(&seen), &[3.0, 0.0].into()).unwrap(); });
    let mut b = dynamic::Filter::start(&filter, &loose, Angles::at(&[2])).unwrap();
    time("  predict, sized at run time", 20, || dynamic::Filter::predict(&filter, &mut b, &FixedMotion(drive), black_box(&wheels), dt).unwrap());
    let reading = nalgebra::DVector::from_column_slice(&[3.0, 0.0]);
    time("  update, sized at run time", 20, || { dynamic::Filter::update(&filter, &mut b, &FixedSensor::<_, 3, 2>(seen), black_box(&reading)).unwrap(); });
}
