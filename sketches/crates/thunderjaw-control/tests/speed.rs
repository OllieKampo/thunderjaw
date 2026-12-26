//! What the best gain costs to find, and how many digits are left of it in f32.
use std::hint::black_box;
use std::time::Instant;
use thunderjaw_control::{Following, Linear, Lqr, Pid, PidState, PurePursuit, Stanley, Tracker, price};
use thunderjaw_core::{Duration, Float, Matrix, Path, Transform3, Vector, Vector3};
use thunderjaw_planning::SpeedLimits;
use thunderjaw_sim::{CartPole, Plant};

fn model<T: Float>(dt: Duration) -> (Linear<4, 1, T>, Matrix<T, 4, 4>, Matrix<T, 1, 1>) {
    let plant = CartPole::<T>::default();
    let model = Linear::around(|x, u: &Vector<T, 1>| plant.after(x, u[0], dt), &Vector::zeros(), &Vector::zeros(), CartPole::<T>::ANGLES);
    (model, price([0.2, 0.1, 0.5, 0.5].map(T::lit)), price([T::lit(3.0)]))
}

/// The usual way: P ← Q + Aᵀ(P − PB(R + BᵀPB)⁻¹BᵀP)A, until it stops changing.
fn by_steps<T: Float>(m: &Linear<4, 1, T>, q: &Matrix<T, 4, 4>, r: &Matrix<T, 1, 1>, close: f64) -> (Matrix<T, 1, 4>, u32) {
    let (mut p, mut last) = (*q, Matrix::<T, 1, 4>::zeros());
    for count in 1.. {
        let gain = (r + m.b.transpose() * p * m.b).try_inverse().unwrap() * m.b.transpose() * p * m.a;
        p = q + m.a.transpose() * p * (m.a - m.b * gain);
        if (gain - last).norm() <= gain.norm() * T::lit(close) || count == 1_000_000 { return (gain, count) }
        last = gain;
    }
    unreachable!()
}

fn micros(count: u32, mut f: impl FnMut()) -> f64 {
    let begin = Instant::now();
    for _ in 0..count { f() }
    begin.elapsed().as_secs_f64() * 1e6 / f64::from(count)
}

#[test]
#[ignore = "takes time"]
fn finding_the_gain() {
    for ms in [20, 10, 1] {
        let dt = Duration::from_millis(ms);
        let (m, q, r) = model::<f64>(dt);
        let gain = Lqr::new(&m, &q, &r).unwrap().gain;
        let (slow, steps) = by_steps(&m, &q, &r, 1e-12);
        let ours = micros(2000, || { black_box(Lqr::new(black_box(&m), &q, &r).unwrap()); });
        let theirs = micros(5, || { black_box(by_steps(black_box(&m), &q, &r, 1e-12)); });
        println!("{ms} ms: {ours:.1} us against {theirs:.0} us in {steps} steps, apart by {:.1e}", (gain - slow).norm() / gain.norm());
        let (n, q, r) = model::<f32>(dt);
        let off = |g: Matrix<f32, 1, 4>| (g.map(f64::from) - gain).norm() / gain.norm();
        let (slow, steps) = by_steps(&n, &q, &r, 1e-6);
        println!("   in f32 off by {:.1e}, and in {steps} steps {:.1e}; with the exact model {:.1e}", off(Lqr::new(&n, &q, &r).unwrap().gain), off(slow),
            off(Lqr::new(&Linear { a: m.a.map(|v| v as f32), b: m.b.map(|v| v as f32) }, &q, &r).unwrap().gain));
    }
}

#[test]
#[ignore = "takes time"]
fn one_step() {
    let dt = Duration::from_millis(10);
    let (m, q, r) = model::<f64>(dt);
    let (pid, lqr, x) = (Pid { i: 1.0, d: 0.1, smoothing: 0.02, ..Default::default() }, Lqr::new(&m, &q, &r).unwrap(), Vector::from([0.1, 0.2, 0.3, 0.4]));
    let mut state = PidState::default();
    println!("Pid::step {:.4} us", micros(1_000_000, || { black_box(pid.step(&mut state, black_box(1.0), 0.5, dt).unwrap()); }));
    println!("Lqr::push {:.4} us", micros(1_000_000, || { black_box(lqr.push(black_box(&x), &Vector::zeros())); }));
    let places: Vec<_> = (0..=1000).map(|i| Vector3::new(f64::from(i) * 0.05, (f64::from(i) * 0.05).sin(), 0.0)).collect();
    let path: Path = SpeedLimits::default().along(&Path::through(&places), 0.0, 0.0);
    let trackers: [(&str, Box<dyn Tracker>); 2] = [("PurePursuit", Box::new(PurePursuit::default())), ("Stanley", Box::new(Stanley::default()))];
    for (name, tracker) in trackers {
        let mut way = Following::new(path.clone()).unwrap();
        let mut far = 0.0_f64;
        let took = micros(50_000, || {
            far += 0.0009;
            let pose = Transform3::from_translation(far, far.sin(), 0.0);
            black_box(tracker.step(&mut way, &pose, dt).unwrap());
        });
        println!("{name}::step {took:.3} us, along 1001 places, {:.1} m done", way.done());
    }
}
