use thunderjaw_control::{Error, Result, *};
use thunderjaw_core::*;

const MS: Duration = Duration::from_millis(1);

/// A first-order system under PI is a second-order one, whose answer to a step is in every book.
#[test]
fn pi_answers_a_step_as_the_book_says() {
    let (lag, p, i) = (0.5_f64, 2.0, 6.0);
    let pid = Pid { p, i, ..Default::default() };
    // y(s)/r(s) = (ps + i) / (lag s² + (1 + p) s + i)
    let (w, z) = ((i / lag).sqrt(), (1.0 + p) / (2.0 * (i * lag).sqrt()));
    let (decay, ring) = (z * w, w * (1.0 - z * z).sqrt());
    let book = |t: f64| 1.0 - (-decay * t).exp() * ((ring * t).cos() + (decay - p / lag) / ring * (ring * t).sin());
    let worst = |step: f64| {
        let (mut state, mut y, mut worst) = (PidState::default(), 0.0_f64, 0.0_f64);
        for k in 0..(3.0 / step).round() as usize {
            worst = worst.max((y - book(k as f64 * step)).abs());
            let u = pid.step(&mut state, 1.0, y, Duration::from_secs(step)).unwrap();
            y = u + (y - u) * (-step / lag).exp();
        }
        worst
    };
    let (rough, fine) = (worst(1e-2), worst(1e-3));
    println!("off by {rough:.5} at 100 Hz and {fine:.5} at 1 kHz");
    assert!(fine < 0.003 && rough / fine > 8.0);
}

#[test]
fn a_limit_does_not_wind_it_up() {
    // A heavy thing with a weak motor: at the limit for most of the way.
    let run = |held: bool| {
        let pid = Pid { p: 4.0, i: 4.0, d: 3.0, limits: [-1.0, 1.0], ..Default::default() };
        let free = Pid { limits: [-f64::INFINITY, f64::INFINITY], ..pid };
        let (mut state, mut x, mut v, mut most) = (PidState::default(), 0.0_f64, 0.0_f64, 0.0_f64);
        for _ in 0..20_000 {
            let u = if held { pid.step(&mut state, 2.0, x, MS) } else { free.step(&mut state, 2.0, x, MS) }.unwrap().clamp(-1.0, 1.0);
            v += u * 1e-3;
            x += v * 1e-3;
            most = most.max(x);
        }
        (most - 2.0, (x - 2.0).abs())
    };
    let (held, free) = (run(true), run(false));
    println!("overshoot {:.3} m held and {:.3} m wound up, {:.1e} m off in the end", held.0, free.0, held.1);
    assert!(held.0 < free.0 * 0.5 && held.1 < 1e-3);
}

#[test]
fn a_new_target_gives_no_kick_and_an_angle_turns_the_short_way() {
    let pid = Pid { p: 0.0, d: 1.0, smoothing: 0.02, angle: true, ..Default::default() };
    let mut state = PidState::default();
    assert_eq!(pid.step(&mut state, 0.0, 3.1, MS).unwrap(), 0.0);
    assert_eq!(pid.step(&mut state, 1.0, 3.1, MS).unwrap(), 0.0);
    // Past half a turn the measurement jumps by nearly a whole one, and the speed does not.
    let mut last = 0.0;
    for k in 1..200 { last = pid.step(&mut state, 0.0, wrap_angle(3.1 + f64::from(k) * 1e-3), MS).unwrap() }
    assert!((last + 1.0).abs() < 1e-3, "{last}");
    let p = Pid { p: 1.0, angle: true, ..Default::default() };
    assert!((p.step(&mut PidState::default(), -3.0, 3.0, MS).unwrap() - (std::f64::consts::TAU - 6.0)).abs() < 1e-12);
}

#[test]
fn smoothing_does_not_depend_on_the_rate_and_errors_leave_no_trace() {
    let pid = Pid { p: 0.0, d: 1.0, smoothing: 0.1, ..Default::default() };
    let after = |parts: i64| {
        let mut state = PidState::default();
        let mut out = pid.step(&mut state, 0.0, 0.0, MS).unwrap();
        for k in 1..=parts { out = pid.step(&mut state, 0.0, 0.2 * k as f64 / parts as f64, Duration::from_nanos(200_000_000 / parts)).unwrap() }
        out
    };
    let exact = -(1.0 - (-2.0_f64).exp());
    for parts in [1, 8, 400] { assert!((after(parts) - exact).abs() < 1e-12) }

    let mut state = PidState::default();
    let i = Pid { i: 1.0, ..Default::default() };
    i.step(&mut state, 1.0, 0.5, MS).unwrap();
    let before = state;
    assert_eq!(i.step(&mut state, 1.0, f64::NAN, MS), Err(Error::NotFinite));
    assert_eq!(i.step(&mut state, 1.0, 0.5, Duration::from_millis(-1)), Err(Error::Backwards));
    assert_eq!(state, before);
}

fn random<const R: usize, const C: usize>(rng: &mut Rng, size: f64) -> Matrix<f64, R, C> { Matrix::from_fn(|_, _| rng.gaussian(0.0, size)) }

/// The gain solves its equation, costs what it says, and no gain near it costs less.
#[test]
fn no_other_gain_costs_less() {
    let mut rng = Rng::new(1);
    let (mut held, mut worst) = (0, 0.0_f64);
    for round in 0..500 {
        let model = Linear { a: random::<4, 4>(&mut rng, 0.7), b: random::<4, 2>(&mut rng, 1.0) };
        let half: Matrix<f64, 4, 4> = random(&mut rng, 1.0);
        let (q, r) = (half * half.transpose(), price([1.0 + rng.uniform::<f64>(), 0.5]));
        let lqr = Lqr::new(&model, &q, &r).unwrap();
        held += 1;
        // The cost to come P is that of the gain itself: P = Q + KᵀRK + (A − BK)ᵀP(A − BK).
        let cost = |gain: &Matrix<f64, 2, 4>| {
            let (mut step, mut p) = (model.a - model.b * gain, q + gain.transpose() * r * gain);
            for _ in 0..60 { (p, step) = (p + step.transpose() * p * step, step * step) }
            p
        };
        let p = cost(&lqr.gain);
        let shared = model.b.transpose() * p;
        let again = (r + shared * model.b).try_inverse().unwrap() * shared * model.a;
        worst = worst.max((again - lqr.gain).norm() / lqr.gain.norm());
        let near = lqr.gain + random::<2, 4>(&mut rng, 1e-3);
        let more = cost(&near) - p;
        assert!(more.symmetric_eigenvalues().min() > -1e-9 * p.norm(), "round {round}");
    }
    println!("{held} random systems, gains off by at most {worst:.1e}");
    assert!(worst < 1e-7);
}

#[test]
fn it_says_when_nothing_can_hold_it() {
    let one = |a: f64, b: f64, q: f64, r: f64| -> Result<f64> { Lqr::<1, 1>::new(&Linear { a: [[a]].into(), b: [[b]].into() }, &[[q]].into(), &[[r]].into()).map(|lqr| lqr.gain[0]) };
    // One number has a closed form.
    let (a, b, q, r) = (1.2_f64, 0.5, 2.0, 0.3);
    let half = (b * b * q + a * a * r - r) / 2.0;
    let p = (half + (half * half + b * b * q * r).sqrt()) / (b * b);
    assert!((one(a, b, q, r).unwrap() - a * b * p / (r + b * b * p)).abs() < 1e-14);
    assert_eq!(one(1.2, 0.0, 1.0, 1.0), Err(Error::CannotHold)); // the push does nothing
    assert_eq!(one(1.2, 1.0, 0.0, 1.0), Err(Error::CannotHold)); // falling costs nothing
    assert_eq!(one(0.5, 1.0, 0.0, 1.0), Ok(0.0)); //               and here it falls to rest by itself
    assert_eq!(one(1.2, 1.0, 1.0, 0.0), Err(Error::BadPrice));
    assert_eq!(one(f64::NAN, 1.0, 1.0, 1.0), Err(Error::NotFinite));
}

#[test]
fn a_model_in_rates_becomes_one_in_steps() {
    // Something that slides, and something that turns.
    let dt = Duration::from_millis(300);
    let slide = Linear::<2, 1>::from_rates(&[[0.0, 0.0], [1.0, 0.0]].into(), &[[0.0, 1.0]].into(), dt);
    assert!((slide.a - Matrix::from([[1.0, 0.0], [0.3, 1.0]])).norm() < 1e-15 && (slide.b - Matrix::from([[0.045, 0.3]])).norm() < 1e-15);
    let w = 40.0_f64;
    let turn = Linear::<2, 1>::from_rates(&[[0.0, w], [-w, 0.0]].into(), &[[1.0, 0.0]].into(), dt);
    let (s, c) = (w * 0.3).sin_cos();
    assert!((turn.a - Matrix::from([[c, s], [-s, c]])).norm() < 1e-13);
    assert!((turn.b - Matrix::from([[s / w, (1.0 - c) / w]])).norm() < 1e-14);
}
