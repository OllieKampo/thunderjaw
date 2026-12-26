//! The balancing demo of 0.4.0: a cart-pole held upright from noisy encoders, then shoved.
use thunderjaw_control::{Linear, Lqr, Pid, PidState, price};
use thunderjaw_core::{Action, Angles, Duration, Float, Gaussian, JointCommand, Matrix, Rng, Transform3, Vector};
use thunderjaw_filters::{Ekf, Filter, MeasurementModel, MotionModel};
use thunderjaw_sim::{CartPole, JointEncoders, Pendulum, Plant, Robot, Scene, Sensor, Standing, World};

const DT: Duration = Duration::from_millis(10);
const MS: Duration = Duration::from_millis(1);

/// What the filter believes about the cart-pole: the same equations, and a push that is a little off.
struct Moves<T: Float>(CartPole<T>);
impl<T: Float> MotionModel<4, T> for Moves<T> {
    type Control = T;
    fn predict(&self, state: &Vector<T, 4>, push: &T, dt: Duration) -> Vector<T, 4> { self.0.after(state, *push, dt) }
    fn process_noise(&self, _: &Vector<T, 4>, _: &T, dt: Duration) -> Matrix<T, 4, 4> {
        let dt = dt.as_secs::<T>();
        Matrix::from_diagonal(&Vector::from([0.0, 0.0, 0.02, 0.1].map(|v| T::lit(v) * dt)))
    }
    fn angles(&self) -> Angles { CartPole::<T>::ANGLES }
}

struct Encoders<T: Float>(JointEncoders<T>);
impl<T: Float> MeasurementModel<4, 4, T> for Encoders<T> {
    fn predict(&self, state: &Vector<T, 4>) -> Vector<T, 4> { *state }
    fn noise(&self) -> Matrix<T, 4, 4> {
        let (count, speed) = (self.0.resolution.powi(2) / T::lit(12.0), self.0.velocity_noise.powi(2));
        Matrix::from_diagonal(&Vector::from([count, count, speed, speed]))
    }
    fn angles(&self) -> Angles { CartPole::<T>::ANGLES }
}

fn lqr<T: Float>(plant: &CartPole<T>) -> Lqr<4, 1, T> {
    let model = Linear::around(|x, u: &Vector<T, 1>| plant.after(x, u[0], DT), &Vector::zeros(), &Vector::zeros(), CartPole::<T>::ANGLES);
    let off = price([0.2, 0.1, 0.5, 0.5].map(T::lit)); // m, rad, m/s, rad/s
    Lqr::new(&model, &off, &price([T::lit(3.0)])).unwrap().with_angles(CartPole::<T>::ANGLES)
}

/// The furthest lean that is brought back, by halving.
fn furthest<T: Float>(run: impl Fn(T) -> bool) -> T {
    let (mut low, mut high) = (T::zero(), T::lit(1.5));
    for _ in 0..12 { let mid = (low + high) * T::lit(0.5); if run(mid) { low = mid } else { high = mid } }
    low
}

fn holds<T: Float>() {
    let plant = CartPole::<T>::default();
    let lqr = lqr(&plant);
    let run = |lean: T| {
        let mut state = Vector::from([T::zero(), lean, T::zero(), T::zero()]);
        for _ in 0..2000 {
            let push = lqr.push(&state, &Vector::zeros())[0];
            for _ in 0..10 { state = plant.after(&state, push, MS) }
        }
        state.norm() < T::lit(1e-3)
    };
    let far = furthest(run);
    println!("{} comes back from a lean of {far} rad", std::any::type_name::<T>());
    assert!(far > T::lit(0.5));
}
#[test]
fn lqr_brings_it_back() { holds::<f64>(); holds::<f32>() }

/// Twenty seconds from noisy encoders, with a shove half way. Gives the largest lean and the
/// furthest the cart went after the first five seconds, or `None` once the pole has fallen.
fn demo(seed: u64, filtered: bool, mut push: impl FnMut(&Vector<f64, 4>) -> f64) -> Option<(f64, f64)> {
    let truth = CartPole { cart: 1.05, pole: 0.11, cart_friction: 0.1, pole_friction: 0.002, ..Default::default() };
    let mut robot = Standing::new(truth, Transform3::identity(), Vector::from([0.0, 0.15, 0.0, 0.0]));
    let encoders = JointEncoders { resolution: std::f64::consts::TAU / 1024.0, velocity_noise: 0.2 };
    let (moves, reads, world) = (Moves(CartPole::default()), Encoders(encoders.clone()), World::new());
    let mut belief = Gaussian { mean: Vector::zeros(), covariance: Matrix::from_diagonal(&Vector::from([0.1, 0.1, 0.1, 0.1])) };
    let (mut rng, mut last, mut most) = (Rng::new(seed), 0.0, (0.0_f64, 0.0_f64));
    for i in 0..2000 {
        let scene = Scene { world: &world, robot: &robot, targets: &[], movers: &[], landmarks: &[], body_to_sensor: Transform3::identity(), time: Default::default(), interval: DT };
        let seen = encoders.sense(&mut (), &scene, &mut rng, None).unwrap().unwrap();
        let seen = Vector::from([seen.positions[0], seen.positions[1], seen.velocities[0], seen.velocities[1]]);
        Ekf.predict(&mut belief, &moves, &last, DT).unwrap();
        Ekf.update(&mut belief, &reads, &seen).unwrap();
        last = push(if filtered { &belief.mean } else { &seen }).clamp(-10.0, 10.0);
        robot.command(&Action::Joints(JointCommand::Torques(vec![last, 0.0]))).unwrap();
        for _ in 0..10 { robot.advance(&world, MS).unwrap(); }
        if i == 1000 { robot.state[2] += 0.5; robot.state[3] += 1.0 }
        if i > 500 { most = (most.0.max(robot.state[1].abs()), most.1.max(robot.state[0].abs())) }
        if robot.state[1].abs() > 1.0 { return None }
    }
    Some(most)
}

#[test]
fn the_demo_holds_and_pid_loses_the_cart() {
    let lqr = lqr(&CartPole::default());
    for filtered in [true, false] {
        let runs: Vec<_> = (0..100).filter_map(|seed| demo(seed, filtered, |x| lqr.push(x, &Vector::zeros())[0])).collect();
        let most = runs.iter().fold((0.0_f64, 0.0_f64), |a, b| (a.0.max(b.0), a.1.max(b.1)));
        println!("LQR {}: {} of 100 stay up, lean {:.3} rad, cart {:.3} m", if filtered { "with the filter" } else { "straight from the encoders" }, runs.len(), most.0, most.1);
        if filtered { assert!(runs.len() == 100 && most.1 < 1.0) }
    }
    let pid = Pid { p: 40.0, i: 0.0, d: 8.0, limits: [-10.0, 10.0], ..Default::default() };
    for i in [0.0, 40.0] {
        let runs: Vec<_> = (0..100).filter_map(|seed| {
            let mut state = PidState::default();
            demo(seed, true, |x| -Pid { i, ..pid }.step(&mut state, 0.0, x[1], DT).unwrap())
        }).collect();
        let least = runs.iter().fold(f64::INFINITY, |a, b| a.min(b.1));
        let most = runs.iter().fold(0.0_f64, |a, b| a.max(b.1));
        let lean = runs.iter().fold(0.0_f64, |a, b| a.max(b.0));
        println!("PID on the lean, i {i}: {} of 100 stay up, lean {lean:.3} rad, cart {least:.1} to {most:.1} m away", runs.len());
        assert!(least > 5.0);
    }
}

#[test]
fn a_pendulum_is_held_by_either() {
    let rod = Pendulum::<f64>::default();
    // Held 0.3 rad off upright, where its weight pulls all the time: only the integral, or a push
    // that is known beforehand, brings it all the way.
    let target = 0.3;
    let weight = -rod.mass * thunderjaw_core::GRAVITY * 0.5 * rod.length * f64::sin(target);
    let ends = |pid: Pid, known: f64| {
        let (mut state, mut run) = (Vector::from([0.0, 0.0]), PidState::default());
        for _ in 0..500 {
            let push = pid.step_on(&mut run, target, state[0], known, DT).unwrap();
            for _ in 0..10 { state = rod.after(&state, push, MS) }
        }
        state[0] - target
    };
    let pd = Pid { p: 30.0, i: 0.0, d: 5.0, limits: [-10.0, 10.0], ..Default::default() };
    let (alone, integral, known) = (ends(pd, 0.0), ends(Pid { i: 40.0, ..pd }, 0.0), ends(pd, weight));
    println!("off by {alone:.4} rad with PD, {integral:.1e} with the integral, {known:.1e} with its weight known");
    assert!(alone > 0.03 && integral.abs() < 1e-6 && known.abs() < 1e-6);
}
