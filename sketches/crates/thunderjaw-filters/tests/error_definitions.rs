#![allow(dead_code)]
#[path = "error_state.rs"] mod e;
use e::*;
use thunderjaw_core::*;
use thunderjaw_filters::error_state::{Belief, MeasurementModel, MotionModel, State};
use thunderjaw_filters::*;

/// K = 0: the usual error, rotation in the body's axes and nothing turned along. 1: a turn takes
/// place and velocity along. 2: velocity only, which is what Navigation does. 3: rotation in the
/// world's axes and nothing turned along.
#[derive(Clone, Copy)] struct V<const K: usize>(Navigation);
impl<const K: usize> State<15> for V<K> {
    fn plus(&self, c: &Vector<f64, 15>) -> Self {
        if K == 0 {
            let part = |at: usize| c.fixed_rows::<3>(at).into_owned();
            let s = &self.0;
            return V(Navigation { pose: Transform3::new(s.pose.rotation * Rotation::from_scaled_axis(part(3)), s.pose.translation + part(0)), velocity: s.velocity + part(6), gyro_bias: s.gyro_bias + part(9), accelerometer_bias: s.accelerometer_bias + part(12) });
        }
        let part = |at: usize| c.fixed_rows::<3>(at).into_owned();
        let turn = Rotation::from_scaled_axis(part(3));
        let p = if K == 1 { turn * self.0.pose.translation } else { self.0.pose.translation };
        let v = if K <= 2 { turn * self.0.velocity } else { self.0.velocity };
        V(Navigation { pose: Transform3::new(turn * self.0.pose.rotation, p + part(0)), velocity: v + part(6), gyro_bias: self.0.gyro_bias + part(9), accelerometer_bias: self.0.accelerometer_bias + part(12) })
    }
    fn minus(&self, from: &Self) -> Vector<f64, 15> {
        if K == 0 {
            let mut c = self.0.minus(&from.0);
            c.fixed_rows_mut::<3>(3).copy_from(&(from.0.pose.rotation.inverse() * self.0.pose.rotation).scaled_axis());
            c.fixed_rows_mut::<3>(6).copy_from(&(self.0.velocity - from.0.velocity));
            return c;
        }
        let turn = self.0.pose.rotation * from.0.pose.rotation.inverse();
        let p = if K == 1 { turn * from.0.pose.translation } else { from.0.pose.translation };
        let v = if K <= 2 { turn * from.0.velocity } else { from.0.velocity };
        let mut c = Vector::<f64, 15>::zeros();
        for (at, x) in [(0, self.0.pose.translation - p), (3, turn.scaled_axis()), (6, self.0.velocity - v), (9, self.0.gyro_bias - from.0.gyro_bias), (12, self.0.accelerometer_bias - from.0.accelerometer_bias)] { c.fixed_rows_mut::<3>(at).copy_from(&x); }
        c
    }
}
struct M<S>(S);
impl<const K: usize> MotionModel<V<K>, 15> for M<Inertial> {
    type Control = ImuSample;
    fn predict(&self, s: &V<K>, c: &ImuSample, dt: Duration) -> V<K> { V(self.0.predict(&s.0, c, dt)) }
    fn process_noise(&self, s: &V<K>, c: &ImuSample, dt: Duration) -> Matrix<f64, 15, 15> {
        // noise in the plain coordinates, taken over by the slope between the two
        let q = self.0.process_noise(&s.0, c, dt);
        let j = carry::<K>(&s.0);
        j * q * j.transpose()
    }
}
/// How the plain change comes out as a change of kind K.
fn carry<const K: usize>(s: &Navigation) -> Matrix<f64, 15, 15> {
    let mut j = Matrix::<f64, 15, 15>::zeros();
    for i in 0..15 { let mut c = Vector::<f64, 15>::zeros(); c[i] = 1e-6; let r = V::<K>(s.plus(&c)).minus(&V(s.plus(&-c))) / 2e-6; j.set_column(i, &r); }
    j
}
impl<const K: usize, Z: MeasurementModel<Navigation, 15, 3>> MeasurementModel<V<K>, 15, 3> for M<Z> {
    fn predict(&self, s: &V<K>) -> Vector<f64, 3> { self.0.predict(&s.0) }
    fn noise(&self) -> Matrix<f64, 3, 3> { self.0.noise() }
}

fn go<const K: usize>(name: &str, flights: &[Flight], spread: f64, wheels: Option<f64>) {
    let (mut all, mut place, mut turn, mut count) = (0.0, 0.0_f64, 0.0_f64, 0.0_f64);
    let mut rng = Rng::new(9);
    let v = |rng: &mut Rng, d: f64| Vector3::from_fn(|_, _| rng.gaussian(0.0, d));
    for f in flights {
        let model = Inertial::<f64>::default();
        let mean = |g: fn(&ImuSample) -> Vector3<f64>| f.imu[..200].iter().map(g).sum::<Vector3<f64>>() / 200.0;
        let rest = ImuSample { angular_velocity: mean(|r| r.angular_velocity), acceleration: mean(|r| r.acceleration) };
        let truth = f.truth[199].0;
        let near = truth.to_planar().angle + rng.gaussian(0.0, spread);
        let first = PositionFix { position: Point3::from(truth.translation + v(&mut rng, 1.0)), covariance: Matrix::identity() };
        let plain = model.at_rest(&rest, &first, near, spread);
        let j = carry::<K>(&plain.state);
        let mut b = Belief { state: V::<K>(plain.state), covariance: j * plain.covariance * j.transpose() };
        for i in 200..f.imu.len() {
            ErrorStateEkf.predict(&mut b, &M(model), &f.imu[i], Duration::from_millis(10)).unwrap();
            if let Some(fix) = &f.gps[i] { let (z, r) = Antenna::of(fix, ARM.into()); let old = b; ErrorStateEkf.update(&mut b, &M(z), &r).unwrap(); if reset() { fix_up(&old, &mut b); } }
            if let (Some(extra), Some(w)) = (wheels, &f.wheels[i]) {
                let (mut z, r) = BodyVelocity::of(w); z.covariance += Matrix::identity() * extra * extra;
                ErrorStateEkf.update(&mut b, &M(z), &r).unwrap();
            }
            if i >= 1200 {
                let there = V::<K>(Navigation { pose: f.truth[i].0, velocity: f.truth[i].1, ..b.state.0 });
                let off = there.minus(&b.state).fixed_rows::<9>(0).into_owned();
                let p = b.covariance.fixed_view::<9, 9>(0, 0).into_owned();
                let Some(root) = p.cholesky() else { println!("broken"); return };
                all += off.dot(&root.solve(&off));
                place += (f.truth[i].0.translation - b.state.0.pose.translation).norm_squared();
                turn += (f.truth[i].0.rotation.inverse() * b.state.0.pose.rotation).angle().powi(2); count += 1.0;
            }
        }
    }
    println!("{name} spread {spread} wheels {wheels:?} kind {K}: {:.3} m {:.4} rad surprise {:.1} of 9", (place / count).sqrt(), (turn / count).sqrt(), all / count);
}

fn all(fly: bool, spread: f64, wheels: Option<f64>) {
    let flights: Vec<_> = (0..16).map(|seed| run(seed, 40, fly, true)).collect();
    let name = if fly { "quad" } else { "rover" };
    go::<0>(name, &flights, spread, wheels); go::<1>(name, &flights, spread, wheels); go::<2>(name, &flights, spread, wheels); go::<3>(name, &flights, spread, wheels);
}
thread_local! { static RESET: std::cell::Cell<bool> = const { std::cell::Cell::new(false) }; }
fn reset() -> bool { RESET.with(|r| r.get()) }
fn fix_up<const K: usize>(old: &Belief<V<K>, 15>, b: &mut Belief<V<K>, 15>) {
    let c = b.state.minus(&old.state);
    let mut g = Matrix::<f64, 15, 15>::zeros();
    for i in 0..15 { let mut e = Vector::<f64, 15>::zeros(); e[i] = 1e-5; let up = old.state.plus(&(c + e)).minus(&b.state); let down = old.state.plus(&(c - e)).minus(&b.state); g.set_column(i, &((up - down) / 2e-5)); }
    b.covariance = g * b.covariance * g.transpose();
    b.covariance = (b.covariance + b.covariance.transpose()) * 0.5;
}
fn some(fly: bool, spread: f64, wheels: Option<f64>, away: f64, runs: u64) {
    let mut flights: Vec<_> = (100..100 + runs).map(|seed| run(seed, 40, fly, true)).collect();
    let shift = Vector3::new(away, -away, 0.0);
    for f in &mut flights { for t in &mut f.truth { t.0.translation += shift; } for g in f.gps.iter_mut().flatten() { g.position += shift; } }
    let name = format!("{} {away} m away", if fly { "quad" } else { "rover" });
    go::<0>(&name, &flights, spread, wheels); go::<1>(&name, &flights, spread, wheels); go::<2>(&name, &flights, spread, wheels);
}
fn resets(fly: bool, spread: f64, wheels: Option<f64>) {
    let flights: Vec<_> = (100..124).map(|seed| run(seed, 40, fly, true)).collect();
    for on in [false, true] { RESET.with(|r| r.set(on)); go::<0>(&format!("reset {on} fly {fly}"), &flights, spread, wheels); go::<2>(&format!("reset {on} fly {fly}"), &flights, spread, wheels); }
}
// Experiments behind the choice of error, run by hand: cargo test --test error_definitions -- --ignored --nocapture
#[test] #[ignore] fn quadrotor() { some(true, 0.3, None, 0.0, 30); }
#[test] #[ignore] fn rover() { some(false, 0.3, Some(0.0), 0.0, 30); }
#[test] #[ignore] fn far_away() { some(false, 0.3, Some(0.0), 10_000.0, 16); }
#[test] #[ignore] fn with_a_reset_of_the_covariance() { resets(true, 0.5, None); }
