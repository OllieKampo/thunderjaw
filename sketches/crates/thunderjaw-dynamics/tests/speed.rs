//! What a step costs, how long it may be, and what each choice in the integrator is worth.
mod common;
use common::{Trot, any_state, loose, quadruped, standing};
use std::sync::Arc;
use thunderjaw_dynamics::contact::{ContactSolver, Impulses, Soft};
use std::hint::black_box;
use std::time::Instant;
use thunderjaw_core::{Duration, Float, Rng, Transform3, Twist3, Vector3};
use thunderjaw_dynamics::*;

fn nanos(count: u32, mut f: impl FnMut()) -> f64 {
    let mut best = f64::INFINITY;
    for _ in 0..20 {
        let begin = Instant::now();
        for _ in 0..count / 20 { f() }
        best = best.min(begin.elapsed().as_secs_f64() * 1e9 / f64::from(count / 20));
    }
    best
}

fn cost<T: Float>(name: &str, body: &ArticulatedBody<T>) {
    let mut scratch = Scratch::default();
    let state = any_state(body, &mut Rng::new(1));
    let n = body.links().len();
    let (torques, ms) = (vec![T::zero(); n], Duration::from_millis(1));
    let look = nanos(200_000, || { black_box(body.look(black_box(&state), &mut scratch).unwrap()); });
    let forward = nanos(200_000, || { black_box(body.look(black_box(&state), &mut scratch).unwrap().forward_dynamics(&torques, &[]).unwrap()); });
    let still = Acceleration { base: Twist3::zero(), joints: torques.clone() };
    let inverse = nanos(200_000, || { black_box(body.look(black_box(&state), &mut scratch).unwrap().inverse_dynamics(&still, &[]).unwrap()); });
    let matrix = nanos(200_000, || { black_box(body.look(black_box(&state), &mut scratch).unwrap().mass_matrix()); });
    let mut moving = body.at_rest(Transform3::identity());
    let step = nanos(200_000, || { body.step(&mut moving, &torques, &[], ms, &mut scratch).unwrap() });
    println!("{name}, {} freedoms, {}: places {look:.0} ns, with ABA {forward:.0}, with RNEA {inverse:.0}, with CRBA {matrix:.0}, a whole step {step:.0}", body.freedoms(), core::any::type_name::<T>());
}

#[test]
#[ignore = "measures"]
fn what_a_step_costs() {
    let body = quadruped().body;
    cost("quadruped", &body);
    cost("quadruped", &body.cast::<f32>());
    let mut arm = ArticulatedBody::<f64>::new("arm", Base::Fixed).unwrap();
    for i in 0..7 {
        let place = Transform3::from_translation(0.0, 0.0, if i == 0 { 0.0 } else { 0.2 });
        let joint = Joint::revolute(&format!("j{i}"), if i % 2 == 0 { Vector3::z() } else { Vector3::y() });
        arm.add(Link { name: format!("l{i}"), parent: (i as usize).checked_sub(1), place, joint, inertia: Inertia::capsule(1.0, 0.04, 0.2) }).unwrap();
    }
    cost("arm", &arm);
}

/// A pull towards a posture and damping at every joint, in the air. The damping is the joint's
/// own, or a torque that is worked out from the speed before the step.
fn holds(rotor: f64, stiff: f64, damping: f64, own: bool, micros: i64) -> bool {
    let mut body = quadruped().body;
    for i in 0..12 { body.change_joint(i, |joint| (joint.damping, joint.rotor_inertia) = (if own { damping } else { 0.0 }, rotor)) }
    let (mut scratch, dt) = (Scratch::default(), Duration::from_nanos(micros * 1000));
    let mut state = any_state(&body, &mut Rng::new(2));
    let mut torques = [0.0; 12];
    for _ in 0..5_000_000 / micros {
        for ((t, p), v) in torques.iter_mut().zip(&state.positions).zip(&state.velocities) { *t = -stiff * p - if own { 0.0 } else { damping * v } }
        if body.step(&mut state, &torques, &[], dt, &mut scratch).is_err() { return false }
    }
    state.velocities.iter().all(|v| v.abs() < 1.0) && state.positions.iter().all(|p| p.abs() < 0.2)
}

#[test]
#[ignore = "measures"]
fn how_long_a_step_may_be() {
    println!("largest step that settles, for a joint pulled with 30 N·m/rad:");
    for rotor in [0.0, 0.002, 0.01] {
        for damping in [0.05, 0.5, 2.0] {
            let largest = |own| (1..=80).map(|i| i * 250).take_while(|&us| holds(rotor, 30.0, damping, own, us)).last().unwrap_or(0) as f64 / 1000.0;
            println!("rotor {rotor:5} kg·m², damping {damping:4}: {:5} ms with the joint's own damping, {:5} ms as a torque", largest(true), largest(false));
        }
    }
}

/// The base's velocity carried on along its own axes instead of the world's.
fn own_axes(body: &ArticulatedBody, state: &mut State, dt: f64, scratch: &mut Scratch) {
    let a = body.look(state, scratch).unwrap().forward_dynamics(&vec![0.0; body.links().len()], &[]).unwrap().clone();
    let twist = Twist3::from_vector(&(state.twist.to_vector() + a.base.to_vector() * dt));
    state.twist = twist;
    state.pose = state.pose.plus(&(twist * dt));
    for ((p, v), a) in state.positions.iter_mut().zip(&mut state.velocities).zip(&a.joints) { *v += a * dt; *p += *v * dt }
}

#[test]
#[ignore = "measures"]
fn how_well_energy_and_momentum_are_kept() {
    let body = loose(&quadruped().body);
    for hz in [500, 1000, 2000, 4000] {
        for own in [false, true] {
            let (mut worst, mut push, mut spin, runs) = (0.0_f64, 0.0_f64, 0.0_f64, 20);
            for seed in 0..runs {
                let mut scratch = Scratch::default();
                let mut state = any_state(&body, &mut Rng::new(seed));
                let mut now = |state: &State| { let now = body.look(state, &mut scratch).unwrap(); (now.kinetic_energy(), now.potential_energy(), now.momentum()) };
                let (kinetic, potential, start) = now(&state);
                let mut other = Scratch::default();
                for _ in 0..hz {
                    if own { own_axes(&body, &mut state, 1.0 / f64::from(hz), &mut other) } else { body.step(&mut state, &[0.0; 12], &[], Duration::from_hz(hz), &mut other).unwrap() }
                }
                let (k, p, end) = now(&state);
                worst = worst.max(((k + p - kinetic - potential) / kinetic).abs());
                push = push.max((end.force - start.force + Vector3::z() * 9.81 * body.mass()).norm() / start.force.norm());
                spin = spin.max((end.torque - start.torque).norm() / start.torque.norm());
            }
            println!("{hz} Hz, along the {} axes: after 1 s energy is off by at most {:.2} %, momentum by {:.3} %, spin by {:.2} %", if own { "body's " } else { "world's" }, worst * 100.0, push * 100.0, spin * 100.0);
        }
    }
}

/// Two links that swing under gravity with nothing to slow them down, which is chaotic. Euler as
/// it is, and the midpoint rule, which looks twice in every step.
#[test]
#[ignore = "measures"]
fn what_a_second_look_is_worth() {
    let mut body = ArticulatedBody::new("ceiling", Base::Fixed).unwrap();
    let rod = Inertia::capsule(1.0, 0.03, 0.4).moved(&Transform3::from_translation(0.0, 0.0, -0.2));
    for (name, parent, z) in [("upper", None, 0.0), ("lower", Some(0), -0.4)] {
        body.add(Link { name: name.into(), parent, place: Transform3::from_translation(0.0, 0.0, z), joint: Joint::revolute(name, Vector3::y()), inertia: rod }).unwrap();
    }
    for hz in [500, 1000, 4000] {
        for midpoint in [false, true] {
            let (mut scratch, h) = (Scratch::default(), 1.0 / f64::from(hz));
            let mut state = body.at_rest(Transform3::identity());
            state.positions = vec![2.0, 1.0];
            let mut energy = |state: &State| { let now = body.look(state, &mut scratch).unwrap(); now.kinetic_energy() + now.potential_energy() };
            let (start, mut worst, mut other) = (energy(&state), 0.0_f64, Scratch::default());
            for _ in 0..60 * hz {
                if midpoint {
                    let a = body.look(&state, &mut other).unwrap().forward_dynamics(&[0.0; 2], &[]).unwrap().joints.clone();
                    let mut half = state.clone();
                    for i in 0..2 { (half.positions[i], half.velocities[i]) = (state.positions[i] + state.velocities[i] * h / 2.0, state.velocities[i] + a[i] * h / 2.0) }
                    let a = body.look(&half, &mut other).unwrap().forward_dynamics(&[0.0; 2], &[]).unwrap().joints.clone();
                    for i in 0..2 { state.positions[i] += half.velocities[i] * h; state.velocities[i] += a[i] * h }
                } else {
                    body.step(&mut state, &[0.0; 2], &[], Duration::from_hz(hz), &mut other).unwrap();
                }
                worst = worst.max((energy(&state) - start).abs());
            }
            println!("{hz} Hz, {}: energy off by at most {worst:.4} J in 60 s, of the 12.2 J it swings with", if midpoint { "midpoint" } else { "Euler" });
        }
    }
}

/// Two seconds of standing, landing from 30 cm and trotting, with both solvers and two stiffnesses.
#[test]
#[ignore = "measures"]
fn how_long_a_step_may_be_on_its_feet() {
    let solvers: [(&str, Arc<dyn ContactSolver<f64>>); 2] = [("hard", Arc::new(Impulses::default())), ("soft", Arc::new(Soft::default()))];
    for (name, solver) in solvers {
        for stiffness in [25.0, 100.0] {
            for micros in [500, 1000, 2000, 4000, 8000, 10_000, 20_000] {
                let (mut machine, stand) = standing(stiffness);
                machine.contact = solver.clone();
                let (dt, mut scratch) = (Duration::from_nanos(micros * 1000), Scratch::default());
                let steps = 2_000_000 / micros;
                let [stood, landed, trotted] = [(0.0, false), (0.3, false), (0.0, true)].map(|(drop, go)| {
                    let (mut start, mut gait) = (stand.clone(), Trot::new(machine.body(), &stand, 0.25));
                    start.pose.translation.z += drop;
                    let mut motion = Motion::new(start);
                    let mut deepest = 0.0_f64;
                    for i in 0..steps {
                        let order = gait.at(if go { i as f64 * micros as f64 * 1e-6 } else { 0.0 }, machine.body(), &mut scratch);
                        let order = if go { order } else { common::targets(&stand.positions) };
                        if machine.step(&mut motion, &order, &[], &Floor::default(), dt, &mut scratch).is_err() { return "breaks".into() }
                        deepest = motion.contacts.iter().fold(deepest, |deep, contact| deep.max(-contact.gap));
                    }
                    let up = (motion.state.pose.rotation * Vector3::z()).z;
                    let moving = motion.state.velocities.iter().fold(0.0_f64, |most, v| most.max(v.abs()));
                    if up < 0.9 { "falls".into() } else if go { format!("{:.2} m", motion.state.pose.translation.x) } else { format!("{:.1} mm in, {moving:.0e} rad/s", deepest * 1e3) }
                });
                println!("{name}, gains {stiffness}, {:>4} ms: stands {stood}, lands {landed}, trots {trotted}", micros as f64 * 1e-3);
            }
        }
    }
}
