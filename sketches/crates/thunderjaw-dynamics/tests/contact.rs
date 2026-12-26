mod common;
use common::*;
use std::sync::Arc;
use thunderjaw_core::*;
use thunderjaw_dynamics::contact::{ContactSolver, Impulses, Soft};
use thunderjaw_dynamics::{Error, *};

const G: f64 = 9.81;
fn solvers() -> [Arc<dyn ContactSolver<f64>>; 2] { [Arc::new(Impulses::default()), Arc::new(Soft::default())] }
fn floor() -> Floor { Floor::default() }
fn none() -> JointCommand { JointCommand::Torques(vec![]) }

/// One solid thing by itself.
fn thing(shape: Shape, friction: f64) -> Machine {
    let inertia = match shape {
        Shape::Box { size } => Inertia::cuboid(2.0, size),
        Shape::Cylinder { radius, height } => Inertia::cylinder(2.0, radius, height),
        Shape::Capsule { radius, height } => Inertia::capsule(2.0, radius, height - 2.0 * radius),
        Shape::Sphere { radius } => Inertia::sphere(2.0, radius),
    };
    let mut body = ArticulatedBody::new("thing", Base::Floating(inertia)).unwrap();
    body.cover(Part { name: "all of it".into(), link: None, solid: Solid::new(shape, Transform3::identity()), friction }).unwrap();
    Machine::new(body)
}

fn energy(machine: &Machine, state: &State, scratch: &mut Scratch) -> f64 {
    let now = machine.body().look(state, scratch).unwrap();
    now.kinetic_energy() + now.potential_energy()
}

#[test]
fn a_robot_lands_and_then_stands_still() {
    for (hard, solver) in [true, false].into_iter().zip(solvers()) {
        for drop in [0.0, 0.3] {
            let (mut machine, mut state) = standing(60.0);
            let order = targets(&state.positions);
            machine.contact = solver.clone();
            state.pose.translation.z += drop;
            let (mut motion, mut scratch, mut deepest) = (Motion::new(state), Scratch::default(), 0.0_f64);
            let mut run = |motion: &mut Motion, steps| for _ in 0..steps {
                machine.step(motion, &order, &[], &floor(), Duration::from_millis(2), &mut scratch).unwrap();
                deepest = motion.contacts.iter().fold(deepest, |deepest, contact| deepest.max(-contact.gap));
            };
            run(&mut motion, 1000);
            let there = motion.state.pose.translation;
            run(&mut motion, 1000);
            let forces: Vec<_> = machine.body().feet().iter().map(|&foot| motion.force_on(foot)).collect();
            let sum = forces.iter().fold(Vector3::zeros(), |sum, force| sum + force);
            let weight = machine.body().mass() * G;
            assert!((sum - Vector3::z() * weight).norm() < 1e-4, "{sum:?} holds up {weight}");
            assert!((forces[0].z - forces[1].z).abs() < 1e-4 && (forces[2].z - forces[3].z).abs() < 1e-4, "{forces:?}");
            let crept = (motion.state.pose.translation - there).norm();
            assert!(crept < if hard { 1e-6 } else { 1e-4 }, "crept {crept}");
            assert!(motion.state.velocities.iter().all(|v| v.abs() < if hard { 1e-6 } else { 1e-4 }));
            assert!(deepest < if hard { 1e-5 } else { 0.03 }, "sank {deepest} in");
        }
    }
}

#[test]
fn friction_holds_a_box_until_the_slope_is_too_steep() {
    // The floor stays level, and gravity leans.
    for (hard, solver) in [true, false].into_iter().zip(solvers()) {
        for (friction, lean) in [(0.5, 0.3), (0.5, 0.45), (0.5, 0.5), (0.5, 0.7), (0.0, 0.2), (1.0, 0.7), (0.2, 1.0_f64)] {
            let mut machine = thing(Shape::Box { size: Vector3::new(0.4, 0.4, 0.1) }, friction);
            machine.contact = solver.clone();
            machine.change(|body| body.gravity = Vector3::new(lean.sin(), 0.0, -lean.cos()) * G);
            let mut motion = Motion::new(machine.body().at_rest(Transform3::from_translation(0.0, 0.0, 0.05)));
            let mut scratch = Scratch::default();
            for _ in 0..500 { machine.step(&mut motion, &none(), &[], &floor(), Duration::from_millis(2), &mut scratch).unwrap() }
            let pull = G * (lean.sin() - friction * lean.cos()).max(0.0);
            let (went, speed) = (motion.state.pose.translation.x, motion.state.twist.linear.x);
            if hard {
                assert!((speed - pull).abs() < 1e-4 * pull.max(1.0) && (went - pull / 2.0).abs() < 0.01 * pull.max(1e-3), "{friction} {lean}: {went} at {speed}, not {pull}");
            } else if pull == 0.0 {
                // Soft friction creeps a little, and it says how much.
                assert!(speed < 0.02, "{friction} {lean}: {speed}");
            }
            let push = motion.contacts.iter().fold(Vector3::zeros(), |sum, contact| sum + contact.force);
            if hard { assert!((push.z - 2.0 * G * lean.cos()).abs() < 1e-3 && push.xy().norm() <= friction * push.z * (1.0 + 1e-9), "{push:?}") }
        }
    }
}

#[test]
fn what_nothing_drives_only_loses_energy() {
    for shape in [Shape::Box { size: Vector3::new(0.3, 0.2, 0.1) }, Shape::Cylinder { radius: 0.1, height: 0.2 }, Shape::Capsule { radius: 0.05, height: 0.3 }, Shape::Sphere { radius: 0.1 }] {
        for millis in [1, 4] {
            let machine = thing(shape, 0.6);
            let mut state = machine.body().at_rest(Transform3::new(Rotation::from_euler_angles(0.5, 0.3, 0.1), Vector3::new(0.0, 0.0, 0.5)));
            state.twist = Twist3 { linear: Vector3::new(1.0, 0.0, 0.0), angular: Vector3::new(2.0, -3.0, 1.0) };
            let (mut motion, mut scratch) = (Motion::new(state), Scratch::default());
            let mut least = energy(&machine, &motion.state, &mut scratch);
            for _ in 0..3000 / millis {
                machine.step(&mut motion, &none(), &[], &floor(), Duration::from_millis(millis), &mut scratch).unwrap();
                let now = energy(&machine, &motion.state, &mut scratch);
                assert!(now < least + 1e-4, "{shape:?} gained {} J at {millis} ms", now - least);
                least = least.min(now);
                assert!(motion.contacts.iter().all(|contact| contact.gap > -1e-3));
            }
        }
    }
}

#[test]
fn a_robot_without_power_falls_in_a_heap() {
    // Every part of it touches, and every joint has its ends.
    let loaded = quadruped();
    let mut machine = loaded.machine();
    let solids: Vec<_> = (0..12).filter(|i| i % 3 > 0).map(|i| (i, Shape::Capsule { radius: 0.01, height: 0.15 })).collect();
    machine.change(|body| {
        body.cover(Part { name: "belly".into(), link: None, solid: Solid::new(Shape::Box { size: Vector3::new(0.28, 0.09, 0.06) }, Transform3::identity()), friction: 0.7 }).unwrap();
        for (link, shape) in solids { body.cover(Part { name: format!("leg {link}"), link: Some(link), solid: Solid::new(shape, Transform3::from_translation(0.0, 0.0, -0.065)), friction: 0.7 }).unwrap(); }
    });
    let (state, order) = (loaded_state(), JointCommand::Torques(vec![0.0; 12]));
    let (mut motion, mut scratch) = (Motion::new(state), Scratch::default());
    let mut least = f64::MAX;
    for _ in 0..1500 {
        machine.step(&mut motion, &order, &[], &floor(), Duration::from_millis(2), &mut scratch).unwrap();
        let now = energy(&machine, &motion.state, &mut scratch);
        assert!(now < least + 1e-3, "gained {}", now - least);
        least = least.min(now);
    }
    let push = motion.contacts.iter().fold(Vector3::zeros(), |sum, contact| sum + contact.force);
    assert!((push.z - machine.body().mass() * G).abs() < 0.05, "{push:?}");
    assert!(motion.state.pose.translation.z > 0.02 && motion.state.pose.translation.z < 0.12, "{:?}", motion.state.pose);
    for (link, position) in machine.body().links().iter().zip(&motion.state.positions) {
        let [low, high] = link.joint.range.unwrap();
        assert!(*position > low - 2e-3 && *position < high + 2e-3, "{} went to {position}", link.joint.name);
    }
}
fn loaded_state() -> State { let mut state = quadruped().postures[0].1.clone(); state.twist.angular.x = 1.0; state }

#[test]
fn a_joint_stops_at_its_end_and_dry_friction_holds() {
    for (hard, solver) in [true, false].into_iter().zip(solvers()) {
        let rod = Inertia::capsule(0.5, 0.01, 0.4).moved(&Transform3::from_translation(0.2, 0.0, 0.0));
        let arm = |joint: Joint| {
            let mut body = ArticulatedBody::new("wall", Base::Fixed).unwrap();
            body.add(Link { name: "rod".into(), parent: None, place: Transform3::identity(), joint, inertia: rod }).unwrap();
            let mut machine = Machine::new(body);
            machine.contact = solver.clone();
            machine
        };
        let run = |machine: &Machine, seconds: f64| {
            let (mut motion, mut scratch) = (Motion::new(machine.body().at_rest(Transform3::identity())), Scratch::default());
            for _ in 0..(seconds * 500.0) as usize { machine.step(&mut motion, &JointCommand::Torques(vec![0.0]), &[], &floor(), Duration::from_millis(2), &mut scratch).unwrap() }
            motion.state
        };
        let level = || Joint::revolute("shoulder", Vector3::y());
        let end = run(&arm(level().range(-1.0, 0.7)), 2.0);
        assert!((end.positions[0] - 0.7).abs() < if hard { 1e-6 } else { 0.01 } && end.velocities[0].abs() < 1e-6, "{end:?}");
        // It takes 0.981 N·m to hold it level.
        let held = run(&arm(level().friction(1.0)), 1.0);
        assert!(held.positions[0].abs() < if hard { 1e-12 } else { 0.05 }, "{held:?}");
        let slips = run(&arm(level().friction(0.9)), 0.2);
        let speeding = (0.5 * G * 0.2 - 0.9) / rod.with(&Inertia::none()).moment.m22.mul_add(1.0, 0.5 * 0.04);
        assert!((slips.velocities[0] / (speeding * 0.2) - 1.0).abs() < 0.05, "{} and not {}", slips.velocities[0], speeding * 0.2);
    }
}

/// As soon as something holds a joint, the next speeds come from the split mass matrix and no
/// longer from the articulated bodies. Friction too weak to matter shows whether both agree.
#[test]
fn both_ways_to_the_next_speeds_agree() {
    let (free, stand) = standing(60.0);
    let mut held = free.clone();
    held.change(|body| for i in 0..12 { body.change_joint(i, |joint| (joint.friction, joint.range) = (1e-13, None)) });
    let mut free = free;
    free.change(|body| for i in 0..12 { body.change_joint(i, |joint| (joint.friction, joint.range) = (0.0, None)) });
    let (mut rng, mut scratch) = (Rng::new(3), Scratch::default());
    for _ in 0..200 {
        let mut state = any_state(free.body(), &mut rng);
        state.pose.translation.z += 10.0;
        let [mut a, mut b] = [Motion::new(state.clone()), Motion::new(state)];
        for (machine, motion) in [(&free, &mut a), (&held, &mut b)] {
            machine.step(motion, &targets(&stand.positions), &[], &floor(), Duration::from_millis(2), &mut scratch).unwrap();
        }
        let apart = a.state.velocities.iter().zip(&b.state.velocities).map(|(a, b)| (a - b).abs()).fold((a.state.twist.linear - b.state.twist.linear).norm(), f64::max);
        assert!(apart < 1e-9, "{apart}");
    }
}

#[test]
fn an_error_leaves_the_motion_alone() {
    let (machine, state) = standing(60.0);
    let (order, mut scratch) = (targets(&state.positions), Scratch::default());
    let mut motion = Motion::new(state);
    for _ in 0..50 { machine.step(&mut motion, &order, &[], &floor(), Duration::from_millis(2), &mut scratch).unwrap() }
    let before = motion.clone();
    let mut step = |order: &JointCommand, pushes: &[Push]| machine.step(&mut motion, order, pushes, &floor(), Duration::from_millis(2), &mut scratch).unwrap_err();
    let wrench = Wrench3 { force: Vector3::new(f64::NAN, 0.0, 0.0), torque: Vector3::zeros() };
    assert_eq!(step(&order, &[Push { site: Site { link: None, place: Transform3::identity() }, wrench }]), Error::NotFinite);
    assert_eq!(step(&JointCommand::Torques(vec![0.0; 3]), &[]), Error::WrongSize { what: "torques", given: 3, wanted: 12 });
    assert_eq!(step(&targets(&[f64::INFINITY; 12]), &[]), Error::NotFinite);
    assert_eq!(motion, before);
}

#[test]
fn it_stands_in_f32_too() {
    let (machine, state) = standing(60.0);
    let (body, state) = (machine.body().cast::<f32>(), state.cast::<f32>());
    let mut machine = Machine::new(body);
    machine.motors.fill(Motor::servo(60.0, 0.5, 5.0));
    let order = JointCommand::Targets { positions: state.positions.clone(), feed_forward: None };
    let (mut motion, mut scratch) = (Motion::new(state), Scratch::default());
    for _ in 0..1000 { machine.step(&mut motion, &order, &[], &Floor::default(), Duration::from_millis(2), &mut scratch).unwrap() }
    let push = motion.contacts.iter().fold(Vector3::zeros(), |sum, contact| sum + contact.force);
    assert!((push.z - machine.body().mass() * G as f32).abs() < 0.01, "{push:?}");
    assert!(motion.state.velocities.iter().all(|v| v.abs() < 1e-3));
}
