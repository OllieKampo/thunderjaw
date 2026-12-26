//! The runs that `python/check_dynamics.py --write` kept from MuJoCo, without MuJoCo.
mod common;
use common::quadruped;
use std::sync::Arc;
use thunderjaw_core::{Duration, JointCommand, Transform3, Twist3, Vector3};
use thunderjaw_dynamics::{contact::Soft, *};

fn follow(kept: &str, mut state: State, torques: impl Fn(f64) -> [f64; 12]) {
    let (body, mut scratch) = (quadruped().body, Scratch::default());
    compare(kept, 1000, 50, 1e-7, |i| {
        body.step(&mut state, &torques(f64::from(i) * 1e-3), &[], Duration::from_millis(1), &mut scratch).unwrap();
        state.clone()
    });
}

/// A step after another, and every so many of them beside MuJoCo's.
fn compare(kept: &str, steps: u32, every: u32, close: f64, mut step: impl FnMut(u32) -> State) {
    let mut lines = kept.lines().skip(1).map(|line| line.split(' ').map(|v| v.parse::<f64>().unwrap()).collect::<Vec<_>>());
    let mut worst = 0.0_f64;
    for i in 0..steps {
        let state = step(i);
        if i % every != every - 1 { continue }
        let theirs = lines.next().unwrap();
        let far = (state.pose.translation - Vector3::from_column_slice(&theirs[..3])).amax();
        let turned = state.pose.rotation.angle_to(&nalgebra::UnitQuaternion::new_normalize(nalgebra::Quaternion::new(theirs[3], theirs[4], theirs[5], theirs[6])));
        let bent = state.positions.iter().zip(&theirs[7..]).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
        worst = worst.max(far).max(turned).max(bent);
        assert!(worst < close, "step {i}: {far:.1e} m, {turned:.1e} rad, {bent:.1e} at a joint");
    }
    println!("at most {worst:.0e} apart");
    assert!(lines.next().is_none());
}

#[test]
fn free_fall_is_as_in_mujoco() {
    let stand = quadruped().postures.remove(0).1;
    let state = State { twist: Twist3 { linear: Vector3::new(0.5, 0.0, 1.0), angular: Vector3::new(0.3, 1.0, -0.5) }, ..stand };
    follow(include_str!("reference/free_fall.txt"), state, |_| [0.0; 12]);
}

#[test]
fn a_joint_swing_is_as_in_mujoco() {
    let stand = quadruped().postures.remove(0).1;
    follow(include_str!("reference/joint_swing.txt"), stand, |t| core::array::from_fn(|i| 0.4 * (2.0 * core::f64::consts::PI * (1.0 + i as f64 / 6.0) * t).sin()));
}

#[test]
fn a_tumble_is_as_in_mujoco() {
    let positions = [0.3, -0.5, 0.8].repeat(4);
    let state = State {
        pose: Transform3::from_translation(0.0, 0.0, 0.21), velocities: positions.iter().map(|p| p * 10.0).collect(), positions,
        twist: Twist3 { linear: Vector3::new(1.0, 2.0, 3.0), angular: Vector3::new(4.0, -5.0, 6.0) },
    };
    follow(include_str!("reference/tumble.txt"), state, |_| [0.0; 12]);
}

#[test]
fn soft_contact_is_as_in_mujoco() {
    // Feet that land, slide and lift off, joints at the ends of their range, and dry friction.
    let loaded = quadruped();
    let mut state = loaded.postures[0].1.clone();
    state.pose.translation.z -= 0.029;
    state.twist.linear.x = 0.3;
    let mut machine = loaded.machine();
    machine.change(|body| for i in 0..12 { body.change_joint(i, |joint| (joint.damping, joint.friction) = (0.0, 0.05)) });
    machine.contact = Arc::new(Soft { rounds: 100_000, tolerance: 1e-14, ..Soft::default() });
    let (floor, mut motion, mut scratch) = (Floor { friction: Some(0.6) }, Motion::new(state), Scratch::default());
    compare(include_str!("reference/stumble.txt"), 400, 20, 1e-7, |i| {
        let torques = (0..12).map(|joint| 0.6 * (0.02 * f64::from(i) + f64::from(joint)).sin()).collect();
        machine.step(&mut motion, &JointCommand::Torques(torques), &[], &floor, Duration::from_millis(1), &mut scratch).unwrap();
        motion.state.clone()
    });
}
