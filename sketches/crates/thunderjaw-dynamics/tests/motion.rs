//! The three algorithms against one another, and against what physics says without them.
mod common;
use common::{any_state, loose, quadruped};
use nalgebra::{DMatrix, DVector};
use thunderjaw_core::{Duration, Float, GRAVITY, Rng, Transform3, Twist3, Vector3};
use thunderjaw_dynamics::*;

/// The mass matrix, the torques for no acceleration, and the acceleration from torques: any two
/// give the third. Nothing in the code shares more than the kinematics.
fn agree<T: Float>(close: f64) {
    let body = quadruped().body.cast::<T>();
    let (mut rng, mut scratch) = (Rng::new(1), Scratch::default());
    for _ in 0..200 {
        let state = any_state(&body, &mut rng);
        let torques: Vec<T> = (0..12).map(|_| rng.gaussian(T::zero(), T::one())).collect();
        let foot = body.find("FL foot").unwrap();
        let push = Push { site: foot, wrench: Wrench3 { force: Vector3::new(T::one(), T::lit(-2.0), T::lit(3.0)), torque: Vector3::zeros() } };
        let mut now = body.look(&state, &mut scratch).unwrap();
        let found = now.forward_dynamics(&torques, &[push]).unwrap().clone();
        let (rest, needed) = now.inverse_dynamics(&found, &[push]).unwrap();
        let miss = needed.iter().zip(&torques).map(|(a, b)| (*a - *b).abs()).chain(rest.force.iter().chain(rest.torque.iter()).map(|v| v.abs()));
        let miss = miss.fold(T::zero(), |a, b| a.max(b)).to_f64();
        assert!(miss < close, "{miss}");

        // M a + bias = torques + Jᵀ push
        let still = Acceleration { base: Twist3::zero(), joints: vec![T::zero(); 12] };
        let (wrench, bias) = now.inverse_dynamics(&still, &[]).unwrap();
        let bias = DVector::from_iterator(18, wrench.force.iter().chain(wrench.torque.iter()).chain(bias).copied());
        let a = DVector::from_iterator(18, found.base.to_vector().iter().chain(&found.joints).copied());
        let mut jacobian = DMatrix::zeros(6, 18);
        now.jacobian(&foot, &mut jacobian);
        let pushed = jacobian.rows(0, 3).tr_mul(&push.wrench.force);
        let mut given = DVector::zeros(18);
        given.rows_mut(6, 12).copy_from_slice(&torques);
        let miss = (now.mass_matrix() * a + bias - given - pushed).amax().to_f64();
        assert!(miss < close, "{miss}");
    }
}

#[test]
fn the_three_algorithms_agree() { agree::<f64>(1e-11) }
#[test]
fn they_agree_in_f32() { agree::<f32>(3e-3) }

#[test]
fn kinematics_are_right() {
    let body = quadruped().body;
    let (mut rng, mut scratch, mut other) = (Rng::new(2), Scratch::default(), Scratch::default());
    for name in ["imu", "RR foot", "FL thigh", "trunk"] {
        let (site, state) = (body.find(name).unwrap(), any_state(&body, &mut rng));
        let mut j = DMatrix::zeros(6, 18);
        let now = body.look(&state, &mut scratch).unwrap();
        now.jacobian(&site, &mut j);
        let speeds = DVector::from_iterator(18, state.twist.to_vector().iter().chain(&state.velocities).copied());
        let moving = &j * &speeds;
        // The same from two places a moment apart.
        let mut later = state.clone();
        let h = 1e-6;
        later.pose = state.pose.plus(&(state.twist * h));
        later.positions.iter_mut().zip(&state.velocities).for_each(|(p, v)| *p += v * h);
        let then = body.look(&later, &mut other).unwrap();
        let speed = (then.point(&site) - now.point(&site)) / h;
        assert!((speed - moving.rows(0, 3)).amax() < 1e-4, "{name}: {speed} {moving}");
        // And in the place's own frame, as an IMU feels it.
        let (pose, twist) = (now.pose(&site), now.twist(&site));
        assert!((pose.rotation * twist.linear - moving.rows(0, 3)).amax() < 1e-12);
        assert!((pose.rotation * twist.angular - moving.rows(3, 3)).amax() < 1e-12);
    }
}

/// How much of its momentum a robot loses or gains in 10 s of tumbling where nothing pulls at it.
fn drift(body: &ArticulatedBody, hz: u32) -> (f64, f64) {
    let mut body = loose(body);
    body.gravity = Vector3::zeros();
    let (mut rng, mut scratch) = (Rng::new(3), Scratch::default());
    let mut state = any_state(&body, &mut rng);
    let torques = vec![0.0; body.links().len()];
    let start = body.look(&state, &mut scratch).unwrap().momentum();
    for _ in 0..10 * hz { body.step(&mut state, &torques, &[], Duration::from_hz(hz), &mut scratch).unwrap() }
    let end = body.look(&state, &mut scratch).unwrap().momentum();
    ((end.force - start.force).norm() / start.force.norm(), (end.torque - start.torque).norm() / start.torque.norm())
}

#[test]
fn momentum_is_kept() {
    let brick = ArticulatedBody::new("brick", Base::Floating(Inertia::cuboid(1.0, Vector3::new(0.1, 0.2, 0.3)))).unwrap();
    let (straight, spin) = drift(&brick, 1000);
    println!("a brick: {straight:.1e} and {spin:.1e}");
    assert!(straight < 1e-10 && spin < 2e-2);
    // With joints that thrash about, one step sees them where they were, so it is as good as the step is short.
    let body = quadruped().body;
    let (coarse, fine) = (drift(&body, 1000), drift(&body, 4000));
    println!("a robot: {:.1e} and {:.1e} at 1 ms, {:.1e} and {:.1e} at 0.25 ms", coarse.0, coarse.1, fine.0, fine.1);
    assert!(coarse.0 < 2e-3 && coarse.1 < 6e-2 && fine.0 < coarse.0 / 2.0 && fine.1 < coarse.1 / 2.0);
}

#[test]
fn a_thrown_robot_follows_a_parabola() {
    let body = quadruped().body;
    let (mut rng, mut scratch) = (Rng::new(4), Scratch::default());
    let mut state = any_state(&body, &mut rng);
    let now = body.look(&state, &mut scratch).unwrap();
    let (from, speed) = (now.center_of_mass(), now.momentum().force / body.mass());
    // Its joints thrash about, but the centre of mass knows only gravity.
    let torques: Vec<f64> = (0..12).map(|i| (f64::from(i) * 1.3).sin()).collect();
    for _ in 0..1000 { body.step(&mut state, &torques, &[], Duration::from_millis(1), &mut scratch).unwrap() }
    let miss = body.look(&state, &mut scratch).unwrap().center_of_mass() - (from + speed - Vector3::z() * GRAVITY / 2.0);
    println!("{:.2} mm off after 1 s", miss.norm() * 1e3);
    assert!(miss.norm() < 0.02);
}

/// A rod on a pin, let go from the side: its period is known in closed form.
#[test]
fn a_pendulum_swings_in_time() {
    let mut body = ArticulatedBody::new("ceiling", Base::Fixed).unwrap();
    let place = Transform3::identity();
    let inertia = Inertia::cylinder(0.5, 0.01, 1.0).moved(&Transform3::from_translation(0.0, 0.0, -0.5));
    body.add(Link { name: "rod".into(), parent: None, place, joint: Joint::revolute("pin", Vector3::y()), inertia }).unwrap();
    let mut state = body.at_rest(place);
    state.positions[0] = core::f64::consts::FRAC_PI_2;
    let (mut scratch, dt, mut crossings) = (Scratch::default(), Duration::from_hz(10_000), vec![]);
    for i in 0..100_000 {
        let before = state.positions[0];
        body.step(&mut state, &[0.0], &[], dt, &mut scratch).unwrap();
        let after = state.positions[0];
        if before > 0.0 && after <= 0.0 { crossings.push((f64::from(i) + before / (before - after)) * 1e-4) }
    }
    let period = (crossings.last().unwrap() - crossings[0]) / (crossings.len() - 1) as f64;
    // The small swing's 2π √(I / m g l), and 1.18034 for a swing of 90°. The rod is 1 cm thick.
    let about_pin = 0.5 * (1.0 / 12.0 + 0.0001 / 4.0 + 0.25);
    let known = 2.0 * core::f64::consts::PI * (about_pin / (0.5 * GRAVITY * 0.5)).sqrt() * 1.180_340_599;
    println!("{period:.6} s against {known:.6} s");
    assert!((period / known - 1.0).abs() < 1e-5);
}

#[test]
fn damping_and_torques_account_for_the_energy() {
    let body = quadruped().body;
    let (mut rng, mut scratch) = (Rng::new(5), Scratch::default());
    let mut state = any_state(&body, &mut rng);
    let torques = [0.2; 12];
    let mut energy = |state: &State| { let now = body.look(state, &mut scratch).unwrap(); now.kinetic_energy() + now.potential_energy() };
    let (before, mut put_in, mut other) = (energy(&state), 0.0, Scratch::default());
    for _ in 0..10_000 {
        body.step(&mut state, &torques, &[], Duration::from_hz(10_000), &mut other).unwrap();
        put_in += state.velocities.iter().zip(body.links()).map(|(v, link)| (0.2 * v - link.joint.damping * v * v) * 1e-4).sum::<f64>();
    }
    let gained = energy(&state) - before;
    println!("gained {gained:.4} J, put in {put_in:.4} J");
    assert!((gained - put_in).abs() < 2e-3 * put_in.abs().max(gained.abs()).max(10.0));
}

#[test]
fn a_bolted_arm_holds_itself_up() {
    let l = load::mjcf_text(r#"<mujoco><worldbody><body name="arm" pos="0 0 1"><joint name="lift" axis="0 1 0" damping="0.5"/>
        <geom type="box" pos="0.5 0 0" size="0.5 0.02 0.02" mass="2" contype="0" conaffinity="0"/></body></worldbody></mujoco>"#, &[]).unwrap();
    let (state, mut scratch) = (l.start, Scratch::default());
    let mut now = l.body.look(&state, &mut scratch).unwrap();
    let still = Acceleration { base: Twist3::zero(), joints: vec![0.0] };
    let (bolts, hold) = now.inverse_dynamics(&still, &[]).unwrap();
    assert!((hold[0] + 2.0 * GRAVITY * 0.5).abs() < 1e-12); // it hangs along x, and y lifts it downward
    assert!((bolts.force - Vector3::z() * 2.0 * GRAVITY).norm() < 1e-12);
    // Its weight pulls at the base half a metre out and one metre up.
    assert!((bolts.torque - Vector3::new(0.0, -GRAVITY, 0.0)).norm() < 1e-12);
    let hold = hold[0];
    assert!(now.forward_dynamics(&[hold], &[]).unwrap().joints[0].abs() < 1e-12);
}

#[test]
fn what_is_welded_on_weighs_the_same_as_what_is_part_of_it() {
    let build = |welded: bool| {
        let (tip, place) = (Inertia::sphere(0.3, 0.05), Transform3::from_translation(0.1, 0.0, -0.4));
        let rod = Inertia::capsule(0.5, 0.02, 0.4);
        let inertia = if welded { rod } else { rod.with(&tip.moved(&place)) };
        let mut body = ArticulatedBody::new("drone", Base::Floating(Inertia::cuboid(1.0, Vector3::new(0.3, 0.3, 0.1)))).unwrap();
        let arm = body.add(Link { name: "arm".into(), parent: None, place: Transform3::identity(), joint: Joint::revolute("swing", Vector3::x()), inertia }).unwrap();
        if welded { body.weld("claw", Site { link: Some(arm), place }, &tip).unwrap(); }
        body
    };
    let (mut a, mut b) = (Scratch::default(), Scratch::default());
    let (one, two) = (build(true), build(false));
    let state = any_state(&one, &mut Rng::new(6));
    let (mut x, mut y) = (one.look(&state, &mut a).unwrap(), two.look(&state, &mut b).unwrap());
    let (x, y): (&Acceleration, &Acceleration) = (x.forward_dynamics(&[0.4], &[]).unwrap(), y.forward_dynamics(&[0.4], &[]).unwrap());
    assert!((x.base.to_vector() - y.base.to_vector()).amax() < 1e-12 && (x.joints[0] - y.joints[0]).abs() < 1e-12);
    assert!(one.find("claw").is_ok() && one.freedoms() == 7);
}

#[test]
fn shapes_have_the_inertia_that_adding_up_points_gives() {
    let mut rng = Rng::new(7);
    let size = Vector3::new(0.1, 0.2, 0.3);
    type Inside = fn(&Vector3<f64>) -> bool;
    let shapes: [(Inertia, Inside); 4] = [
        (Inertia::cuboid(2.0, size * 2.0), |_| true),
        (Inertia::ellipsoid(2.0, size), |p| p.component_div(&Vector3::new(0.1, 0.2, 0.3)).norm() < 1.0),
        (Inertia::cylinder(2.0, 0.1, 0.6), |p| p.xy().norm() < 0.1),
        (Inertia::capsule(2.0, 0.1, 0.4), |p| (p - Vector3::z() * p.z.clamp(-0.2, 0.2)).norm() < 0.1),
    ];
    for (known, inside) in shapes {
        let mut sum = Inertia::none();
        while sum.mass < 2e5 {
            let mut one = || rng.uniform::<f64>() * 2.0 - 1.0;
            let p = Vector3::new(one(), one(), one()).component_mul(&size);
            if inside(&p) { sum = Inertia { mass: sum.mass + 1.0, center: Vector3::zeros(), moment: sum.moment + (nalgebra::Matrix3::from_diagonal_element(p.norm_squared()) - p * p.transpose()) } }
        }
        let miss = (sum.moment * (known.mass / sum.mass) - known.moment).amax() / known.moment.amax();
        assert!(miss < 6e-3, "{miss}");
    }
}

#[test]
fn an_error_leaves_the_state_alone() {
    let (l, mut scratch) = (quadruped(), Scratch::default());
    let (body, before) = (&l.body, l.start.clone());
    let mut state = before.clone();
    let ms = Duration::from_millis(1);
    assert_eq!(body.step(&mut state, &[0.0; 11], &[], ms, &mut scratch), Err(Error::WrongSize { what: "torques", given: 11, wanted: 12 }));
    assert_eq!(body.step(&mut state, &[f64::NAN; 12], &[], ms, &mut scratch), Err(Error::NotFinite));
    let push = Push { site: body.find("imu").unwrap(), wrench: Wrench3 { force: Vector3::repeat(f64::INFINITY), torque: Vector3::zeros() } };
    assert_eq!(body.step(&mut state, &[0.0; 12], &[push], ms, &mut scratch), Err(Error::NotFinite));
    assert_eq!(state, before);
    state.velocities[3] = f64::NAN;
    assert_eq!(body.step(&mut state, &[0.0; 12], &[], ms, &mut scratch), Err(Error::NotFinite));
    state.velocities.pop();
    assert_eq!(body.step(&mut state, &[0.0; 12], &[], ms, &mut scratch), Err(Error::WrongSize { what: "velocities", given: 11, wanted: 12 }));
}

#[test]
fn a_body_that_cannot_be_is_refused() {
    let mut body = ArticulatedBody::new("base", Base::Fixed).unwrap();
    let link = |name: &str, inertia| Link { name: name.into(), parent: None, place: Transform3::identity(), joint: Joint::revolute(name, Vector3::z()), inertia };
    let mut odd = Inertia::sphere(1.0, 0.1);
    odd.moment.m11 *= 3.0;
    assert!(matches!(body.add(link("a", odd)), Err(Error::Impossible { .. })));
    assert!(matches!(body.add(link("a", Inertia::sphere(-1.0, 0.1))), Err(Error::Impossible { .. })));
    assert!(matches!(body.add(Link { parent: Some(3), ..link("a", Inertia::none()) }), Err(Error::NoSuchName(_))));
    body.add(link("a", Inertia::none())).unwrap();
    assert_eq!(body.add(link("a", Inertia::none())), Err(Error::NameTaken("a".into())));
    assert_eq!(body.find("b"), Err(Error::NoSuchName("b".into())));
    // It may be a part of the way to something heavier, so only moving it is an error.
    let (state, mut scratch) = (body.at_rest(Transform3::identity()), Scratch::default());
    assert_eq!(body.look(&state, &mut scratch).unwrap().forward_dynamics(&[1.0], &[]), Err(Error::MovesNothing("a".into())));
}
