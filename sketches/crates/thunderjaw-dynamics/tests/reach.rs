mod common;
use common::*;
use thunderjaw_core::*;
use thunderjaw_dynamics::*;

fn arm(joints: usize) -> ArticulatedBody {
    let mut body = ArticulatedBody::new("table", Base::Fixed).unwrap();
    let axes = [Vector3::z(), Vector3::y(), Vector3::y(), Vector3::x(), Vector3::y(), Vector3::x(), Vector3::z()];
    for i in 0..joints {
        let place = Transform3::from_translation(0.0, 0.0, if i == 0 { 0.1 } else { 0.2 });
        let joint = Joint::revolute(&format!("joint {i}"), axes[i]).range(-2.8, 2.8);
        body.add(Link { name: format!("link {i}"), parent: i.checked_sub(1), place, joint, inertia: Inertia::sphere(0.5, 0.05) }).unwrap();
    }
    body.mark("hand", Site { link: Some(joints - 1), place: Transform3::from_translation(0.0, 0.0, 0.1) }).unwrap();
    body
}

#[test]
fn a_hand_reaches_every_pose_that_the_arm_can_have() {
    let (body, mut rng, mut scratch) = (arm(7), Rng::new(1), Scratch::default());
    let hand = body.find("hand").unwrap();
    let (mut missed, mut rounds) = (0, 0);
    for _ in 0..500 {
        let mut there = body.at_rest(Transform3::identity());
        there.positions.iter_mut().for_each(|p| *p = rng.uniform::<f64>() * 5.0 - 2.5);
        let aim = body.look(&there, &mut scratch).unwrap().pose(&hand);
        // From somewhere near, as a robot that moves always is.
        let mut from = there.clone();
        from.positions.iter_mut().for_each(|p| *p += rng.gaussian(0.0, 0.4));
        let found = Reach::default().solve(&body, &from, &[(hand, Aim::Pose(aim))], &mut scratch).unwrap();
        from.positions.clone_from(&found.positions);
        assert!(found.positions.iter().all(|p| p.abs() <= 2.8));
        if !found.done { missed += 1; continue }
        rounds += found.rounds;
        let got = body.look(&from, &mut scratch).unwrap().pose(&hand);
        assert!((got.translation - aim.translation).norm() < 2e-4 && got.rotation.angle_to(&aim.rotation) < 2e-4);
    }
    println!("missed {missed} of 500, {:.1} rounds each", rounds as f64 / (500 - missed) as f64);
    assert!(missed <= 25, "{missed} of 500");
}

#[test]
fn out_of_reach_it_gets_as_near_as_it_can() {
    let (body, mut scratch) = (arm(3), Scratch::default());
    let hand = body.find("hand").unwrap();
    let mut from = body.at_rest(Transform3::identity());
    from.positions = vec![0.1, 0.5, 0.5];
    // The arm is 0.6 m long, from a shoulder 0.1 m up, and the first 0.2 m of it always stand.
    let found = Reach::default().solve(&body, &from, &[(hand, Aim::Point(Point3::new(2.0, 0.0, 0.3)))], &mut scratch).unwrap();
    assert!(!found.done && (found.off - 1.7).abs() < 1e-3, "{found:?}");
    assert!(found.positions[0].abs() < 1e-3 && (found.positions[1] - core::f64::consts::FRAC_PI_2).abs() < 1e-2, "{found:?}");
    assert!(Reach::default().solve(&body, &from, &[(hand, Aim::Point(Point3::new(f64::NAN, 0.0, 0.0)))], &mut scratch).is_err());
}

#[test]
fn four_feet_are_placed_at_once() {
    let (machine, state) = standing(60.0);
    let (body, mut scratch) = (machine.body(), Scratch::default());
    let feet: Vec<Site> = body.feet().iter().map(|&foot| Site { link: body.parts()[foot].link, place: body.parts()[foot].solid.at }).collect();
    let now = body.look(&state, &mut scratch).unwrap();
    let there: Vec<_> = feet.iter().map(|site| now.point(site)).collect();
    // The trunk leans, and the feet stay where they are.
    let lean = State { pose: state.pose * Transform3::new(Rotation::from_euler_angles(0.1, -0.1, 0.1), Vector3::new(0.01, 0.0, -0.02)), ..state.clone() };
    let aims: Vec<_> = feet.iter().zip(&there).map(|(&site, &point)| (site, Aim::Point(point))).collect();
    let found = Reach::default().solve(body, &lean, &aims, &mut scratch).unwrap();
    assert!(found.done && found.rounds <= 5, "{found:?}");
    let lean = State { positions: found.positions, ..lean };
    let now = body.look(&lean, &mut scratch).unwrap();
    assert!(feet.iter().zip(&there).all(|(site, there)| (now.point(site) - there).norm() < 2e-4));
}

struct Walk { went: Vector3<f64>, legs: Vector3<f64>, deaf: Vector3<f64>, turned: [f64; 3], within: f64 }

/// Ten seconds of trotting, with the odometry of the legs beside it.
fn walk(begin: f64, noise: f64) -> Walk {
    let (machine, state) = standing(100.0);
    let mut trot = Trot::new(machine.body(), &state, 0.3);
    trot.begin = begin;
    let (feet, legs, mut rng, mut scratch) = (machine.body().feet(), LegOdometry::default(), Rng::new(3), Scratch::default());
    let (mut walked, mut deaf) = (Walked::new(state.pose), Walked::new(state.pose));
    let (mut motion, mut hits) = (Motion::new(state), 0);
    for i in 0..5000 {
        let order = trot.at(f64::from(i) * 0.002, machine.body(), &mut scratch);
        machine.step(&mut motion, &order, &[], &Floor::default(), Duration::from_millis(2), &mut scratch).unwrap();
        let joints = JointState { positions: motion.state.positions.iter().map(|q| q + rng.gaussian(0.0, noise)).collect(), ..JointState::default() };
        let forces: Vec<_> = feet.iter().map(|&foot| motion.force_on(foot)).collect();
        let contacts = FootContacts { touching: forces.iter().map(|force| force.z > 3.0).collect(), forces };
        let mut hear = |walked: &mut Walked, gyro| legs.step(machine.body(), walked, &joints, &contacts, gyro, Duration::from_millis(2), &mut scratch).unwrap();
        let said = hear(&mut walked, Some(motion.state.twist.angular));
        hear(&mut deaf, None);
        let off = said.twist.linear.x - motion.state.twist.linear.x;
        hits += u32::from(off * off < 4.0 * said.twist_covariance[(0, 0)]);
    }
    let (roll, pitch, yaw) = motion.state.pose.rotation.euler_angles();
    Walk { went: motion.state.pose.translation, legs: walked.pose.translation, deaf: deaf.pose.translation, turned: [roll, pitch, yaw], within: f64::from(hits) / 5000.0 }
}

#[test]
fn legs_know_how_far_they_walked() {
    let Walk { went, legs, deaf, within, .. } = walk(0.0, 0.001);
    println!("went {went:?}, the legs say {legs:?}, without a gyro {deaf:?}, within two deviations {within:.3}");
    assert!(went.x > 2.0, "{went:?}");
    assert!((legs - went).norm() < 0.08 * went.norm(), "{legs:?} and not {went:?}");
    assert!(within > 0.9, "{within}");
}

#[test]
fn a_mirrored_gait_gives_the_mirrored_walk() {
    let (left, right) = (walk(0.0, 0.0), walk(0.5, 0.0));
    let off = (left.went - right.went.component_mul(&Vector3::new(1.0, -1.0, 1.0))).norm();
    println!("{off} m apart after {} m", left.went.x);
    assert!(off < 0.01);
    assert!((left.turned[2] + right.turned[2]).abs() < 0.01);
}
