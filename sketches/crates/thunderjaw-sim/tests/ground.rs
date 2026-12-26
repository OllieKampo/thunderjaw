//! Robots of links among walls and boxes and on uneven ground.
#![cfg(feature = "dynamics")]
#[path = "../../thunderjaw-dynamics/tests/common.rs"]
mod common;
use common::{Trot, standing};
use thunderjaw_core::*;
use thunderjaw_dynamics::contact::{Meeting, Soft};
use thunderjaw_dynamics::*;
use thunderjaw_sim::{Terrain, World};

const STEP: Duration = Duration::from_millis(2);

fn hills() -> (World, Terrain) {
    let mut world = World::new();
    let terrain = Terrain { corner: [-1.0, 2.0], ..Terrain::rough([4.0, 3.0], 0.5, 0.7, 3) };
    world.set_terrain(terrain.clone()).unwrap();
    (world, terrain)
}

/// A single solid with nothing in it that moves.
fn thing(shape: Shape, mass: f64, friction: f64) -> Machine {
    let size = match shape {
        Shape::Box { size } => size,
        Shape::Sphere { radius } => Vector3::repeat(radius * 1.55),
        Shape::Cylinder { radius, height } | Shape::Capsule { radius, height } => Vector3::new(radius * 1.8, radius * 1.8, height),
    };
    let mut body = ArticulatedBody::new("thing", Base::Floating(Inertia::cuboid(mass, size))).unwrap();
    body.cover(Part { name: "it".into(), link: None, solid: Solid::new(shape, Transform3::identity()), friction }).unwrap();
    Machine::new(body)
}

const SHAPES: [Shape; 4] = [
    Shape::Box { size: Vector3::new(0.3, 0.2, 0.1) },
    Shape::Sphere { radius: 0.1 },
    Shape::Cylinder { radius: 0.1, height: 0.2 },
    Shape::Capsule { radius: 0.05, height: 0.3 },
];

fn run(machine: &Machine, motion: &mut Motion, world: &World, seconds: f64, mut look: impl FnMut(&Motion)) {
    let (limp, mut scratch) = (JointCommand::Torques(vec![]), Scratch::default());
    for _ in 0..Duration::from_secs(seconds).div_steps(STEP) {
        machine.step(motion, &limp, &[], world, STEP, &mut scratch).unwrap();
        look(motion);
    }
}

fn energy(machine: &Machine, motion: &Motion, scratch: &mut Scratch) -> f64 {
    let now = machine.body().look(&motion.state, scratch).unwrap();
    now.kinetic_energy() + now.potential_energy()
}

fn thrown(machine: &Machine, x: f64, y: f64, z: f64, velocity: Vector3<f64>) -> Motion {
    let mut state = machine.body().at_rest(Transform3::from_translation(x, y, z));
    state.twist.linear = velocity;
    Motion::new(state)
}

#[test]
fn heights_are_where_they_were_put() {
    let (world, terrain) = hills();
    for (row, heights) in terrain.heights.iter().enumerate() {
        for (column, height) in heights.iter().enumerate() {
            let here = Point2::new(-1.0 + column as f64 * 0.1, 2.0 + row as f64 * 0.1);
            assert!((world.ground_at(&here).0 - height).abs() < 1e-12, "{here}");
        }
    }
    // Its edge leads down to the floor within one cell.
    assert_eq!(world.ground_at(&Point2::new(-1.1, 3.0)).0, 0.0);
    assert_eq!(world.ground_at(&Point2::new(-5.0, 3.0)), (0.0, Vector3::z()));
}

#[test]
fn rays_and_distances_agree_with_the_heights() {
    let (world, _) = hills();
    let mut rng = Rng::new(5);
    let above = |p: &Point3<f64>| p.z - world.ground_at(&p.xy()).0;
    let (mut hits, mut near) = (0, 0.0_f64);
    for _ in 0..2000 {
        let mut between = |low: f64, high: f64| low + rng.uniform::<f64>() * (high - low);
        let from = Point3::new(between(-2.0, 4.0), between(1.0, 6.0), between(0.0, 1.0));
        let to = Point3::new(between(-2.0, 4.0), between(1.0, 6.0), between(-0.5, 1.0));
        if above(&from) < 1e-6 { assert_eq!(world.clearance(&from), Some(0.0)); continue }
        let (way, length) = ((to - from).normalize(), (to - from).norm());
        let hit = world.cast_ray(&from, &way, length);
        let until = hit.map_or(length, |hit| hit.range);
        // Nothing before it, and the surface right there, facing the eye.
        assert!((0..400).all(|i| above(&(from + way * until * f64::from(i) / 400.0)) > -1e-9));
        if let Some(hit) = hit {
            assert!(above(&(from + way * hit.range)).abs() < 1e-9 && hit.normal.dot(&way) < 0.0, "{hit:?}");
            hits += 1;
        }
        // A ball of this size around the point touches the ground, and a smaller one does not.
        let room = world.clearance(&from).unwrap();
        let mut closest = f64::MAX;
        for _ in 0..400 {
            let on = Vector3::new(between(-1.0, 1.0), between(-1.0, 1.0), between(-1.0, 1.0)).normalize();
            closest = closest.min(above(&(from + on * room)));
        }
        assert!(closest > -1e-9, "{closest}");
        near = near.max(closest / room);
    }
    println!("{hits} hits, and the nearest of 400 places on a ball at most {near:.2} radii off");
    assert!(hits > 700 && near < 0.2);
}

#[test]
fn level_terrain_is_as_good_as_a_floor() {
    // Whatever slides over the edges between the triangles must not trip on them.
    let mut level = World::new();
    level.set_terrain(Terrain { heights: vec![vec![0.0; 60]; 60], cell: 0.07, corner: [-2.03, -2.03] }).unwrap();
    for (shape, height) in SHAPES.into_iter().zip([0.05, 0.1, 0.1, 0.15]) {
        let machine = thing(shape, 2.0, 0.4);
        let slid = [&World::new(), &level].map(|world| {
            let mut motion = thrown(&machine, 0.0, 0.0, height, Vector3::new(1.5, 0.4, 0.0));
            run(&machine, &mut motion, world, 1.0, |_| {});
            motion.state.pose.translation
        });
        println!("{shape:?} went to {:.4?} and {:.4?}", slid[0].as_slice(), slid[1].as_slice());
        assert!((slid[0] - slid[1]).norm() < 0.02 * slid[0].norm(), "{shape:?}: {slid:?}");
    }
}

#[test]
fn everything_comes_to_rest_on_hills_and_never_gains_energy() {
    let (world, _) = hills();
    let mut rng = Rng::new(9);
    for shape in SHAPES {
        let machine = thing(shape, 2.0, 0.8);
        let (mut deepest, mut gained) = (0.0_f64, 0.0_f64);
        for _ in 0..12 {
            let mut one = || rng.uniform::<f64>();
            let mut motion = thrown(&machine, -0.5 + one() * 3.0, 2.5 + one() * 2.0, 1.0, Vector3::new(one() - 0.5, one() - 0.5, 0.0));
            motion.state.pose.rotation = Rotation::from_euler_angles(one() * 3.0, one() * 3.0, one() * 3.0);
            motion.state.twist.angular = Vector3::new(one(), one(), one()) * 3.0;
            let mut scratch = Scratch::default();
            let mut last = energy(&machine, &motion, &mut scratch);
            run(&machine, &mut motion, &world, 3.0, |motion| {
                let now = energy(&machine, motion, &mut scratch);
                (gained, last) = (gained.max(now - last), now);
                deepest = motion.contacts.iter().map(|c| -c.gap).fold(deepest, f64::max);
                let middle = motion.state.pose.translation;
                assert!(middle.z > world.ground_at(&middle.xy().into()).0, "{shape:?} went under the ground");
            });
        }
        println!("{shape:?}: {:.1} mm deep at most, and {gained:.1e} J up in one step at most", deepest * 1e3);
        assert!(deepest < 0.01 && gained < 0.05, "{shape:?}: {deepest} m, {gained} J");
    }
}

#[test]
fn boxes_stand_on_boxes() {
    let mut world = World::new();
    world.add(Solid::block([0.6, 0.6, 0.4], 0.0, 0.0, 0.3)); // it rises from the floor
    for (shape, half) in SHAPES.into_iter().zip([0.05, 0.1, 0.1, 0.15]) {
        let machine = thing(shape, 2.0, 0.6);
        let mut motion = thrown(&machine, 0.05, 0.02, 0.4 + half + 0.05, Vector3::zeros());
        run(&machine, &mut motion, &world, 1.0, |_| {});
        let force: Vector3<f64> = motion.force_on(0);
        assert!((force.z - 2.0 * GRAVITY).abs() < 1e-2, "{shape:?} {force}");
        assert!((motion.state.pose.translation.z - 0.4 - half).abs() < 1e-3, "{shape:?} {}", motion.state.pose.translation);
    }
}

#[test]
fn a_robot_that_is_pushed_into_a_box_stops_there() {
    let (machine, stand) = standing(60.0);
    let mut limp = machine.clone();
    limp.motors.fill(Motor::default());
    let mut world = World::new();
    world.add(Solid::block([0.4, 2.0, 1.0], 0.55, 0.0, 0.0));
    for (machine, order, name) in [(machine, common::targets(&stand.positions), "held up"), (limp, JointCommand::Torques(vec![0.0; 12]), "limp")] {
        for soft in [false, true] {
            let mut machine = machine.clone();
            if soft { machine.contact = std::sync::Arc::new(Soft::default()) }
            let (mut motion, mut scratch) = (Motion::new(stand.clone()), Scratch::default());
            let push = Push { site: Site { link: None, place: Transform3::identity() }, wrench: Wrench3 { force: Vector3::new(60.0, 0.0, 0.0), torque: Vector3::zeros() } };
            let (mut deepest, mut gained, mut last, mut hit) = (0.0_f64, 0.0_f64, None, 0.0_f64);
            for i in 0..1500 {
                let pushes = if i < 50 { &[push][..] } else { &[] };
                machine.step(&mut motion, &order, pushes, &world, STEP, &mut scratch).unwrap();
                let wall = motion.contacts.iter().filter(|c| c.solid != SolidId::GROUND);
                for contact in wall { (deepest, hit) = (deepest.max(-contact.gap), hit.max(contact.force.norm())) }
                let now = energy(&machine, &motion, &mut scratch);
                if i >= 50 { gained = gained.max(now - last.unwrap_or(now)) }
                last = Some(now);
            }
            println!("{name}, {}: {:.1} mm into the box, {hit:.0} N, energy up by {gained:.1e} J in one step, ends at {:.3?} with {:.1e} m/s",
                if soft { "soft" } else { "hard" }, deepest * 1e3, motion.state.pose.translation.as_slice(), motion.state.twist.linear.norm());
            assert!(hit > 50.0 && deepest < if soft { 0.03 } else { 0.001 });
            assert!(motion.state.pose.translation.x < 0.35);
            // Held up, its motors put energy in too.
            if name == "limp" { assert!(gained < if soft { 0.2 } else { 0.01 }, "{gained} J") }
        }
    }
}

#[test]
fn it_trots_over_uneven_ground() {
    let (machine, stand) = standing(60.0);
    let mut world = World::new();
    world.set_terrain(Terrain { corner: [0.3, -1.0], ..Terrain::rough([3.0, 2.0], 0.03, 0.3, 1) }).unwrap();
    let (mut motion, mut scratch, mut trot) = (Motion::new(stand.clone()), Scratch::default(), Trot::new(machine.body(), &stand, 0.3));
    let mut deepest = 0.0_f64;
    for i in 0..2500 {
        let order = trot.at(f64::from(i) * 0.002, machine.body(), &mut scratch);
        machine.step(&mut motion, &order, &[], &world, STEP, &mut scratch).unwrap();
        deepest = motion.contacts.iter().map(|c| -c.gap).fold(deepest, f64::max);
        let up = motion.state.pose.rotation * Vector3::z();
        assert!(up.z > 0.9, "it fell after {} s", f64::from(i) * 0.002);
    }
    let at = motion.state.pose.translation;
    println!("at {:.3?} after 5 s, {:.2} mm deep at most", at.as_slice(), deepest * 1e3);
    assert!(at.x > 0.8 && deepest < 0.003);
}

#[test]
fn a_meeting_is_told_as_it_is() {
    // A foot between a floor and a wall meets both.
    let mut world = World::new();
    world.friction = Some(0.3);
    let wall = world.add(Solid::block([0.2, 2.0, 1.0], 0.119, 0.0, 0.0));
    let mut met: Vec<Meeting> = vec![];
    let foot = Solid::new(Shape::Sphere { radius: 0.02 }, Transform3::from_translation(0.0, 0.0, 0.015));
    world.meet(&foot, 0.01, &mut |meeting| met.push(meeting));
    assert_eq!(met.len(), 2);
    assert!((met[0].gap + 0.005).abs() < 1e-12 && met[0].solid == SolidId::GROUND && met[0].normal == Vector3::z());
    assert!((met[1].gap + 0.001).abs() < 1e-12 && met[1].solid == wall && (met[1].normal + Vector3::x()).norm() < 1e-12);
    assert!(met.iter().all(|m| m.friction == Some(0.3)));
    assert!((met[1].point - Point3::new(0.0195, 0.0, 0.015)).norm() < 1e-9, "{:?}", met[1]);
}

#[test]
#[ignore = "measures"]
fn what_a_step_costs() {
    let (machine, stand) = standing(60.0);
    let (mut boxes, mut hills) = (World::new(), World::new());
    for i in 0..200 { boxes.add(Solid::block([0.5, 0.5, 1.0], 1.0 + f64::from(i % 20), f64::from(i / 20) - 5.0, 0.3)); }
    hills.set_terrain(Terrain { corner: [-5.0, -5.0], ..Terrain::rough([10.0, 10.0], 0.03, 0.3, 1) }).unwrap();
    let mut step = World::new();
    step.add(Solid::block([1.0, 1.0, 0.2], 0.0, 0.0, 0.0));
    for (name, world) in [("on the floor", &World::new()), ("among 200 boxes", &boxes), ("on hills of 100 by 100 cells", &hills), ("on a step", &step)] {
        let (mut motion, mut scratch, order) = (Motion::new(stand.clone()), Scratch::default(), common::targets(&stand.positions));
        motion.state.pose.translation.z += world.ground_at(&Point2::<f64>::origin()).0 + if name == "on a step" { 0.1 } else { 0.03 };
        let mut go = |steps: u32| for _ in 0..steps { machine.step(&mut motion, &order, &[], world, STEP, &mut scratch).unwrap() };
        go(1000);
        let clock = std::time::Instant::now();
        go(50_000);
        println!("{name}: {:.1} µs, {} contacts", clock.elapsed().as_secs_f64() / 0.05, motion.contacts.len());
    }
}
