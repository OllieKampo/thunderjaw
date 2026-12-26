use thunderjaw_core::*;
use thunderjaw_sim::{Error, Result, *};

const MS: Duration = Duration::from_millis(1);

/// Half a turn of a swing, by the arithmetic-geometric mean of Gauss: exact for any height.
fn period(rod: &Pendulum, from_hanging: f64) -> f64 {
    let (mut a, mut g) = (1.0, (from_hanging / 2.0).cos());
    while (a - g).abs() > 1e-15 { (a, g) = ((a + g) / 2.0, (a * g).sqrt()) }
    std::f64::consts::TAU * (2.0 * rod.length / (3.0 * GRAVITY)).sqrt() / a
}

#[test]
fn a_pendulum_swings_as_long_as_the_formula_says() {
    let rod = Pendulum { length: 0.7, ..Default::default() };
    for height in [0.1, 1.0, 2.5, 3.0] {
        let mut state = Vector::from([std::f64::consts::PI - height, 0.0]);
        let (mut crossings, mut before, mut time) = (vec![], state[0], 0.0);
        while crossings.len() < 5 {
            state = rod.after(&state, 0.0, MS);
            time += 1e-3;
            let (was, is) = (before - std::f64::consts::PI, state[0] - std::f64::consts::PI);
            if was < 0.0 && is >= 0.0 { crossings.push(time - 1e-3 * is / (is - was)) }
            before = state[0];
        }
        let took = (crossings[4] - crossings[0]) / 4.0;
        let exact = period(&rod, height);
        println!("a swing of {height} rad takes {took:.7} s, exactly {exact:.7} s");
        assert!((took / exact - 1.0).abs() < 1e-5);
    }
}

#[test]
fn energy_and_momentum_are_kept_and_friction_takes_them() {
    let cart = CartPole { pole: 0.5, ..Default::default() };
    let mut state = Vector::from([0.0, 0.4, 0.3, 0.0]);
    let momentum = |s: &Vector<f64, 4>| (cart.cart + cart.pole) * s[2] + cart.pole * cart.length * 0.5 * s[1].cos() * s[3];
    let (energy, sideways) = (cart.energy(&state), momentum(&state));
    let mut worst = (0.0_f64, 0.0_f64);
    for _ in 0..100_000 {
        state = cart.after(&state, 0.0, MS);
        worst = (worst.0.max((cart.energy(&state) - energy).abs()), worst.1.max((momentum(&state) - sideways).abs()));
    }
    println!("after 100 s the energy is off by at most {:.1e} J, the momentum by {:.1e} kg·m/s", worst.0, worst.1);
    assert!(worst.0 < 1e-8 && worst.1 < 1e-8);
    let rough = CartPole { cart_friction: 0.5, pole_friction: 0.02, ..cart };
    let mut last = rough.energy(&state);
    for _ in 0..400_000 {
        state = rough.after(&state, 0.0, MS);
        assert!(rough.energy(&state) <= last + 1e-12);
        last = rough.energy(&state);
    }
    assert!((state[1].cos() + 1.0).abs() < 1e-6 && state[2].abs() < 1e-6); // hanging, and still
}

#[test]
fn a_plant_is_a_robot_that_a_scenario_can_hold() -> Result<()> {
    let text = r#"
        format = 1
        [[robots]]
        name = "pole"
        start = { x = 2.0 }
        joints = [0.0, 0.1]
        model = { cart_pole = { length = 0.8 } }
        [[robots.sensors]]
        name = "encoders"
        hz = 100.0
        sensor = { joint_encoders = { resolution = 0.001, velocity_noise = 0.0 } }
    "#;
    let scenario = Scenario::<f64>::from_toml(text)?;
    assert_eq!(Scenario::from_toml(&scenario.to_toml()?)?, scenario);
    let mut sim = scenario.build()?;
    let pole = sim.find_robot("pole")?;
    sim.send(pole, Action::Joints(JointCommand::Torques(vec![1.0, 0.0])))?;
    let mut seen = 0;
    for _ in 0..100 {
        for (_, reading) in &sim.step()?.readings { if let Reading::Joints(joints) = &reading.value { seen += 1; assert_eq!(joints.efforts[0], 1.0) } }
    }
    let robot = sim.robot(pole).unwrap();
    let joints = robot.joints().unwrap();
    assert!(seen == 20 && joints.positions[0] > 0.01 && (robot.state().pose.translation.x - 2.0 - joints.positions[0]).abs() < 1e-12);
    assert!((robot.state().acceleration.x - 0.9).abs() < 0.1, "{}", robot.state().acceleration.x);
    for wrong in [Action::Velocity(VelocityCommand::default()), Action::Joints(JointCommand::Torques(vec![1.0]))] {
        assert!(matches!(sim.send(pole, wrong), Err(Error::CannotObey { .. })));
    }
    assert!(Scenario::<f64>::from_toml(&text.replace("[0.0, 0.1]", "[0.1]"))?.build().is_err());
    Ok(())
}
