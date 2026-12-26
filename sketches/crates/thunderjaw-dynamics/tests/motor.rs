use thunderjaw_core::*;
use thunderjaw_dynamics::*;

const STEP: Duration = Duration::from_millis(2);

/// A wheel on a wall, of 0.01 kg·m², that nothing else moves.
fn wheel(motor: Motor) -> Machine {
    let mut body = ArticulatedBody::new("wall", Base::Fixed).unwrap();
    let inertia = Inertia { mass: 0.0, center: Vector3::zeros(), moment: nalgebra::Matrix3::from_diagonal_element(0.01) };
    body.add(Link { name: "wheel".into(), parent: None, place: Transform3::identity(), joint: Joint::revolute("axle", Vector3::z()), inertia }).unwrap();
    let mut machine = Machine::new(body);
    machine.motors[0] = motor;
    machine
}

/// Its position, speed and torque after every step.
fn run(machine: &Machine, order: impl Fn(usize) -> JointCommand, steps: usize) -> Vec<[f64; 3]> {
    let (mut motion, mut scratch) = (Motion::new(machine.body().at_rest(Transform3::identity())), Scratch::default());
    (0..steps).map(|i| {
        machine.step(&mut motion, &order(i), &[], &Floor::default(), STEP, &mut scratch).unwrap();
        [motion.state.positions[0], motion.state.velocities[0], motion.torques[0]]
    }).collect()
}
fn torque(value: f64) -> JointCommand { JointCommand::Torques(vec![value]) }
fn target(value: f64) -> JointCommand { JointCommand::Targets { positions: vec![value], feed_forward: None } }

#[test]
fn a_motor_gives_no_more_than_it_can() {
    let motor = Motor { peak: 2.0, stall: 4.0, no_load: 20.0, ..Motor::default() };
    assert_eq!([0.0, 5.0, 10.0, 15.0, 20.0, 30.0, -10.0].map(|speed| motor.limit(speed)), [2.0, 2.0, 2.0, 1.0, 0.0, 0.0, 2.0]);
    // It speeds up at its peak, then along the slope, and never gets past its no-load speed.
    let ran = run(&wheel(motor), |_| torque(9.0), 1000);
    assert!((ran[20][1] - 21.0 * 0.4).abs() < 1e-9 && ran[20][2] == 2.0);
    assert!(ran.windows(2).all(|two| two[1][1] >= two[0][1]) && ran[999][1] <= 20.0 && ran[999][1] > 19.99, "{:?}", ran[999]);
    // Against its turning it gives all it has.
    let braked = run(&wheel(motor), |i| torque(if i < 200 { 9.0 } else { -9.0 }), 201);
    assert_eq!(braked[200][2], -2.0);
    assert_eq!(run(&wheel(Motor::none()), |_| torque(1.0), 3)[2], [0.0; 3]);
}

#[test]
fn stiff_gains_do_not_make_it_swing() {
    // Ten thousand times as stiff as an explicit controller could be at this step.
    for (stiffness, damping) in [(10.0, 0.6), (1e3, 5.0), (1e6, 0.0), (0.0, 1e4)] {
        let mut servo = Motor::servo(stiffness, damping, 1e9);
        servo.peak = f64::MAX;
        let ran = run(&wheel(servo), |_| target(1.0), 2000);
        assert!(ran.iter().all(|[position, ..]| (0.0..=2.0).contains(position)), "{stiffness} {damping}");
        if stiffness > 0.0 { assert!((ran[1999][0] - 1.0).abs() < 1e-3, "{stiffness} {damping}: {:?}", ran[1999]) }
    }
    // With a peak it gets there as fast as it can.
    let ran = run(&wheel(Motor::servo(50.0, 1.5, 1.0)), |_| target(1.0), 1000);
    println!("{:?} {:?}", ran.iter().map(|r| r[2].abs()).fold(0.0, f64::max), ran[999]);
    assert!(ran.iter().all(|[.., torque]| torque.abs() < 1.05) && (ran[999][0] - 1.0).abs() < 1e-6);
}

#[test]
fn an_order_takes_its_time() {
    for (millis, steps) in [(0, 0), (1, 1), (2, 1), (10, 5), (11, 5)] {
        let motor = Motor { delay: Duration::from_millis(millis), ..Motor::default() };
        let ran = run(&wheel(motor), |i| torque(i as f64 + 1.0), 12);
        let heard: Vec<f64> = ran.iter().map(|[.., torque]| *torque).collect();
        let expected: Vec<f64> = (0..12).map(|i| if i < steps { 0.0 } else { (i - steps) as f64 + 1.0 }).collect();
        assert_eq!(heard, expected, "{millis} ms");
    }
}

#[test]
fn a_target_needs_gains() {
    let machine = wheel(Motor::default());
    let mut motion = Motion::new(machine.body().at_rest(Transform3::identity()));
    let said = machine.step(&mut motion, &target(1.0), &[], &Floor::default(), STEP, &mut Scratch::default()).unwrap_err();
    assert_eq!(said.to_string(), "the motor of \"axle\" only takes torques: it has no gains");
}
