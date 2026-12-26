mod common;
use common::*;
use std::sync::Arc;
use thunderjaw_core::{Duration, Rng, VelocityCommand};
use thunderjaw_gym::*;
use thunderjaw_sim::{Robot as _, WorldSpec, Terrain};

#[test]
fn standing_still_is_worth_what_the_formulas_say() {
    let mut task = plain();
    task.commands.often = [0.0; 3]; // asked to stand
    let mut env = task.env::<f64>().unwrap();
    let mut seen = vec![0.0; env.sizes().observation()];
    env.reset(1, &mut seen).unwrap();
    assert_eq!(env.command(), VelocityCommand::default());
    let mut result = StepResult { reward: 0.0, failed: true };
    for _ in 0..200 { result = env.step(&[0.0; 12], &mut seen).unwrap() }
    // Speed and turn as asked give 1 and 0.5 a second, and the stance almost 0.5.
    assert!(!result.failed && (1.4..2.0).contains(&(result.reward / 0.02)), "{result:?}");
    let feet = &env.rollout().feet;
    assert!(feet.iter().all(|foot| foot.down && foot.height.abs() < 1e-3 && foot.velocity.norm() < 1e-3), "{feet:?}");
    let up = &seen[3..6];
    assert!(up[2] > 0.999, "{up:?}");
    // Four feet down, and what is hidden says so.
    let hidden = &seen[45..];
    let feet = &hidden[9 + 36..];
    assert_eq!([feet[0], feet[5], feet[10], feet[15]], [1.0; 4]);
    assert_eq!(hidden.len(), env.sizes().hidden);
    let (names, sums) = env.terms();
    assert_eq!(names.len(), sums.len());
    let of = |name: &str| sums[names.iter().position(|n| *n == name).unwrap()];
    assert!((3.0..4.0).contains(&of("speed")) && of("slip") == 0.0 && of("fall") == 0.0, "{names:?} {sums:?}");
}

#[test]
fn limp_legs_and_wild_ones_fall() {
    let mut env = walking().env::<f64>().unwrap();
    let mut seen = vec![0.0; env.sizes().observation()];
    let mut rng = Rng::new(5);
    let mut lengths = vec![];
    for seed in 0..20 {
        env.reset(seed, &mut seen).unwrap();
        lengths.push((1..=1000).find(|_| env.step(&anything(&mut rng, 12, 6.0), &mut seen).unwrap().failed).unwrap_or(1000));
    }
    assert!(lengths.iter().filter(|&&n| n < 1000).count() >= 18, "{lengths:?}");
}

#[test]
fn every_attempt_has_a_robot_of_its_own() {
    let mut task = walking();
    task.arena.randomizer = Randomizer { load: [0.0, 1.0], delay: [Duration::ZERO, ms(12)], ..Randomizer::default() };
    let mut env = task.env::<f64>().unwrap();
    let mut seen = vec![0.0; env.sizes().observation()];
    let (mut masses, mut grips, mut peaks, mut delays) = (vec![], vec![], vec![], vec![]);
    for seed in 0..200 {
        env.reset(seed, &mut seen).unwrap();
        let machine = &env.rollout().robot.machine;
        masses.push(machine.body().mass());
        grips.push(env.rollout().world.friction.unwrap());
        peaks.push(machine.motors[3].peak);
        delays.push(machine.motors[3].delay.as_secs::<f64>());
        // A motor's gains go with its strength, and all hear an order together.
        for motor in &machine.motors {
            assert!((motor.gains.unwrap().stiffness / 10.0 - motor.peak / 3.0).abs() < 1e-12 && motor.delay == machine.motors[0].delay);
        }
    }
    let ends = |list: &[f64]| (list.iter().copied().fold(f64::MAX, f64::min), list.iter().copied().fold(0.0, f64::max));
    let near = |found: (f64, f64), low: f64, high: f64| assert!(found.0 >= low - 1e-9 && found.0 < low + 0.1 * (high - low) && found.1 <= high + 1e-9 && found.1 > high - 0.1 * (high - low), "{found:?}, {low} to {high}");
    (near(ends(&grips), 0.4, 1.0), near(ends(&peaks), 2.7, 3.3), near(ends(&delays), 0.0, 0.012));
    let (low, high) = ends(&masses);
    assert!((2.6..2.9).contains(&low) && (3.7..4.0).contains(&high), "{low} {high}");
    // The numbers follow from the seed alone, whatever came before it.
    env.reset(7, &mut seen).unwrap();
    assert_eq!(env.rollout().robot.machine.body().mass(), masses[7]);
}

#[test]
fn what_is_not_random_stays_the_same_when_something_else_is() {
    let command = |task: QuadrupedVelocity| {
        let mut env = task.env::<f64>().unwrap();
        env.reset(3, &mut vec![0.0; env.sizes().observation()]).unwrap();
        (env.command(), env.rollout().robot.state().pose)
    };
    assert_eq!(command(plain()), command(walking()));
}

#[test]
fn pushes_come_and_go() {
    let mut task = plain();
    task.arena.randomizer.push = Pushing { every: [ms(500), ms(700)], speed: [0.4, 0.4], time: ms(100) };
    let mut env = task.env::<f64>().unwrap();
    let mut seen = vec![0.0; env.sizes().observation()];
    env.reset(1, &mut seen).unwrap();
    let pushed: Vec<bool> = (0..200).map(|_| { env.step(&[0.0; 12], &mut seen).unwrap(); env.rollout().push.norm() > 0.0 }).collect();
    let starts = pushed.windows(2).filter(|w| !w[0] && w[1]).count();
    let share = pushed.iter().filter(|&&p| p).count();
    assert!((5..=6).contains(&starts) && share == 5 * starts, "{starts} {share}");
    assert!((env.rollout().robot.machine.body().mass() * 4.0 - 11.2).abs() < 1e-9); // N, for 0.1 s
}

#[test]
fn it_stands_on_hills_too() {
    let mut task = plain();
    task.commands.often = [0.0; 3];
    let hills = Terrain::rough([6.0, 6.0], 0.04, 0.5, 1);
    task.arena.world = WorldSpec { terrain: Some(hills), ..WorldSpec::default() };
    let mut env = task.env::<f64>().unwrap();
    let mut seen = vec![0.0; env.sizes().observation()];
    for seed in 0..5 {
        env.reset(seed, &mut seen).unwrap();
        assert!((0..100).all(|_| !env.step(&[0.0; 12], &mut seen).unwrap().failed));
    }
}

#[test]
fn a_task_survives_a_file() {
    for task in [plain(), walking()].map(Task::from).into_iter().chain([PendulumTask::default().into(), CartPoleTask::default().into()]) {
        assert_eq!(Task::from_toml(&task.to_toml().unwrap()).unwrap(), task);
    }
}

#[test]
fn a_policy_and_its_task_survive_a_file() {
    let mut rng = Rng::new(1);
    let mut some = |n: usize| anything(&mut rng, n, 0.1);
    let layers = vec![Layer { weights: some(45 * 16), biases: some(16) }, Layer { weights: some(16 * 12), biases: some(12) }];
    let policy = Policy::new(walking().into(), some(45), vec![1.0; 45], layers).unwrap();
    let bytes = policy.to_bytes().unwrap();
    let again = Policy::from_bytes(&bytes).unwrap();
    assert_eq!(again, policy);
    let seen = some(45);
    assert_eq!(policy.act(&seen).unwrap(), again.act(&seen).unwrap());
    // By hand, without the clever sums.
    let row = |layer: &Layer, input: &[f32], i: usize| layer.biases[i] as f64 + input.iter().enumerate().map(|(j, &v)| f64::from(v) * f64::from(layer.weights[i * input.len() + j])).sum::<f64>();
    let first: Vec<f32> = seen.iter().zip(&policy.mean).map(|(v, m)| v - m).collect();
    let middle: Vec<f32> = (0..16).map(|i| { let v = row(&policy.layers[0], &first, i); if v < 0.0 { v.exp_m1() as f32 } else { v as f32 } }).collect();
    for (i, v) in policy.act(&seen).unwrap().iter().enumerate() { assert!((f64::from(*v) - row(&policy.layers[1], &middle, i)).abs() < 1e-6) }

    assert!(Arc::new(again).control::<f64>().is_ok());
    let wrong = |bytes: &[u8]| Policy::from_bytes(bytes).unwrap_err().to_string();
    assert!(wrong(b"nonsense").contains("not a safetensors file"));
    assert!(wrong(&bytes[..bytes.len() - 4]).contains("not a safetensors file"));
    let mut short = policy.clone();
    short.layers.pop();
    assert!(Arc::new(short).control::<f64>().is_err());
    assert!(policy.act(&seen[1..]).is_err());
}

#[test]
fn the_bare_robot_shows_what_the_task_sees() {
    let task = plain();
    let (mut walk, mut bare) = (task.env::<f64>().unwrap(), task.arena.env::<f64>().unwrap());
    let (mut seen, mut all) = (vec![0.0; walk.sizes().observation()], vec![0.0; bare.sizes().seen]);
    let layout = bare.layout();
    assert_eq!(layout.iter().map(|field| field.size).sum::<usize>(), all.len());
    (walk.reset(4, &mut seen).unwrap(), bare.reset(4, &mut all).unwrap());
    let stance: Vec<f64> = bare.0.start().positions.clone();
    let mut rng = Rng::new(2);
    for _ in 0..20 {
        let action = anything(&mut rng, 12, 0.3);
        let targets: Vec<f32> = action.iter().zip(&stance).map(|(&a, rest)| (rest + f64::from(a) * task.reach) as f32).collect();
        (walk.step(&action, &mut seen).unwrap(), bare.step(&targets, &mut all).unwrap());
    }
    let of = |name: &str| { let field = layout.iter().find(|field| field.name == name).unwrap(); &all[field.start..][..field.size] };
    let hidden = &seen[45..];
    for (there, here) in [(of("linear"), &hidden[..3]), (of("angular"), &hidden[3..6]), (of("velocities"), &hidden[21..33]), (of("torques"), &hidden[33..45])] {
        assert!(there.iter().zip(here).all(|(a, b)| (a - b).abs() < 1e-3), "{there:?} {here:?}"); // targets in f32
    }
}

/// Half a metre a second, over ice, with a push from the side and half a kilogram on its back.
#[test]
fn the_trained_policy_walks_in_the_robots_own_loop() {
    use thunderjaw_sim::*;
    let policy = Arc::new(Policy::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../../python/policies/quadruped.safetensors")).unwrap());
    let Task::QuadrupedVelocity(task) = &policy.task else { panic!("another task") };
    let load = Some(Load { mass: 0.5, at: [0.0, 0.0, 0.04], size: [0.1, 0.05, 0.02], on: None });
    let mut s = Scenario::<f64> { duration: Duration::from_secs(8.0), seed: 1, ..Scenario::default() };
    let dog = s.add_robot("dog", Dynamic { load, ..task.arena.robot.clone() }, At { z: -0.013, ..At::default() });
    dog.mount("joints", JointEncoders { resolution: 0.001, velocity_noise: 0.05 }, 50.0, At::default());
    dog.mount("imu", Imu::default(), 50.0, At::default());
    s.world.patches.push(Patch { center: [1.8, 0.0], size: [1.0, 3.0], yaw: 0.0, friction: 0.15 });
    s.cue(Duration::from_secs(1.0), "dog", Order::Velocity(VelocityCommand { forward: 0.5, ..VelocityCommand::default() }));
    s.cue(Duration::from_secs(6.0), "dog", Order::Push(Shove { force: nalgebra::Vector3::new(0.0, 15.0, 0.0), time: Duration::from_millis(100), on: None }));
    let mut dog = Lockstep::new(Run::new(s).unwrap(), "dog").unwrap();
    dog.drive(&mut policy.control().unwrap()).unwrap();
    let gait = dog.gait();
    assert!(gait.fall.is_none() && gait.speed_error.unwrap() < 0.1 && gait.busiest() < 0.25, "{gait:?}");
}

#[test]
fn a_robot_that_is_bolted_down_cannot_be_asked_to_walk() {
    let arm = r#"<mujoco><worldbody><body name="arm"><joint name="shoulder" type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 0 0 1" size="0.02" mass="1"/></body></worldbody></mujoco>"#;
    let gains = robot().gains;
    let task = QuadrupedVelocity::new(thunderjaw_sim::Dynamic { text: Some(arm.into()), gains, ..Default::default() });
    let error = task.env::<f64>().err().unwrap().to_string();
    assert!(error.contains("bolted"), "{error}");
}
