//! The errand as the file has it, and in many other yards.
use std::fs::File;
use std::io::BufReader;
use thunderjaw::lab::{InScenario, Setting};
use thunderjaw::nav::State;
use thunderjaw::sim::{Replay, Run, Scenario};
use thunderjaw::{Time, Transform3};
use thunderjaw_demos::{Demo, Fetching, Play, Program, play};

const FILE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../scenarios/errand.toml");

fn errand(seed: u64, faults: bool) -> Fetching {
    let scenario = InScenario::load(FILE).unwrap().scenario(&Setting::new(), seed).unwrap();
    let Program::Errand(errand) = scenario.program().unwrap() else { panic!() };
    let mut run = Run::new(scenario.clone()).unwrap();
    run.simulation_mut().switch_faults(faults);
    errand.start(&scenario, run).unwrap()
}

#[test]
fn it_fetches_and_comes_back_and_the_log_runs_again() {
    let log = std::env::temp_dir().join(format!("errand-{}.tjlog", std::process::id()));
    let verdict = play(Scenario::load(FILE).unwrap(), &Play { log: Some(log.clone()), ..Play::default() }).unwrap();
    assert!(verdict.passed(), "{verdict}");
    let mut replay = Replay::<_, f64>::open(BufReader::new(File::open(&log).unwrap())).unwrap();
    assert_eq!(replay.rerun().unwrap(), None);
    std::fs::remove_file(log).unwrap();
}

/// With readings that come late or never, and a lidar that turns while the robot sways. Seed 519 is
/// one in which the very first reading of the joints is lost.
#[test]
fn it_does_the_same_with_poor_sensors() {
    for seed in [1, 519] {
        let verdict = play(Scenario::load(FILE).unwrap(), &Play { seed: Some(seed), faults: true, ..Play::default() }).unwrap();
        assert!(verdict.passed(), "seed {seed}:\n{verdict}");
    }
}

/// What the map in its head shows is what stands in the yard.
#[test]
fn its_map_is_the_yard() {
    let mut demo = errand(1, false);
    while !demo.run().done() && demo.step().unwrap() {}
    let trip = demo.trip.as_ref().unwrap();
    assert_eq!(trip.state(), State::Arrived);
    // Home again, by its own account and in truth.
    let truth = demo.truth().unwrap();
    assert!(demo.survey.pose().translation.norm() < 0.15 && truth.translation.norm() < 0.3, "{truth:?}");
    let map = demo.survey.map();
    let seen = map.grid().bounds();
    let size = seen.high - seen.low;
    assert!((14.0..20.0).contains(&size.x) && (8.0..17.0).contains(&size.y));
}

/// One run, a line for each second: `SEED=2 cargo test ... watch -- --ignored --nocapture`.
#[test]
#[ignore]
fn watch() {
    let seed = std::env::var("SEED").map_or(1, |n| n.parse().unwrap());
    let mut demo = errand(seed, std::env::var("FAULTS").is_ok());
    let mut tick = 0;
    loop {
        let on = !demo.run().done() && demo.step().unwrap();
        tick += 1;
        if tick % 50 == 0 || !on {
            let s = demo.run().simulation();
            let truth: Transform3 = s.robot(thunderjaw::RobotId(0)).unwrap().state().pose;
            let guess = demo.survey.pose();
            let status = demo.trip.as_ref().map(|trip| trip.status());
            let off = demo.truth().map_or([0.0; 3], |t| { let d = guess.translation - t.translation; [d.x, d.y, (guess.angle - t.angle).to_degrees()] });
            println!("{:5.1} at {:.2} {:.2} facing {:.0}°, off {off:.3?}, {:?}, told {:.2} {:.2}", (s.clock().now() - Time::ZERO).as_secs::<f64>(), truth.translation.x, truth.translation.y, truth.to_planar().angle.to_degrees(), status.map(|s| (s.state, s.left, s.off, s.searches)), demo.told.order.forward, demo.told.order.turn);
        }
        if !on { break }
    }
    println!("{}", demo.run_mut().verdict().unwrap());
}

/// What the gait makes of an order on the ground of the yard, from a stand, over seconds two to five
/// of it. Every number is over eight yards: how often it hardly does anything, and what it does on
/// average otherwise.
#[test]
#[ignore]
fn answers() {
    use std::sync::Arc;
    use thunderjaw::gym::Policy;
    use thunderjaw::sim::*;
    use thunderjaw::{Duration, RobotId, VelocityCommand};
    let policy = Arc::new(Policy::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../python/policies/quadruped.safetensors")).unwrap());
    let given = |seed: u64, forward: f64, turn: f64| {
        let mut s = InScenario::load(FILE).unwrap().scenario(&Setting::new(), seed).unwrap();
        (s.script, s.pass, s.duration) = (vec![], vec![], Duration::from_secs(6.0));
        s.robots[0].sensors.pop(); // the lidar
        let mut dog = Lockstep::new(Run::new(s).unwrap(), "dog").unwrap();
        let mut gait = policy.control().unwrap();
        let (mut sum, mut count) = ([0.0; 2], 0.0);
        while !dog.run().done() {
            let time = dog.senses().time - Time::ZERO;
            if time > Duration::from_secs(1.0) { dog.walk(VelocityCommand { forward, turn, ..VelocityCommand::default() }) }
            let order = gait.step(dog.senses()).unwrap();
            dog.step(order).unwrap();
            if time > Duration::from_secs(3.0) {
                let state = *dog.run().simulation().robot(RobotId(0)).unwrap().state();
                let along = state.pose.rotation * thunderjaw::Vector3::x();
                sum[0] += state.velocity().dot(&along);
                sum[1] += state.twist.angular.z;
                count += 1.0;
            }
        }
        sum.map(|v| v / count)
    };
    let orders: Vec<(f64, f64)> = [0.0, 0.1, 0.2, 0.3, 0.4, 0.55].iter().flat_map(|f| [0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.5].map(|t| (*f, t))).collect();
    let part = orders.len().div_ceil(4);
    let rows: Vec<String> = std::thread::scope(|scope| {
        let threads: Vec<_> = orders.chunks(part).map(|part| scope.spawn(|| part.iter().map(|&(f, t)| {
            let all: Vec<[f64; 2]> = (0..8).map(|k| given(k, f, if k % 2 == 0 { t } else { -t })).collect();
            let share = |v: &[f64; 2], k: usize| if f == 0.0 && t == 0.0 { 1.0 } else { ((v[0] / f.max(0.1)).powi(2) + (v[1] * if k % 2 == 0 { 1.0 } else { -1.0 } / t.max(0.2)).powi(2)).sqrt() };
            let lazy = all.iter().enumerate().filter(|(k, v)| share(v, *k) < 0.3).count();
            let mean = |i: usize| all.iter().enumerate().map(|(k, v)| if i == 1 && k % 2 == 1 { -v[i] } else { v[i] }).sum::<f64>() / 8.0;
            format!("forward {f:.2} turn {t:.2}: {:.2} {:.2}   does nothing {lazy} of 8", mean(0), mean(1))
        }).collect::<Vec<_>>())).collect();
        threads.into_iter().flat_map(|thread| thread.join().unwrap()).collect()
    });
    println!("{}", rows.join("\n"));
}
