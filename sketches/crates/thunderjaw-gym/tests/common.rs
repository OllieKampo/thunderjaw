#![allow(dead_code)]
use thunderjaw_core::{Duration, Rng};
use thunderjaw_dynamics::Gains;
use thunderjaw_gym::*;
use thunderjaw_sim::Dynamic;

pub const MODEL: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../thunderjaw-dynamics/tests/models/quadruped.xml");

pub fn robot() -> Dynamic {
    let mut robot = Dynamic::from_file(MODEL, &["own contact"]).unwrap();
    (robot.posture, robot.gains) = (Some("stand".to_owned()), Some(Gains { stiffness: 10.0, damping: 0.3 }));
    robot
}

pub fn walking() -> QuadrupedVelocity { QuadrupedVelocity::new(robot()) }

/// Without anything left to chance but where it stands.
pub fn plain() -> QuadrupedVelocity {
    let mut task = walking();
    task.arena.randomizer = Randomizer::none();
    task.noise = SenseNoise { gyro: 0.0, up: 0.0, positions: 0.0, velocities: 0.0 };
    task
}

/// Actions that anyone could take, the same each time.
pub fn anything(rng: &mut Rng, count: usize, size: f64) -> Vec<f32> { (0..count).map(|_| rng.gaussian(0.0, size) as f32).collect() }

pub fn ms(ms: i64) -> Duration { Duration::from_millis(ms) }
