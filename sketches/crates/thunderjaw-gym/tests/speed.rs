//! `cargo test --release -p thunderjaw-gym --test speed -- --ignored --nocapture`
mod common;
use common::*;
use std::time::Instant;
use thunderjaw_core::Rng;
use thunderjaw_gym::*;

#[test]
#[ignore = "a measurement"]
fn how_many_steps_a_second() {
    let task = Task::from(walking());
    let count = 2048;
    let actions: Vec<f32> = anything(&mut Rng::new(1), count * 12, 0.3);
    let measure = |name: &str, mut batch: BatchEnv<Box<dyn Env>>, threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
        pool.install(|| {
            let mut rows = batch.rows();
            batch.reset(&mut rows.observations).unwrap();
            for _ in 0..50 { batch.step(&actions, rows.each()).unwrap() }
            let (begin, mut steps) = (Instant::now(), 0);
            while begin.elapsed().as_secs_f64() < 4.0 { batch.step(&actions, rows.each()).unwrap(); steps += count }
            println!("{name}, {threads} threads: {:.0} steps of the loop a second", steps as f64 / begin.elapsed().as_secs_f64());
        });
    };
    for threads in [1, 4] {
        measure("f64", task.batch::<f64>(count, 1).unwrap(), threads);
        measure("f32", task.batch::<f32>(count, 1).unwrap(), threads);
    }
}
