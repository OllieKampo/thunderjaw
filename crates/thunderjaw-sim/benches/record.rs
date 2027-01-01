//! What a log adds to a run, and how long it takes to read one. `just bench
//! sim` runs this. The run is the one behind release 0.2.0's gate: 16 s in
//! 8,000 steps, with wheel odometry and a lidar.

use criterion::{BatchSize, Criterion};
use std::fs::{self, File};
use std::io::{self, Cursor, Write};
use std::sync::{Arc, Mutex};
use thunderjaw_core::{Duration, Float, Rng, Time};
use thunderjaw_sim::{Keep, Replay, Run, Scenario};

const ROUTE: &str = include_str!("../../../scenarios/route.toml");

/// Keeps what a run writes, for after the run.
#[derive(Clone, Default)]
struct Kept(Arc<Mutex<Vec<u8>>>);

impl Write for Kept {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.0.lock().expect("nobody else writes").write(bytes)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn route<T: Float>() -> Run<T> {
    let scenario = Scenario::from_toml(ROUTE).expect("it is a scenario");
    Run::new(scenario).expect("it makes sense")
}

fn finish<T: Float>(mut run: Run<T>) {
    let verdict = run.finish().expect("nothing goes wrong");
    run.close_log().expect("there is room");
    assert!(verdict.passed());
}

/// All of a run but putting it together: its steps, and its log from the
/// header to the index.
fn writing<T: Float>(c: &mut Criterion, number: &str) {
    let mut group = c.benchmark_group("record");
    group.sample_size(20);
    let mut time = |name: &str, record: &dyn Fn(&mut Run<T>)| {
        group.bench_function(format!("{name}, {number}"), |b| {
            let play = |mut run: Run<T>| {
                record(&mut run);
                finish(run);
            };
            b.iter_batched(route::<T>, play, BatchSize::LargeInput);
        });
    };
    time("the route without a log", &|_| {});
    time("the route with a log that is not stored", &|run| {
        run.record(io::sink(), Keep::default()).expect("it begins");
    });
    let path = std::env::temp_dir().join(format!("thunderjaw-{}.tjlog", std::process::id()));
    time("the route with a log in a file", &|run| {
        let file = File::create(&path).expect("there is a folder for it");
        run.record(file, Keep::default()).expect("it begins");
    });
    // It is not there if only others were asked for.
    _ = fs::remove_file(path);
}

fn reading<T: Float>(c: &mut Criterion, number: &str) {
    let kept = Kept::default();
    let mut run = route::<T>();
    run.record(kept.clone(), Keep::default())
        .expect("it begins");
    finish(run);
    let bytes = kept.0.lock().expect("nobody writes any more").clone();
    let open = || Replay::<_, T>::open(Cursor::new(&bytes[..])).expect("it is a log");

    let mut group = c.benchmark_group("record");
    group.bench_function(format!("a log is opened, {number}"), |b| b.iter(open));
    let mut log = open();
    let mut rng = Rng::new(1);
    group.bench_function(format!("any moment of it is found, {number}"), |b| {
        b.iter(|| {
            let seconds = 16.0 * rng.uniform::<f64>();
            let time = Time::ZERO + Duration::from_secs(seconds);
            log.seek(time).expect("it is as it was written");
        });
    });
    group.sample_size(20);
    group.bench_function(format!("all of it is read, {number}"), |b| {
        b.iter(|| {
            log.seek(Time::ZERO).expect("it is as it was written");
            let mut steps = 0;
            while log.step().expect("it is as it was written").is_some() {
                steps += 1;
            }
            assert_eq!(steps, 8000);
        });
    });
    group.bench_function(format!("it is run again, {number}"), |b| {
        b.iter(|| assert!(log.rerun().expect("it has a scenario").is_same()));
    });
    let mut other = open();
    group.bench_function(format!("it is compared with another, {number}"), |b| {
        b.iter(|| assert!(log.compare(&mut other).expect("both are whole").is_same()));
    });
}

fn main() {
    let mut c = Criterion::default().configure_from_args();
    writing::<f64>(&mut c, "f64");
    writing::<f32>(&mut c, "f32");
    reading::<f64>(&mut c, "f64");
    reading::<f32>(&mut c, "f32");
    c.final_summary();
}
