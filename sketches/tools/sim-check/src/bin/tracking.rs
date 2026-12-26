//! How long a tracker's step takes, by the number of targets, and the solvers alone.
use std::{hint::black_box, time::Instant};
use thunderjaw_core::*;
use thunderjaw_filters::*;
use thunderjaw_tracking::*;

fn main() {
    let mut rng = Rng::new(1);
    println!("{:>8} {:>16} {:>16} {:>16} {:>16}", "targets", "Hungarian", "Greedy", "turning", "Ukf");
    for count in [10, 30, 100, 300, 1000] {
        // Spread out so that each has about 40 square metres, as on a busy square.
        let side = (count as f64 * 40.0).sqrt();
        let mut u = || rng.uniform::<f64>() * side;
        let starts: Vec<_> = (0..count).map(|_| (Vector2::new(u(), u()), Vector2::new(u() / side - 0.5, u() / side - 0.5))).collect();
        let steps = if count < 300 { 60 } else { 20 };
        let scans: Vec<Vec<Detection>> = (0..steps).map(|i| {
            let mut seen: Vec<_> = starts.iter().filter(|_| rng.happens(0.9)).map(|(p, v)| (p + v * (i as f64 * 0.1)).push(0.0)).collect::<Vec<_>>();
            for _ in 0..count / 5 { seen.push(Vector3::new(rng.uniform::<f64>() * side, rng.uniform::<f64>() * side, 0.0)); }
            rng.shuffle(&mut seen);
            seen.into_iter().map(|p| Detection { position: (p + Vector3::new(rng.gaussian(0.0, 0.1), rng.gaussian(0.0, 0.1), 0.0)).into(), covariance: Matrix::identity() * 0.01 }).collect()
        }).collect();
        fn best<const N: usize, P: TargetModel<N, 2>, F: Filter<N>, A: Assignment>(tracker: Tracker<P, F, A>, scans: &[Vec<Detection>]) -> f64 {
            let tracker = Tracker { clutter: 5e-3, ..tracker };
            (0..5).map(|_| {
                let mut tracks = Tracks::new();
                let mut spent = 0.0;
                for (i, scan) in scans.iter().enumerate() {
                    let start = Instant::now();
                    tracker.step(&mut tracks, Time::from_nanos(i as i64 * 100_000_000), black_box(scan)).unwrap();
                    if i >= 10 { spent += start.elapsed().as_secs_f64(); }
                }
                spent / (scans.len() - 10) as f64 * 1e6
            }).fold(f64::MAX, f64::min)
        }
        let line = Tracker::new(ConstantVelocity::<2> { wander: 0.3 });
        let turn = Tracker::new(CoordinatedTurn { wander: 0.3, turn_wander: 0.2 });
        println!("{count:>8} {:>13.0} us {:>13.0} us {:>13.0} us {:>13.0} us", best(line, &scans), best(line.with_solver(Greedy), &scans), best(turn, &scans), best(line.with_filter(Ukf::default()), &scans));
    }
    println!("\n{:>8} {:>16} {:>16}   costs drawn evenly, every pair allowed", "size", "Hungarian", "Greedy");
    for size in [10, 100, 1000] {
        let costs = Costs::new(size, size, |_, _| rng.uniform::<f64>());
        fn time(costs: &Costs, solver: impl Assignment) -> f64 {
            (0..5).map(|_| { let start = Instant::now(); black_box(solver.solve(black_box(costs))); start.elapsed().as_secs_f64() * 1e6 }).fold(f64::MAX, f64::min)
        }
        println!("{size:>8} {:>13.0} us {:>13.0} us", time(&costs, Hungarian), time(&costs, Greedy));
    }
}
