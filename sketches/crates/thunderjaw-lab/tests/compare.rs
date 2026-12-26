//! Comparisons behind the choices, run by hand:
//! cargo test --release -p thunderjaw-lab --test compare -- --ignored --nocapture
use thunderjaw_core::Rng;
use thunderjaw_lab::*;

fn space(n: usize) -> Space { (0..n).fold(Space::new(), |s, i| s.real(&format!("x{i:02}"), 0.0, 1.0)) }
fn place(s: &Setting) -> Vec<f64> { s.iter().map(|(name, _)| s.real(name).unwrap()).collect() }

fn sphere(u: &[f64]) -> f64 { u.iter().map(|u| { let x = 10.0 * u - 4.0; x * x }).sum() }
fn ellipsoid(u: &[f64]) -> f64 {
    let n = u.len() as f64 - 1.0;
    // Turned, so that no axis is on its own.
    let x: Vec<f64> = u.iter().map(|u| 10.0 * u - 4.0).collect();
    let sum: f64 = x.iter().sum::<f64>() * 2.0 / x.len() as f64;
    x.iter().enumerate().map(|(i, x)| 1e6f64.powf(i as f64 / n) * (x - sum).powi(2)).sum()
}
fn rosenbrock(u: &[f64]) -> f64 {
    let x: Vec<f64> = u.iter().map(|u| 10.0 * u - 5.0).collect();
    x.windows(2).map(|w| 100.0 * (w[1] - w[0] * w[0]).powi(2) + (1.0 - w[0]).powi(2)).sum()
}
fn branin(u: &[f64]) -> f64 {
    let (x, y) = (15.0 * u[0] - 5.0, 15.0 * u[1]);
    let pi = std::f64::consts::PI;
    (y - 5.1 / (4.0 * pi * pi) * x * x + 5.0 / pi * x - 6.0).powi(2) + 10.0 * (1.0 - 1.0 / (8.0 * pi)) * x.cos() + 10.0 - 0.39788735773
}
fn hartmann(u: &[f64]) -> f64 {
    let a = [[10.0, 3.0, 17.0, 3.5, 1.7, 8.0], [0.05, 10.0, 17.0, 0.1, 8.0, 14.0], [3.0, 3.5, 1.7, 10.0, 17.0, 8.0], [17.0, 8.0, 0.05, 10.0, 0.1, 14.0]];
    let p = [[1312.0, 1696.0, 5569.0, 124.0, 8283.0, 5886.0], [2329.0, 4135.0, 8307.0, 3736.0, 1004.0, 9991.0], [2348.0, 1451.0, 3522.0, 2883.0, 3047.0, 6650.0], [4047.0, 8828.0, 8732.0, 5743.0, 1091.0, 381.0]];
    let c = [1.0, 1.2, 3.0, 3.2];
    3.32236801 - (0..4).map(|i| c[i] * (-(0..6).map(|j| a[i][j] * (u[j] - p[i][j] * 1e-4f64).powi(2)).sum::<f64>()).exp()).sum::<f64>()
}

fn middle(mut v: Vec<f64>) -> f64 { v.sort_by(f64::total_cmp); v[v.len() / 2] }

/// How many settings until a function is below 1e-8.
#[test]
#[ignore]
fn cma_es_speed() {
    for (name, f, n, budget) in [("sphere", sphere as fn(&[f64]) -> f64, 5, 4000), ("sphere", sphere, 10, 6000), ("ellipsoid", ellipsoid, 5, 8000), ("ellipsoid", ellipsoid, 10, 20000), ("rosenbrock", rosenbrock, 5, 10000), ("rosenbrock", rosenbrock, 10, 30000)] {
        let counts: Vec<f64> = (0..21).map(|seed| {
            let e = Experiment { seeds: 1, budget, fresh: 0, seed, search: CmaEs { width: 0.2, ..Default::default() }.into(), ..Experiment::new("", space(n), Goal::least("score")) };
            let mut hit = f64::INFINITY;
            let objective = |s: &Setting, _| Ok(f(&place(s)));
            Runner { threads: 1, record: None }.run_watched(&e, &e.search, &objective, &mut |run| {
                if run.scores.scores["score"] < 1e-8 && hit.is_infinite() { hit = run.done as f64; }
                if hit.is_finite() { std::ops::ControlFlow::Break(()) } else { std::ops::ControlFlow::Continue(()) }
            }).unwrap();
            hit
        }).collect();
        println!("{name} {n}: {} of 21 got there, middle {}", counts.iter().filter(|c| c.is_finite()).count(), middle(counts));
    }
}

/// The best true value after a budget of settings, without noise and with it.
#[test]
#[ignore]
fn which_search() {
    for (name, f, n, count, noise) in [
        ("branin", branin as fn(&[f64]) -> f64, 2, 40, 0.0), ("hartmann", hartmann, 6, 60, 0.0), ("hartmann", hartmann, 6, 120, 0.0), ("sphere 4", sphere, 4, 60, 0.0),
        ("branin, noise", branin, 2, 40, 5.0), ("hartmann, noise", hartmann, 6, 120, 0.3),
    ] {
        for (which, search) in [("random", Method::from(Random {})), ("cma-es", CmaEs::default().into()), ("halving", Halving::default().into()), ("bayes", Bayes::default().into()), ("bayes, 4 at once", Bayes { batch: 4, ..Default::default() }.into())] {
            let seeds = if noise > 0.0 { 10 } else { 1 };
            let runs = 24;
            let start = std::time::Instant::now();
            let found: Vec<f64> = std::thread::scope(|scope| {
                let work: Vec<_> = (0..4).map(|core| { let search = search.clone(); scope.spawn(move || (0..runs).filter(|s| s % 4 == core).map(|seed| {
                    let e = Experiment { seeds, budget: count * u64::from(seeds), fresh: 0, seed, search: search.clone(), ..Experiment::new("", space(n), Goal::least("score")) };
                    let objective = |s: &Setting, seed: u64| Ok(f(&place(s)) + noise * Rng::new(seed).gaussian(0.0, 1.0) + 0.3 * noise * Rng::new(seed).child(s.to_string().bytes().fold(7u64, |h, b| h.wrapping_mul(31).wrapping_add(b.into()))).gaussian(0.0, 1.0));
                    let results = Runner { threads: 1, record: None }.run(&e, &objective).unwrap();
                    f(&place(&results.best().unwrap().unwrap().setting))
                }).collect::<Vec<_>>()) }).collect();
                work.into_iter().flat_map(|w| w.join().unwrap()).collect()
            });
            let mean = found.iter().sum::<f64>() / runs as f64;
            println!("{name:<16} {which:<18} after {count}: middle {:.4}, mean {mean:.4}, {:.0} ms each", middle(found), start.elapsed().as_secs_f64() * 4000.0 / runs as f64);
        }
    }
}

fn zdt1(u: &[f64]) -> [f64; 2] {
    let g = 1.0 + 9.0 * u[1..].iter().sum::<f64>() / (u.len() as f64 - 1.0);
    [u[0], g * (1.0 - (u[0] / g).sqrt())]
}
fn zdt2(u: &[f64]) -> [f64; 2] {
    let g = 1.0 + 9.0 * u[1..].iter().sum::<f64>() / (u.len() as f64 - 1.0);
    [u[0], g * (1.0 - (u[0] / g).powi(2))]
}
/// The area that a front covers below (1.1, 1.1).
fn covered(mut front: Vec<[f64; 2]>) -> f64 {
    front.retain(|p| p[0] < 1.1 && p[1] < 1.1);
    front.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let (mut area, mut top) = (0.0, 1.1);
    for [x, y] in front { if y < top { area += (1.1 - x) * (top - y); top = y; } }
    area
}

#[test]
#[ignore]
fn fronts() {
    for (name, f, all) in [("zdt1", zdt1 as fn(&[f64]) -> [f64; 2], 0.21 + 2.0 / 3.0), ("zdt2", zdt2, 0.21 + 1.0 / 3.0)] {
        for count in [60, 120] {
            for (which, search) in [("random", Method::from(Random {})), ("pareto", Pareto::default().into()), ("pareto, 4 at once", Pareto { batch: 4 }.into())] {
                let work: Vec<f64> = std::thread::scope(|scope| {
                    let work: Vec<_> = (0..12).map(|seed| { let search = search.clone(); scope.spawn(move || {
                        let e = Experiment { seeds: 1, budget: count, fresh: 0, seed, search, goals: vec![Goal::least("a"), Goal::least("b")], ..Experiment::new("", space(5), Goal::least("a")) };
                        let results = Runner { threads: 1, record: None }.run(&e, &|s: &Setting, _| { let [a, b] = f(&place(s)); Ok([("a", a), ("b", b)]) }).unwrap();
                        covered(results.front().unwrap().iter().map(|t| f(&place(&t.setting))).collect())
                    }) }).collect();
                    work.into_iter().map(|w| w.join().unwrap()).collect()
                });
                println!("{name} after {count}, {which:<18}: {:.1}% of the area", 100.0 * middle(work) / all);
            }
        }
    }
}

/// Whether each cloud should get seeds of its own, when most of the luck is new for every setting.
#[test]
#[ignore]
fn new_seeds() {
    for (name, f, n) in [("hartmann", hartmann as fn(&[f64]) -> f64, 6), ("sphere", sphere, 4)] {
        for (noise, common) in [(0.5, 0.0), (0.5, 0.9), (3.0, 0.0), (3.0, 0.9)] {
            for (which, search) in [("new", CmaEs::default()), ("same", CmaEs { new_seeds: false, ..Default::default() })] {
                let (mut promised, mut found) = (0.0, vec![]);
                for seed in 0..300 {
                    let e = Experiment { seeds: 5, budget: 1500, fresh: 0, seed, search: search.clone().into(), ..Experiment::new("", space(n), Goal::least("score")) };
                    let objective = |s: &Setting, seed: u64| {
                        let own = s.to_string().bytes().fold(7u64, |h, b| h.wrapping_mul(31).wrapping_add(b.into()));
                        Ok(f(&place(s)) + noise * (f64::sqrt(common) * Rng::new(seed).gaussian(0.0, 1.0) + f64::sqrt(1.0 - common) * Rng::new(seed).child(own).gaussian(0.0, 1.0)))
                    };
                    let results = Runner { threads: 1, record: None }.run(&e, &objective).unwrap();
                    let best = results.best().unwrap().unwrap();
                    promised += results.summary(best, "score").mean / 300.0;
                    found.push(f(&place(&best.setting)));
                }
                println!("{name}, noise {noise}, {:.0}% common, {which} seeds: {:.3} found, {promised:.3} promised", 100.0 * common, found.iter().sum::<f64>() / 300.0);
            }
        }
    }
}

/// What the lab takes for itself.
#[test]
#[ignore]
fn costs() {
    let took = |search: Method, count: u64, n: usize| {
        let e = Experiment { seeds: 1, budget: count, fresh: 0, search, ..Experiment::new("", space(n), Goal::least("score")) };
        let start = std::time::Instant::now();
        Runner { threads: 1, record: None }.run(&e, &|s: &Setting, _| Ok(sphere(&place(s)))).unwrap();
        start.elapsed().as_secs_f64()
    };
    println!("random: {:.1} us a run", took(Random {}.into(), 100_000, 6) * 10.0);
    println!("cma-es: {:.1} us a run", took(CmaEs { width: 0.3, size: Some(20), new_seeds: true }.into(), 50_000, 6) * 20.0);
    let bayes: Vec<f64> = [90, 100, 190, 200, 290, 300].map(|count| took(Bayes::default().into(), count, 6)).into();
    for i in 0..3 { println!("bayes: {:.0} ms for the next setting after {}", (bayes[2 * i + 1] - bayes[2 * i]) * 100.0, (i + 1) * 100) }
}
