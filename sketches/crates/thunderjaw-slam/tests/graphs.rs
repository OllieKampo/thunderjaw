//! The pose graph, in the plane and in space.
use thunderjaw_core::*;
use thunderjaw_slam::{Error, *};

fn any(rng: &mut Rng, size: f64) -> f64 { (rng.uniform::<f64>() - 0.5) * 2.0 * size }
fn step2(rng: &mut Rng, size: f64) -> Transform2 { Transform2::new(any(rng, size), any(rng, size), any(rng, size)) }
fn step3(rng: &mut Rng, size: f64) -> Transform3 { Transform3::exp(&Twist3::from_vector(&Vector::<f64, 6>::from_fn(|_, _| any(rng, size)))) }

/// A walk of `count` poses, with edges between some that are far apart along the way.
fn walk<P: Pose<N, f64>, const N: usize>(count: usize, loops: usize, noise: f64, step: fn(&mut Rng, f64) -> P) -> (Graph<P, N>, Vec<P>) {
    let mut rng = Rng::new(3);
    let mut truth = vec![step(&mut rng, 1.0)];
    for _ in 1..count { let next = truth[truth.len() - 1] * step(&mut rng, 0.8); truth.push(next) }
    let mut graph = Graph::default();
    graph.poses.push(truth[0]);
    let pairs = (1..count).map(|to| (to - 1, to)).chain((0..loops).map(|k| (k * 7 % count, (k * 7 + count / 2) % count)));
    for (from, to) in pairs.collect::<Vec<_>>() {
        let measured = truth[from].inverse() * truth[to] * step(&mut rng, noise);
        if to == graph.poses.len() { let next = graph.poses[from] * measured; graph.poses.push(next) }
        let information = Matrix::from_diagonal(&Vector::from_fn(|i, _| 1.0 + i as f64)) / (noise * noise).max(1e-6);
        graph.edges.push(Edge { from, to, measured, information, doubted: false });
    }
    (graph, truth)
}

fn furthest<P: Pose<N, f64>, const N: usize>(graph: &Graph<P, N>, truth: &[P]) -> f64 {
    graph.poses.iter().zip(truth).map(|(a, b)| (a.inverse() * *b).log().norm()).fold(0.0, f64::max)
}

#[test]
fn it_finds_the_truth_again() {
    let (mut flat, truth) = walk(60, 12, 0.0, step2);
    for (k, pose) in flat.poses.iter_mut().enumerate().skip(1) { *pose = *pose * Transform2::new(0.1 * (k as f64).sin(), 0.2, -0.1) }
    assert!(Solve::default().run(&mut flat).unwrap().settled);
    assert!(furthest(&flat, &truth) < 1e-6);
    let (mut space, truth) = walk(60, 12, 0.0, step3);
    for pose in space.poses.iter_mut().skip(1) { *pose = *pose * Transform3::exp(&Twist3 { linear: Vector3::new(0.1, -0.2, 0.1), angular: Vector3::new(0.1, 0.05, -0.1) }) }
    assert!(Solve::default().run(&mut space).unwrap().settled);
    assert!(furthest(&space, &truth) < 1e-6);
}

#[test]
fn closed_loops_share_the_error_out() {
    for method in [Method::GaussNewton, Method::LevenbergMarquardt] {
        let (mut graph, truth) = walk(200, 60, 0.03, step2);
        let before = furthest(&graph, &truth);
        let told = Solve { method, ..Solve::default() }.run(&mut graph).unwrap();
        assert!(told.settled && told.strain.len() < 10, "{method:?} {:?}", told.strain);
        assert!(told.strain[told.strain.len() - 1] < told.strain[0] * 0.1);
        assert!(furthest(&graph, &truth) < before * 0.4, "{before} {}", furthest(&graph, &truth));
        // At rest nothing pulls: any small shove makes it worse.
        let strain = |graph: &PoseGraph| graph.edges.iter().map(|edge| graph.strain(edge)).sum::<f64>();
        let rest = strain(&graph);
        for (pose, i) in [(1, 0), (50, 1), (199, 2)] { for by in [-1e-3, 1e-3] {
            let mut other = graph.clone();
            other.poses[pose] = other.poses[pose] * Transform2::exp(&Twist2::from_vector(&Vector::<f64, 3>::from_fn(|k, _| if k == i { by } else { 0.0 })));
            assert!(strain(&other) > rest);
        } }
    }
}

#[test]
fn a_false_loop_is_outvoted_if_it_is_doubted() {
    let off = |doubted: bool| {
        let (mut graph, truth) = walk(100, 30, 0.01, step2);
        let information = graph.edges[0].information;
        graph.edges.push(Edge { from: 10, to: 90, measured: Transform2::new(1.0, 5.0, 5.0), information, doubted });
        Solve::default().run(&mut graph).unwrap();
        furthest(&graph, &truth)
    };
    assert!(off(true) < 0.1, "{}", off(true));
    assert!(off(false) > 0.5, "{}", off(false));
}

#[test]
fn it_says_what_is_wrong() {
    let (graph, _) = walk(10, 0, 0.01, step2);
    let run = |change: fn(&mut PoseGraph)| { let mut graph = graph.clone(); change(&mut graph); let before = graph.clone(); let error = Solve::default().run(&mut graph).unwrap_err(); assert_eq!(format!("{graph:?}"), format!("{before:?}")); error };
    assert!(matches!(run(|g| g.edges[4].to = 10), Error::Edge(4)));
    assert!(matches!(run(|g| g.edges[4].to = 4), Error::Edge(4)));
    assert!(matches!(run(|g| { g.edges.remove(4); }), Error::Loose(5..)));
    assert!(matches!(run(|g| g.edges[2].information[(1, 1)] = f64::NAN), Error::NotFinite));
    assert!(matches!(Solve { doubt: 0.0, ..Solve::default() }.run(&mut graph.clone()), Err(Error::Setting(_))));
}
