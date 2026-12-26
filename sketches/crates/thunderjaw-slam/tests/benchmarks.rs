//! Experiments on public benchmark graphs, in TORO's format, from the folder in GRAPHS.
use std::time::Instant;
use thunderjaw_core::*;
use thunderjaw_slam::*;

fn read(name: &str) -> Vec<Vec<f64>> {
    let text = std::fs::read_to_string(format!("{}/{name}", std::env::var("GRAPHS").unwrap())).unwrap();
    text.lines().filter(|line| line.starts_with("EDGE")).map(|line| line.split_whitespace().skip(1).map(|v| v.parse().unwrap()).collect()).collect()
}

/// Each pose hung from the one before, as odometry gives them.
fn chain<P: Pose<N, T>, const N: usize, T: Float>(first: P, edges: Vec<Edge<P, N, T>>) -> Graph<P, N, T> {
    let count = edges.iter().map(|e| e.from.max(e.to) + 1).max().unwrap();
    let mut poses = vec![first; count];
    for k in 1..count {
        let step = edges.iter().find(|e| (e.from, e.to) == (k - 1, k) || (e.to, e.from) == (k - 1, k)).expect("a chain");
        poses[k] = poses[k - 1] * if step.to == k { step.measured } else { step.measured.inverse() };
    }
    Graph { poses, edges }
}

pub fn flat<T: Float>(name: &str) -> PoseGraph<T> {
    let l = T::lit;
    chain(Transform2::identity(), read(name).iter().map(|v| {
        let i = |k: usize| l(v[5 + k]);
        // TORO writes I11 I12 I22 I33 I13 I23, and g2o the upper triangle row by row.
        let [a, b, c, d, e, f] = if v[7] == 0.0 { [0, 1, 2, 3, 4, 5] } else { [0, 1, 4, 2, 5, 3] };
        let information = Matrix::<T, 3, 3>::new(i(a), i(b), i(c), i(b), i(d), i(e), i(c), i(e), i(f));
        Edge { from: v[0] as usize, to: v[1] as usize, measured: Transform2::new(l(v[4]), l(v[2]), l(v[3])), information, doubted: false }
    }).collect())
}

pub fn space<T: Float>(name: &str) -> PoseGraph3<T> {
    let l = T::lit;
    chain(Transform3::identity(), read(name).iter().map(|v| {
        let mut information = Matrix::<T, 6, 6>::zeros();
        let mut at = 8;
        for i in 0..6 { for j in i..6 { (information[(i, j)], information[(j, i)]) = (l(v[at]), l(v[at])); at += 1 } }
        // GTSAM takes the numbers of this file to be for the rotation first.
        if std::env::var("GTSAM").is_ok() { let old = information; information = Matrix::from_fn(|i, j| old[((i + 3) % 6, (j + 3) % 6)]) }
        let rotation = Rotation::from_euler_angles(l(v[5]), l(v[6]), l(v[7]));
        Edge { from: v[0] as usize, to: v[1] as usize, measured: Transform3::new(rotation, Vector3::new(l(v[2]), l(v[3]), l(v[4]))), information, doubted: false }
    }).collect())
}

fn solve<P: Pose<N, T>, const N: usize, T: Float>(name: &str, graph: &Graph<P, N, T>) {
    for method in [Method::GaussNewton, Method::LevenbergMarquardt] {
        let mut graph = graph.clone();
        let clock = Instant::now();
        let steps = std::env::var("STEPS").map_or(50, |v| v.parse().unwrap());
        let told = Solve { method, steps, ..Default::default() }.run(&mut graph);
        let took = clock.elapsed().as_secs_f64();
        match told {
            Ok(told) => println!("{name} {} poses, {} edges, {method:?}: {:.3} -> {:.6} in {} steps, {:.1} ms a step, settled {}", graph.poses.len(), graph.edges.len(), told.strain[0], told.strain[told.strain.len() - 1], told.strain.len() - 1, took * 1e3 / (told.strain.len() - 1) as f64, told.settled),
            Err(error) => println!("{name} {method:?}: {error}"),
        }
    }
}

#[test]
#[ignore]
fn plane() { for name in ["w100.graph", "w10000.graph", "w20000.txt"] { solve(name, &flat::<f64>(name)) } }

#[test]
#[ignore]
fn plane_in_f32() { solve("w10000.graph", &flat::<f32>("w10000.graph")) }

#[test]
#[ignore]
fn sphere() { solve("sphere2500.txt", &space::<f64>("sphere2500.txt")) }
