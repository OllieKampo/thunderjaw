use thunderjaw_core::*;
fn twist<T: Float>(v: [f64; 6]) -> Twist3<T> {
    Twist3 { linear: Vector3::new(v[0], v[1], v[2]).map(T::lit), angular: Vector3::new(v[3], v[4], v[5]).map(T::lit) }
}
fn round_trip<T: Float>(tol: f64) {
    let mut rng = Rng::new(1);
    for scale in [0.0, 1e-7, 1e-5, 1e-4, 1e-3, 0.05, 0.0999, 0.11, 0.5, 1.5] {
        for _ in 0..200 {
            let v: [f64; 6] = core::array::from_fn(|i| rng.gaussian(0.0, 1.0) * if i < 3 { 1.0 } else { scale });
            let t = twist::<T>(v);
            if t.angular.norm().to_f64() > 3.0 { continue; }
            let back = Transform3::exp(&t).log();
            let e = (back.to_vector() - t.to_vector()).norm().to_f64();
            assert!(e < tol, "scale {scale} err {e}");
            // against f64 with a direct series sum of the V matrix
            let w = nalgebra::Matrix3::<f64>::new(0.,-v[5],v[4], v[5],0.,-v[3], -v[4],v[3],0.);
            let (mut term, mut sum) = (nalgebra::Matrix3::<f64>::identity(), nalgebra::Matrix3::<f64>::identity());
            for k in 1..40 { term = term * w / (k as f64 + 1.0); sum += term; }
            let expect = sum * Vector3::new(v[0], v[1], v[2]);
            let got = Transform3::exp(&t).translation.map(|x: T| x.to_f64());
            assert!((expect - got).norm() < tol, "scale {scale} V err {}", (expect-got).norm());
        }
    }
}
#[test] fn exp_log_f64() { round_trip::<f64>(1e-10); }
#[test] fn exp_log_f32() { round_trip::<f32>(2e-5); }
#[test] fn plus_minus_inverse_points() {
    let a = Transform3::exp(&twist::<f64>([1., 2., 3., 0.3, -0.8, 1.1]));
    let b = Transform3::exp(&twist::<f64>([-1., 0.5, 2., -0.6, 0.2, 0.4]));
    let c = a.plus(&b.minus(&a));
    assert!((c.translation - b.translation).norm() < 1e-12 && c.rotation.angle_to(&b.rotation) < 1e-7);
    let p = Point3::new(0.3, -2.0, 5.0);
    assert!((a.to_child(a.to_parent(p)) - p).norm() < 1e-12);
    assert!(((a * b).to_parent(p) - a.to_parent(b.to_parent(p))).norm() < 1e-12);
    // adjoint: a * exp(t) == exp(Ad_a t) * a
    let t = twist::<f64>([0.1, -0.2, 0.3, 0.2, 0.1, -0.3]);
    let l = a * Transform3::exp(&t);
    let r = Transform3::exp(&Twist3::from_vector(&(a.adjoint() * t.to_vector()))) * a;
    assert!((l.translation - r.translation).norm() < 1e-12);
    let h = a.cast::<f32>().cast::<f64>();
    assert!((h.translation - a.translation).norm() < 1e-6);
    assert!((a.interpolate(&b, 1.0).translation - b.translation).norm() < 1e-12);
}
#[test] fn planar() {
    let t = Transform2::<f32>::exp(&Twist2 { linear: Vector2::new(1.0, 0.0), angular: 1e-4 });
    assert!((t.translation.y - 5e-5).abs() < 1e-9);
    let q = Transform2::exp(&Twist2 { linear: Vector2::new(std::f64::consts::FRAC_PI_2, 0.0), angular: std::f64::consts::FRAC_PI_2 });
    assert!((q.translation - Vector2::new(1.0, 1.0)).norm() < 1e-12);
    assert!((q.to_parent(Point2::new(1.0, 0.0)) - Point2::new(1.0, 2.0)).norm() < 1e-12);
    let pi = std::f64::consts::PI;
    assert_eq!(wrap_angle(-pi), pi); assert_eq!(wrap_angle(pi), pi); assert!((wrap_angle(3.5 * pi) + 0.5 * pi).abs() < 1e-12);
}
/// The plane is a slice of space, so both give the same answers there.
#[test] fn planar_is_spatial_and_level() {
    let mut rng = Rng::new(3);
    let mut any = |size: f64| (rng.uniform::<f64>() - 0.5) * size;
    let near = |a: Transform2, b: Transform3| (a.to_spatial(0.0).translation - b.translation).norm() < 1e-12 && a.to_spatial(0.0).rotation.angle_to(&b.rotation) < 1e-7;
    for i in 0..1000 {
        let size = [1e-9, 1e-3, 1.0, 6.2][i % 4];
        let (a, b) = (Transform2::new(any(6.2), any(9.0), any(9.0)), Transform2::new(any(size), any(size), any(size)));
        let (c, d) = (a.to_spatial(0.0), b.to_spatial(0.0));
        assert!(near(a * b, c * d) && near(a.inverse(), c.inverse()) && near(a.interpolate(&b, 0.3), c.interpolate(&d, 0.3)));
        let (small, same) = (b.log(), d.log());
        assert!((small.linear - same.linear.xy()).norm() < 1e-12 && (small.angular - same.angular.z).abs() < 1e-12, "{small:?} {same:?}");
        assert!(near(Transform2::exp(&small), d) && near(a.plus(&b.minus(&a)), d));
        let p = Point2::new(any(5.0), any(5.0));
        assert!((a.to_child(a.to_parent(p)) - p).norm() < 1e-12);
        let flat = |m: Matrix<f64, 6, 6>| Matrix::<f64, 3, 3>::from_fn(|i, j| m[([0, 1, 5][i], [0, 1, 5][j])]);
        assert!((a.adjoint() - flat(c.adjoint())).norm() < 1e-12);
        let short = b.cast::<f32>().log();
        assert!((short.linear.cast::<f64>() - small.linear).norm() < 3e-6 * size && (f64::from(short.angular) - small.angular).abs() < 1e-6 * size, "{size}: {short:?} {small:?}");
    }
}
#[test] fn frames() {
    let mut tree = FrameTree::<f64>::new();
    let body = tree.add(FrameId::WORLD, "rover", Transform3::from_translation(2.0, 1.0, 0.0)).unwrap();
    let lidar = tree.add(body, "rover/lidar", Transform3::from_translation(0.1, 0.0, 0.4)).unwrap();
    assert_eq!(lidar, FrameId::named("rover/lidar"));
    assert!((tree.between(FrameId::WORLD, lidar).unwrap().translation - Vector3::new(2.1, 1.0, 0.4)).norm() < 1e-12);
    assert!((tree.between(lidar, body).unwrap().translation - Vector3::new(-0.1, 0.0, -0.4)).norm() < 1e-12);
    let i = Transform3::<f64>::identity();
    let wb = Framed { parent: FrameId::WORLD, child: body, transform: i };
    let bl = Framed { parent: body, child: lidar, transform: i };
    assert!(wb.then(bl).is_ok()); assert!(bl.then(wb).is_err());
    assert!(tree.add(body, "rover", i).is_err() && tree.add(FrameId::named("no"), "x", i).is_err());
}
#[test] fn noise() {
    let mut a = Rng::new(7); let c1: f64 = a.child(3).uniform();
    for _ in 0..100 { a.uniform::<f64>(); }
    assert_eq!(c1, a.child(3).uniform::<f64>()); assert_ne!(c1, a.child(4).uniform::<f64>());
    let n = 200_000; let (mut m, mut s) = (0.0, 0.0);
    for _ in 0..n { let x: f64 = a.gaussian(1.0, 2.0); m += x; s += x * x; }
    let (m, v) = (m / n as f64, s / n as f64 - (m / n as f64).powi(2));
    assert!((m - 1.0).abs() < 0.02 && (v - 4.0).abs() < 0.05, "{m} {v}");
    let mut lo = 1f32; let mut hi = 0f32;
    for _ in 0..1_000_000 { let x: f32 = a.uniform(); lo = lo.min(x); hi = hi.max(x); }
    assert!(lo >= 0.0 && hi < 1.0);
    let g = Gaussian { mean: Vector2::new(1.0, 2.0), covariance: Matrix::<f64, 2, 2>::new(2.0, 0.5, 0.5, 1.0) };
    assert!(g.sample(&mut a).is_ok());
    assert!((0..1000).all(|_| a.below(6) < 6));
    // Flat, empty and impossible covariances
    let flat = Matrix::<f64, 3, 3>::new(4.0, 2.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0, 0.0);
    let g = Gaussian { mean: Vector3::new(1.0, 2.0, 3.0), covariance: flat };
    for _ in 0..100 { let x = g.sample(&mut a).unwrap(); assert!((x.x - 1.0 - 2.0 * (x.y - 2.0)).abs() < 1e-12 && x.z == 3.0); }
    let bad = [Matrix::<f32, 2, 2>::new(0.0, 1.0, 1.0, 0.0), Matrix::<f32, 2, 2>::new(1.0, 2.0, 2.0, 1.0), Matrix::<f32, 2, 2>::new(f32::NAN, 0.0, 0.0, 1.0), Matrix::<f32, 2, 2>::new(-1.0, 0.0, 0.0, 1.0)];
    for covariance in bad { assert!(Gaussian { mean: Vector2::zeros(), covariance }.sample(&mut a).is_err(), "{covariance}"); }
    for seed in 0..20_000 {
        let mut rng = Rng::new(seed); // of rank 1 to 5, in f32
        let half = Matrix::<f32, 5, 5>::from_fn(|_, column| if column as u64 <= seed % 5 { rng.gaussian(0.0, 1.0) } else { 0.0 });
        let whole = half * half.transpose(); let mut root = whole;
        square_root(whole.as_slice(), root.as_mut_slice(), 5).unwrap();
        assert!((root * root.transpose() - whole).abs().max() < 2e-5 * whole.max(), "{seed} {whole} {root}");
    }
}
struct Wall; // blocked from x = 3
impl Occupancy<2> for Wall {
    fn is_free(&self, p: &Point2<f64>) -> bool { p.x < 3.0 }
    fn is_segment_free(&self, a: &Point2<f64>, b: &Point2<f64>) -> bool { a.x < 3.0 && b.x < 3.0 }
}
#[test] fn occupancy() {
    let hit = Wall.first_hit(&Point2::new(0.0, 0.0), &Point2::new(10.0, 0.0)).unwrap();
    assert!((hit.x - 3.0).abs() < 1e-5);
    assert_eq!(Wall.state(&Point2::new(4.0, 0.0)), CellState::Occupied);
}
#[test] fn time() {
    assert_eq!(Duration::from_hz(500), Duration::from_millis(2));
    let mut t = Time::ZERO; for _ in 0..1_000_000 { t = t + Duration::from_hz(500); }
    assert_eq!(t.as_nanos(), 2_000_000_000_000);
    let dt: f64 = Duration::from_millis(2).as_secs(); assert!((dt - 0.002).abs() < 1e-18);
}
#[test] fn defaults() {
    let t = Transform3::from_translation(2.0, 1.0, 0.5); // falls back to f64
    let _: f64 = t.translation.x;
}
#[test] fn hexes() { println!("HEX {:?} {:?}", Rng::new(7).gaussian(0.0, 1.0f64), Rng::new(7).child(3).gaussian(0.0, 1.0f64)); }

#[test]
fn poisson_and_shuffle() {
    fn check<T: Float>() {
        let mut rng = Rng::new(4);
        for mean in [0.0, 0.5, 3.0, 40.0] {
            let n = 40_000;
            let draws: Vec<f64> = (0..n).map(|_| f64::from(rng.poisson(T::lit(mean)))).collect();
            let average = draws.iter().sum::<f64>() / n as f64;
            let variance = draws.iter().map(|d| (d - average).powi(2)).sum::<f64>() / n as f64;
            assert!((average - mean).abs() <= 0.03 * mean && (variance - mean).abs() <= 0.05 * mean, "{mean} {average} {variance}");
        }
        let mut places = [0; 4];
        for _ in 0..40_000 {
            let mut list = [0, 1, 2, 3];
            rng.shuffle(&mut list);
            places[list.iter().position(|&v| v == 0).unwrap()] += 1;
        }
        assert!(places.iter().all(|&p: &i32| (p - 10_000).abs() < 400), "{places:?}");
    }
    check::<f64>();
    check::<f32>();
}

#[test]
fn cells_between_places() {
    fn check<T: Float>() {
        // It goes on below zero, and is the walk through a grid that begins elsewhere.
        let l = T::lit;
        let cells = |a: [f64; 2], b: [f64; 2]| cells_between(Point2::from(a.map(l)), Point2::from(b.map(l))).map(|(cell, _)| cell).collect::<Vec<_>>();
        assert_eq!(cells([1.5, 0.5], [-1.5, 0.5]), [[1, 0], [0, 0], [-1, 0], [-2, 0]]);
        assert_eq!(cells([0.5, 0.5], [0.5, 0.5]), [[0, 0]]);
        assert_eq!(cells([-0.5, -0.5], [0.5, 0.5]), [[-1, -1], [0, -1], [-1, 0], [0, 0]]); // through a corner
        let mut rng = Rng::new(8);
        let grid = Grid::<3, T> { low: [l(-4.0); 3].into(), cell: l(1.0), size: [8; 3] };
        for _ in 0..2000 {
            let mut any = || Point3::from(std::array::from_fn(|_| l(rng.uniform::<f64>() * 7.8 - 3.9)));
            let (a, b) = (any(), any());
            let walked: Vec<_> = cells_between(a, b).collect();
            assert!(walked.windows(2).all(|two| two[0].1 <= two[1].1 && two[0].0 != two[1].0));
            for (cell, entered) in &walked {
                // Where it enters a cell it touches it.
                let p = a + (b - a) * *entered;
                assert!((0..3).all(|i| p[i] > l(cell[i] as f64 - 1e-4) && p[i] < l(cell[i] as f64 + 1.0 + 1e-4)));
            }
            let within: Vec<_> = grid.cells_along(&a, &b).map(|(cell, _)| cell.unwrap().map(|at| at as i64 - 4)).collect();
            assert_eq!(within.len(), walked.len());
            assert!(within.iter().zip(&walked).all(|(a, b)| *a == b.0));
        }
    }
    check::<f64>();
    check::<f32>();
}
