// Prints what the harness compares: for each case, the body's numbers in one state.
use nalgebra::DMatrix;
use thunderjaw_core::{Duration, Twist3, Vector3};
use thunderjaw_dynamics::*;
fn main() {
    let path = std::env::args().nth(1).unwrap();
    let leave: Vec<String> = std::env::args().skip(2).collect();
    let leave: Vec<&str> = leave.iter().map(|s| s.as_str()).collect();
    let read = if leave.first() == Some(&"--urdf") { load::urdf(&path, leave[1] == "floating", &leave) } else { load::mjcf(&path, &leave) };
    let l = match read { Ok(l) => l, Err(e) => { println!("ERR {e}"); return } };
    let b = &l.body;
    let n = b.links().len();
    let mut s = l.start.clone();
    for i in 0..n { s.positions[i] = 0.3 * (i as f64 * 1.7).sin(); s.velocities[i] = (i as f64 * 0.9 + 1.0).cos() * 2.0 }
    if b.is_floating() { s.twist = Twist3 { linear: Vector3::new(0.4, -0.3, 0.7), angular: Vector3::new(1.0, -2.0, 0.5) } }
    let tau: Vec<f64> = (0..n).map(|i| (i as f64 * 2.3).sin()).collect();
    for l in b.links() { println!("joint| {}", l.joint.name) }
    let mut scratch = Scratch::default();
    let p = |name: &str, v: Vec<f64>| println!("{name} {}", v.iter().map(|v| format!("{v:?}")).collect::<Vec<_>>().join(" "));
    p("n", vec![n as f64, b.mass()]);
    let mut k = b.look(&s, &mut scratch).unwrap();
    p("mass", k.mass_matrix().iter().copied().collect());
    p("energy", vec![k.kinetic_energy(), k.potential_energy()]);
    p("com", k.center_of_mass().iter().copied().collect());
    let zero = Acceleration { base: Twist3::zero(), joints: vec![0.0; n] };
    let (w, t) = k.inverse_dynamics(&zero, &[]).unwrap();
    p("bias", w.force.iter().chain(w.torque.iter()).chain(t).copied().collect());
    let a = k.forward_dynamics(&tau, &[]).unwrap();
    p("acc", a.base.linear.iter().chain(a.base.angular.iter()).chain(&a.joints).copied().collect());
    let mut j = DMatrix::zeros(0, 0);
    for (name, site) in b.sites() {
        let q = k.pose(site);
        p(&format!("site|{}", name.replace(' ', "~")), q.translation.iter().copied().chain([q.rotation.w, q.rotation.i, q.rotation.j, q.rotation.k]).collect());
        k.jacobian(site, &mut j);
        p(&format!("jac|{}", name.replace(' ', "~")), j.iter().copied().collect());
    }
    for (name, s) in &l.postures { p(&format!("key|{}", name.replace(' ', "~")), s.pose.translation.iter().copied().chain(s.positions.iter().copied()).collect()) }
    let mut s2 = s.clone();
    for _ in 0..1000 { b.step(&mut s2, &tau, &[], Duration::from_millis(1), &mut scratch).unwrap() }
    p("moved", s2.pose.translation.iter().copied().chain([s2.pose.rotation.w, s2.pose.rotation.i, s2.pose.rotation.j, s2.pose.rotation.k]).chain(s2.positions.iter().copied()).collect());
}
