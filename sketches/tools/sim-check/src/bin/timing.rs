//! How long each sensor takes, in a hall with 60 crates.
use std::hint::black_box;
use std::time::Instant;
use thunderjaw_core::*;
use thunderjaw_sim::*;

fn time<S: Sensor + 'static>(name: &str, sensor: S) {
    let hall = WorldGen { place: Place::Hall { crates: 60 }, size: [20.0, 20.0], seed: 3, robot_radius: 0.3 };
    let mut s = Simulation::new(hall.build().unwrap().world, Duration::from_millis(1), 7);
    let r = s.add_robot("r", Kinematic::new(Omni::default(), Transform3::from_translation(0.8, 0.8, 0.0))).unwrap();
    for i in 0..5 { s.add_target(Point3::new(i as f64 * 4.0, 5.0, 0.5), Vector3::zeros(), TargetMotion::Wander { turn: 0.0, push: 0.0 }); s.add_landmark(Point3::new(4.0, i as f64 * 4.0, 0.5)); }
    let lap = |s: &mut Simulation| {
        let (start, mut n) = (Instant::now(), 0u32);
        while start.elapsed().as_millis() < 400 { for _ in 0..10 { black_box(s.step().unwrap()); n += 1; } }
        start.elapsed().as_secs_f64() * 1e6 / f64::from(n)
    };
    let without = lap(&mut s);
    s.mount(r, "s", Transform3::from_translation(0.1, 0.0, 0.4), 1000.0, sensor).unwrap();
    println!("{name:14} {:8.2} us", lap(&mut s) - without);
}
fn main() {
    time("wheels", WheelOdometry::default()); time("imu", Imu::default()); time("gps", Gps::default());
    time("lidar 360", Lidar2::default()); time("lidar 16x360", Lidar3::default()); time("camera 80x60", DepthCamera::default());
    time("detector", Detector::default()); time("beacons", BeaconReceiver::default());
}
