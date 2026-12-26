//! Pose fusion on a robot with legs: what its feet say, its IMU and GPS.
#[path = "../../thunderjaw-dynamics/tests/common.rs"]
mod common;
use common::{Trot, standing};
use thunderjaw_core::*;
use thunderjaw_dynamics::{LegOdometry, Scratch, Walked};
use thunderjaw_nav::PoseFusion;
use thunderjaw_sim::*;

#[derive(Default)]
struct Score { place: f64, speed: f64, tilt: f64, count: f64 }

impl Score {
    fn say(&self, name: &str) -> [f64; 3] {
        let [place, speed, tilt] = [self.place, self.speed, self.tilt].map(|sum| (sum / self.count).sqrt());
        println!("{name:<16} {place:.3} m, {speed:.3} m/s, {:.2}° of tilt", tilt.to_degrees());
        [place, speed, tilt]
    }
}

/// Trots for 20 seconds over bumps, and says how far off the filter was, with and without the legs.
fn walk(seed: u64) -> [Score; 2] {
    let step = Duration::from_millis(2);
    let (machine, stand) = standing(60.0);
    let body = machine.body().clone();
    let mut world = World::new();
    world.set_terrain(Terrain { corner: [0.3, -3.0], ..Terrain::rough([7.0, 6.0], 0.02, 0.4, seed) }).unwrap();
    let mut s = Simulation::new(world, step, seed);
    let id = s.add_robot("walker", DynamicRobot::new(machine, stand.clone()).unwrap()).unwrap();
    let place = Transform3::identity();
    let knees = s.mount(id, "knees", place, 250.0, JointEncoders { resolution: 0.001, velocity_noise: 0.02 }).unwrap();
    let feet = s.mount(id, "feet", place, 250.0, FootSwitches { threshold: 3.0 }).unwrap();
    let imu = s.mount(id, "imu", place, 250.0, Imu::default()).unwrap();
    let gps = s.mount(id, "gps", place, 5.0, Gps::default()).unwrap();

    let (fusion, legs) = (PoseFusion::<f64>::inertial(), LegOdometry::default());
    let (mut trot, mut scratch) = (Trot::new(&body, &stand, 0.3), Scratch::default());
    let mut walked = Walked::new(stand.pose);
    let (mut known, mut scores): ([Option<_>; 2], _) = ([None, None], [Score::default(), Score::default()]);
    let mut turn = Vector3::zeros();
    for i in 0..11_000 {
        // It sinks into its knees first, and then the filter needs it to stand still for a while.
        if i >= 1000 { s.send(id, Action::Joints(trot.at(f64::from(i - 1000) * 0.002, &body, &mut scratch))).unwrap() }
        let report = s.step().unwrap();
        for fix in report.readings_of(gps) {
            for robot in &mut known {
                let fix = Stamped { time: fix.time, frame: fix.frame, value: *fix.value };
                match robot {
                    Some(robot) => { fusion.hear(robot, &fix).unwrap(); }
                    None if i < 500 => {}
                    None => *robot = Some(fusion.start(&fix, 0.0, 0.05).unwrap()),
                }
            }
        }
        for reading in report.readings_of(imu) {
            turn = reading.value.angular_velocity;
            for robot in known.iter_mut().flatten() { fusion.hear(robot, &Stamped { time: reading.time, frame: reading.frame, value: *reading.value }).unwrap(); }
        }
        for (joints, down) in report.readings_of(knees).zip(report.readings_of(feet)) {
            let moved = legs.step(&body, &mut walked, joints.value, down.value, Some(turn), step * 2, &mut scratch).unwrap();
            if let Some(robot) = &mut known[0] { fusion.hear(robot, &Stamped { time: joints.time, frame: joints.frame, value: moved }).unwrap(); }
        }
        if i < 3000 { continue }
        let (now, truth) = (s.clock().now(), *s.robot(id).unwrap().state());
        for (robot, score) in known.iter().zip(&mut scores) {
            let guess = fusion.at(robot.as_ref().unwrap(), now).unwrap();
            score.place += (guess.pose.translation - truth.pose.translation).norm_squared();
            score.speed += (guess.twist.linear - truth.twist.linear).norm_squared();
            let up = |pose: &Transform3| pose.rotation.inverse() * Vector3::z();
            score.tilt += up(&guess.pose).angle(&up(&truth.pose)).powi(2);
            score.count += 1.0;
        }
    }
    println!("walked to {:.2?}, and the legs alone say {:.2?}", s.robot(id).unwrap().state().pose.translation.as_slice(), walked.pose.translation.as_slice());
    scores
}

#[test]
fn legs_tell_the_filter_how_fast_it_walks() {
    let runs: Vec<_> = std::thread::scope(|scope| (1..=4).map(|seed| scope.spawn(move || walk(seed))).collect::<Vec<_>>().into_iter().map(|run| run.join().unwrap()).collect());
    for scores in runs {
        let (with, without) = (scores[0].say("with its legs"), scores[1].say("without them"));
        assert!(with[1] < 0.5 * without[1] && with[0] < without[0], "{with:?} {without:?}");
        assert!(with[1] < 0.06 && with[2] < 0.02, "{with:?}");
    }
}
