//! The smaller examples in `scenarios/`. Each says in its first lines what it
//! shows, and has to show it.

use thunderjaw_core::{Duration, Float, RobotId};
use thunderjaw_sim::{Run, Scenario};

const PARKING: &str = include_str!("../../../scenarios/parking.toml");
const LATE_LIDAR: &str = include_str!("../../../scenarios/late_lidar.toml");

fn run<T: Float>(text: &str) -> Run<T> {
    let scenario = Scenario::from_toml(text).unwrap_or_else(|error| panic!("{error}"));
    Run::new(scenario).expect("it makes sense")
}

#[test]
fn the_car_backs_into_the_gap_and_stands_straight() {
    fn check<T: Float>() {
        let mut run = run::<T>(PARKING);
        let verdict = run.finish().expect("nothing goes wrong");
        assert!(verdict.passed(), "{verdict:?}");
        let car = run.simulation().robot(RobotId(0)).expect("it has a car");
        let yaw = car.state().pose.to_planar().angle.to_f64();
        assert!(yaw.abs() < 0.001, "it stands askew by {yaw} rad");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_scans_come_late_or_never_and_the_robot_drives_all_the_same() {
    fn check<T: Float>() {
        let mut run = run::<T>(LATE_LIDAR);
        let (mut scans, mut together) = (0, 0);
        while !run.is_over() {
            let report = run.step().expect("nothing goes wrong");
            let here = report.readings.iter().filter(|(sensor, _)| *sensor == 1);
            let before = scans;
            for (_, scan) in here {
                let late = report.time - scan.time;
                let range = Duration::from_millis(150)..=Duration::from_millis(400);
                assert!(range.contains(&late), "{late:?}");
                scans += 1;
            }
            together += i32::from(scans > before + 1);
        }
        // It takes 180, of which it loses one in four, and some of them wait
        // for the one before.
        assert!((115..155).contains(&scans), "{scans}");
        assert!(together > 5, "{together}");
        let verdict = run.verdict();
        assert!(verdict.passed(), "{verdict:?}");
    }
    check::<f32>();
    check::<f64>();
}
