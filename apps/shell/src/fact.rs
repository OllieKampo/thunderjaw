//! What is set and what is read, by its name and with its unit, for a panel.

use serde::Serialize;
use thunderjaw_core::{Action, Float, ImuNoise, Reading, Time, VelocityCommand};
use thunderjaw_sim::{Limits, RobotModel, SensorModel, SensorSpec};

/// One number that a panel shows, or a few that belong together.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Fact {
    /// What it is, for a person to read.
    pub name: &'static str,
    /// How much.
    pub value: Vec<f64>,
    /// In what. Empty for a count or a share.
    pub unit: &'static str,
}

fn fact<const N: usize>(name: &'static str, value: [f64; N], unit: &'static str) -> Fact {
    let value = value.to_vec();
    Fact { name, value, unit }
}

/// What a robot of this kind is called, and its settings.
pub(crate) fn robot(model: &RobotModel) -> (&'static str, Vec<Fact>) {
    let wheel_base = |far| fact("Wheel base", [far], "m");
    let limits = |limits: &Limits| {
        vec![
            fact("Max speed", [limits.speed], "m/s"),
            fact("Max acceleration", [limits.acceleration], "m/s²"),
            fact("Max turn", [limits.turn], "rad/s"),
            fact("Turn acceleration", [limits.turn_acceleration], "rad/s²"),
        ]
    };
    match model {
        RobotModel::DiffDrive(drive) => {
            let mut facts = vec![wheel_base(drive.wheel_base)];
            facts.extend(limits(&drive.limits));
            ("Differential drive", facts)
        }
        RobotModel::Ackermann(car) => {
            let facts = vec![
                wheel_base(car.wheel_base),
                fact("Max speed", [car.speed], "m/s"),
                fact("Max acceleration", [car.acceleration], "m/s²"),
                fact("Max steering angle", [car.max_steer], "rad"),
                fact("Steering rate", [car.steer_rate], "rad/s"),
            ];
            ("Ackermann steering", facts)
        }
        RobotModel::Omni(omni) => ("Omnidirectional", limits(&omni.limits)),
        // The simulator may come to have more kinds than this knows.
        _ => ("Robot", Vec::new()),
    }
}

/// What a sensor of this kind is called, and its settings, with the faults
/// that it has.
pub(crate) fn sensor(spec: &SensorSpec) -> (&'static str, Vec<Fact>) {
    let (kind, mut facts) = model(&spec.sensor);
    let faults = [
        fact("Delay", [spec.faults.delay.as_secs()], "s"),
        fact("Jitter", [spec.faults.jitter.as_secs()], "s"),
        fact("Lost readings", [spec.faults.loss], ""),
    ];
    facts.extend(faults.into_iter().filter(|fault| fault.value != [0.0]));
    (kind, facts)
}

fn model(model: &SensorModel) -> (&'static str, Vec<Fact>) {
    match model {
        SensorModel::WheelOdometry(wheels) => {
            let noise = &wheels.noise;
            let facts = vec![
                fact("Distance, per metre", [noise.distance_per_metre], "m"),
                fact("Distance, per radian", [noise.distance_per_radian], "m"),
                fact("Turn, per metre", [noise.turn_per_metre], "rad"),
                fact("Turn, per radian", [noise.turn_per_radian], "rad"),
                fact("Wheels too large by", [wheels.radius_error], ""),
                fact("Wheels too far apart by", [wheels.base_error], ""),
            ];
            ("Wheel odometry", facts)
        }
        SensorModel::Imu(imu) => {
            let noise = |names: [&'static str; 3], noise: &ImuNoise, units: [&'static str; 3]| {
                let numbers = [noise.density, noise.bias_walk, noise.start_bias];
                [0, 1, 2].map(|at| fact(names[at], [numbers[at]], units[at]))
            };
            let turns = ["Gyroscope noise", "Gyroscope bias walk", "Gyroscope bias"];
            let pushes = [
                "Accelerometer noise",
                "Accelerometer bias walk",
                "Accelerometer bias",
            ];
            let units = ["rad/s/√Hz", "rad/s/√s", "rad/s"];
            let mut facts = noise(turns, &imu.gyroscope, units).to_vec();
            let units = ["m/s²/√Hz", "m/s²/√s", "m/s²"];
            facts.extend(noise(pushes, &imu.accelerometer, units));
            ("IMU", facts)
        }
        SensorModel::Gps(gps) => {
            let facts = vec![
                fact("Level deviation", [gps.level_noise], "m"),
                fact("Height deviation", [gps.height_noise], "m"),
                fact("Outages", [gps.outages.len() as f64], ""),
            ];
            ("GPS", facts)
        }
        SensorModel::Lidar2(lidar) => {
            let facts = vec![
                fact("Beams", [f64::from(lidar.beams)], ""),
                fact("Field of view", [lidar.field_of_view], "rad"),
                fact("Min range", [lidar.min_range], "m"),
                fact("Max range", [lidar.max_range], "m"),
                fact("Range deviation", [lidar.range_noise], "m"),
            ];
            ("Lidar 2D", facts)
        }
        _ => ("Sensor", Vec::new()),
    }
}

/// What a sensor read.
pub(crate) fn reading(reading: &Reading) -> Vec<Fact> {
    match reading {
        Reading::Odometry(odometry) => {
            let (moved, twist) = (odometry.pose.to_planar(), &odometry.twist);
            let along = [moved.translation.x, moved.translation.y];
            vec![
                fact("Counted way", along, "m"),
                fact("Counted heading", [moved.angle], "rad"),
                fact("Velocity", [twist.linear.x, twist.linear.y], "m/s"),
                fact("Turn", [twist.angular.z], "rad/s"),
            ]
        }
        Reading::Imu(sample) => {
            let [turn, push] = [sample.angular_velocity, sample.acceleration].map(Into::into);
            vec![
                fact("Angular velocity", turn, "rad/s"),
                fact("Acceleration", push, "m/s²"),
            ]
        }
        Reading::Position(fix) => vec![fact("Position", fix.position.coords.into(), "m")],
        Reading::Scan(scan) => {
            let met = scan.ranges.iter().filter(|range| range.is_finite());
            let nearest = met.clone().copied().reduce(Float::smaller);
            let mut facts = vec![fact("Beams that met something", [met.count() as f64], "")];
            facts.extend(nearest.map(|range| fact("Nearest", [range], "m")));
            facts
        }
        Reading::Numbers(numbers) => vec![Fact {
            name: "Numbers",
            value: numbers.clone(),
            unit: "",
        }],
        _ => Vec::new(),
    }
}

/// An order in words, with its numbers as a scenario has them: `0.5 m/s, turn
/// 0.5 rad/s`.
pub(crate) fn order(action: &Action) -> String {
    let Action::Velocity(velocity) = action else {
        return match action {
            Action::Stop => "stop".to_owned(),
            _ => format!("{action:?}"),
        };
    };
    let VelocityCommand {
        forward,
        sideways,
        up,
        turn,
    } = velocity;
    let mut words = format!("{forward} m/s");
    for (way, number, unit) in [
        ("sideways", sideways, "m/s"),
        ("up", up, "m/s"),
        ("turn", turn, "rad/s"),
    ] {
        if *number != 0.0 {
            words += &format!(", {way} {number} {unit}");
        }
    }
    words
}

/// A moment in seconds since the start.
pub(crate) fn seconds(time: Time) -> f64 {
    (time - Time::ZERO).as_secs()
}
