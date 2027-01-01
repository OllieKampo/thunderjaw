//! Scenarios at random, all of which can be built.

use super::{between, some_shape};
use thunderjaw_core::{
    Action, Duration, Float, ImuNoise, Point3, Rng, Shape, Time, VelocityCommand,
};
use thunderjaw_sim::{
    Ackermann, At, Check, DiffDrive, Faults, Gps, Imu, Lidar2, Limits, Measure, OdometryNoise,
    Omni, Outage, RobotModel, RobotSpec, Scenario, SensorModel, SolidSpec, WheelOdometry, When,
};

/// Names that a file has to write with care are among them.
pub const NAMES: [&str; 6] = [
    "rover",
    "cart 2",
    "a.b",
    "Zoë",
    "say \"hi\"",
    "two\nlines\\",
];

/// Numbers, places and settings at random, all of which make sense.
pub struct Draw<'a>(pub &'a mut Rng);

impl Draw<'_> {
    pub fn number<T: Float>(&mut self, low: f64, high: f64) -> T {
        T::lit(between(self.0, low, high))
    }

    /// One in three numbers is zero, which a file may leave out.
    pub fn at<T: Float>(&mut self, mut low: [f64; 3], high: [f64; 3]) -> At<T> {
        let mut number = |low, high| match self.0.below(3) {
            0 => T::zero(),
            _ => T::lit(between(self.0, low, high)),
        };
        low[2] = low[2].abs();
        At {
            x: number(low[0], high[0]),
            y: number(low[1], high[1]),
            z: number(low[2], high[2]),
            yaw: number(-3.0, 3.0),
            pitch: number(-1.5, 1.5),
            roll: number(-3.0, 3.0),
        }
    }

    pub fn limits<T: Float>(&mut self) -> Limits<T> {
        Limits {
            speed: self.number(0.1, 3.0),
            acceleration: self.number(0.1, 3.0),
            turn: self.number(0.1, 3.0),
            turn_acceleration: self.number(0.1, 9.0),
        }
    }

    pub fn model<T: Float>(&mut self) -> RobotModel<T> {
        match self.0.below(3) {
            0 => DiffDrive {
                wheel_base: self.number(0.1, 0.6),
                limits: self.limits(),
            }
            .into(),
            1 => Ackermann {
                wheel_base: self.number(0.2, 1.0),
                max_steer: self.number(0.1, 1.5),
                steer_rate: self.number(0.1, 3.0),
                speed: self.number(0.1, 3.0),
                acceleration: self.number(0.1, 3.0),
            }
            .into(),
            _ => {
                let limits = self.limits();
                Omni { limits }.into()
            }
        }
    }

    pub fn sensor<T: Float>(&mut self) -> SensorModel<T> {
        let mut noise = || ImuNoise {
            density: self.number(0.0, 0.1),
            bias_walk: self.number(0.0, 0.1),
            start_bias: self.number(0.0, 0.1),
        };
        let (gyroscope, accelerometer) = (noise(), noise());
        match self.0.below(4) {
            0 => WheelOdometry {
                noise: OdometryNoise {
                    distance_per_metre: self.number(0.0, 0.1),
                    distance_per_radian: self.number(0.0, 0.1),
                    turn_per_metre: self.number(0.0, 0.1),
                    turn_per_radian: self.number(0.0, 0.1),
                },
                radius_error: self.number(-0.1, 0.1),
                base_error: self.number(-0.1, 0.1),
            }
            .into(),
            1 => Imu {
                gyroscope,
                accelerometer,
            }
            .into(),
            2 => {
                let time = |nanos: u64| Time::from_nanos(nanos as i64);
                let from = self.0.below(1 << 40);
                let during = Outage::During {
                    from: time(from),
                    to: time(from + self.0.below(1 << 40)),
                };
                let mut corner = |low| Point3::from([(); 3].map(|()| self.number(low, low + 5.0)));
                let inside = Outage::Inside {
                    low: corner(-5.0),
                    high: corner(0.0),
                };
                Gps {
                    level_noise: self.number(0.0, 3.0),
                    height_noise: self.number(0.0, 3.0),
                    outages: [vec![], vec![during], vec![inside, during]][self.0.below(3) as usize]
                        .clone(),
                }
                .into()
            }
            _ => Lidar2 {
                beams: 1 + self.0.below(40) as u32,
                field_of_view: self.number(0.1, 6.2),
                min_range: self.number(0.0, 0.5),
                max_range: self.number(0.6, 30.0),
                range_noise: self.number(0.0, 0.1),
            }
            .into(),
        }
    }

    /// One that can be built: up to three robots on one side, and up to five
    /// solids on the other.
    pub fn scenario<T: Float>(&mut self) -> Scenario<T> {
        let step = [1_000_000, 2_000_000, 1_234_567, 10_000_000][self.0.below(4) as usize];
        let mut scenario = Scenario {
            seed: self.0.below(u64::MAX),
            step: Duration::from_nanos(step),
            duration: Duration::from_nanos(1_000_000_000 + self.0.below(1 << 50) as i64),
            ..Scenario::default()
        };
        for _ in 0..self.0.below(6) {
            let kind = self.0.below(4) as usize;
            let shape = some_shape(self.0, kind).cast();
            let at = self.at([8.0, -9.0, 0.0], [20.0, 9.0, 3.0]);
            // A zero would bring it to the robots.
            let x = self.number(8.0, 20.0);
            scenario.world.add(shape, At { x, ..at });
        }
        for &name in &NAMES[..self.0.below(4) as usize] {
            let start = At {
                x: self.number(-9.0, 0.0),
                y: self.number(-9.0, 9.0),
                yaw: self.number(-3.0, 3.0),
                ..At::default()
            };
            let model = self.model::<T>();
            let robot = scenario.add_robot(name, model, start);
            if self.0.below(2) == 0 {
                let shape = Shape::Sphere {
                    radius: self.number(0.1, 0.4),
                };
                let at = self.at([-0.1, -0.1, 0.5], [0.1, 0.1, 0.6]);
                let z = self.number(0.5, 0.6);
                robot.body = SolidSpec {
                    shape,
                    at: At { z, ..at },
                };
            }
            for &name in &NAMES[..self.0.below(5) as usize] {
                let model = self.sensor::<T>();
                let at = match model {
                    SensorModel::WheelOdometry(_) => At::default(),
                    _ => self.at([-0.2, -0.2, 0.0], [0.2, 0.2, 0.5]),
                };
                let hz = 1e9 / (step as f64 * (1 + self.0.below(40)) as f64);
                let mounted = robot.mount(name, model, hz, at);
                if self.0.below(2) == 0 {
                    mounted.faults = Faults {
                        delay: Duration::from_nanos(self.0.below(200_000_000) as i64),
                        jitter: Duration::from_nanos(self.0.below(200_000_000) as i64),
                        loss: self.number(0.0, 1.0),
                    };
                }
            }
        }
        self.script(&mut scenario);
        self.pass(&mut scenario);
        scenario
    }

    /// Up to five orders in the first half second, in no order of time.
    pub fn script<T: Float>(&mut self, scenario: &mut Scenario<T>) {
        for _ in 0..self.0.below(6) {
            let Some(robot) = self.robot(scenario) else {
                return;
            };
            let can_go_sideways = matches!(robot.model, RobotModel::Omni(_));
            let time = Duration::from_nanos(self.0.below(500_000_000) as i64);
            let order = match self.0.below(4) {
                0 => Action::Stop,
                _ => Action::Velocity(VelocityCommand {
                    forward: self.number(-2.0, 2.0),
                    sideways: match can_go_sideways {
                        true => self.number(-2.0, 2.0),
                        false => T::zero(),
                    },
                    turn: self.number(-3.0, 3.0),
                    ..VelocityCommand::default()
                }),
            };
            scenario.cue(time, &robot.name, order);
        }
    }

    /// Up to four checks, of every kind.
    pub fn pass<T: Float>(&mut self, scenario: &mut Scenario<T>) {
        for name in &NAMES[..self.0.below(5) as usize] {
            let robot = self.robot(scenario).map(|robot| robot.name);
            let measure = match (robot, self.0.below(3)) {
                (Some(robot), 0) => Measure::Distance {
                    robot,
                    to: Point3::from([(); 3].map(|()| self.number(-9.0, 9.0))),
                },
                (Some(robot), 1) => Measure::Collisions { robot },
                _ => Measure::Note("said \"so\"".to_owned()),
            };
            let (low, high) = (self.number(0.0, 3.0), self.number(4.0, 9.0));
            let (at_most, at_least) = match self.0.below(3) {
                0 => (None, Some(low)),
                1 => (Some(high), None),
                _ => (Some(high), Some(low)),
            };
            scenario.pass.push(Check {
                at_most,
                at_least,
                when: [When::AtEnd, When::Always, When::Once][self.0.below(3) as usize],
                because: (self.0.below(2) == 0).then(|| "of a rule".to_owned()),
                ..Check::new(name, measure)
            });
        }
    }

    pub fn robot<T: Float>(&mut self, scenario: &Scenario<T>) -> Option<RobotSpec<T>> {
        let count = scenario.robots.len() as u64;
        (count > 0).then(|| scenario.robots[self.0.below(count) as usize].clone())
    }
}
