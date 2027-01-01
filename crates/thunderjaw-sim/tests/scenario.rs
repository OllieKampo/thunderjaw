//! Scenarios: written to a file and read back, built, and refused.

mod common;

use common::{between, some_shape};
use std::io::ErrorKind;
use thunderjaw_core::{
    Action, Duration, Float, ImuNoise, LaserScan, Point3, PositionFix, Rng, RobotId, Shape, Solid,
    Time, Transform2, Transform3, Vector3, VelocityCommand,
};
use thunderjaw_sim::{
    Ackermann, At, Check, DiffDrive, Error, Faults, Gps, Imu, Kinematic, Lidar2, Limits, Measure,
    OdometryNoise, Omni, Outage, Report, RobotModel, RobotSpec, Run, Scenario, SensorModel,
    Simulation, SolidSpec, WheelOdometry, When, World,
};

/// Names that a file has to write with care are among them.
const NAMES: [&str; 6] = [
    "rover",
    "cart 2",
    "a.b",
    "Zoë",
    "say \"hi\"",
    "two\nlines\\",
];

/// Numbers, places and settings at random, all of which make sense.
struct Draw<'a>(&'a mut Rng);

impl Draw<'_> {
    fn number<T: Float>(&mut self, low: f64, high: f64) -> T {
        T::lit(between(self.0, low, high))
    }

    /// One in three numbers is zero, which a file may leave out.
    fn at<T: Float>(&mut self, mut low: [f64; 3], high: [f64; 3]) -> At<T> {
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

    fn limits<T: Float>(&mut self) -> Limits<T> {
        Limits {
            speed: self.number(0.1, 3.0),
            acceleration: self.number(0.1, 3.0),
            turn: self.number(0.1, 3.0),
            turn_acceleration: self.number(0.1, 9.0),
        }
    }

    fn model<T: Float>(&mut self) -> RobotModel<T> {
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

    fn sensor<T: Float>(&mut self) -> SensorModel<T> {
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
    fn scenario<T: Float>(&mut self) -> Scenario<T> {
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
    fn script<T: Float>(&mut self, scenario: &mut Scenario<T>) {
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
    fn pass<T: Float>(&mut self, scenario: &mut Scenario<T>) {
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

    fn robot<T: Float>(&mut self, scenario: &Scenario<T>) -> Option<RobotSpec<T>> {
        let count = scenario.robots.len() as u64;
        (count > 0).then(|| scenario.robots[self.0.below(count) as usize].clone())
    }
}

/// What a run of half a second reports, with every robot told to drive.
fn reports<T: Float>(mut simulation: Simulation<T>) -> Vec<Report<T>> {
    let robots: Vec<RobotId> = simulation.robots().map(|(id, _)| id).collect();
    let order = VelocityCommand {
        forward: T::lit(0.8),
        turn: T::lit(0.3),
        ..VelocityCommand::default()
    };
    for robot in robots {
        (simulation.send(robot, Action::Velocity(order))).expect("each of them can do that");
    }
    let steps = 500_000_000 / simulation.clock().step().as_nanos();
    let mut step = || simulation.step().expect("nothing goes wrong").clone();
    (0..steps).map(|_| step()).collect()
}

#[test]
fn a_scenario_comes_back_from_its_text_as_it_was() {
    fn check<T: Float>() {
        for seed in 0..1000 {
            let scenario = Draw(&mut Rng::new(seed)).scenario::<T>();
            let text = scenario.to_toml().expect("it can be written");
            let back = Scenario::from_toml(&text).unwrap_or_else(|error| panic!("{seed}: {error}"));
            assert_eq!(back, scenario, "{seed}");
            assert_eq!(back.to_toml().expect("it can be written"), text, "{seed}");
            if seed < 20 {
                let played = |scenario: Scenario<T>| {
                    let mut run = Run::new(scenario).expect("it makes sense");
                    let step = run.scenario().step.as_nanos();
                    let mut next = || run.step().expect("nothing goes wrong").clone();
                    let reports: Vec<_> = (0..500_000_000 / step).map(|_| next()).collect();
                    (reports, run.verdict())
                };
                assert_eq!(played(back), played(scenario), "{seed}");
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

/// A zero below zero can turn a robot the other way round, so it is kept.
#[test]
fn a_zero_with_a_minus_is_not_left_out() {
    let mut scenario = Scenario::<f64>::default();
    let start = At {
        x: -0.0,
        ..At::default()
    };
    scenario.add_robot("rover", Omni::default(), start);
    let text = scenario.to_toml().expect("it can be written");
    assert!(text.contains("x = -0.0"), "{text}");
    let back = Scenario::<f64>::from_toml(&text).expect("it can be read");
    assert!(back.robots[0].start.x.is_sign_negative());
}

/// One robot of each kind, with one sensor of each kind on the first, an order
/// of each kind and every measure. All that has a default is left at it, but
/// for some places.
fn one_of_each<T: Float>() -> Scenario<T> {
    let mut scenario = Scenario::default();
    let [low, high] = [0.5, 2.0].map(T::lit);
    let at = |x: f64, y: f64, z: f64| At {
        x: T::lit(x),
        y: T::lit(y),
        z: T::lit(z),
        ..At::default()
    };
    let size = Vector3::new(T::lit(0.2), T::lit(4.0), T::one());
    scenario.world.add(Shape::Box { size }, at(3.0, 0.0, 0.5));
    scenario
        .world
        .add(Shape::Sphere { radius: low }, at(0.0, 4.0, 0.5));
    let (radius, height) = (low, high);
    let post = At {
        yaw: T::lit(0.1),
        pitch: T::lit(0.2),
        roll: T::lit(0.3),
        ..at(-3.0, 4.0, 1.0)
    };
    scenario.world.add(Shape::Cylinder { radius, height }, post);
    scenario
        .world
        .add(Shape::Capsule { radius, height }, at(-3.0, -4.0, 1.0));
    let rover = scenario.add_robot("rover", DiffDrive::default(), At::default());
    rover.mount("wheels", WheelOdometry::default(), 50.0, At::default());
    rover.mount("imu", Imu::default(), 100.0, At::default());
    let time = |seconds: i64| Time::from_nanos(1_000_000_000 * seconds);
    let outages = vec![
        Outage::During {
            from: time(3),
            to: time(5),
        },
        Outage::Inside {
            low: Point3::new(low, low, T::zero()),
            high: Point3::new(high, high, high),
        },
    ];
    let gps = Gps {
        outages,
        ..Gps::default()
    };
    rover.mount("gps", gps, 1.0, at(0.0, 0.0, 0.5));
    rover.mount("lidar", Lidar2::default(), 10.0, at(0.1, 0.0, 0.3));
    scenario.add_robot("car", Ackermann::default(), at(0.0, -2.0, 0.0));
    scenario.add_robot("cart", Omni::default(), at(0.0, 2.0, 0.0));

    let ahead = VelocityCommand {
        forward: low,
        ..VelocityCommand::default()
    };
    scenario.cue(Duration::from_secs(1.5), "rover", Action::Velocity(ahead));
    scenario.cue(Duration::from_secs(4.0), "rover", Action::Stop);
    let robot = || "rover".to_owned();
    let to = Point3::new(high, T::zero(), T::zero());
    scenario.pass = vec![
        Check {
            at_most: Some(low),
            because: Some("a door is that wide".to_owned()),
            ..Check::new("gets there", Measure::Distance { robot: robot(), to })
        },
        Check {
            at_most: Some(T::zero()),
            when: When::Always,
            ..Check::new("touches nothing", Measure::Collisions { robot: robot() })
        },
        Check {
            at_least: Some(low),
            at_most: Some(high),
            when: When::Once,
            ..Check::new("knows the way", Measure::Note("progress".to_owned()))
        },
    ];
    scenario
}

#[test]
fn a_saved_file_has_every_setting() {
    let stored = include_str!("every_setting.toml");
    let text = one_of_each::<f64>().to_toml().expect("it can be written");
    assert!(
        text == stored,
        "a saved scenario is no longer the text in tests/every_setting.toml. If a default or \
         a setting changed on purpose, store this one:\n{text}"
    );
    let read = Scenario::from_toml(stored).expect("it is a scenario");
    assert_eq!(read, one_of_each::<f64>());
}

#[test]
fn what_a_file_leaves_out_has_its_default() {
    fn check<T: Float>() {
        let text = r#"
            format = 1
            [[world.solids]]
            shape = { sphere = { radius = 1 } }
            at = { x = 3 }
            [[robots]]
            name = "rover"
            model = { diff_drive = { limits = { speed = 2 } } }
            [[robots.sensors]]
            name = "wheels"
            hz = 50
            sensor = { wheel_odometry = { noise = { turn_per_metre = 0.5 } } }
            faults = { loss = 0.25 }
            [[robots]]
            name = "car"
            model = { ackermann = {} }
            start = { y = 2 }
            body = { shape = { sphere = { radius = 0.125 } }, at = { z = 0.5 } }
        "#;
        let read = Scenario::<T>::from_toml(text).expect("it is a scenario");

        let mut built = Scenario::default();
        let sphere = |radius: f64| Shape::Sphere {
            radius: T::lit(radius),
        };
        let (x, y, z) = (T::lit(3.0), T::lit(2.0), T::lit(0.5));
        built.world.add(sphere(1.0), At { x, ..At::default() });
        let mut wheels = DiffDrive::default();
        wheels.limits.speed = T::lit(2.0);
        let rover = built.add_robot("rover", wheels, At::default());
        let mut count = WheelOdometry::default();
        count.noise.turn_per_metre = T::lit(0.5);
        let count = rover.mount("wheels", count, 50.0, At::default());
        count.faults.loss = T::lit(0.25);
        let start = At { y, ..At::default() };
        let car = built.add_robot("car", Ackermann::default(), start);
        car.body = SolidSpec {
            shape: sphere(0.125),
            at: At { z, ..At::default() },
        };
        assert_eq!(read, built);
        assert_eq!(read.step, Duration::from_millis(2));
        assert_eq!(read.duration, Duration::from_secs(10.0));
    }
    check::<f32>();
    check::<f64>();
}

/// A scenario does nothing that a program could not do by hand.
#[test]
fn a_scenario_builds_what_a_program_would() {
    fn check<T: Float>() {
        let mut scenario = one_of_each::<T>();
        let faults = Faults {
            delay: Duration::from_millis(20),
            jitter: Duration::from_millis(30),
            loss: T::lit(0.2),
        };
        scenario.seed = 9;
        scenario.step = Duration::from_millis(5);
        scenario.robots[0].start.yaw = T::lit(0.4);
        scenario.robots[0].sensors[1].faults = faults;

        let [half, one, two, four] = [0.5, 1.0, 2.0, 4.0].map(T::lit);
        let none = T::zero();
        let mut world = World::new();
        let turn = Transform3::<T>::new(
            thunderjaw_core::Rotation::from_euler_angles(T::lit(0.3), T::lit(0.2), T::lit(0.1)),
            Vector3::new(T::lit(-3.0), four, one),
        );
        let place = Transform3::from_translation;
        let cylinder = Shape::Cylinder {
            radius: half,
            height: two,
        };
        let capsule = Shape::Capsule {
            radius: half,
            height: two,
        };
        for solid in [
            Solid::block([T::lit(0.2), four, one], T::lit(3.0), none, none),
            Solid {
                shape: Shape::Sphere { radius: half },
                at: place(none, four, half),
            },
            Solid {
                shape: cylinder,
                at: turn,
            },
            Solid {
                shape: capsule,
                at: place(T::lit(-3.0), -four, one),
            },
        ] {
            world.add(solid).expect("it makes sense");
        }
        let mut by_hand = Simulation::new(world, Duration::from_millis(5), 9).expect("a step");
        let round = Solid {
            shape: Shape::Cylinder {
                radius: T::lit(0.3) * T::lit(0.7),
                height: T::lit(0.3),
            },
            at: place(none, none, T::lit(0.15)),
        };
        let start = Transform2::new(T::lit(0.4), none, none);
        let rover = Kinematic::new(DiffDrive::default(), round, start).expect("it makes sense");
        let rover = by_hand.add_robot("rover", rover).expect("it is free there");
        let (wheels, here) = (WheelOdometry::default(), Transform3::identity());
        (by_hand.mount(rover, "wheels", here, 50.0, wheels)).expect("it makes sense");
        let imu = (by_hand.mount(rover, "imu", here, 100.0, Imu::default())).expect("as well");
        by_hand.set_faults(imu, faults).expect("they make sense");
        let SensorModel::Gps(gps) = &scenario.robots[0].sensors[2].sensor else {
            panic!("the third one is a GPS");
        };
        let mast = place(none, none, half);
        (by_hand.mount(rover, "gps", mast, 1.0, gps.clone())).expect("it makes sense");
        let front = place(T::lit(0.1), none, T::lit(0.3));
        (by_hand.mount(rover, "lidar", front, 10.0, Lidar2::default())).expect("it makes sense");
        let long = Solid {
            shape: Shape::Box {
                size: Vector3::new(half * T::lit(1.4), half * T::lit(0.6), half * T::lit(0.6)),
            },
            at: place(T::lit(0.25), none, half * T::lit(0.6) * half),
        };
        let car = Kinematic::new(
            Ackermann::default(),
            long,
            Transform2::new(none, none, -two),
        );
        (by_hand.add_robot("car", car.expect("it makes sense"))).expect("it is free there");
        let round = Solid {
            shape: Shape::Cylinder {
                radius: T::lit(0.21),
                height: T::lit(0.3),
            },
            ..round
        };
        let cart = Kinematic::new(Omni::default(), round, Transform2::new(none, none, two));
        (by_hand.add_robot("cart", cart.expect("it makes sense"))).expect("it is free there");

        let simulation = scenario.build().expect("it makes sense");
        assert_eq!(simulation.robots().count(), 3);
        assert_eq!(reports(simulation), reports(by_hand));
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_mistake_in_the_text_is_refused_with_its_line() {
    // The line that is wrong, and what the error says of it.
    for (wrong, says) in [
        // Words that it does not know, at every depth.
        ("durtaion = 3.0", "unknown field `durtaion`"),
        ("world = { solid = [] }", "unknown field `solid`"),
        (
            "world = { solids = [{ shape = { cone = {} } }] }",
            "unknown variant `cone`",
        ),
        (
            "robots = [{ name = 'a', model = { tank = {} } }]",
            "unknown variant `tank`",
        ),
        (
            "robots = [{ name = 'a', model = { omni = { wheel_base = 1 } } }]",
            "unknown field `wheel_base`",
        ),
        (
            "robots = [{ name = 'a', model = { omni = {} }, colour = 'red' }]",
            "unknown field `colour`",
        ),
        (
            "robots = [{ name = 'a', model = { omni = {} }, start = { heading = 1 } }]",
            "unknown field `heading`",
        ),
        (
            "robots = [{ name = 'a', model = { omni = {} }, sensors = [{ name = 'b', hz = 10, sensor = { lidar2 = { beems = 1 } } }] }]",
            "unknown field `beems`",
        ),
        (
            "robots = [{ name = 'a', model = { omni = {} }, sensors = [{ name = 'b', hz = 10, sensor = { gps = {} }, faults = { lost = 1 } }] }]",
            "unknown field `lost`",
        ),
        (
            "world = { solids = [{ shape = { sphere = { radius = 1 } }, color = 3 }] }",
            "unknown field `color`",
        ),
        (
            "robots = [{ name = 'a', model = { omni = {} }, sensors = [{ name = 'b', rate = 10, sensor = { gps = {} } }] }]",
            "unknown field `rate`",
        ),
        (
            "script = [{ time = 1, robot = 'a', order = 'halt' }]",
            "unknown variant `halt`",
        ),
        (
            "script = [{ time = 1, robot = 'a', order = { velocity = { ahead = 1 } } }]",
            "unknown field `ahead`",
        ),
        (
            "script = [{ time = 1, robot = 'a', order = 'stop', for = 2 }]",
            "unknown field `for`",
        ),
        (
            "pass = [{ name = 'a', measure = { speed = { robot = 'b' } } }]",
            "unknown variant `speed`",
        ),
        (
            "pass = [{ name = 'a', measure = { collisions = { robot = 'b', with = 'c' } } }]",
            "unexpected keys in table: with",
        ),
        (
            "pass = [{ name = 'a', measure = { note = 'b' }, at_mots = 1 }]",
            "unknown field `at_mots`",
        ),
        (
            "pass = [{ name = 'a', measure = { note = 'b' }, when = 'never' }]",
            "unknown variant `never`",
        ),
        // A word that it needs.
        (
            "script = [{ robot = 'a', order = 'stop' }]",
            "missing field `time`",
        ),
        (
            "script = [{ time = 1, order = 'stop' }]",
            "missing field `robot`",
        ),
        (
            "script = [{ time = 1, robot = 'a' }]",
            "missing field `order`",
        ),
        (
            "pass = [{ measure = { note = 'b' } }]",
            "missing field `name`",
        ),
        ("pass = [{ name = 'a' }]", "missing field `measure`"),
        (
            "world = { solids = [{ at = { x = 1 } }] }",
            "missing field `shape`",
        ),
        (
            "robots = [{ model = { omni = {} } }]",
            "missing field `name`",
        ),
        ("robots = [{ name = 'a' }]", "missing field `model`"),
        (
            "robots = [{ name = 'a', model = { omni = {} }, sensors = [{ name = 'b', sensor = { gps = {} } }] }]",
            "missing field `hz`",
        ),
        // What is of another type, or not TOML.
        ("duration = 'long'", "invalid type: string \"long\""),
        ("seed = -1", "integer `-1`"),
        ("robots = 3", "expected a sequence"),
        ("step = ", "string values must be quoted"),
        ("format = 1", "duplicate key"),
        // Numbers that no shape and no order can have.
        (
            "script = [{ time = 1, robot = 'a', order = { velocity = { turn = inf } } }]",
            "`turn` is inf",
        ),
        ("duration = nan", "NaN"),
        (
            "world = { solids = [{ shape = { sphere = { radius = 0 } } }] }",
            "`radius` is 0, and must be above zero",
        ),
        (
            "world = { solids = [{ shape = { sphere = { radius = nan } } }] }",
            "`radius` is NaN",
        ),
    ] {
        for (text, line) in [
            (format!("format = 1\n# Two.\n\n{wrong}\n"), 4),
            (format!("format = 1\r\n# Two.\r\n# Zoë\r\n\r\n{wrong}"), 5),
        ] {
            let error = Scenario::<f64>::from_toml(&text).expect_err(wrong);
            let told = error.to_string();
            let Error::NotAScenario { line: found, .. } = error else {
                panic!("{wrong} is refused as something else: {told}");
            };
            assert_eq!(found, Some(line), "{told}");
            assert!(told.contains(&format!("line {line}, column ")), "{told}");
            assert!(told.contains(says) && told.contains(wrong), "{told}");
        }
    }
}

/// In a saved file a number and the shape, the order or the noise that it is
/// part of are on lines of their own. The line is that of the number.
#[test]
fn a_mistake_in_a_saved_file_is_refused_with_its_own_line() {
    let saved = include_str!("every_setting.toml");
    // What is wrong, in place of which line under which header, and what the
    // error says of it. A header can be there more than once.
    for (header, good, bad, says) in [
        (
            "[world.solids.shape.sphere]",
            "radius = 0.5",
            "radius = -0.5",
            "number 1 of `radius` is -0.5",
        ),
        (
            "[world.solids.shape.capsule]",
            "height = 2.0",
            "height = 0.5",
            "number 1 of `height` is 0.5",
        ),
        (
            "[world.solids.at]",
            "roll = 0.3",
            "rol = 0.3",
            "unknown field `rol`",
        ),
        (
            "[robots.body.shape.box]",
            "size = [0.7, 0.3, 0.3]",
            "size = [0.7, 0.3, 0.0]",
            "number 3 of `size` is 0",
        ),
        (
            "[robots.sensors.sensor.imu.gyroscope]",
            "density = 0.000244",
            "density = -1",
            "number 1 of `density` is -1",
        ),
        (
            "[robots.sensors.sensor.imu.accelerometer]",
            "density = 0.00186",
            "density = -1",
            "number 1 of `density` is -1",
        ),
        (
            "[robots.sensors.sensor.imu.accelerometer]",
            "start_bias = 0.196",
            "start_bias = nan",
            "number 1 of `start_bias` is NaN",
        ),
        (
            "[robots.sensors.faults]",
            "jitter = 0.0",
            "jitter = inf",
            "inf",
        ),
        (
            "[script.order.velocity]",
            "turn = 0.0",
            "turn = inf",
            "number 1 of `turn` is inf",
        ),
        (
            "[script.order.velocity]",
            "forward = 0.5",
            "forward = 'slow'",
            "invalid type: string \"slow\"",
        ),
        (
            "[[pass]]",
            "when = \"always\"",
            "when = \"often\"",
            "unknown variant `often`",
        ),
    ] {
        let after = saved
            .find(&format!("\n{header}\n"))
            .expect("it is in the file");
        let place = after
            + saved[after..]
                .find(&format!("\n{good}\n"))
                .expect("so is this")
            + 1;
        let text = format!("{}{bad}{}", &saved[..place], &saved[place + good.len()..]);
        let line = 1 + saved[..place].matches('\n').count();
        let error = Scenario::<f64>::from_toml(&text).expect_err(bad);
        let told = error.to_string();
        let Error::NotAScenario { line: found, .. } = error else {
            panic!("{bad} is refused as something else: {told}");
        };
        assert_eq!(found, Some(line), "{told}");
        assert!(told.starts_with(&format!("line {line}, column ")), "{told}");
        assert!(told.contains(says), "{told}");
        assert!(told.contains(&format!("\n{line} | {bad}\n")), "{told}");
    }
}

/// The whole of a message, for a word in the middle of a line, a number far
/// down and a mistake at the very end.
#[test]
fn a_mistake_is_shown_in_its_line() {
    let told = |text: &str| {
        let error = Scenario::<f64>::from_toml(text).expect_err("it is wrong");
        error.to_string()
    };
    let solids =
        "format = 1\n# Zoë\nworld = { solids = [{ shape = { sphere = { radius = 0 } } }] }";
    let expected = "\
line 3, column 53: number 1 of `radius` is 0, and must be above zero
3 | world = { solids = [{ shape = { sphere = { radius = 0 } } }] }
  |                                                     ^";
    assert_eq!(told(solids), expected);
    // Counted in letters, not in bytes.
    let after_a_name = "format = 1\nrobots = [{ name = \"Zoë\", kid = 1 }]";
    let shown = told(after_a_name);
    let marked = shown.lines().last().expect("it has lines");
    assert!(
        shown.starts_with("line 2, column 27: unknown field `kid`"),
        "{shown}"
    );
    assert_eq!(marked, format!("  | {}^^^", " ".repeat(26)), "{shown}");
    // What goes on over several lines is marked in its first.
    let shown = told("format = 1\nseed = [\n  1,\n]\n");
    assert!(
        shown.starts_with("line 2, column 8: invalid type: sequence"),
        "{shown}"
    );
    assert!(shown.ends_with("\n2 | seed = [\n  |        ^"), "{shown}");
    // One number of several has its own line as well.
    let size = "format = 1\n[[world.solids]]\n[world.solids.shape.box]\nsize = [\n  1,\n  -2.5,\n  1,\n]\n";
    let expected = "\
line 6, column 3: number 2 of `size` is -2.5, and must be above zero
6 |   -2.5,
  |   ^^^^";
    assert_eq!(told(size), expected);
    let far_down = format!("format = 1{}é = 1", "\n".repeat(99));
    let shown = told(&far_down);
    let marked = shown.lines().last().expect("it has lines");
    assert!(shown.contains("\n100 | é = 1\n"), "{shown}");
    assert_eq!(marked, "    | ^", "{shown}");
    let at_the_end = told("format = 1\nseed =");
    assert!(at_the_end.starts_with("line 2, column 7: "), "{at_the_end}");
    assert!(
        at_the_end.ends_with("\n2 | seed =\n  |       ^"),
        "{at_the_end}"
    );
}

/// Whatever is done to a file, it is read or refused, and never a panic.
#[test]
fn a_file_that_is_damaged_is_read_or_refused() {
    let saved = include_str!("every_setting.toml");
    let letters: Vec<char> = saved.chars().collect();
    let mut rng = Rng::new(17);
    let (mut read, mut refused) = (0, 0);
    for _ in 0..3000 {
        let mut damaged = letters.clone();
        for _ in 0..1 + rng.below(3) {
            let place = rng.below(damaged.len() as u64) as usize;
            let other =
                ['é', '世', '\n', '\r', '"', '[', '}', '=', '9', '\0'][rng.below(10) as usize];
            match rng.below(4) {
                0 => damaged.truncate(place + 1),
                1 => damaged[place] = other,
                2 => damaged.insert(place, other),
                // The last letter stays, or there is no place for the next one.
                _ if damaged.len() > 1 => drop(damaged.remove(place)),
                _ => {}
            }
        }
        let text: String = damaged.into_iter().collect();
        match Scenario::<f64>::from_toml(&text) {
            Ok(_) => read += 1,
            Err(Error::NotAScenario { line, reason }) => {
                let lines = text.matches('\n').count() + 1;
                assert!(
                    line.is_none_or(|line| (1..=lines).contains(&line)),
                    "{reason}"
                );
                refused += 1;
            }
            Err(other) => panic!("{other}"),
        }
    }
    assert!(read > 100 && refused > 1000, "{read} and {refused}");
}

#[test]
fn another_format_is_refused_before_all_else() {
    let error = |text: &str| Scenario::<f64>::from_toml(text).expect_err("no such format");
    let new = error("# Of the future.\narena = 3\nformat = 2\n");
    let reason = "\
line 3, column 10: the format is 2, and this version reads 1
3 | format = 2
  |          ^"
        .to_owned();
    let line = Some(3);
    assert_eq!(new, Error::NotAScenario { line, reason });
    for format in ["0", "-1", "0x1", "1.0", "'1'", "[1]", "true"] {
        let told = error(&format!("format = {format}")).to_string();
        let expected = format!("line 1, column 10: the format is {format}, and this version");
        assert!(told.starts_with(&expected), "{told}");
    }
    let none = error("seed = 3\n").to_string();
    assert_eq!(
        none,
        "a scenario says `format = 1`, and this text has no format"
    );
}

#[test]
fn a_mistake_in_what_a_scenario_says_is_refused_with_its_name() {
    type Change = fn(&mut Scenario);
    fn sensor(scenario: &mut Scenario, at: usize) -> &mut thunderjaw_sim::SensorSpec {
        &mut scenario.robots[0].sensors[at]
    }
    let changes: [(Change, &str); 21] = [
        (
            |s| s.step = Duration::ZERO,
            "a step takes some time, one nanosecond or more, and not 0 s",
        ),
        (
            |s| s.world.solids[1].shape = Shape::Sphere { radius: -1.0 },
            "solid 2 of the world: number 1 of `radius` is -1, and must be above zero",
        ),
        (
            |s| s.world.solids[3].at.pitch = f64::NAN,
            "solid 4 of the world: number 1 of `rotation` is NaN",
        ),
        (
            |s| {
                s.robots[0].model = DiffDrive {
                    wheel_base: 0.0,
                    ..DiffDrive::default()
                }
                .into()
            },
            "robot `rover`: number 1 of `wheel_base` is 0, and must be above zero",
        ),
        (
            |s| s.robots[1].body.shape = Shape::Sphere { radius: 0.0 },
            "robot `car`: number 1 of `radius` is 0, and must be above zero",
        ),
        (
            |s| s.robots[1].start.x = f64::INFINITY,
            "robot `car`: number 1 of `start` is inf",
        ),
        (
            |s| s.robots[1].start.yaw = f64::NAN,
            "robot `car`: number 1 of `start` is NaN",
        ),
        (
            |s| s.robots[2].start.z = 0.3,
            "robot `cart`: a robot on wheels starts on the floor and upright, so the z of its start is zero, and not 0.3",
        ),
        (
            |s| s.robots[2].start.pitch = f64::NAN,
            "robot `cart`: a robot on wheels starts on the floor and upright, so the pitch of its start is zero, and not NaN",
        ),
        (
            |s| s.robots[2].start.roll = 0.2,
            "robot `cart`: a robot on wheels starts on the floor and upright, so the roll of its start is zero, and not 0.2",
        ),
        (
            |s| {
                s.robots[2].start = At {
                    x: 3.0,
                    ..At::default()
                }
            },
            "robot `cart`: a robot starts where nothing is, and this one is in the solid with the id 0",
        ),
        (
            |s| s.robots[1].body.at.z = 0.1,
            "robot `car`: a robot starts on the floor or above it, and this one reaches below it",
        ),
        (
            |s| s.robots[2].name = "rover".to_owned(),
            "robot `rover`: a name stands for one thing alone, and `rover` is taken",
        ),
        (
            |s| sensor(s, 1).name = "wheels".to_owned(),
            "sensor `rover/wheels`: a name stands for one thing alone, and `rover/wheels` is taken",
        ),
        (
            |s| sensor(s, 3).hz = 400.0,
            "sensor `rover/lidar`: a sensor reads every so many whole steps",
        ),
        (|s| sensor(s, 3).hz = f64::NAN, "sensor `rover/lidar`: "),
        (
            |s| sensor(s, 0).at.x = 0.1,
            "sensor `rover/wheels`: this sensor is of the whole robot",
        ),
        (
            |s| sensor(s, 2).at.y = f64::NAN,
            "sensor `rover/gps`: number 2 of `robot_to_sensor` is NaN",
        ),
        (
            |s| {
                sensor(s, 3).sensor = Lidar2 {
                    beams: 0,
                    ..Lidar2::default()
                }
                .into()
            },
            "sensor `rover/lidar`: ",
        ),
        (
            |s| sensor(s, 2).faults.loss = 1.5,
            "sensor `rover/gps`: number 1 of `loss` is 1.5, and must be from 0 to 1",
        ),
        (
            |s| sensor(s, 1).faults.delay = Duration::from_millis(-1),
            "sensor `rover/imu`: number 1 of `delay` is -0.001, and must be zero or more",
        ),
    ];
    assert!(one_of_each::<f64>().build().is_ok());
    for (change, says) in changes {
        let mut scenario = one_of_each();
        change(&mut scenario);
        let Err(error) = scenario.build() else {
            panic!("this was built, and not refused: {says}");
        };
        let told = error.to_string();
        assert!(told.starts_with(says), "{told}");
        // The text has it as well, so a file gives the same answer.
        let text = scenario.to_toml().expect("it can be written");
        if let Ok(read) = Scenario::<f64>::from_toml(&text) {
            let again = read.build().err().map(|error| error.to_string());
            assert_eq!(again, Some(told));
        }
    }
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "it has no folder for files")]
fn a_file_is_saved_and_loaded() {
    let folder = std::env::temp_dir().join(format!("thunderjaw-scenario-{}", std::process::id()));
    std::fs::create_dir_all(&folder).expect("a folder can be made");
    let path = folder.join("one.toml");
    let scenario = one_of_each::<f32>();
    scenario.save(&path).expect("it can be written");
    assert_eq!(Scenario::load(&path), Ok(scenario));

    // What is wrong in a file comes with its path.
    std::fs::write(&path, "format = 1\nsead = 3\n").expect("it can be written");
    let error = Scenario::<f64>::load(&path).expect_err("no such word");
    let start = format!(
        "{}: line 2, column 1: unknown field `sead`, expected ",
        path.display()
    );
    assert!(error.to_string().starts_with(&start), "{error}");

    // And so does a file that cannot be used.
    let kind_of = |error| match error {
        Error::File { path, kind, reason } => {
            let told = Error::File {
                path: path.clone(),
                kind,
                reason: reason.clone(),
            };
            assert_eq!(told.to_string(), format!("{}: {reason}", path.display()));
            (path, kind)
        }
        other => panic!("{other}"),
    };
    let nowhere = folder.join("nowhere").join("two.toml");
    let missing = (nowhere.clone(), ErrorKind::NotFound);
    let error = Scenario::<f64>::load(&nowhere).expect_err("there is no such file");
    assert_eq!(kind_of(error), missing);
    let error = Scenario::<f64>::default().save(&nowhere);
    assert_eq!(
        kind_of(error.expect_err("there is no such folder")),
        missing
    );
    std::fs::write(&path, [0xff, 0xfe]).expect("it can be written");
    let error = Scenario::<f64>::load(&path).expect_err("that is no text");
    assert_eq!(kind_of(error), (path, ErrorKind::InvalidData));
    std::fs::remove_dir_all(&folder).expect("it can be taken away");
}

#[test]
fn a_place_is_turned_by_yaw_then_pitch_then_roll() {
    let quarter = std::f64::consts::FRAC_PI_2;
    let turned = |at: At, along: Vector3<f64>| at.transform().direction_to_parent(along);
    let is = |found: Vector3<f64>, expected: [f64; 3]| {
        let far = (found - Vector3::from(expected)).norm();
        assert!(far < 1e-15, "{found} and not {expected:?}");
    };
    let (x, y) = (Vector3::x(), Vector3::y());
    let none = At::default();
    is(
        turned(
            At {
                yaw: quarter,
                ..none
            },
            x,
        ),
        [0.0, 1.0, 0.0],
    );
    is(
        turned(
            At {
                pitch: quarter,
                ..none
            },
            x,
        ),
        [0.0, 0.0, -1.0],
    );
    is(
        turned(
            At {
                roll: quarter,
                ..none
            },
            y,
        ),
        [0.0, 0.0, 1.0],
    );
    // All three. After the yaw and the pitch its y is along -x and its z
    // along y, and the roll brings its y to where its z was.
    let all = At {
        yaw: quarter,
        pitch: quarter,
        roll: quarter,
        ..none
    };
    is(turned(all, y), [0.0, 1.0, 0.0]);
    let at = At {
        x: 1.0,
        y: 2.0,
        z: 3.0,
        ..all
    };
    assert_eq!(at.transform().translation, Vector3::new(1.0, 2.0, 3.0));
}

/// A car without a body of its own stops as its front meets the wall, and
/// every kind of robot stands on the floor.
#[test]
fn the_usual_body_fits_the_robot() {
    fn check<T: Float>() {
        let near = |found: T, expected: f64| {
            assert!(
                (found.to_f64() - expected).abs() < 1e-6,
                "{found} and not {expected}"
            );
        };
        // How far each of them gets towards a wall at 3 m.
        let models: [(RobotModel<T>, f64); 3] = [
            (DiffDrive::default().into(), 3.0 - 0.21),
            (Omni::default().into(), 3.0 - 0.21),
            (Ackermann::default().into(), 3.0 - 0.6),
        ];
        for (model, far) in models {
            let mut scenario = Scenario::default();
            let size = Vector3::new(T::one(), T::lit(4.0), T::one());
            let (x, z) = (T::lit(3.5), T::lit(0.5));
            let wall = At {
                x,
                z,
                ..At::default()
            };
            scenario.world.add(Shape::Box { size }, wall);
            scenario.add_robot("one", model, At::default());
            let mut simulation = scenario.build().expect("it makes sense");
            let order = VelocityCommand {
                forward: T::one(),
                ..VelocityCommand::default()
            };
            (simulation.send(RobotId(0), Action::Velocity(order))).expect("it can do that");
            for _ in 0..2000 {
                simulation.step().expect("nothing goes wrong");
            }
            let robot = simulation.robot(RobotId(0)).expect("it is there");
            let place = robot.state().pose.translation.x;
            assert!((place.to_f64() - far).abs() < 1e-4, "{place} and not {far}");
        }

        // At any size: on the floor, and around the wheels.
        for wheel_base in [0.01, 0.233, 0.5, 2.7, 40.0] {
            let wheel_base = T::lit(wheel_base);
            let two = DiffDrive {
                wheel_base,
                ..DiffDrive::default()
            };
            let car = Ackermann {
                wheel_base,
                ..Ackermann::default()
            };
            for model in [RobotModel::from(two), car.into()] {
                let body = model.usual_body().solid();
                near(body.at.translation.z - body.extent(&Vector3::z()), 0.0);
                let long = body.extent(&Vector3::x()) + body.extent(&Vector3::x());
                let share = long / wheel_base;
                near(share, 1.4);
                let mut scenario = Scenario::default();
                scenario.add_robot("one", model, At::default());
                assert!(scenario.build().is_ok());
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn robots_and_sensors_are_found_by_their_names() {
    let simulation = one_of_each::<f64>().build().expect("it makes sense");
    assert_eq!(simulation.find_robot("car"), Ok(RobotId(1)));
    let lidar = simulation.find_sensor::<LaserScan>("rover/lidar");
    assert_eq!(lidar.map(|lidar| lidar.index()), Ok(3));

    let told = |error: Error| error.to_string();
    let robot = simulation.find_robot("rovr").map_err(told);
    assert_eq!(
        robot,
        Err("there is no robot `rovr`, only `rover`, `car`, `cart`".to_owned())
    );
    let sensor = simulation.find_sensor::<LaserScan>("lidar").map_err(told);
    let names = "`rover/wheels`, `rover/imu`, `rover/gps`, `rover/lidar`";
    assert_eq!(
        sensor,
        Err(format!("there is no sensor `lidar`, only {names}"))
    );
    let wrong = simulation.find_sensor::<PositionFix>("rover/lidar");
    let told_wrong = told(wrong.expect_err("a lidar gives scans"));
    let [gives, asked] = ["LaserScan", "PositionFix"].map(|name| told_wrong.find(name));
    assert!(gives.is_some() && gives < asked, "{told_wrong}");

    let empty = Scenario::<f64>::default().build().expect("it makes sense");
    let none = empty.find_robot("rover").map_err(told);
    assert_eq!(
        none,
        Err("there is no robot `rover`, and no other one either".to_owned())
    );
    let mut many = Scenario::<f64>::default();
    for i in 0..12 {
        let y = f64::from(i);
        many.add_robot(&format!("r{i}"), Omni::default(), At { y, ..At::default() });
    }
    let none = many
        .build()
        .expect("they fit")
        .find_robot("r12")
        .map_err(told);
    let names = "`r0`, `r1`, `r2`, `r3`, `r4`, `r5`, `r6`, `r7`, `r8`, `r9` and 2 more";
    assert_eq!(none, Err(format!("there is no robot `r12`, only {names}")));
}
