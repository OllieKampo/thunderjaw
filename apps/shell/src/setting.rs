//! What a robot, a sensor and a run are set to, and what of it a person can
//! change while the run goes.
//!
//! Each kind has one table of its settings. What a panel shows comes from it,
//! and so does the place that a change goes to, so the two cannot differ.

use crate::Fact;
use serde::{Deserialize, Serialize};
use thunderjaw_core::{Duration, Float, ImuNoise};
use thunderjaw_sim::{Error, Limits, Result, RobotModel, RobotSpec, Scenario};
use thunderjaw_sim::{SensorModel, SensorSpec};

/// Something that a person sets while a run goes.
///
/// A setting goes by the name that its panel shows, and takes what is within
/// the [`Range`] there.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum Change {
    /// A setting of the robot at this place in the list.
    Robot(usize, String, f64),
    /// A setting of the sensor at this place in the list of all sensors.
    Sensor(usize, String, f64),
    /// How long the run takes, in seconds.
    Length(f64),
    /// The seed, as text: JavaScript has no whole numbers of 64 bits.
    Seed(String),
    /// The next seed. Any two give errors that have nothing in common, so this
    /// one does as well as one that is drawn.
    NextSeed,
    /// Everything back to what the scenario's file has.
    AsInTheFile,
}

/// What the run's own setting is called.
const LENGTH: &str = "Length";

/// From where to where a setting goes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Range {
    /// The lowest value.
    pub from: f64,
    /// The highest one.
    pub to: f64,
    /// How far apart the values are that a slider stops at.
    pub step: f64,
}

/// One setting: a line of a table.
pub(crate) struct Setting<'a> {
    name: &'static str,
    unit: &'static str,
    place: Place<'a>,
    /// None if nobody can change it here.
    range: Option<Range>,
}

/// Where a setting is in the scenario.
enum Place<'a> {
    Number(&'a mut f64),
    Count(&'a mut u32),
    Time(&'a mut Duration),
    /// Not a number of its own there, but what comes of others.
    Nowhere(f64),
}

fn number<'a>(name: &'static str, place: &'a mut f64, unit: &'static str) -> Setting<'a> {
    Setting::new(name, Place::Number(place), unit)
}

impl<'a> Setting<'a> {
    fn new(name: &'static str, place: Place<'a>, unit: &'static str) -> Self {
        Self {
            name,
            unit,
            place,
            range: None,
        }
    }

    /// The same, for a person to change within these. What the file has is
    /// always within them too.
    fn within(mut self, from: f64, to: f64, step: f64) -> Self {
        let value = self.value();
        self.range = Some(Range {
            from: from.smaller(value),
            to: to.larger(value),
            step,
        });
        self
    }

    fn value(&self) -> f64 {
        match &self.place {
            Place::Number(number) => **number,
            Place::Count(count) => f64::from(**count),
            Place::Time(time) => time.as_secs(),
            Place::Nowhere(number) => *number,
        }
    }

    fn set(&mut self, to: f64) -> Result<()> {
        match &mut self.place {
            Place::Number(number) => **number = to,
            // It is within a range of counts.
            Place::Count(count) => **count = to.round() as u32,
            Place::Time(time) => **time = Duration::try_from_secs(to)?,
            Place::Nowhere(_) => {}
        }
        Ok(())
    }

    fn fact(&self, range: Option<Range>) -> Fact {
        Fact {
            range,
            name: self.name,
            value: vec![self.value()],
            unit: self.unit,
        }
    }
}

/// What a robot of this kind is called, and its settings.
fn of_robot(robot: &mut RobotSpec) -> (&'static str, Vec<Setting<'_>>) {
    fn of_limits(limits: &mut Limits) -> [Setting<'_>; 4] {
        [
            number("Max speed", &mut limits.speed, "m/s").within(0.1, 2.0, 0.05),
            number("Max acceleration", &mut limits.acceleration, "m/s²"),
            number("Max turn", &mut limits.turn, "rad/s").within(0.1, 4.0, 0.1),
            number("Turn acceleration", &mut limits.turn_acceleration, "rad/s²"),
        ]
    }
    match &mut robot.model {
        RobotModel::DiffDrive(drive) => {
            let mut settings = vec![number("Wheel base", &mut drive.wheel_base, "m")];
            settings.extend(of_limits(&mut drive.limits));
            ("Differential drive", settings)
        }
        RobotModel::Ackermann(car) => {
            let steering = number("Max steering angle", &mut car.max_steer, "rad");
            let settings = vec![
                number("Wheel base", &mut car.wheel_base, "m"),
                number("Max speed", &mut car.speed, "m/s").within(0.1, 2.0, 0.05),
                number("Max acceleration", &mut car.acceleration, "m/s²"),
                steering.within(0.05, 1.2, 0.05),
                number("Steering rate", &mut car.steer_rate, "rad/s"),
            ];
            ("Ackermann steering", settings)
        }
        RobotModel::Omni(omni) => ("Omnidirectional", of_limits(&mut omni.limits).into()),
        // The simulator may come to have more kinds than this knows.
        _ => ("Robot", Vec::new()),
    }
}

/// What a sensor of this kind is called, and its settings, with the faults on
/// the way from it.
fn of_sensor(sensor: &mut SensorSpec) -> (&'static str, Vec<Setting<'_>>) {
    let (kind, mut settings) = of_model(&mut sensor.sensor);
    let faults = &mut sensor.faults;
    settings
        .push(Setting::new("Delay", Place::Time(&mut faults.delay), "s").within(0.0, 1.0, 0.01));
    if faults.jitter != Duration::ZERO {
        settings.push(Setting::new("Jitter", Place::Time(&mut faults.jitter), "s"));
    }
    settings.push(number("Chance of a loss", &mut faults.loss, "").within(0.0, 1.0, 0.05));
    (kind, settings)
}

fn of_model(model: &mut SensorModel) -> (&'static str, Vec<Setting<'_>>) {
    match model {
        SensorModel::WheelOdometry(wheels) => {
            let noise = &mut wheels.noise;
            let size = number("Wheels too large by", &mut wheels.radius_error, "");
            let settings = vec![
                number("Distance, per metre", &mut noise.distance_per_metre, "m"),
                number("Distance, per radian", &mut noise.distance_per_radian, "m"),
                number("Turn, per metre", &mut noise.turn_per_metre, "rad"),
                number("Turn, per radian", &mut noise.turn_per_radian, "rad"),
                size.within(-0.1, 0.1, 0.005),
                number("Wheels too far apart by", &mut wheels.base_error, ""),
            ];
            ("Wheel odometry", settings)
        }
        SensorModel::Imu(imu) => {
            fn of_noise<'a>(
                names: [&'static str; 3],
                noise: &'a mut ImuNoise,
                units: [&'static str; 3],
            ) -> [Setting<'a>; 3] {
                [
                    number(names[0], &mut noise.density, units[0]),
                    number(names[1], &mut noise.bias_walk, units[1]),
                    number(names[2], &mut noise.start_bias, units[2]),
                ]
            }
            let turns = ["Gyroscope noise", "Gyroscope bias walk", "Gyroscope bias"];
            let pushes = [
                "Accelerometer noise",
                "Accelerometer bias walk",
                "Accelerometer bias",
            ];
            let units = ["rad/s/√Hz", "rad/s/√s", "rad/s"];
            let mut settings = Vec::from(of_noise(turns, &mut imu.gyroscope, units));
            let units = ["m/s²/√Hz", "m/s²/√s", "m/s²"];
            settings.extend(of_noise(pushes, &mut imu.accelerometer, units));
            ("IMU", settings)
        }
        SensorModel::Gps(gps) => {
            let outages = gps.outages.len() as f64;
            let settings = vec![
                number("Level deviation", &mut gps.level_noise, "m").within(0.0, 5.0, 0.1),
                number("Height deviation", &mut gps.height_noise, "m"),
                Setting::new("Outages", Place::Nowhere(outages), ""),
            ];
            ("GPS", settings)
        }
        SensorModel::Lidar2(lidar) => {
            // It has to see further than where it begins to.
            let nearest = (lidar.min_range + 0.5).larger(1.0);
            let beams = Setting::new("Beams", Place::Count(&mut lidar.beams), "");
            let settings = vec![
                beams.within(10.0, 720.0, 10.0),
                number("Field of view", &mut lidar.field_of_view, "rad"),
                number("Min range", &mut lidar.min_range, "m"),
                number("Max range", &mut lidar.max_range, "m").within(nearest, 20.0, 0.5),
                number("Range deviation", &mut lidar.range_noise, "m").within(0.0, 0.1, 0.005),
            ];
            ("Lidar 2D", settings)
        }
        _ => ("Sensor", Vec::new()),
    }
}

/// How long the run takes. It does not end before the script does, for an
/// order after the end would never come.
fn of_length(scenario: &mut Scenario) -> Setting<'_> {
    let last = scenario.script.iter().map(|cue| cue.time).max();
    let last = last.map_or(0.0, |time| time.as_secs::<f64>());
    let length = Setting::new(LENGTH, Place::Time(&mut scenario.duration), "s");
    length.within(last.floor() + 1.0, 300.0, 1.0)
}

/// What these settings are, as a panel shows them. How far each goes is as in
/// the file, and does not narrow as one is changed.
fn facts(now: &[Setting<'_>], in_the_file: &[Setting<'_>]) -> Vec<Fact> {
    let both = now.iter().zip(in_the_file);
    both.map(|(now, in_the_file)| now.fact(in_the_file.range))
        .collect()
}

/// What this robot is, in words, and its settings. The other is the same one
/// in the scenario's file.
pub(crate) fn robot(now: &RobotSpec, in_the_file: &RobotSpec) -> (&'static str, Vec<Fact>) {
    let (mut now, mut in_the_file) = (now.clone(), in_the_file.clone());
    let (kind, settings) = of_robot(&mut now);
    (kind, facts(&settings, &of_robot(&mut in_the_file).1))
}

/// What this sensor is, in words, and its settings. The other is the same one
/// in the scenario's file.
pub(crate) fn sensor(now: &SensorSpec, in_the_file: &SensorSpec) -> (&'static str, Vec<Fact>) {
    let (mut now, mut in_the_file) = (now.clone(), in_the_file.clone());
    let (kind, settings) = of_sensor(&mut now);
    (kind, facts(&settings, &of_sensor(&mut in_the_file).1))
}

/// How long a run of this scenario takes. The other is the one in the file.
pub(crate) fn length(now: &Scenario, in_the_file: &Scenario) -> Fact {
    let (mut now, mut in_the_file) = (now.clone(), in_the_file.clone());
    of_length(&mut now).fact(of_length(&mut in_the_file).range)
}

impl Change {
    /// The scenario with this change in it, where the other is the one in the
    /// file. Refused is what its panel has no place for.
    pub(crate) fn make(&self, now: &Scenario, in_the_file: &Scenario) -> Result<Scenario> {
        let mut changed = now.clone();
        match self {
            Self::Robot(_, name, to) | Self::Sensor(_, name, to) => {
                self.set(&mut changed, in_the_file, name, *to)?;
            }
            Self::Length(to) => self.set(&mut changed, in_the_file, LENGTH, *to)?,
            Self::Seed(text) => {
                changed.seed = text.trim().parse().map_err(|_| {
                    let most = u64::MAX;
                    refused(format!(
                        "a seed is a whole number from 0 to {most}, and this is `{text}`"
                    ))
                })?;
            }
            Self::NextSeed => changed.seed = now.seed.wrapping_add(1),
            Self::AsInTheFile => changed = in_the_file.clone(),
        }
        Ok(changed)
    }

    /// The table that this is a change in.
    fn table<'a>(&self, scenario: &'a mut Scenario) -> Option<Vec<Setting<'a>>> {
        match self {
            Self::Robot(at, ..) => Some(of_robot(scenario.robots.get_mut(*at)?).1),
            Self::Sensor(at, ..) => {
                let robots = scenario.robots.iter_mut();
                let mut sensors = robots.flat_map(|robot| &mut robot.sensors);
                Some(of_sensor(sensors.nth(*at)?).1)
            }
            _ => Some(vec![of_length(scenario)]),
        }
    }

    fn set(&self, now: &mut Scenario, in_the_file: &Scenario, name: &str, to: f64) -> Result<()> {
        let mut in_the_file = in_the_file.clone();
        let both = self.table(now).zip(self.table(&mut in_the_file));
        let both = both
            .into_iter()
            .flat_map(|(now, file)| now.into_iter().zip(file));
        let (mut setting, range) = both
            .filter_map(|(setting, file)| Some((setting, file.range?)))
            .find(|(setting, _)| setting.name == name)
            .ok_or_else(|| refused(format!("nothing called `{name}` can be changed there")))?;
        let Range { from, to: most, .. } = range;
        if !(from..=most).contains(&to) {
            let unit = setting.unit;
            return Err(refused(format!(
                "`{name}` goes from {from} to {most} {unit}, and this is {to}"
            )));
        }
        setting.set(to)
    }
}

/// An error for the person to read.
fn refused(reason: String) -> Error {
    Error::NotAScenario { line: None, reason }
}

#[cfg(test)]
mod tests {
    use super::*;
    use thunderjaw_sim::{Gps, Lidar2, WheelOdometry};

    /// Every kind of robot and sensor.
    fn everything() -> Scenario {
        let text = include_str!("../../../scenarios/everything.toml");
        Scenario::from_toml(text).unwrap()
    }

    fn range(settings: &[Setting<'_>], name: &str) -> Option<Range> {
        let found = settings.iter().find(|setting| setting.name == name);
        found.unwrap().range
    }

    #[test]
    fn a_change_goes_to_its_place_and_nowhere_else() {
        let file = everything();
        let robot = |at, name: &str, to| Change::Robot(at, name.to_owned(), to);
        let sensor = |at, name: &str, to| Change::Sensor(at, name.to_owned(), to);
        // The sensors are wheels, IMU, GPS and lidar on each robot.
        type Place = fn(&mut Scenario);
        let changes: [(Change, Place); 17] = [
            (robot(0, "Max speed", 1.5), |to| {
                match &mut to.robots[0].model {
                    RobotModel::DiffDrive(drive) => drive.limits.speed = 1.5,
                    _ => unreachable!(),
                }
            }),
            (robot(0, "Max turn", 0.5), |to| {
                match &mut to.robots[0].model {
                    RobotModel::DiffDrive(drive) => drive.limits.turn = 0.5,
                    _ => unreachable!(),
                }
            }),
            (robot(1, "Max speed", 0.2), |to| {
                match &mut to.robots[1].model {
                    RobotModel::Ackermann(car) => car.speed = 0.2,
                    _ => unreachable!(),
                }
            }),
            (robot(1, "Max steering angle", 1.0), |to| {
                match &mut to.robots[1].model {
                    RobotModel::Ackermann(car) => car.max_steer = 1.0,
                    _ => unreachable!(),
                }
            }),
            (robot(2, "Max speed", 1.5), |to| {
                match &mut to.robots[2].model {
                    RobotModel::Omni(omni) => omni.limits.speed = 1.5,
                    _ => unreachable!(),
                }
            }),
            (robot(2, "Max turn", 1.5), |to| {
                match &mut to.robots[2].model {
                    RobotModel::Omni(omni) => omni.limits.turn = 1.5,
                    _ => unreachable!(),
                }
            }),
            (sensor(4, "Wheels too large by", -0.1), |to| {
                let wheels = WheelOdometry {
                    radius_error: -0.1,
                    ..Default::default()
                };
                to.robots[1].sensors[0].sensor = SensorModel::WheelOdometry(wheels);
            }),
            (sensor(10, "Level deviation", 0.0), |to| {
                let gps = Gps {
                    level_noise: 0.0,
                    ..Default::default()
                };
                to.robots[2].sensors[2].sensor = SensorModel::Gps(gps);
            }),
            (sensor(3, "Beams", 90.0), |to| {
                let lidar = Lidar2 {
                    beams: 90,
                    ..Default::default()
                };
                to.robots[0].sensors[3].sensor = SensorModel::Lidar2(lidar);
            }),
            (sensor(11, "Max range", 3.5), |to| {
                let lidar = Lidar2 {
                    beams: 180,
                    max_range: 3.5,
                    ..Default::default()
                };
                to.robots[2].sensors[3].sensor = SensorModel::Lidar2(lidar);
            }),
            (sensor(11, "Range deviation", 0.05), |to| {
                let lidar = Lidar2 {
                    beams: 180,
                    range_noise: 0.05,
                    ..Default::default()
                };
                to.robots[2].sensors[3].sensor = SensorModel::Lidar2(lidar);
            }),
            (sensor(1, "Delay", 0.25), |to| {
                to.robots[0].sensors[1].faults.delay = Duration::from_millis(250);
            }),
            (sensor(6, "Chance of a loss", 1.0), |to| {
                to.robots[1].sensors[2].faults.loss = 1.0
            }),
            (Change::Length(20.0), |to| {
                to.duration = Duration::from_millis(20_000)
            }),
            (Change::Seed("18446744073709551615".to_owned()), |to| {
                to.seed = u64::MAX
            }),
            (Change::NextSeed, |to| to.seed += 1),
            (Change::AsInTheFile, |_| ()),
        ];
        for (change, place) in changes {
            let mut wanted = file.clone();
            place(&mut wanted);
            let made = change.make(&file, &file).unwrap();
            assert!(made == wanted, "{change:?}");
            assert!(Change::AsInTheFile.make(&made, &file).unwrap() == file);
        }
        let mut last = file.clone();
        last.seed = u64::MAX;
        assert_eq!(Change::NextSeed.make(&last, &file).unwrap().seed, 0);
    }

    #[test]
    fn what_no_panel_offers_is_refused() {
        let file = everything();
        let named = |name: &str, to| Change::Robot(0, name.to_owned(), to);
        for (change, why) in [
            (
                named("Max speed", 2.5),
                "`Max speed` goes from 0.1 to 2 m/s, and this is 2.5",
            ),
            (
                named("Max speed", f64::NAN),
                "`Max speed` goes from 0.1 to 2 m/s, and this is NaN",
            ),
            (
                named("Wheel base", 0.5),
                "nothing called `Wheel base` can be changed there",
            ),
            (
                named("Beams", 90.0),
                "nothing called `Beams` can be changed there",
            ),
            (
                Change::Robot(3, "Max speed".to_owned(), 1.0),
                "nothing called `Max speed` can be changed there",
            ),
            (
                Change::Sensor(12, "Delay".to_owned(), 1.0),
                "nothing called `Delay` can be changed there",
            ),
            (
                Change::Length(7.0),
                "`Length` goes from 12 to 300 s, and this is 7",
            ),
            (
                Change::Seed("-1".to_owned()),
                "a seed is a whole number from 0 to 18446744073709551615, and this is `-1`",
            ),
        ] {
            let refused = change.make(&file, &file).unwrap_err();
            assert_eq!(refused.to_string(), why);
        }
    }

    #[test]
    fn what_the_file_has_is_within_the_range_and_can_be_had_again() {
        let mut file = everything();
        let RobotModel::DiffDrive(drive) = &mut file.robots[0].model else {
            unreachable!()
        };
        drive.limits.speed = 15.0;
        let slow = Change::Robot(0, "Max speed".to_owned(), 0.5);
        let slow = slow.make(&file, &file).unwrap();
        let (_, facts) = robot(&slow.robots[0], &file.robots[0]);
        let speed = facts.iter().find(|fact| fact.name == "Max speed").unwrap();
        assert_eq!(speed.value, [0.5]);
        assert_eq!(speed.range.unwrap().to, 15.0);
        let back = Change::Robot(0, "Max speed".to_owned(), 15.0);
        assert!(back.make(&slow, &file).unwrap() == file);
    }

    /// Some limits depend on other settings.
    #[test]
    fn no_range_has_a_value_that_makes_no_sense() {
        let lidar = Lidar2 {
            min_range: 3.0,
            max_range: 3.2,
            ..Default::default()
        };
        let mut model = SensorModel::Lidar2(lidar);
        let found = range(&of_model(&mut model).1, "Max range").unwrap();
        assert_eq!((found.from, found.to), (3.2, 20.0));

        let mut short = Scenario::default();
        let found = of_length(&mut short).range.unwrap();
        assert_eq!((found.from, found.to), (1.0, 300.0));
    }
}
