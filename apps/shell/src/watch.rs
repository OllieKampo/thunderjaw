//! What has to be remembered of a run to draw it.

use std::collections::VecDeque;

use crate::fact;
use crate::frame::{Moving, Read};
use crate::plot::{Drive, Off};
use serde::Serialize;
use thunderjaw_core::{Duration, Point3, Reading, RobotId, Stamped, Time, Transform3, Vector3};
use thunderjaw_sim::{BodyState, Clock, Report, Result, Run, Scenario, SolidId};

/// The way that something went, as points that lie apart.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Trail {
    points: Vec<Point3<f64>>,
    /// How far each point is from the one before, at the least.
    apart: f64,
}

impl Trail {
    /// As many points as it ever has. A robot is then 200 m on its way, and
    /// only every second point stays, so that a long run costs no more to
    /// draw than a short one.
    const MOST: usize = 4_096;

    fn from(start: Point3<f64>) -> Self {
        let (points, apart) = (vec![start], 0.05);
        Self { points, apart }
    }

    fn goes_to(&mut self, place: Point3<f64>) {
        let last = self.points.last().expect("it has a start");
        if (place - last).norm() < self.apart {
            return;
        }
        self.points.push(place);
        if self.points.len() > Self::MOST {
            let mut stays = false;
            self.points.retain(|_| {
                stays = !stays;
                stays
            });
            self.apart *= 2.0;
        }
    }

    pub(crate) fn points(&self) -> &[Point3<f64>] {
        &self.points
    }
}

/// What a robot was told and what became of it.
#[derive(Clone, Debug)]
pub(crate) struct Driven {
    pub(crate) trail: Trail,
    /// Its last order in words, and when it came.
    pub(crate) told: Option<(Time, String)>,
    pub(crate) collisions: u32,
    /// How fast it goes and turns.
    pub(crate) drive: Drive,
}

/// A sensor and the last that came from it.
#[derive(Clone, Debug)]
pub(crate) struct Heard {
    robot: RobotId,
    /// Where its robot started.
    start: Transform3,
    /// Where it is on its robot.
    at: Transform3,
    /// It measures every so many steps.
    every: i64,
    /// How long a reading can take to come. One that takes longer is lost.
    latest: Duration,
    /// Where it was at each of its readings that can still come.
    places: VecDeque<Was>,
    /// Its newest reading, and where it was then. That is not known of one
    /// that came later than its scenario allows, as a program can have it.
    last: Option<(Option<Transform3>, Stamped<Reading>)>,
    /// The same as it is drawn, if it is a scan. It is worked out when it is
    /// first asked for: in slow motion there are many frames for each scan,
    /// and in fast motion many scans for each frame.
    pub(crate) seen: Option<Scan>,
    /// How far it was off, if it tells a place.
    pub(crate) off: Option<Off>,
}

/// Where a sensor was as it read.
#[derive(Clone, Copy, Debug)]
struct Was {
    time: Time,
    place: Transform3,
    /// Whether it truly was there, for a log does not have it of every step.
    is_exact: bool,
}

/// Something that happened to a robot.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Event {
    /// When, in seconds since the start.
    pub time: f64,
    /// To which robot, by its place in the list.
    pub robot: usize,
    /// What, in words.
    pub what: String,
}

/// What was seen of a run so far, which may be one that is read from its log.
#[derive(Clone, Debug)]
pub(crate) struct Watch {
    /// Where each robot is and how it moves.
    pub(crate) states: Vec<BodyState>,
    pub(crate) robots: Vec<Driven>,
    pub(crate) sensors: Vec<Heard>,
    /// The newest ones, the last of them at the end.
    pub(crate) events: VecDeque<Event>,
}

impl Watch {
    /// How many events it remembers. All of them are in the log.
    const EVENTS: usize = 50;

    /// Starts with a run that has made no step.
    pub(crate) fn new(run: &Run) -> Result<Self> {
        let clock = run.simulation().clock();
        let states: Vec<_> = states(run).collect();
        let robots = states.iter().map(|state| Driven {
            trail: Trail::from(state.pose.translation.into()),
            told: None,
            collisions: 0,
            drive: Drive::new(),
        });
        // The simulation counts its sensors in this order.
        let robots_by_id = run.simulation().robots().zip(&run.scenario().robots);
        let specs = robots_by_id.zip(&states);
        let specs = specs.flat_map(|(((robot, _), spec), state)| {
            let sensors = spec.sensors.iter().zip(Off::of(&spec.sensors));
            sensors.map(move |(sensor, off)| (robot, state.pose, sensor, off))
        });
        let sensors = specs.map(|(robot, start, spec, off)| {
            Ok(Heard {
                robot,
                start,
                off,
                at: spec.at.transform(),
                every: clock.steps_between(spec.hz)?,
                // It is there with the first step that ends after that.
                latest: spec.faults.delay + spec.faults.jitter + clock.step(),
                places: VecDeque::new(),
                last: None,
                seen: None,
            })
        });
        Ok(Self {
            sensors: sensors.collect::<Result<_>>()?,
            robots: robots.collect(),
            events: VecDeque::new(),
            states,
        })
    }

    /// Looks at the run after a step.
    pub(crate) fn look(&mut self, run: &Run) {
        self.states.clear();
        self.states.extend(states(run));
        let simulation = run.simulation();
        self.take(
            run.scenario(),
            simulation.clock(),
            simulation.report(),
            true,
        );
    }

    /// Takes in a step of this scenario, after which the robots are as they are
    /// in [`states`](Self::states) already. `is_exact` says whether they truly
    /// were like that, for a log does not have it of every step.
    pub(crate) fn take(
        &mut self,
        scenario: &Scenario,
        clock: &Clock,
        report: &Report,
        is_exact: bool,
    ) {
        for (event, (_, order)) in orders(clock, report).zip(&report.orders) {
            let driven = &mut self.robots[event.robot];
            driven.told = Some((clock.now() - clock.step(), event.what.clone()));
            driven.drive.is_told(order);
            self.happened(event);
        }
        for event in collisions(scenario, report) {
            self.robots[event.robot].collisions += 1;
            self.happened(event);
        }

        for (driven, state) in self.robots.iter_mut().zip(&self.states) {
            driven.trail.goes_to(state.pose.translation.into());
            if is_exact {
                let (speed, turn) = (state.twist.linear.norm(), state.twist.angular.z);
                driven.drive.goes(clock.steps(), speed, turn);
            }
        }
        for sensor in &mut self.sensors {
            if clock.steps() % sensor.every == 0
                && let Some(state) = self.states.get(usize::from(sensor.robot.0))
            {
                sensor.places.push_back(Was {
                    time: clock.now(),
                    place: state.pose * sensor.at,
                    is_exact,
                });
            }
            // Of some, no reading ever comes.
            let is_lost = |was: &Was| clock.now() - was.time > sensor.latest;
            while sensor.places.front().is_some_and(is_lost) {
                sensor.places.pop_front();
            }
        }
        for (sensor, reading) in &report.readings {
            // A program may have put in one that the scenario does not have.
            let Some(sensor) = self.sensors.get_mut(usize::from(*sensor)) else {
                continue;
            };
            // Those before it were lost, for none overtakes another.
            let over = sensor
                .places
                .partition_point(|was| was.time <= reading.time);
            let was = sensor.places.drain(..over).next_back();
            let was = was.filter(|was| was.time == reading.time);
            if let (Some(off), Some(was)) = (&mut sensor.off, &was)
                && was.is_exact
            {
                let step = (reading.time - Time::ZERO).div_steps(clock.step());
                off.reads(step, &reading.value, &was.place, &sensor.start);
            }
            sensor.last = Some((was.map(|was| was.place), reading.clone()));
            sensor.seen = None;
        }
    }

    /// Makes the last scan of each lidar ready to be drawn.
    pub(crate) fn see(&mut self) {
        for (at, sensor) in self.sensors.iter_mut().enumerate() {
            if sensor.seen.is_none() {
                sensor.seen = sensor.scan(at);
            }
        }
    }

    /// How each robot moves, for the person to read.
    pub(crate) fn moving(&self) -> Vec<Moving> {
        let robots = self.states.iter().zip(&self.robots);
        let robots = robots.map(|(BodyState { pose, twist, .. }, driven)| {
            let (since, order) = driven.told.clone().unzip();
            Moving {
                place: pose.translation.into(),
                yaw: pose.to_planar().angle,
                speed: twist.linear.norm(),
                turn: twist.angular.z,
                order,
                since: since.map_or(0.0, fact::seconds),
                collisions: driven.collisions,
            }
        });
        robots.collect()
    }

    /// The last that came from each sensor, for the person to read.
    pub(crate) fn readings(&self) -> Vec<Option<Read>> {
        let sensors = self.sensors.iter().map(|sensor| {
            let (_, reading) = sensor.last.as_ref()?;
            Some(Read {
                time: fact::seconds(reading.time),
                facts: fact::reading(&reading.value),
            })
        });
        sensors.collect()
    }

    fn happened(&mut self, event: Event) {
        if self.events.len() == Self::EVENTS {
            self.events.pop_front();
        }
        self.events.push_back(event);
    }
}

/// What the robots were told in the step that was just made, in words.
pub(crate) fn orders(clock: &Clock, report: &Report) -> impl Iterator<Item = Event> {
    let time = fact::seconds(clock.now() - clock.step());
    (report.orders.iter()).map(move |(robot, order)| Event {
        time,
        robot: usize::from(robot.0),
        what: fact::order(order),
    })
}

/// What they ran into in this step, in words.
pub(crate) fn collisions(scenario: &Scenario, report: &Report) -> impl Iterator<Item = Event> {
    (report.collisions.iter()).map(|collision| {
        let (at, speed) = (&collision.touch.point, collision.touch.speed);
        let what = solid(scenario, collision.touch.solid);
        Event {
            time: fact::seconds(collision.time),
            robot: usize::from(collision.robot.0),
            what: format!(
                "ran into {what} at {:.2}, {:.2} m, {speed:.2} m/s",
                at.x, at.y
            ),
        }
    })
}

fn states(run: &Run) -> impl Iterator<Item = BodyState> {
    let simulation = run.simulation();
    let robots = simulation.robots();
    let robots = robots.filter_map(|(id, _)| simulation.robot(id));
    robots.map(|robot| *robot.state())
}

/// What a solid is, in words.
fn solid(scenario: &Scenario, id: SolidId) -> &'static str {
    use thunderjaw_core::Shape;
    let solids = &scenario.world.solids;
    match usize::try_from(id.as_u32())
        .ok()
        .and_then(|at| solids.get(at))
    {
        Some(solid) => match solid.shape {
            Shape::Box { .. } => "a box",
            Shape::Sphere { .. } => "a sphere",
            Shape::Cylinder { .. } => "a cylinder",
            Shape::Capsule { .. } => "a capsule",
        },
        None => "the floor",
    }
}

/// The last scan of a lidar, as the places where its beams end.
#[derive(Clone, Debug, PartialEq)]
pub struct Scan {
    /// Which sensor, by its place in the list.
    pub sensor: usize,
    /// Where the lidar was when it measured, which for a scan that comes late
    /// is not where it is now.
    pub from: Point3<f64>,
    /// Where the beams end that met something, as far as the lidar can tell.
    pub hits: Vec<Point3<f64>>,
    /// How far those could see that met nothing. One that met something too
    /// near is in neither.
    pub misses: Vec<Point3<f64>>,
}

impl Heard {
    /// Where the beams of its last reading went, if that is a scan.
    fn scan(&self, sensor: usize) -> Option<Scan> {
        let (Some(place), reading) = self.last.as_ref()? else {
            return None;
        };
        let Reading::Scan(scan) = &reading.value else {
            return None;
        };
        let (mut hits, mut misses) = (Vec::new(), Vec::new());
        for (beam, range) in scan.ranges.iter().enumerate() {
            let way = Vector3::z_axis();
            let way = thunderjaw_core::Rotation::from_axis_angle(&way, scan.angle(beam));
            let end = |range: f64| place.to_parent((way * Vector3::x() * range).into());
            if range.is_finite() {
                hits.push(end(*range));
            } else if *range == f64::INFINITY {
                misses.push(end(scan.max_range));
            }
        }
        let from = place.translation.into();
        Some(Scan {
            sensor,
            from,
            hits,
            misses,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use thunderjaw_core::LaserScan;
    use thunderjaw_sim::Faults;

    #[test]
    fn a_long_trail_has_fewer_points_and_the_same_way() {
        let mut trail = Trail::from(Point3::origin());
        for step in 1..=1_000_000 {
            let along = f64::from(step) * 1e-3;
            trail.goes_to(Point3::new(along, 0.0, 0.0));
        }
        // After 205, 410 and 819 m, half of them went.
        let points = trail.points();
        assert_eq!(points[0], Point3::origin());
        for two in points.windows(2) {
            assert!((0.399..0.41).contains(&(two[1].x - two[0].x)), "{two:?}");
        }
        assert!(points[points.len() - 1].x > 999.5);
    }

    /// A run of this scenario in which the lidar of its first robot has these
    /// faults, whatever the scenario says.
    fn watched(text: &str, set: impl Fn(&mut Faults), does: impl Fn(&mut Faults)) -> (Watch, Run) {
        let mut scenario = Scenario::from_toml(text).unwrap();
        let sensors = &mut scenario.robots[0].sensors;
        let at = sensors
            .iter()
            .position(|spec| spec.name == "lidar")
            .unwrap();
        set(&mut sensors[at].faults);
        let mut faults = sensors[at].faults;
        does(&mut faults);
        let mut simulation = scenario.build().unwrap();
        let lidar = simulation.find_sensor::<LaserScan>("rover/lidar").unwrap();
        simulation.set_faults(lidar, faults).unwrap();
        let mut run = Run::with_simulation(scenario, simulation).unwrap();
        let mut watch = Watch::new(&run).unwrap();
        for _ in 0..2_000 {
            run.step().unwrap();
            watch.look(&run);
        }
        watch.sensors.swap(0, at);
        (watch, run)
    }

    const ROUTE: &str = include_str!("../../../scenarios/route.toml");

    #[test]
    fn nothing_piles_up_of_readings_that_never_come() {
        let (lost, _) = watched(ROUTE, |faults| faults.loss = 1.0, |_| {});
        assert!(lost.sensors[0].last.is_none());
        assert!(lost.sensors[0].places.len() <= 1);
        // 40 scans in 4 s, of which three can be on their way.
        let late = |faults: &mut Faults| faults.delay = Duration::from_millis(250);
        let (late, _) = watched(ROUTE, late, |_| {});
        assert!((1..=3).contains(&late.sensors[0].places.len()));
        assert!(late.sensors[0].scan(0).is_some());
    }

    #[test]
    fn a_scan_later_than_any_can_be_is_read_and_not_drawn_elsewhere() {
        let late = |faults: &mut Faults| faults.delay = Duration::from_millis(250);
        let (watch, run) = watched(ROUTE, |_| {}, late);
        let (place, reading) = watch.sensors[0].last.as_ref().unwrap();
        assert_eq!(*place, None);
        let behind = run.simulation().clock().now() - reading.time;
        assert!(behind >= Duration::from_millis(250));
        assert!(watch.readings().iter().all(Option::is_some));
        assert_eq!(watch.sensors[0].scan(0), None);
    }
}
