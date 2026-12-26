use crate::{Demo, Result};
use serde::{Deserialize, Serialize};
use std::path::PathBuf;
use std::sync::Arc;
use thunderjaw::cloud::ToScan;
use thunderjaw::control::PurePursuit;
use thunderjaw::dynamics::{ArticulatedBody, LegOdometry, Scratch, Walked};
use thunderjaw::gym::{Policy, PolicyLoop};
use thunderjaw::mapping::DistanceField;
use thunderjaw::nav::{Around, Goal, Navigator, State, Trip};
use thunderjaw::planning::{DStarLite, SpeedLimits};
use thunderjaw::sim::{ControlLoop, Lockstep, RobotModel, Run, Scenario};
use thunderjaw::slam::{Rig, Slam2d, Survey};
use thunderjaw::{Bounds, Duration, JointState, Occupancy, Point2, Reading, RobotId, Stamped, Time, Transform2, Transform3, Vector2, Vector3, VelocityCommand, angle_between};

/// A walking robot that fetches something from a place it has never seen, over ground that is not
/// level: it maps as it walks, finds its way on that map, goes there, waits a moment and comes back.
/// It is given its goal as so far ahead and so far to the side of where it stands, and nothing else.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Errand {
    /// The trained network that moves its legs. The public one if left out.
    pub policy: Option<PathBuf>,
    pub radius: f64, // m, of the robot
    pub room: f64,   // m, kept free beyond that
    pub cell: f64,   // m, for finding ways
    pub limits: SpeedLimits,
    pub tracker: PurePursuit,
    pub handover: Handover,
    /// How it counts its steps. On this ground its feet slip more than a foot should.
    pub legs: LegOdometry,
    /// Which of the lidar's points are walls, on ground that rises and falls.
    pub to_scan: ToScan,
    pub wait: Duration, // at the goal
}

/// Between a navigator, which thinks of wheels, and a gait, which takes a stride to do as it is told.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Handover {
    /// How quickly the order may change.
    pub speed_up: f64, // m/s²
    pub turn_up: f64,  // rad/s²
    /// What the gait makes of an order. It is asked for so much more.
    pub delivers: f64,
    /// The least and the most that it is asked for. A gait does not lift a foot for a small order.
    pub speed: [f64; 2], // m/s
    pub turn: [f64; 2],  // rad/s, the least only where it turns on the spot
    /// Out of a walk it can come to a stand with its legs crossed, and stay there. After so long on
    /// one spot it takes a step to where it has the most room, and if that does not help another.
    pub stuck: Duration,
    pub step: (f64, Duration), // how fast, m/s, and how long
}

impl Default for Handover {
    fn default() -> Self {
        let (stuck, step) = (Duration::from_millis(500), (0.3, Duration::from_millis(400)));
        Self { speed_up: 2.0, turn_up: 4.0, delivers: 0.9, speed: [0.2, 0.8], turn: [0.4, 0.6], stuck, step }
    }
}

impl Default for Errand {
    fn default() -> Self {
        Self {
            policy: None, radius: 0.22, room: 0.12, cell: 0.1,
            limits: SpeedLimits { top: 0.5, speed_up: 0.5, slow_down: 0.5, sideways: 0.5, turn: 0.5, ..SpeedLimits::default() },
            tracker: PurePursuit { least: 0.4, delay: 0.2, spin: Some(0.5), ..PurePursuit::default() },
            handover: Handover::default(), legs: LegOdometry { slip: 0.1, ..LegOdometry::default() }, to_scan: ToScan::default(), wait: Duration::from_millis(1000),
        }
    }
}

const PUBLIC: &[u8] = include_bytes!("../../python/policies/quadruped.safetensors");

/// The errand on its way.
pub struct Fetching {
    settings: Errand,
    walk: Lockstep,
    gait: PolicyLoop,
    robot: RobotId,
    // What it knows of itself.
    legs: Legs,
    // What it knows of the place.
    slam: Slam2d,
    pub survey: Survey,
    field: DistanceField<2>,
    changed: Vec<Bounds<2>>,
    // Where it goes.
    navigator: Navigator,
    asked: Vec<thunderjaw::Action>, // before it had a map to put them on
    pub trip: Option<Trip>,
    pub told: Told,
    waited: Duration,
    returning: bool,
    /// Where its map begins, in the world. Only for measuring how far off it is, and to give it
    /// a goal from the scenario in its own terms.
    home: Option<Transform2>,
}

impl Errand {
    pub fn start(self, scenario: &Scenario, run: Run) -> Result<Fetching> {
        let spec = scenario.robots.first().ok_or("the errand needs a robot")?;
        let RobotModel::Dynamic(model) = &spec.model else { return Err("the errand needs a robot with legs".into()) };
        let body = model.robot::<f64>(Transform3::identity(), &[])?.machine.body().clone();
        let at = |what: &str| spec.sensors.iter().find(|sensor| sensor.name == what).map_or(Transform3::identity(), |sensor| sensor.at.transform());
        // How high its middle is while it stands.
        let height = spec.start.z + body.at_rest(Transform3::identity()).pose.translation.z;
        let rig = Rig { lidar: at("lidar"), imu: at("imu"), height, to_scan: self.to_scan, ..Rig::default() };
        let name = spec.name.clone();
        let size = scenario.world.generate.as_ref().map_or([30.0; 2], |world| world.size);

        let policy = match &self.policy { Some(file) => Policy::load(file)?, None => Policy::from_bytes(PUBLIC)? };
        let gait = Arc::new(policy).control()?;
        let walk = Lockstep::new(run, &name)?;
        let robot = walk.run().simulation().find_robot(&name)?;

        let slam = Slam2d { rig, ..Slam2d::default() };
        let survey = slam.start()?;
        // It does not know which way the place goes on from where it stands.
        let far = size[0] + size[1];
        let area = Bounds::new([-far, -far], [far, far]);
        let field = DistanceField::new(&survey.map().hopeful(), survey.map().grid_over(&area), 1.0)?;
        let mut navigator = Navigator::new(DStarLite { cell: self.cell }, self.tracker, self.radius, area);
        (navigator.limits, navigator.room) = (self.limits, self.room);
        Ok(Fetching {
            walk, gait, robot, slam, legs: Legs { odometry: self.legs, body, walked: Walked::new(Transform3::identity()), scratch: Scratch::default(), gyro: (Vector3::zeros(), 0.0), bias: 0.0, apart: None, joints: None, last: Time::ZERO },
            survey, field, changed: vec![], navigator, asked: vec![], trip: None,
            told: Told { order: VelocityCommand::default(), stood: Transform2::identity(), still: Duration::ZERO, step: None, tries: 0 }, waited: Duration::ZERO, returning: false, home: None, settings: self,
        })
    }
}

impl Fetching {
    /// Everything its sensors said in the last period, in the order in which it came.
    fn listen(&mut self) -> Result<()> {
        for (_, reading) in &self.walk.report().readings {
            let walked = self.legs.hear(reading)?;
            let news = self.slam.hear(&mut self.survey, walked.as_ref().unwrap_or(reading))?;
            if news.overlap.is_some() { self.legs.learn(self.survey.pose().angle, reading.time) }
            self.field.update(&self.survey.map().hopeful(), &news.changed);
            self.changed.extend(news.changed);
        }
        Ok(())
    }

    /// Where it is on its map. For measuring, and for nothing else.
    pub fn truth(&self) -> Option<Transform2> {
        let here = self.walk.run().simulation().robot(self.robot)?.state().pose.to_planar();
        Some(self.home?.inverse() * here)
    }

    /// The next goal, once there is a map to put it on.
    fn go(&mut self, now: f64) -> Result<()> {
        let Some(home) = self.home else { return Ok(()) };
        for order in std::mem::take(&mut self.asked) {
            let Some(goal) = Goal::<2>::of(&order) else { continue };
            // Whichever way it stands there. A gait does not follow the last slow bit of a turn.
            self.trip = Some(self.navigator.start(Goal { place: home.to_child(goal.place), heading: None, ..goal })?);
        }
        if self.trip.as_ref().is_some_and(|trip| trip.state() == State::Arrived) && !self.returning {
            if self.waited == Duration::ZERO { self.walk.run_mut().note("at the goal", now)? }
            self.waited = self.waited + self.walk.period();
            if self.waited >= self.settings.wait {
                self.returning = true;
                self.trip = Some(self.navigator.start(Goal { place: Point2::origin(), ..Goal::at([0.0; 2]) })?);
            }
        }
        Ok(())
    }
}

/// Its joints and its feet together say how it has moved, as wheels do for another robot.
struct Legs {
    odometry: LegOdometry,
    body: ArticulatedBody,
    walked: Walked,
    scratch: Scratch,
    gyro: (Vector3<f64>, f64), // the sum of what it said since the last step, and how often it did
    /// How far off the gyro is about the upright axis, rad/s. The walls on the map tell.
    bias: f64,
    apart: Option<(Time, f64)>, // when the two headings were last compared, and how far apart they were
    joints: Option<JointState>,
    last: Time,
}

impl Legs {
    fn hear(&mut self, reading: &Stamped<Reading>) -> Result<Option<Stamped<Reading>>> {
        let (time, frame) = (reading.time, reading.frame);
        match &reading.value {
            Reading::Imu(imu) => self.gyro = (self.gyro.0 + imu.angular_velocity, self.gyro.1 + 1.0),
            Reading::Joints(joints) => self.joints = Some(joints.clone()),
            Reading::Feet(feet) if time > self.last => if let Some(joints) = &self.joints {
                let (sum, count) = std::mem::replace(&mut self.gyro, (Vector3::zeros(), 0.0));
                let gyro = (count > 0.0).then(|| sum / count - Vector3::z() * self.bias);
                let moved = self.odometry.step(&self.body, &mut self.walked, joints, feet, gyro, time - self.last, &mut self.scratch)?;
                self.last = time;
                return Ok(Some(Stamped { time, frame, value: moved.into() }));
            }
            _ => {}
        }
        Ok(None)
    }

    /// Learns the gyro's bias from the heading that the walls give, a little every two seconds.
    fn learn(&mut self, heading: f64, now: Time) {
        let apart = angle_between(heading, self.walked.pose.to_planar().angle);
        let Some((then, was)) = self.apart else { return self.apart = Some((now, apart)) };
        let secs = (now - then).as_secs::<f64>();
        if secs < 2.0 { return }
        self.bias += 0.3 * angle_between(was, apart) / secs;
        self.apart = Some((now, apart));
    }
}

impl Demo for Fetching {
    fn step(&mut self) -> Result<bool> {
        let order = self.gait.step(self.walk.senses())?;
        self.walk.step(order)?;
        self.listen()?;
        let now = (self.walk.senses().time - Time::ZERO).as_secs::<f64>();
        self.asked.extend(self.walk.report().asked.iter().filter(|(_, order)| !matches!(order, thunderjaw::Action::Velocity(_))).map(|(_, order)| order.clone()));
        if self.home.is_none() && !self.survey.graph().poses.is_empty() { self.home = self.walk.run().simulation().robot(self.robot).map(|robot| robot.state().pose.to_planar()) }
        self.go(now)?;

        let guess = self.survey.pose();
        let mut wish = VelocityCommand::default();
        if let Some(trip) = &mut self.trip {
            wish = self.navigator.step(trip, &guess.to_spatial(0.0), &Around::new(&self.field).changed(&self.changed), self.walk.period())?;
            self.changed.clear();
        }
        let room = |place| self.field.clearance(&place).unwrap_or(0.0);
        self.settings.handover.pass_on(&mut self.told, &wish, &guess, room, self.walk.period());
        self.walk.walk(self.told.order);

        let truth = self.truth();
        let run = self.walk.run_mut();
        if let Some(truth) = truth {
            run.note("metres off", (guess.translation - truth.translation).norm())?;
            run.note("degrees off", angle_between(truth.angle, guess.angle).abs().to_degrees())?;
        }
        let over = self.returning && self.trip.as_ref().is_some_and(|trip| trip.state().is_over());
        if over && self.trip.as_ref().is_some_and(|trip| trip.state() == State::Arrived) { run.note("back", now)? }
        let failed = self.trip.as_ref().is_some_and(|trip| matches!(trip.state(), State::Failed(_)));
        Ok(!over && !failed && self.walk.gait().fall.is_none())
    }
    fn run(&self) -> &Run { self.walk.run() }
    fn run_mut(&mut self) -> &mut Run { self.walk.run_mut() }
}

impl Handover {
    /// What the gait is told next, of what the navigator wishes and where the robot is.
    fn pass_on(&self, told: &mut Told, wish: &VelocityCommand, here: &Transform2, room: impl Fn(Point2<f64>) -> f64, dt: Duration) {
        // As much as it takes to get so much, but no less than it lifts a foot for.
        let ask = |wish: f64, [least, most]: [f64; 2]| if wish == 0.0 { 0.0 } else { (wish.abs() / self.delivers).clamp(least, most).copysign(wish) };
        let turns = wish.turn.abs() > 0.1 && wish.forward.abs() < 0.05;
        let mut next = VelocityCommand {
            forward: if turns { 0.0 } else { ask(wish.forward, self.speed) },
            sideways: ask(wish.sideways, self.speed),
            turn: ask(wish.turn, [if turns { self.turn[0] } else { 0.0 }, self.turn[1]]),
            ..VelocityCommand::default()
        };

        let moved = (here.translation - told.stood.translation).norm() > 0.05 || angle_between(here.angle, told.stood.angle).abs() > 0.1;
        if moved || *wish == VelocityCommand::default() { (told.stood, told.still, told.tries) = (*here, Duration::ZERO, 0) }
        told.still = told.still + dt;
        if told.still >= self.stuck {
            let mut steps = [[-1.0, 0.0], [0.0, 1.0], [0.0, -1.0], [1.0, 0.0]].map(Vector2::from);
            let beside = |step: &Vector2<f64>| room(here.to_parent(Point2::from(step * 0.3)));
            steps.sort_by(|a, b| beside(b).total_cmp(&beside(a)));
            told.step = Some((steps[told.tries % 3] * self.step.0, self.step.1));
            (told.still, told.tries) = (Duration::ZERO - self.step.1, told.tries + 1);
        }
        if let Some((step, left)) = told.step {
            next = VelocityCommand { forward: step.x, sideways: step.y, ..VelocityCommand::default() };
            told.step = (left > dt).then(|| (step, left - dt));
        }

        let dt = dt.as_secs::<f64>();
        let toward = |last: f64, next: f64, change: f64| last + (next - last).clamp(-change * dt, change * dt);
        told.order = VelocityCommand {
            forward: toward(told.order.forward, next.forward, self.speed_up),
            sideways: toward(told.order.sideways, next.sideways, self.speed_up),
            turn: toward(told.order.turn, next.turn, self.turn_up),
            ..VelocityCommand::default()
        };
    }
}

/// What the gait is told, and whether it does it.
#[derive(Clone, Copy, Debug)]
pub struct Told {
    pub order: VelocityCommand,
    stood: Transform2, // where it last moved to
    still: Duration,   // since then
    step: Option<(Vector2<f64>, Duration)>, // to get free, and for how much longer
    tries: usize,
}
