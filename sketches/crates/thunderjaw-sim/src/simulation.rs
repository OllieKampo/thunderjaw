use serde::{Deserialize, Serialize};
use crate::record::{Entry, Keep, Recorder, Truth};
use crate::sensor::{Mounted, Post, Running, arrived};
use crate::{
    Clock, Error, Faults, Figure, Mover, Result, Robot, Route, Scenario, Scene, Sensor, SensorFrame, Shove,
    Solid, SolidId, Target, TargetMotion, Touch, World,
};
use std::any::TypeId;
use std::io::Write;
use std::marker::PhantomData;
use std::mem;
use thunderjaw_core::{
    Action, Command, Duration, Float, FrameId, FrameTree, Measurement, Point3, Reading, Rng, RobotId,
    SensorInfo, Stamped, Time, Transform3, Vector3,
};

/// The world, everything in it, and the clock. One call to `step` moves it all by one step.
pub struct Simulation<T: Float = f64> {
    world: World,
    clock: Clock,
    robots: Vec<Box<dyn Robot<T>>>, // visited in the order they were added
    bumped: Vec<Option<(SolidId, Point3<T>)>>, // what stopped each robot, and where
    movers: Vec<Mover<T>>,
    targets: Vec<Target<T>>,
    waiting: Vec<(RobotId, Action<T>)>,
    asked: Vec<(RobotId, Action<T>)>,
    shoves: Vec<(RobotId, Shove<T>)>,
    falling: Vec<Solid<T>>, // into the world at the next step
    names: Vec<(String, FrameId)>,
    landmarks: Vec<Point3<T>>,
    sensors: Vec<Mounted<T>>, // read in the order they were mounted
    post: Post<T>,            // readings that have not arrived yet
    faults_on: bool,
    frames: FrameTree<T>,
    seed: Rng, // never drawn from: every part takes a child of it
    report: Report<T>,
    recorder: Option<Recorder<T>>,
}

/// What happened in one step, or in all the steps of one `run`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(bound = "")]
pub struct Report<T: Float = f64> {
    pub time: Time, // at the end
    /// What the robots were told, as they began the step.
    pub orders: Vec<(RobotId, Action<T>)>,
    /// What began to push them from outside. A log needs these too.
    pub shoves: Vec<(RobotId, Shove<T>)>,
    /// What was put into the world as the step began, such as a wall in a robot's way. The log keeps
    /// it in a record of its own, because hardly any step has one.
    #[serde(skip)]
    pub put: Vec<Solid<T>>,
    /// Orders that this robot cannot carry out alone: goals for a `Navigator`, and speeds for the
    /// control loop of a robot on legs.
    pub asked: Vec<(RobotId, Action<T>)>,
    pub faults_on: bool,
    pub collisions: Vec<Collision<T>>,
    pub readings: Vec<(u16, Stamped<Reading<T>>)>, // that arrived meanwhile
}

impl<T: Float> Report<T> {
    /// Moves what a later step holds to the end of this one.
    fn append(&mut self, later: &mut Self) {
        (self.time, self.faults_on) = (later.time, later.faults_on);
        self.orders.append(&mut later.orders);
        self.shoves.append(&mut later.shoves);
        self.put.append(&mut later.put);
        self.asked.append(&mut later.asked);
        self.collisions.append(&mut later.collisions);
        self.readings.append(&mut later.readings);
    }

    /// What one sensor said, as the type it gives. Usually none or one, and more when late
    /// readings arrive together.
    pub fn readings_of<O: Measurement<T>>(
        &self,
        sensor: SensorId<O>,
    ) -> impl Iterator<Item = Stamped<&O>> {
        self.readings.iter().filter(move |(from, _)| *from == sensor.index).filter_map(|(_, r)| {
            Some(Stamped { time: r.time, frame: r.frame, value: O::from_reading(&r.value)? })
        })
    }
}

/// One mounted sensor, and the type of what it gives.
#[derive(Debug)]
pub struct SensorId<O> {
    pub index: u16,
    gives: PhantomData<fn() -> O>,
}

impl<O> Clone for SensorId<O> {
    fn clone(&self) -> Self { *self }
}
impl<O> Copy for SensorId<O> {}

/// Reported once, on the step it begins. It counts as new again when the robot has been 1 cm
/// away, because a robot that keeps pushing creeps forward and touches many times.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "")]
pub struct Collision<T: Float = f64> {
    pub time: Time,
    pub robot: RobotId,
    pub touch: Touch<T>,
    pub speed: T, // m/s, just before
}

/// Where each kind of part takes its random numbers from.
const TARGETS: u64 = 1;
const SENSORS: u64 = 2;

impl<T: Float> Simulation<T> {
    pub fn new(world: World, step: Duration, seed: u64) -> Self {
        Self {
            world,
            clock: Clock::new(step),
            robots: Vec::new(),
            bumped: Vec::new(),
            movers: Vec::new(),
            targets: Vec::new(),
            waiting: Vec::new(),
            asked: Vec::new(),
            shoves: Vec::new(),
            falling: Vec::new(),
            names: Vec::new(),
            landmarks: Vec::new(),
            sensors: Vec::new(),
            post: Post::new(),
            faults_on: true,
            frames: FrameTree::new(),
            seed: Rng::new(seed),
            report: Report::default(),
            recorder: None,
        }
    }

    pub fn add_robot(&mut self, name: &str, mut robot: impl Robot<T> + 'static) -> Result<RobotId> {
        self.may_change()?;
        let frame = self.frames.add(FrameId::WORLD, name, robot.state().pose)?;
        self.names.push((name.to_owned(), frame));
        self.world.show(self.robots.len(), |tell| robot.solids(tell));
        self.robots.push(Box::new(robot));
        self.bumped.push(None);
        Ok(RobotId(self.robots.len() as u16 - 1))
    }

    pub fn add_target(&mut self, position: Point3<T>, velocity: Vector3<T>, motion: TargetMotion<T>) {
        let rng = self.seed.child(TARGETS).child(self.targets.len() as u64);
        self.targets.push(Target::new(position, velocity, motion, rng));
    }

    pub fn add_mover(&mut self, figure: Figure<T>, route: Route<T>, reactivity: T) {
        let mut mover = Mover::new(figure, route, &mut self.world);
        mover.reactivity = reactivity;
        self.movers.push(mover);
    }

    /// Puts a sensor on a robot, `at` a place on its body, to read `hz` times a second. Its frame
    /// is named after both, as in `rover/lidar`.
    pub fn mount<S: Sensor<T> + 'static>(
        &mut self,
        robot: RobotId,
        name: &str,
        at: Transform3<T>,
        hz: f64,
        sensor: S,
    ) -> Result<SensorId<S::Output>> {
        self.may_change()?;
        let on = usize::from(robot.0);
        let (robot_name, body) = self.names.get(on).ok_or(Error::NoSuchRobot(robot))?;
        let name = format!("{robot_name}/{name}");
        // The noise belongs to the name, so adding a sensor never changes what another one says.
        let draws = self.seed.child(SENSORS).child(FrameId::named(&name).as_u32().into());
        let (mut noise, fault_draws) = (draws.child(0), draws.child(1));

        let steps_between = self.clock.steps_between(hz)?;
        self.world.turn(Some(on));
        let state = sensor.start(&Scene {
            world: &self.world,
            robot: &*self.robots[on],
            targets: &self.targets,
            movers: &self.movers,
            landmarks: &self.landmarks,
            body_to_sensor: at,
            time: self.clock.now(),
            interval: Duration::ZERO,
        }, &mut noise);
        self.world.turn(None);
        let state = state?;
        let start = self.robots[on].state().pose;
        let frame = match sensor.frame() {
            SensorFrame::Mount => self.frames.add(*body, &name, at)?,
            SensorFrame::Start => self.frames.add(FrameId::WORLD, &name, start)?,
            SensorFrame::World => self.frames.add(*body, &name, at).map(|_| FrameId::WORLD)?,
        };
        self.sensors.push(Mounted {
            name,
            gives: TypeId::of::<S::Output>(),
            sensor: Box::new(Running(sensor, state)),
            robot,
            body_to_sensor: at,
            frame,
            steps_between,
            since: self.clock.steps(),
            faults: Faults::default(),
            noise,
            fault_draws,
            taken: 0,
            last_arrival: Time::ZERO,
        });
        Ok(SensorId { index: self.sensors.len() as u16 - 1, gives: PhantomData })
    }

    pub fn set_faults<O>(&mut self, sensor: SensorId<O>, faults: Faults<T>) {
        self.sensors[usize::from(sensor.index)].faults = faults;
    }

    /// One switch for every fault that has been set, so that a demo can be run both ways.
    pub fn switch_faults(&mut self, on: bool) { self.faults_on = on; }

    /// A place that beacon receivers can hear. The number it gets is the one they report.
    pub fn add_landmark(&mut self, at: Point3<T>) -> u32 {
        self.landmarks.push(at);
        self.landmarks.len() as u32 - 1
    }

    /// Queues an order for the start of the next step. Clock commands go to a `Pacer` instead,
    /// because a simulation does not know how fast it is being run.
    pub fn send(&mut self, robot: RobotId, action: Action<T>) -> Result<()> {
        if usize::from(robot.0) >= self.robots.len() {
            return Err(Error::NoSuchRobot(robot));
        }
        if matches!(action, Action::Waypoint(_) | Action::Goal(_) | Action::Explore) {
            return Err(Error::NeedsNavigator);
        }
        if !action.is_finite() { return Err(Error::NotFinite) }
        self.robots[usize::from(robot.0)].check(&action)?;
        self.waiting.push((robot, action));
        Ok(())
    }

    /// Pushes a robot from outside, from the start of the next step. Only a robot that has masses
    /// can be pushed.
    pub fn push(&mut self, robot: RobotId, shove: Shove<T>) -> Result<()> {
        if usize::from(robot.0) >= self.robots.len() { return Err(Error::NoSuchRobot(robot)) }
        self.shoves.push((robot, shove));
        Ok(())
    }

    /// Puts something into the world that was not there before, from the start of the next step. It
    /// stays where it is put, and whatever stands there already is inside it.
    pub fn put(&mut self, solid: Solid<T>) -> Result<()> {
        let sizes = [Vector3::x(), Vector3::y(), Vector3::z()].map(|along| solid.extent(&along));
        let sound = |v: &T| v.is_finite() && *v > T::zero();
        if !sizes.iter().all(sound) || !solid.at.translation.iter().all(|v| v.is_finite()) { return Err(Error::NotFinite) }
        self.falling.push(solid);
        Ok(())
    }

    pub fn step(&mut self) -> Result<&Report<T>> {
        let dt = self.clock.step();
        self.report.collisions.clear();
        self.report.readings.clear();

        self.report.faults_on = self.faults_on;
        // 1. Orders, in the order they came.
        self.report.orders = mem::take(&mut self.waiting);
        self.report.asked = mem::take(&mut self.asked);
        for (robot, action) in &self.report.orders {
            self.robots[usize::from(robot.0)].command(action)?;
        }
        self.report.shoves = mem::take(&mut self.shoves);
        for (robot, shove) in &self.report.shoves {
            self.robots[usize::from(robot.0)].push(shove)?;
        }
        self.report.put = mem::take(&mut self.falling);
        for solid in &self.report.put { self.world.add(*solid); }
        // 2. Movers, which see the robots as the last step left them.
        let stood: Vec<_> = self.robots.iter().map(|r| r.state().pose.translation.into()).collect();
        for mover in &mut self.movers {
            mover.advance(&stood, dt, &mut self.world);
        }
        // 3. Robots, one after the other. Each meets the others where they stand by then.
        let time = self.clock.now() + dt;
        let alone = self.robots.len() == 1;
        for (i, robot) in self.robots.iter_mut().enumerate() {
            let speed = robot.state().twist.linear.norm();
            self.world.turn(Some(i));
            let touch = robot.advance(&self.world, dt);
            self.world.turn(None);
            let touch = touch?;
            if !alone { self.world.show(i, |tell| robot.solids(tell)) }
            let here = Point3::from(robot.state().pose.translation);
            let bumped = &mut self.bumped[i];
            *bumped = bumped.filter(|(_, place)| (here - place).norm() < T::lit(0.01));
            // One that goes on touching, as it slides along, has not been away.
            if let (Some((solid, place)), Some(touch)) = (&mut *bumped, &touch) && *solid == touch.solid { *place = here }
            if let Some(touch) = touch.filter(|t| bumped.is_none_or(|(solid, _)| solid != t.solid)) {
                *bumped = Some((touch.solid, here));
                self.report.collisions.push(Collision { time, robot: RobotId(i as u16), touch, speed });
            }
            self.frames.set(self.names[i].1, robot.state().pose)?;
        }
        // 4. Targets.
        for target in &mut self.targets {
            target.advance(dt);
        }
        // 5. The clock, so that a reading carries the time its robot is really there.
        self.clock.tick();
        self.report.time = time;
        // 6. Every sensor that is due.
        for (i, mounted) in self.sensors.iter_mut().enumerate() {
            if self.clock.is_due(mounted.since, mounted.steps_between) {
                self.world.turn(Some(usize::from(mounted.robot.0)));
                let scene = Scene {
                    world: &self.world,
                    robot: &*self.robots[usize::from(mounted.robot.0)],
                    targets: &self.targets,
                    movers: &self.movers,
                    landmarks: &self.landmarks,
                    body_to_sensor: mounted.body_to_sensor,
                    time,
                    interval: dt * mounted.steps_between,
                };
                let read = mounted.read(i as u16, &scene, self.faults_on, &mut self.post);
                self.world.turn(None);
                read?;
            }
        }
        // 7. Hand over what has arrived. Without faults that is what was just read.
        while let Some(reading) = arrived(&mut self.post, time) {
            self.report.readings.push(reading);
        }
        // 8. The log, which borrows the report for a moment.
        if let Some(mut recorder) = self.recorder.take() {
            let entry = Entry::new(mem::take(&mut self.report), Some(self.truth()));
            self.report = recorder.step(entry)?;
            self.recorder = Some(recorder);
        }
        Ok(&self.report)
    }

    /// Many steps, and one report of everything that happened in them.
    pub fn run(&mut self, time: Duration) -> Result<Report<T>> {
        let mut all = Report { time: self.clock.now(), ..Default::default() };
        for _ in 0..time.div_steps(self.clock.step()) {
            self.step()?;
            all.append(&mut self.report);
        }
        Ok(all)
    }

    /// Everything that moves, as it truly is.
    pub fn truth(&self) -> Truth<T> {
        let place = |&id: &SolidId| (id, self.world.solid(id).at.cast());
        Truth {
            robots: self.robots.iter().map(|robot| *robot.state()).collect(),
            movers: self.movers.iter().flat_map(|mover| mover.parts()).map(place).collect(),
            targets: self.targets.iter().map(|target| (target.position, target.velocity)).collect(),
            joints: self.robots.iter().zip(0..).filter_map(|(robot, id)| Some((RobotId(id), robot.joints()?.clone()))).collect(),
        }
    }

    /// One number for the whole state. Two machines agree on it, or the run has diverged.
    pub fn fingerprint(&self) -> u64 { crate::record::digest(&self.truth()) }

    /// Keeps a log of every step from now on. The robots and the sensors are fixed from here.
    pub fn record(&mut self, to: impl Write + Send + 'static, keep: Keep) -> Result<()> {
        self.record_as(to, keep, None)
    }

    pub(crate) fn record_as(
        &mut self,
        to: impl Write + Send + 'static,
        keep: Keep,
        scenario: Option<Scenario<T>>,
    ) -> Result<()> {
        self.recorder = Some(Recorder::new(Box::new(to), keep, self, scenario)?);
        Ok(())
    }

    /// Ends the log. One that is never ended can still be read, up to its last whole block.
    pub fn stop_recording(&mut self) -> Result<()> {
        self.recorder.take().map_or(Ok(()), Recorder::finish)
    }

    /// Puts a number of your own in the log, such as how far off an estimate is.
    pub fn note(&mut self, name: &str, value: T) -> Result<()> {
        self.recorder.as_mut().map_or(Ok(()), |recorder| recorder.note(name, value))
    }

    fn may_change(&self) -> Result<()> {
        if self.recorder.is_some() { Err(Error::Recording) } else { Ok(()) }
    }

    pub(crate) fn ask(&mut self, robot: RobotId, action: Action<T>) { self.asked.push((robot, action)); }

    pub fn find_robot(&self, name: &str) -> Result<RobotId> {
        let place = self.names.iter().position(|(known, _)| known == name);
        place.map(|i| RobotId(i as u16)).ok_or_else(|| Error::NoSuchName(name.to_owned()))
    }

    /// A sensor by its full name, as in `rover/lidar`. The type is what it gives, and is checked.
    pub fn find_sensor<O: Measurement<T>>(&self, name: &str) -> Result<SensorId<O>> {
        let place = self.sensors.iter().position(|s| s.name == name);
        let index = place.ok_or_else(|| Error::NoSuchName(name.to_owned()))?;
        if self.sensors[index].gives != TypeId::of::<O>() {
            return Err(Error::GivesSomethingElse(name.to_owned()));
        }
        Ok(SensorId { index: index as u16, gives: PhantomData })
    }

    /// The first sensor on a robot that gives this.
    pub fn sensor_on<O: Measurement<T>>(&self, robot: RobotId) -> Option<SensorId<O>> {
        let index = self.sensors.iter().position(|s| s.robot == robot && s.gives == TypeId::of::<O>())?;
        Some(SensorId { index: index as u16, gives: PhantomData })
    }

    /// How often a sensor reads.
    pub fn interval<O>(&self, sensor: SensorId<O>) -> Duration { self.clock.step() * self.sensors[usize::from(sensor.index)].steps_between }

    /// Every sensor and where it sits, in the order of the numbers that readings carry.
    pub fn sensors(&self) -> impl Iterator<Item = SensorInfo<T>> {
        self.sensors.iter().map(|s| SensorInfo { name: s.name.clone(), robot: s.robot, body_to_sensor: s.body_to_sensor, every: self.clock.step() * s.steps_between })
    }

    pub fn robot_names(&self) -> impl Iterator<Item = &str> { self.names.iter().map(|(name, _)| &**name) }
    pub fn sensor_names(&self) -> impl Iterator<Item = &str> { self.sensors.iter().map(|s| &*s.name) }
    pub fn report(&self) -> &Report<T> { &self.report }
    pub(crate) fn hand_over(&mut self, to: &mut Report<T>) { to.append(&mut self.report); }

    pub fn world(&self) -> &World { &self.world }
    pub fn clock(&self) -> &Clock { &self.clock }
    pub fn frames(&self) -> &FrameTree<T> { &self.frames }
    pub fn robot(&self, id: RobotId) -> Option<&dyn Robot<T>> {
        self.robots.get(usize::from(id.0)).map(|r| &**r)
    }
    pub fn movers(&self) -> &[Mover<T>] { &self.movers }
    pub fn targets(&self) -> &[Target<T>] { &self.targets }
    /// For a caller that already has a whole `Command`, such as a script or `link`.
    pub fn send_command(&mut self, command: Command<T>, pacer: &mut crate::Pacer) -> Result<()> {
        match command {
            Command::Robot { robot, action } => self.send(robot, action),
            Command::Clock(command) => { pacer.command(command); Ok(()) }
            _ => Err(Error::NeedsNavigator),
        }
    }
}
