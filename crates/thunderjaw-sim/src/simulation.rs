//! The world, the robots in it, their sensors and the clock, and the step that
//! moves them.

use crate::fingerprint::Fingerprint;
use crate::sensor::{Delivery, Mounted, Running, Scene, SensorFrame};
use crate::{
    BodyState, Clock, Error, Faults, Result, Robot, Sensor, SensorId, SolidId, Touch, World,
};
use serde::{Deserialize, Serialize};
use std::any::TypeId;
use thunderjaw_core::checks::finite;
use thunderjaw_core::{
    Action, Duration, Float, FrameId, FrameTree, Measurement, Reading, Rng, RobotId, Stamped, Time,
    Transform3,
};

/// How far a robot has to be from a solid before it can run into it anew, in
/// metres.
const AWAY: f64 = 0.01;

/// A world, the robots that drive in it, their sensors, and the clock.
///
/// Each step does the same things in the same order: the robots take the
/// orders that came since the last one, in the order they came. Then the
/// robots move, in the order they were added, and then the clock does. Last,
/// the sensors look, in the order they were mounted. So the same seed and the
/// same orders at the same steps give the same run, to the last bit, on every
/// platform.
///
/// ```
/// use thunderjaw_core::{Action, Duration, Solid, Transform2, VelocityCommand};
/// use thunderjaw_sim::{DiffDrive, Kinematic, Simulation, World};
///
/// // A wall across x at 2 m.
/// let mut world = World::new();
/// let wall = world.add(Solid::block([0.2, 4.0, 1.0], 2.0, 0.0, 0.0))?;
/// let mut simulation = Simulation::new(world, Duration::from_millis(2), 42)?;
///
/// let body = Solid::block([0.4, 0.3, 0.2], 0.0, 0.0, 0.0);
/// let rover = Kinematic::new(DiffDrive::default(), body, Transform2::identity())?;
/// let rover = simulation.add_robot("rover", rover)?;
///
/// // It drives at the wall for 5 s, and runs into it once.
/// let ahead = VelocityCommand { forward: 1.0, ..Default::default() };
/// simulation.send(rover, Action::Velocity(ahead))?;
/// let mut collisions = Vec::new();
/// for _ in 0..2500 {
///     collisions.extend_from_slice(&simulation.step()?.collisions);
/// }
/// assert_eq!(collisions.len(), 1);
/// assert_eq!(collisions[0].touch.solid, wall);
/// assert!((collisions[0].touch.speed - 1.0_f64).abs() < 1e-9);
/// assert_eq!(simulation.clock().now().as_nanos(), 5_000_000_000);
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
///
/// Robots do not see each other yet, and drive through one another.
pub struct Simulation<T: Float = f64> {
    world: World,
    clock: Clock,
    robots: Vec<Member<T>>,
    sensors: Vec<Mounted<T>>,
    /// The one switch for the faults of all the sensors.
    are_faults_on: bool,
    frames: FrameTree<T>,
    /// What the run's seed stands for. Nothing is drawn from it, for every
    /// sensor has a child of its own.
    seed: Rng,
    /// The orders for the next step.
    waiting: Vec<(RobotId, Action<T>)>,
    report: Report<T>,
    /// What a robot runs into, kept here so that a step allocates nothing.
    touches: Vec<Touch<T>>,
    /// A step has begun and not ended, which is only seen after an error.
    is_halfway: bool,
}

/// A robot that takes part.
struct Member<T: Float> {
    robot: Box<dyn Robot<T>>,
    name: String,
    frame: FrameId,
    /// The solids it ran into, and has not been away from since.
    near: Vec<SolidId>,
}

/// What happened in one step.
#[derive(Clone, Debug, Default, PartialEq)]
#[non_exhaustive]
pub struct Report<T: Float = f64> {
    /// The time at the end of the step.
    pub time: Time,
    /// What the robots were told as the step began, in the order it came.
    pub orders: Vec<(RobotId, Action<T>)>,
    /// Whether the faults of the sensors were [on](Simulation::switch_faults).
    pub faults_on: bool,
    /// What they ran into, in the order of the robots and then of the solids.
    pub collisions: Vec<Collision<T>>,
    /// What arrived from the sensors in the step, each with its sensor's
    /// [`SensorId::index`]. Without [`Faults`] that is what they read at the
    /// end of it. They are in the order in which the sensors were mounted,
    /// and those of one sensor from old to new. If you have the sensor's id,
    /// [`readings_of`](Self::readings_of) is simpler.
    pub readings: Vec<(u16, Stamped<Reading<T>>)>,
}

impl<T: Float> Report<T> {
    /// What one sensor read, as the type that it gives. Most often that is
    /// nothing, or one reading.
    pub fn readings_of<M: Measurement<T>>(
        &self,
        sensor: SensorId<M>,
    ) -> impl Iterator<Item = Stamped<&M>> {
        let readings = self.readings.iter();
        let readings = readings.filter(move |(index, _)| *index == sensor.index());
        readings.filter_map(|(_, reading)| {
            Some(Stamped {
                time: reading.time,
                frame: reading.frame,
                value: M::from_reading(&reading.value)?,
            })
        })
    }
}

/// A robot ran into something.
///
/// It is reported once, for the step in which it begins. A robot that goes on
/// pushing, or that turns beside what it touches, is still in the same
/// collision. It can have a new one with the same solid after it was 1 cm
/// away from it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct Collision<T: Float = f64> {
    /// The time at the end of the step in which it ran into it.
    pub time: Time,
    /// Which robot.
    pub robot: RobotId,
    /// What it ran into, where and how fast.
    pub touch: Touch<T>,
}

impl<T: Float> Simulation<T> {
    /// A simulation of this world, without robots, whose clock stands at
    /// zero. A step that does not go forward is refused.
    ///
    /// All that is random comes from the seed. With another one, the same
    /// orders move the robots in the same way, and their sensors err in
    /// another.
    pub fn new(world: World, step: Duration, seed: u64) -> Result<Self> {
        Ok(Self {
            world,
            clock: Clock::new(step)?,
            robots: Vec::new(),
            sensors: Vec::new(),
            are_faults_on: true,
            frames: FrameTree::new(),
            seed: Rng::new(seed),
            waiting: Vec::new(),
            report: Report::default(),
            touches: Vec::new(),
            is_halfway: false,
        })
    }

    /// Adds a robot, whose frame gets this name. It takes part from the next
    /// step on.
    ///
    /// Refused are a name that another one has, and a robot that starts in a
    /// solid or below the floor.
    pub fn add_robot(&mut self, name: &str, robot: impl Robot<T> + 'static) -> Result<RobotId> {
        let Ok(id) = u16::try_from(self.robots.len()) else {
            return Err(Error::TooManyRobots);
        };
        let pose = robot.state().pose;
        for body in robot.body() {
            if let Some(solid) = self.world.overlap(body, &pose)? {
                return Err(Error::StartsInside { solid });
            }
        }
        let frame = add_frame(&mut self.frames, FrameId::WORLD, name, pose)?;
        self.robots.push(Member {
            robot: Box::new(robot),
            name: name.to_owned(),
            frame,
            near: Vec::new(),
        });
        Ok(RobotId(id))
    }

    /// Puts a sensor on a robot, at this pose in the robot's frame, to read so
    /// many times a second.
    ///
    /// The robot's name and the sensor's make one, such as `rover/lidar`. It is
    /// the name of the sensor's frame, and the noise goes by it: one more
    /// sensor, or one less, changes the readings of no other.
    ///
    /// A reading comes every so many whole steps, and the first one that long
    /// from now. So the rate moves to the nearest that fits, as
    /// [`Clock::steps_between`] says, and [`interval`](Self::interval) tells
    /// what it is.
    ///
    /// Refused are a robot that is not there, a name that is taken, a rate
    /// that would move by more than 5%, a pose that is not finite, settings
    /// that make no sense, and a place on the robot for a sensor that has
    /// none.
    pub fn mount<S: Sensor<T> + 'static>(
        &mut self,
        robot: RobotId,
        name: &str,
        robot_to_sensor: Transform3<T>,
        hz: f64,
        sensor: S,
    ) -> Result<SensorId<S::Output>> {
        let Some(member) = self.robots.get(usize::from(robot.0)) else {
            return Err(self.no_such(robot));
        };
        let Ok(index) = u16::try_from(self.sensors.len()) else {
            return Err(Error::TooManySensors);
        };
        let every = self.clock.steps_between(hz)?;
        finite("robot_to_sensor", robot_to_sensor.translation.as_slice())?;
        finite(
            "robot_to_sensor",
            robot_to_sensor.rotation.coords.as_slice(),
        )?;
        sensor.validate()?;
        let has_no_place = sensor.frame() == SensorFrame::Start;
        if has_no_place && robot_to_sensor != Transform3::identity() {
            return Err(Error::HasNoPlace);
        }

        let name = format!("{}/{name}", member.name);
        let mut noise = self.seed.named(&name);
        let delivery = Delivery::new(noise.named("faults"));
        let scene = Scene {
            world: &self.world,
            robot: &*member.robot,
            robot_to_sensor,
            time: self.clock.now(),
            step: self.clock.step(),
            interval: self.clock.step() * every,
        };
        let state = sensor.start(&scene, &mut noise)?;
        // Last, for it is the first thing that changes anything.
        let frames = &mut self.frames;
        let frame = match sensor.frame() {
            SensorFrame::Own => add_frame(frames, member.frame, &name, robot_to_sensor)?,
            SensorFrame::Start => add_frame(frames, FrameId::WORLD, &name, scene.body().pose)?,
            SensorFrame::World => {
                add_frame(frames, member.frame, &name, robot_to_sensor)?;
                FrameId::WORLD
            }
        };
        self.sensors.push(Mounted {
            name,
            robot,
            robot_to_sensor,
            frame,
            every,
            since: self.clock.steps(),
            noise,
            delivery,
            gives: (
                TypeId::of::<S::Output>(),
                std::any::type_name::<S::Output>(),
            ),
            sensor: Box::new(Running { sensor, state }),
        });
        Ok(SensorId::new(index))
    }

    fn no_such(&self, robot: RobotId) -> Error {
        let count = self.robots.len();
        Error::NoSuchRobot { robot, count }
    }

    /// Makes the readings of a sensor come late or not at all, from the next
    /// one on. What is on its way already arrives as it would have, and the
    /// next ones wait for it.
    ///
    /// The draws for it come from a stream of their own. So faults change
    /// when a reading comes and whether it does, and never what it says, and
    /// those of one sensor change nothing of another.
    ///
    /// Refused are a sensor that is not there, a delay or a jitter below
    /// zero, and a loss that is not from 0 to 1.
    pub fn set_faults<M>(&mut self, sensor: SensorId<M>, faults: Faults<T>) -> Result<()> {
        let (sensor, count) = (sensor.index(), self.sensors.len());
        let Some(mounted) = self.sensors.get_mut(usize::from(sensor)) else {
            return Err(Error::NoSuchSensor { sensor, count });
        };
        faults.validate()?;
        mounted.delivery.faults = faults;
        Ok(())
    }

    /// Switches the faults of all the sensors off, or on again. They are on
    /// from the start, and no sensor has any until they are set.
    ///
    /// Switched off before the first step, a run is the same as one without
    /// faults, to the last bit. Switched during one, it counts from the next
    /// readings on, as with [`set_faults`](Self::set_faults).
    pub fn switch_faults(&mut self, on: bool) {
        self.are_faults_on = on;
    }

    /// Gives a robot an order, which it takes as the next step begins and
    /// keeps until it gets another. Of two for the same step, the later one
    /// counts.
    ///
    /// An order for a robot that is not there is refused, and so is one that
    /// the robot has no way to carry out.
    pub fn send(&mut self, robot: RobotId, action: Action<T>) -> Result<()> {
        let Some(member) = self.robots.get(usize::from(robot.0)) else {
            return Err(self.no_such(robot));
        };
        member.robot.check(&action)?;
        self.waiting.push((robot, action));
        Ok(())
    }

    /// Moves everything by one step, and says what happened in it.
    ///
    /// It fails if a robot is to go further in this one step than
    /// [`World::travel`] looks, which is 2,500 times the width of its body. It
    /// also fails if a robot or a sensor of your own gives an
    /// [error](Error::outside), if the robot moves to where no number is, or
    /// if the reading is not valid. Some robots have then moved and others
    /// not, so every later step fails as well.
    pub fn step(&mut self) -> Result<&Report<T>> {
        if self.is_halfway {
            return Err(Error::StoppedHalfway);
        }
        self.is_halfway = true;

        // 1. The orders.
        self.report.orders.clear();
        self.report.orders.append(&mut self.waiting);
        for (robot, action) in &self.report.orders {
            self.robots[usize::from(robot.0)].robot.command(action)?;
        }

        // 2. The robots.
        self.report.collisions.clear();
        let step = self.clock.step();
        let time = self.clock.now() + step;
        for (id, member) in (0..).map(RobotId).zip(&mut self.robots) {
            self.touches.clear();
            let robot = &mut member.robot;
            robot.advance(&self.world, step, &mut self.touches)?;
            let pose = robot.state().pose;
            self.frames.set(member.frame, pose)?;

            (member.near).retain(|solid| is_near(&self.world, *solid, &**robot, &pose));
            for touch in &self.touches {
                if !member.near.contains(&touch.solid) {
                    member.near.push(touch.solid);
                    self.report.collisions.push(Collision {
                        time,
                        robot: id,
                        touch: *touch,
                    });
                }
            }
        }

        // 3. The clock.
        self.clock.tick();
        self.report.time = self.clock.now();

        // 4. The sensors.
        self.report.faults_on = self.are_faults_on;
        self.report.readings.clear();
        for (index, mounted) in (0..).zip(&mut self.sensors) {
            let robot = &*self.robots[usize::from(mounted.robot.0)].robot;
            let reading = mounted.after_step(&self.world, robot, &self.clock)?;
            let readings = &mut self.report.readings;
            (mounted.delivery).pass_on(reading, self.report.time, self.are_faults_on, |reading| {
                readings.push((index, reading));
            });
        }
        self.is_halfway = false;
        Ok(&self.report)
    }

    /// What happened in the last step.
    pub fn report(&self) -> &Report<T> {
        &self.report
    }

    /// The world that the robots drive in.
    pub fn world(&self) -> &World {
        &self.world
    }

    /// The time in the simulation.
    pub fn clock(&self) -> &Clock {
        &self.clock
    }

    /// Where the frame of each robot and of each sensor is now, by its name.
    pub fn frames(&self) -> &FrameTree<T> {
        &self.frames
    }

    /// A robot. None if there is no such one.
    pub fn robot(&self, id: RobotId) -> Option<&dyn Robot<T>> {
        let member = self.robots.get(usize::from(id.0))?;
        Some(&*member.robot)
    }

    /// The name of every robot, in the order in which they were added.
    pub fn robots(&self) -> impl ExactSizeIterator<Item = (RobotId, &str)> {
        let names = self.robots.iter().enumerate();
        names.map(|(i, member)| (RobotId(i as u16), &*member.name))
    }

    /// The robot with this name.
    pub fn find_robot(&self, name: &str) -> Result<RobotId> {
        let found = self.robots().find(|(_, one)| *one == name);
        found.map(|(id, _)| id).ok_or_else(|| Error::NoSuchName {
            kind: "robot",
            name: name.to_owned(),
            known: self.robots().map(|(_, one)| one.to_owned()).collect(),
        })
    }

    /// The name of every sensor with that of its robot, such as `rover/lidar`,
    /// in the order in which they were mounted.
    pub fn sensors(&self) -> impl ExactSizeIterator<Item = (u16, &str)> {
        let names = self.sensors.iter().enumerate();
        names.map(|(i, mounted)| (i as u16, &*mounted.name))
    }

    /// The sensor with this name, such as `rover/lidar`. One that gives
    /// something else than what is asked for is refused.
    ///
    /// ```
    /// use thunderjaw_core::LaserScan;
    /// use thunderjaw_sim::Scenario;
    ///
    /// let mut simulation = Scenario::<f64>::from_toml(
    ///     r#"
    ///     format = 1
    ///     robots = [{ name = "rover", model = { diff_drive = {} }, sensors = [
    ///         { name = "lidar", hz = 10.0, sensor = { lidar2 = {} } },
    ///     ] }]
    ///     "#,
    /// )?
    /// .build()?;
    /// let lidar = simulation.find_sensor::<LaserScan>("rover/lidar")?;
    /// for _ in 0..49 {
    ///     simulation.step()?;
    /// }
    /// assert_eq!(simulation.step()?.readings_of(lidar).count(), 1);
    /// # Ok::<(), thunderjaw_sim::Error>(())
    /// ```
    pub fn find_sensor<M: Measurement<T> + 'static>(&self, name: &str) -> Result<SensorId<M>> {
        let Some(index) = self.sensors.iter().position(|one| one.name == name) else {
            return Err(Error::NoSuchName {
                kind: "sensor",
                name: name.to_owned(),
                known: self.sensors().map(|(_, one)| one.to_owned()).collect(),
            });
        };
        let (gives, type_name) = self.sensors[index].gives;
        if gives != TypeId::of::<M>() {
            return Err(Error::GivesSomethingElse {
                sensor: name.to_owned(),
                gives: type_name,
                asked: std::any::type_name::<M>(),
            });
        }
        Ok(SensorId::new(index as u16))
    }

    /// How long it is from one reading of a sensor to the next. None if there
    /// is no such sensor.
    pub fn interval<M>(&self, sensor: SensorId<M>) -> Option<Duration> {
        let mounted = self.sensors.get(usize::from(sensor.index()))?;
        Some(self.clock.step() * mounted.every)
    }

    /// One number for the time and for every robot: where it is, how it moves
    /// and what it remembers.
    ///
    /// Two runs are compared by it after every step. The first step where the
    /// two differ is the first in which a robot did something else. One that
    /// is the same once says only that the robots are in the same state then.
    /// Left out are the orders and the readings, which the [`Report`] has, and
    /// which collisions go on.
    ///
    /// It is the hash FNV-1a with 64 bits, over the time in nanoseconds, and
    /// for each robot over the 16 numbers of its [`BodyState`], in the order
    /// of their fields, and those of [`Robot::remembered`]. Each is taken as
    /// an `f64`, the lowest byte first.
    pub fn fingerprint(&self) -> u64 {
        let mut fingerprint = Fingerprint::new();
        fingerprint.time(self.clock.now());
        for member in &self.robots {
            let state: &BodyState<T> = member.robot.state();
            fingerprint.state(state);
            fingerprint.numbers(member.robot.remembered());
        }
        fingerprint.number()
    }
}

/// Names a robot or a sensor, unless something else has that name.
fn add_frame<T: Float>(
    frames: &mut FrameTree<T>,
    parent: FrameId,
    name: &str,
    pose: Transform3<T>,
) -> Result<FrameId> {
    frames.add(parent, name, pose).map_err(|error| match error {
        thunderjaw_core::Error::FrameAlreadyPlaced { .. } => Error::NameIsTaken {
            name: name.to_owned(),
        },
        other => other.into(),
    })
}

fn is_near<T: Float>(
    world: &World,
    solid: SolidId,
    robot: &dyn Robot<T>,
    pose: &Transform3<T>,
) -> bool {
    let mut bodies = robot.body().iter();
    bodies.any(|body| world.is_near(solid, body, pose, AWAY))
}
