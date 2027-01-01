//! The world, the robots in it and the clock, and the step that moves them.

use crate::fingerprint::Fingerprint;
use crate::{BodyState, Clock, Error, Result, Robot, SolidId, Touch, World};
use thunderjaw_core::{Action, Duration, Float, FrameId, FrameTree, RobotId, Time, Transform3};

/// How far a robot has to be from a solid before it can run into it anew, in
/// metres.
const AWAY: f64 = 0.01;

/// A world, the robots that drive in it, and the clock.
///
/// Each step does the same things in the same order: the robots take the
/// orders that came since the last one, in the order they came. Then the
/// robots move, in the order they were added, and then the clock does. So the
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
/// let mut simulation = Simulation::new(world, Duration::from_millis(2))?;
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
    frames: FrameTree<T>,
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
    /// What they ran into, in the order of the robots and then of the solids.
    pub collisions: Vec<Collision<T>>,
}

/// A robot ran into something.
///
/// It is reported once, for the step in which it begins. A robot that goes on
/// pushing, or that turns beside what it touches, is still in the same
/// collision. It can have a new one with the same solid after it was 1 cm
/// away from it.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", deny_unknown_fields)
)]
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
    pub fn new(world: World, step: Duration) -> Result<Self> {
        Ok(Self {
            world,
            clock: Clock::new(step)?,
            robots: Vec::new(),
            frames: FrameTree::new(),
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
        let frame = self.frames.add(FrameId::WORLD, name, pose)?;
        self.robots.push(Member {
            robot: Box::new(robot),
            name: name.to_owned(),
            frame,
            near: Vec::new(),
        });
        Ok(RobotId(id))
    }

    /// Gives a robot an order, which it takes as the next step begins and
    /// keeps until it gets another. Of two for the same step, the later one
    /// counts.
    ///
    /// An order for a robot that is not there is refused, and so is one that
    /// the robot has no way to carry out.
    pub fn send(&mut self, robot: RobotId, action: Action<T>) -> Result<()> {
        let Some(member) = self.robots.get(usize::from(robot.0)) else {
            return Err(Error::NoSuchRobot {
                robot,
                count: self.robots.len(),
            });
        };
        member.robot.check(&action)?;
        self.waiting.push((robot, action));
        Ok(())
    }

    /// Moves everything by one step, and says what happened in it.
    ///
    /// It fails if a robot is to go further in this one step than
    /// [`World::travel`] looks, which is 2,500 times the width of its body. It
    /// also fails if a robot of your own gives an error, or moves to where no
    /// number is. Some robots have then moved and others not, so every later
    /// step fails as well.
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

    /// Where the frame of each robot is now, by the robot's name.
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

    /// One number for the time and for every robot: where it is, how it moves
    /// and what it remembers.
    ///
    /// Two runs are compared by it after every step. The first step where the
    /// two differ is the first in which a robot did something else. One that
    /// is the same once says only that the robots are in the same state then.
    /// Left out are the orders, which the [`Report`] has, and which
    /// collisions go on.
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

fn is_near<T: Float>(
    world: &World,
    solid: SolidId,
    robot: &dyn Robot<T>,
    pose: &Transform3<T>,
) -> bool {
    let mut bodies = robot.body().iter();
    bodies.any(|body| world.is_near(solid, body, pose, AWAY))
}
