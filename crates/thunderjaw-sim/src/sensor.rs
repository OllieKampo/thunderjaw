//! What sensors share: how one is written, what it may look at, and how it
//! is mounted on a robot.

mod fault;
mod gps;
mod imu;
mod lidar;
mod odometry;

#[cfg(doc)]
use crate::Error;
use crate::{BodyState, Result, Robot, World};
pub(crate) use fault::Delivery;
pub use fault::Faults;
pub use gps::{Gps, Outage};
pub use imu::Imu;
pub use lidar::Lidar2;
pub use odometry::{OdometryNoise, WheelOdometry};
use std::any::TypeId;
use std::fmt;
use std::marker::PhantomData;
use thunderjaw_core::{
    Duration, Float, FrameId, Measurement, Reading, Rng, RobotId, Stamped, Time, Transform3,
    Vector3,
};

/// Anything that measures.
///
/// The type holds the settings and nothing else, so it can be copied, stored
/// and mounted on any number of robots. What one of them remembers is its
/// [`State`](Self::State). A [`Simulation`](crate::Simulation) says when a
/// reading is due, and stamps it with its time and its frame. An error that
/// this crate does not know goes through [`Error::outside`].
///
/// A sonar, which says how far away the nearest thing ahead is:
///
/// ```
/// use thunderjaw_core::{Duration, Rng, Solid, Transform2, Transform3, Vector3};
/// use thunderjaw_sim::{DiffDrive, Kinematic, Result, Scene, Sensor, Simulation, World};
///
/// struct Sonar {
///     /// How far it reaches, in metres.
///     range: f64,
///     /// The deviation of a distance, in metres.
///     noise: f64,
/// }
///
/// impl Sensor for Sonar {
///     type Output = Vec<f64>;
///     type State = ();
///
///     fn sense(&self, _: &mut (), scene: &Scene, rng: &mut Rng) -> Result<Option<Vec<f64>>> {
///         let pose = scene.pose();
///         let ahead = pose.direction_to_parent(Vector3::x());
///         let hit = scene.world.cast_ray(&pose.translation.into(), &ahead, self.range)?;
///         Ok(hit.map(|hit| vec![rng.gaussian(hit.range, self.noise)]))
///     }
/// }
///
/// // A wall at 3 m, and a robot with the sonar on its nose.
/// let mut world = World::new();
/// world.add(Solid::block([0.2, 4.0, 1.0], 3.1, 0.0, 0.0))?;
/// let mut simulation = Simulation::new(world, Duration::from_millis(2), 7)?;
/// let body = Solid::block([0.4, 0.3, 0.2], 0.0, 0.0, 0.0);
/// let rover = Kinematic::new(DiffDrive::default(), body, Transform2::identity())?;
/// let rover = simulation.add_robot("rover", rover)?;
/// let nose = Transform3::from_translation(0.21, 0.0, 0.1);
/// let sonar = Sonar { range: 5.0, noise: 0.01 };
/// let sonar = simulation.mount(rover, "sonar", nose, 10.0, sonar)?;
///
/// let mut heard = Vec::new();
/// for _ in 0..500 {
///     for reading in simulation.step()?.readings_of(sonar) {
///         heard.push(reading.value[0]);
///     }
/// }
/// assert_eq!(heard.len(), 10);
/// assert!(heard.iter().all(|far| (far - 2.79).abs() < 0.05));
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
pub trait Sensor<T: Float = f64>: Send {
    /// What it gives.
    type Output: Measurement<T>;

    /// What it remembers from one step or reading to the next, such as a bias
    /// that wanders. Most remember nothing, which is `()`.
    type State: Default + Send;

    /// The frame that its readings are in.
    fn frame(&self) -> SensorFrame {
        SensorFrame::Own
    }

    /// Refuses settings that make no sense.
    fn validate(&self) -> Result<()> {
        Ok(())
    }

    /// Called once, as it is mounted.
    fn start(&self, _: &Scene<'_, T>, _: &mut Rng) -> Result<Self::State> {
        Ok(Self::State::default())
    }

    /// Called after every step, for a sensor whose reading depends on how the
    /// robot got to where it is, such as one that counts the turns of a wheel.
    /// In a step with a reading it comes before [`sense`](Self::sense).
    fn follow(&self, _: &mut Self::State, _: &Scene<'_, T>, _: &mut Rng) -> Result<()> {
        Ok(())
    }

    /// One reading. None if there is nothing to tell, as from a GPS receiver
    /// in a tunnel.
    ///
    /// All noise comes from the generator, which belongs to this sensor alone.
    /// Draw as often whatever there is to see, and a change in the world then
    /// changes only the readings that it has to.
    fn sense(
        &self,
        state: &mut Self::State,
        scene: &Scene<'_, T>,
        noise: &mut Rng,
    ) -> Result<Option<Self::Output>>;
}

/// The frame that the readings of a sensor are in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SensorFrame {
    /// Its own, which goes with the robot. So it is for a lidar and an IMU.
    Own,
    /// Where the robot was as the sensor was mounted, which stays there. So
    /// it is for odometry, which only knows how far it came. Such a sensor is
    /// of the whole robot and has no place on it.
    Start,
    /// The world. So it is for a GPS receiver.
    World,
}

/// What a sensor may look at: the truth, and its own place in it.
#[non_exhaustive]
pub struct Scene<'a, T: Float = f64> {
    /// The solids, for rays.
    pub world: &'a World,
    /// The robot that it is on.
    pub robot: &'a dyn Robot<T>,
    /// Where it is on the robot.
    pub robot_to_sensor: Transform3<T>,
    /// The time at the end of the step.
    pub time: Time,
    /// How long a step is.
    pub step: Duration,
    /// How long it is from one reading to the next. The first one comes this
    /// long after the sensor was mounted.
    pub interval: Duration,
}

impl<T: Float> Scene<'_, T> {
    /// Where the robot truly is and how it moves.
    pub fn body(&self) -> &BodyState<T> {
        self.robot.state()
    }

    /// Where the sensor is in the world.
    pub fn pose(&self) -> Transform3<T> {
        self.body().pose * self.robot_to_sensor
    }

    /// How fast the sensor goes, along the world's axes, in m/s. Away from
    /// the middle of a robot that turns this is not how fast the robot goes.
    pub fn velocity(&self) -> Vector3<T> {
        let BodyState { pose, twist, .. } = self.body();
        let around = twist.angular.cross(&self.robot_to_sensor.translation);
        pose.direction_to_parent(twist.linear + around)
    }
}

/// A mounted sensor, and the type of what it gives.
///
/// The type lets [`Report::readings_of`](crate::Report::readings_of) give its
/// readings as what they are.
pub struct SensorId<M> {
    index: u16,
    /// Only a name for the type. None of it is in here.
    gives: PhantomData<fn() -> M>,
}

impl<M> SensorId<M> {
    pub(crate) fn new(index: u16) -> Self {
        let gives = PhantomData;
        Self { index, gives }
    }

    /// Its place in the order in which the sensors were mounted, from 0 on.
    /// The report has it beside each reading.
    pub fn index(self) -> u16 {
        self.index
    }
}

// Not derived, for that would ask the same of what the sensor gives.
impl<M> Clone for SensorId<M> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<M> Copy for SensorId<M> {}

impl<M> PartialEq for SensorId<M> {
    fn eq(&self, other: &Self) -> bool {
        self.index == other.index
    }
}

impl<M> Eq for SensorId<M> {}

impl<M> fmt::Debug for SensorId<M> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("SensorId").field(&self.index).finish()
    }
}

/// A sensor on its robot, and all that belongs to it.
pub(crate) struct Mounted<T: Float> {
    /// With the robot's, such as `rover/lidar`.
    pub(crate) name: String,
    pub(crate) robot: RobotId,
    pub(crate) robot_to_sensor: Transform3<T>,
    /// The one that its readings are in.
    pub(crate) frame: FrameId,
    /// How many steps it is from one reading to the next.
    pub(crate) every: i64,
    /// How many steps were made when it was mounted.
    pub(crate) since: i64,
    pub(crate) noise: Rng,
    pub(crate) delivery: Delivery<T>,
    /// The type of its readings, and what that is called.
    pub(crate) gives: (TypeId, &'static str),
    pub(crate) sensor: Box<dyn AnySensor<T>>,
}

impl<T: Float> Mounted<T> {
    /// Lets it follow the step that was just made, and gives its reading if
    /// one is due and it has one.
    pub(crate) fn after_step(
        &mut self,
        world: &World,
        robot: &dyn Robot<T>,
        clock: &crate::Clock,
    ) -> Result<Option<Stamped<Reading<T>>>> {
        let scene = Scene {
            world,
            robot,
            robot_to_sensor: self.robot_to_sensor,
            time: clock.now(),
            step: clock.step(),
            interval: clock.step() * self.every,
        };
        self.sensor.follow(&scene, &mut self.noise)?;
        if (clock.steps() - self.since) % self.every != 0 {
            return Ok(None);
        }
        let Some(value) = self.sensor.sense(&scene, &mut self.noise)? else {
            return Ok(None);
        };
        // So whoever gets a reading, or reads one from a log, can rely on it.
        value.validate()?;
        Ok(Some(Stamped {
            time: scene.time,
            frame: self.frame,
            value,
        }))
    }
}

/// A sensor with what it remembers, whatever it gives. So one list holds them
/// all.
pub(crate) trait AnySensor<T: Float>: Send {
    fn follow(&mut self, scene: &Scene<'_, T>, noise: &mut Rng) -> Result<()>;
    fn sense(&mut self, scene: &Scene<'_, T>, noise: &mut Rng) -> Result<Option<Reading<T>>>;
}

pub(crate) struct Running<S, M> {
    pub(crate) sensor: S,
    pub(crate) state: M,
}

impl<T: Float, S: Sensor<T>> AnySensor<T> for Running<S, S::State> {
    fn follow(&mut self, scene: &Scene<'_, T>, noise: &mut Rng) -> Result<()> {
        self.sensor.follow(&mut self.state, scene, noise)
    }

    fn sense(&mut self, scene: &Scene<'_, T>, noise: &mut Rng) -> Result<Option<Reading<T>>> {
        let reading = self.sensor.sense(&mut self.state, scene, noise)?;
        Ok(reading.map(Into::into))
    }
}
