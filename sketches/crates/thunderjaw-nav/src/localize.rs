use crate::{Error, Result};
use std::collections::VecDeque;
use thunderjaw_core::{
    Duration, Float, ImuNoise, ImuSample, Matrix, Measurement, Odometry, PositionFix, Reading, Rotation, Stamped, Time, Transform3,
    Twist3, Vector3,
};
use thunderjaw_filters::{DeadReckoning, Inertial, Innovation, gate};

mod floor;
mod space;
use floor::Floor;
use space::Space;

/// Works out where a robot is from its wheels, its IMU and GPS. Without a map it is as good as
/// the GPS in the long run and as good as the wheels or the IMU in the short run. Only settings:
/// what a robot has heard so far is a `Whereabouts`.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct PoseFusion<T: Float = f64> {
    pub motion: Motion<T>,
    pub antenna: Vector3<T>,  // of the GPS, from the middle of the body, in its axes
    pub imu: Transform3<T>,   // from the body to the IMU
    /// How the GPS wanders, for one whose error lasts longer than a reading. Its covariance does
    /// not tell, so a filter that is not told soon grows far too sure.
    pub drift: Option<Drift<T>>,
    /// The share of honest fixes to take in. The rest are too far off to be believed.
    pub gate: T,
    /// Unless nothing else has come for this long. Then the filter must be the one that is wrong.
    pub give_in: Duration,
    /// How late a reading may come. It is put in its place, and what came after is done again.
    pub late: Duration,
}

/// What carries the pose from one moment to the next.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", rename_all = "snake_case", deny_unknown_fields))]
pub enum Motion<T: Float = f64> {
    /// A robot on a level floor goes as far as its wheels say, and turns as its gyro says, or as
    /// its wheels say if it has none.
    Wheels { wheels: DeadReckoning<T>, gyro: Option<ImuNoise<T>> },
    /// Anything that carries an IMU, in space and at any tilt. Wheels help if there are any.
    Imu(Inertial<T>),
}

/// An error that wanders about zero and fades with time.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", deny_unknown_fields))]
pub struct Drift<T: Float = f64> {
    pub size: T, // m, its usual size on each axis
    pub memory: Duration,
}

/// Where a robot was and is, as far as its sensors tell: the readings of the last moments, and
/// what was believed after each. A value, so it can be copied and kept.
#[derive(Clone, Debug)]
pub struct Whereabouts<T: Float = f64> {
    before: Held<T>, // all that has been heard and dropped
    heard: VecDeque<(Kind<T>, Held<T>, Heard)>, // in the order it was measured
}

/// What became of a reading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Heard {
    Used,
    /// Too far off to be believed.
    Refused,
    /// Older than `PoseFusion::late`.
    TooLate,
    /// The same sensor's reading of that very moment has been heard already.
    Again,
    /// Of a kind that this fusion has no use for.
    NoUse,
}

/// A pose, and how far off it may be.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Estimate<T: Float = f64> {
    pub pose: Transform3<T>,
    pub twist: Twist3<T>, // in the body frame
    /// Of the place and then of the rotation, both along the world's axes.
    pub covariance: Matrix<T, 6, 6>,
}

/// One reading that counts.
#[derive(Clone, Copy, Debug)]
enum Kind<T: Float> {
    Imu(ImuSample<T>),
    Wheels(Odometry<T>),
    Fix(PositionFix<T>),
}

/// Everything known at one moment.
#[derive(Clone, Copy, Debug)]
struct Held<T: Float> {
    time: Time,
    order: u8, // of the reading that led here, among those of one moment
    body: Body<T>,
    trusted: Time, // when a fix was last taken in
}

#[derive(Clone, Copy, Debug)]
enum Body<T: Float> {
    Floor(Floor<T>),
    Space(Space<T>),
}

impl<T: Float> Default for PoseFusion<T> {
    fn default() -> Self {
        Self {
            motion: Motion::Wheels { wheels: DeadReckoning::default(), gyro: Some(ImuNoise::small_gyro()) },
            antenna: Vector3::zeros(),
            imu: Transform3::identity(),
            drift: None,
            gate: T::lit(0.999),
            give_in: Duration::from_millis(20_000),
            late: Duration::from_millis(500),
        }
    }
}

impl<T: Float> PoseFusion<T> {
    /// For something that carries an IMU through space, such as a quadrotor.
    pub fn inertial() -> Self { Self { motion: Motion::Imu(Inertial::default()), ..Self::default() } }

    /// From a first fix of the antenna, before the robot moves. The heading must come from
    /// somewhere, because neither wheels nor an IMU nor GPS can tell it from a robot that stands
    /// still.
    pub fn start(&self, first: &Stamped<PositionFix<T>>, heading: T, deviation: T) -> Result<Whereabouts<T>> {
        let PositionFix { position, covariance } = first.value;
        finite(position.iter().chain(&covariance).chain(&[heading, deviation]))?;
        let position = position - Rotation::from_euler_angles(T::zero(), T::zero(), heading) * self.antenna;
        let (place, time, drift) = (&PositionFix { position, covariance }, first.time, self.drift.as_ref());
        let body = match &self.motion {
            Motion::Wheels { gyro, .. } => Body::Floor(Floor::start(place, heading, deviation, gyro.as_ref(), drift)),
            Motion::Imu(imu) => Body::Space(Space::start(imu, place, heading, deviation, drift, time)),
        };
        let before = Held { time, order: 0, body, trusted: time };
        Ok(Whereabouts { before, heard: VecDeque::new() })
    }

    /// Takes a reading in. They may come late, and in any order: the outcome is the same to the
    /// last bit.
    pub fn hear<M: Measurement<T> + Clone>(&self, robot: &mut Whereabouts<T>, reading: &Stamped<M>) -> Result<Heard> {
        let Some(kind) = self.kind(&reading.value.clone().into())? else { return Ok(Heard::NoUse) };
        let key = (reading.time, kind.order());
        if key <= (robot.before.time, robot.before.order) {
            return Ok(Heard::TooLate);
        }
        let place = robot.heard.partition_point(|(_, held, _)| (held.time, held.order) < key);
        if robot.heard.get(place).is_some_and(|(_, held, _)| (held.time, held.order) == key) {
            return Ok(Heard::Again);
        }
        // Everything that was measured after it is worked out again, and only kept if all goes well.
        let mut held = if place == 0 { robot.before } else { robot.heard[place - 1].1 };
        let later = robot.heard.range(place..).map(|(kind, held, _)| (held.time, *kind));
        let again = std::iter::once((reading.time, kind)).chain(later).map(|(time, kind)| {
            let heard = self.step(&mut held, time, Some(&kind))?;
            Ok((kind, held, heard))
        });
        let again = again.collect::<Result<Vec<_>>>()?;
        let heard = again[0].2;
        robot.heard.truncate(place);
        robot.heard.extend(again);
        while robot.heard.len() > 1 && robot.time() - robot.heard[0].1.time > self.late {
            robot.before = robot.heard.pop_front().map_or(robot.before, |(_, held, _)| held);
        }
        Ok(heard)
    }

    /// Where the robot is at a moment, or was: from the last reading before it, going on as it
    /// went then. Nothing for a moment longer ago than it remembers, or before the IMU has shown
    /// for half a second which way is up.
    pub fn at(&self, robot: &Whereabouts<T>, time: Time) -> Option<Estimate<T>> {
        let after = robot.heard.partition_point(|(_, held, _)| held.time <= time);
        let mut held = if after == 0 { robot.before } else { robot.heard[after - 1].1 };
        if time < held.time {
            return None;
        }
        self.step(&mut held, time, None).ok()?;
        held.body.is_ready().then(|| match &held.body {
            Body::Floor(floor) => floor.estimate(),
            Body::Space(space) => space.estimate(self),
        })
    }

    /// The reading, if it is of a kind that counts.
    fn kind(&self, reading: &Reading<T>) -> Result<Option<Kind<T>>> {
        let gyro = !matches!(self.motion, Motion::Wheels { gyro: None, .. });
        Ok(Some(match reading {
            Reading::Imu(imu) if gyro => {
                let ImuSample { angular_velocity, acceleration } = imu;
                finite(angular_velocity.iter().chain(acceleration))?;
                let turn = |v: &Vector3<T>| self.imu.direction_to_parent(*v);
                Kind::Imu(ImuSample { angular_velocity: turn(angular_velocity), acceleration: turn(acceleration) })
            }
            Reading::Odometry(wheels) => {
                let Odometry { pose, twist, twist_covariance } = wheels;
                finite(pose.translation.iter().chain(&twist.linear).chain(&twist.angular).chain(twist_covariance))?;
                Kind::Wheels(*wheels)
            }
            Reading::Position(fix) => {
                finite(fix.position.iter().chain(&fix.covariance))?;
                Kind::Fix(*fix)
            }
            _ => return Ok(None),
        }))
    }

    /// Moves everything on to `time`, and takes in what was read then.
    fn step(&self, held: &mut Held<T>, time: Time, kind: Option<&Kind<T>>) -> Result<Heard> {
        let dt = time - held.time;
        (held.time, held.order) = (time, kind.map_or(0, Kind::order));
        match (&self.motion, &mut held.body) {
            (Motion::Wheels { wheels, gyro }, Body::Floor(floor)) => floor.step(self, wheels, gyro.as_ref(), dt, time, kind)?,
            (Motion::Imu(imu), Body::Space(space)) => space.step(self, imu, dt, time, kind)?,
            _ => return Err(Error::OtherMotion),
        }
        let Some(Kind::Fix(fix)) = kind else { return Ok(Heard::Used) };
        if !held.body.is_ready() {
            return Ok(Heard::NoUse);
        }
        let waited = time - held.trusted >= self.give_in;
        let used = match &mut held.body {
            Body::Floor(floor) => floor.fix(self, fix, waited)?,
            Body::Space(space) => space.fix(self, fix, waited)?,
        };
        if used {
            held.trusted = time;
        }
        Ok(if used { Heard::Used } else { Heard::Refused })
    }
}

impl<T: Float> Whereabouts<T> {
    /// Of the last thing that was measured.
    pub fn time(&self) -> Time { self.heard.back().map_or(self.before.time, |(_, held, _)| held.time) }
}

impl<T: Float> Body<T> {
    fn is_ready(&self) -> bool { if let Self::Space(space) = self { space.is_ready() } else { true } }
}

impl<T: Float> Kind<T> {
    /// Of readings of one moment, the ones that say how the robot moved until then come first.
    fn order(&self) -> u8 {
        match self {
            Self::Imu(_) => 1,
            Self::Wheels(_) => 2,
            Self::Fix(_) => 3,
        }
    }
}

impl<T: Float> Drift<T> {
    /// What is left of an error after a while.
    fn keep(&self, dt: Duration) -> T { (-dt.as_secs::<T>() / self.memory.as_secs::<T>()).exp() }

    /// The variance of what has come in its place.
    fn fresh(&self, dt: Duration) -> T {
        let keep = self.keep(dt);
        self.size * self.size * (T::one() - keep * keep)
    }
}

/// Whether a reading is to be believed, and how much less the filter should believe itself first.
fn taken<const M: usize, T: Float>(fusion: &PoseFusion<T>, innovation: &Innovation<M, T>, waited: bool) -> Option<Matrix<T, M, M>> {
    if innovation.distance_squared <= gate(fusion.gate, M) {
        return Some(Matrix::zeros());
    }
    waited.then(|| innovation.difference * innovation.difference.transpose())
}

fn finite<'a, T: Float>(numbers: impl IntoIterator<Item = &'a T>) -> Result<()> {
    if numbers.into_iter().all(|v| v.is_finite()) { Ok(()) } else { Err(Error::NotFinite) }
}
