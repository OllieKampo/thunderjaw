//! Wheels that count how far they turned, and so how far the robot came.
//!
//! The model is that of S. Thrun, W. Burgard and D. Fox, *Probabilistic
//! Robotics* (2005), section 5.4, with two changes. The noise is on the way
//! ahead, the way sideways and the turn, so it suits a robot that goes any
//! way. And its variance grows with the distance and not with its square, so
//! the error after a drive does not depend on how often somebody asks.

use super::{Scene, Sensor, SensorFrame};
use crate::Result;
use serde::{Deserialize, Serialize};
use thunderjaw_core::checks::{finite, possible, zero_or_more};
use thunderjaw_core::{Float, Matrix, Odometry, Rng, Transform3, Twist3, Vector3};

/// Counts the turns of the wheels and adds them up, so its error grows with
/// the way and never shrinks.
///
/// The pose starts at the identity where the robot is as this is mounted. The
/// velocity is the mean since the last reading, along axes that turn with the
/// robot. It is mounted with the identity, for it is of the whole robot.
///
/// ```
/// use thunderjaw_core::{Action, Duration, Solid, Transform2, Transform3, VelocityCommand};
/// use thunderjaw_sim::{DiffDrive, Kinematic, Simulation, WheelOdometry, World};
///
/// let mut simulation = Simulation::new(World::new(), Duration::from_millis(5), 1)?;
/// let body = Solid::block([0.4, 0.3, 0.2], 0.0, 0.0, 0.0);
/// let rover = Kinematic::new(DiffDrive::default(), body, Transform2::new(0.0, 7.0, 3.0))?;
/// let rover = simulation.add_robot("rover", rover)?;
/// let wheels = WheelOdometry::default();
/// let wheels = simulation.mount(rover, "wheels", Transform3::identity(), 50.0, wheels)?;
///
/// // Twenty seconds ahead at half a metre a second.
/// let ahead = VelocityCommand { forward: 0.5, ..Default::default() };
/// simulation.send(rover, Action::Velocity(ahead))?;
/// let mut last = None;
/// for _ in 0..4000 {
///     last = simulation.step()?.readings_of(wheels).next().map(|reading| *reading.value);
/// }
/// // It says about 10 m, and is some centimetres off.
/// let pose = last.expect("it reads in the last step").pose;
/// assert!((pose.translation.x - 10.0_f64).abs() < 0.3);
/// assert!(pose.translation.y.abs() < 0.9);
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct WheelOdometry<T: Float = f64> {
    /// The errors that differ from one moment to the next.
    pub noise: OdometryNoise<T>,
    /// How much larger the wheels are than the robot takes them to be, as a
    /// share: with 0.01 it goes 1% further than it counts.
    pub radius_error: T,
    /// How much further apart they are than it takes them to be, as a share:
    /// with 0.01 it turns 1% less than it counts.
    pub base_error: T,
}

/// How far off the count is after a metre, and after a turn by one radian, as
/// a deviation.
///
/// It grows with the square root of the way: after 4 m it is twice this, and
/// after 100 m ten times. The errors over the distance and over the turn add
/// up as variances.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct OdometryNoise<T: Float = f64> {
    /// That of the distance after a metre, in metres. Ahead and sideways are
    /// counted apart, each with its own error.
    pub distance_per_metre: T,
    /// That of the distance ahead after a radian, in metres.
    pub distance_per_radian: T,
    /// That of the turn after a metre, in radians.
    pub turn_per_metre: T,
    /// That of the turn after a radian, in radians.
    pub turn_per_radian: T,
}

impl<T: Float> Default for WheelOdometry<T> {
    /// A robot with good wheels on a hard floor, whose sizes it knows exactly.
    /// After 10 m straight ahead it is off by 6 cm along the way and by 18 cm
    /// across it, as a deviation.
    fn default() -> Self {
        Self {
            noise: OdometryNoise::default(),
            ..Self::perfect()
        }
    }
}

impl<T: Float> Default for OdometryNoise<T> {
    /// That of good wheels on a hard floor: 2 cm and 0.6° after a metre, and
    /// 5 mm and 1.7° after a turn by one radian.
    fn default() -> Self {
        let [
            distance_per_metre,
            distance_per_radian,
            turn_per_metre,
            turn_per_radian,
        ] = [0.02, 0.005, 0.01, 0.03].map(T::lit);
        Self {
            distance_per_metre,
            distance_per_radian,
            turn_per_metre,
            turn_per_radian,
        }
    }
}

impl<T: Float> WheelOdometry<T> {
    /// Without any error.
    pub fn perfect() -> Self {
        let none = T::zero();
        Self {
            noise: OdometryNoise {
                distance_per_metre: none,
                distance_per_radian: none,
                turn_per_metre: none,
                turn_per_radian: none,
            },
            radius_error: none,
            base_error: none,
        }
    }
}

impl<T: Float> OdometryNoise<T> {
    /// The variance of each count, for a motion ahead, sideways and about z.
    fn variances(&self, moved: &Vector3<T>) -> Vector3<T> {
        let (distance, [ahead, sideways, turn]) = (moved.xy().norm(), moved.abs().into());
        let square = |deviation: T| deviation * deviation;
        let along = square(self.distance_per_metre);
        Vector3::new(
            along * ahead + square(self.distance_per_radian) * turn,
            along * sideways,
            square(self.turn_per_metre) * distance + square(self.turn_per_radian) * turn,
        )
    }
}

/// What the wheels have counted.
#[derive(Clone, Copy, Debug, Default)]
pub struct Counted<T: Float> {
    /// Where the robot truly was after the last step.
    truth: Transform3<T>,
    /// Where it is since the start, by what was counted.
    pose: Transform3<T>,
    /// How far it went ahead and sideways since the last reading, and how far
    /// it turned, by what was counted.
    motion: Vector3<T>,
    /// The variance of each of them.
    variances: Vector3<T>,
}

/// Three numbers, ahead, sideways and about z, each in its place.
fn on_the_floor<T: Float>(numbers: Vector3<T>) -> Twist3<T> {
    Twist3::planar(numbers.x, numbers.y, numbers.z)
}

impl<T: Float> Sensor<T> for WheelOdometry<T> {
    type Output = Odometry<T>;
    type State = Counted<T>;

    fn frame(&self) -> SensorFrame {
        SensorFrame::Start
    }

    fn validate(&self) -> Result<()> {
        let noise = &self.noise;
        zero_or_more("distance_per_metre", &[noise.distance_per_metre])?;
        zero_or_more("distance_per_radian", &[noise.distance_per_radian])?;
        zero_or_more("turn_per_metre", &[noise.turn_per_metre])?;
        zero_or_more("turn_per_radian", &[noise.turn_per_radian])?;
        for (part, error) in [
            ("radius_error", self.radius_error),
            ("base_error", self.base_error),
        ] {
            finite(part, &[error])?;
            possible(part, &[error], |error| error > -T::one(), "above -1")?;
        }
        Ok(())
    }

    fn start(&self, scene: &Scene<'_, T>, _: &mut Rng) -> Result<Counted<T>> {
        Ok(Counted {
            truth: scene.body().pose,
            ..Counted::default()
        })
    }

    // After every step, for the way that a robot went is longer than that
    // from where it was at the last reading. One that drove there and back
    // would otherwise have no error.
    fn follow(
        &self,
        counted: &mut Counted<T>,
        scene: &Scene<'_, T>,
        noise: &mut Rng,
    ) -> Result<()> {
        let truth = scene.body().pose;
        let moved = truth.minus(&counted.truth);
        counted.truth = truth;
        let moved = Vector3::new(moved.linear.x, moved.linear.y, moved.angular.z);

        let variances = self.noise.variances(&moved);
        let error = variances.map(|variance| noise.gaussian(T::zero(), variance.sqrt()));
        // A wheel that is larger than it is taken to be turns less often.
        let distances = T::one() / (T::one() + self.radius_error);
        let turns = distances * (T::one() + self.base_error);
        let motion = moved.component_mul(&Vector3::new(distances, distances, turns)) + error;

        counted.pose = counted.pose.plus(&on_the_floor(motion));
        counted.motion += motion;
        counted.variances += variances;
        Ok(())
    }

    fn sense(
        &self,
        counted: &mut Counted<T>,
        scene: &Scene<'_, T>,
        _: &mut Rng,
    ) -> Result<Option<Odometry<T>>> {
        let motion = std::mem::take(&mut counted.motion);
        let variances = std::mem::take(&mut counted.variances);
        let rate = T::one() / scene.interval.as_secs();
        let variances = on_the_floor(variances * (rate * rate));
        Ok(Some(Odometry {
            pose: counted.pose,
            twist: on_the_floor(motion * rate),
            twist_covariance: Matrix::from_diagonal(&variances.to_vector()),
        }))
    }
}
