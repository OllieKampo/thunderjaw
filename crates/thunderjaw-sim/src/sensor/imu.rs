//! A gyroscope and an accelerometer, which say how a robot turns and what
//! pushes it.
//!
//! The noise is the usual model of both: white noise, and a bias that walks
//! at random. O. J. Woodman, *An introduction to inertial navigation* (2007),
//! sections 3.2 and 4.2, says where each comes from, and that a real bias
//! stays within a range. This one does not, so it fits some minutes better
//! than it fits days. The scale is taken to be exact, the three axes to be
//! square to each other, and no push to be too strong to measure.

use super::{Scene, Sensor};
use crate::Result;
use thunderjaw_core::{Float, GRAVITY, ImuNoise, ImuSample, Rng, Transform3, Vector3};

/// An inertial measurement unit: a gyroscope and an accelerometer in one.
///
/// A reading is the mean since the last one, as a real one gives. So the
/// turns and the pushes add up to how the robot truly turned and sped up,
/// however slowly it reads, and a bump between two readings is not missed.
///
/// A robot without forces changes its speed at once when it runs into
/// something, and all of that is then in one reading.
///
/// ```
/// use thunderjaw_core::{Action, Duration, Solid, Transform2, Transform3, VelocityCommand};
/// use thunderjaw_sim::{DiffDrive, Imu, Kinematic, Simulation, World};
///
/// let mut simulation = Simulation::new(World::new(), Duration::from_millis(5), 1)?;
/// let body = Solid::block([0.4, 0.3, 0.2], 0.0, 0.0, 0.0);
/// let rover = Kinematic::new(DiffDrive::default(), body, Transform2::identity())?;
/// let rover = simulation.add_robot("rover", rover)?;
/// let imu = simulation.mount(rover, "imu", Transform3::identity(), 100.0, Imu::perfect())?;
///
/// // Half a second at 0.5 m/s in a curve to the left.
/// let curve = VelocityCommand { forward: 0.5, turn: 1.0, ..Default::default() };
/// simulation.send(rover, Action::Velocity(curve))?;
/// let mut last = None;
/// for _ in 0..100 {
///     last = simulation.step()?.readings_of(imu).next().map(|reading| *reading.value);
/// }
/// // It turns, is pulled to the left, and the floor pushes it up.
/// let last = last.expect("it reads in the last step");
/// assert!((last.angular_velocity.z - 1.0_f64).abs() < 1e-9);
/// assert!((last.acceleration.y - 0.5_f64).abs() < 1e-4);
/// assert!((last.acceleration.z - 9.81_f64).abs() < 1e-9);
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
///
/// From one reading to the next it has to turn by less than half a round. A
/// larger turn looks like a smaller one the other way.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", deny_unknown_fields)
)]
pub struct Imu<T: Float = f64> {
    /// The noise of the gyroscope. Its unit is rad/s.
    pub gyroscope: ImuNoise<T>,
    /// The noise of the accelerometer. Its unit is m/s².
    pub accelerometer: ImuNoise<T>,
}

impl<T: Float> Default for Imu<T> {
    /// A small chip, switched on and not calibrated.
    ///
    /// The noise and the offsets are those of Bosch's BMI088 (data sheet 1.3,
    /// tables 4 and 5): 0.014 °/s and 190 µg per √Hz, 1 °/s and 20 mg. How
    /// fast the bias wanders is not in there, and is that of the ADIS16448 in
    /// the EuRoC data set.
    fn default() -> Self {
        let noise = |numbers: [f64; 3]| {
            let [density, bias_walk, start_bias] = numbers.map(T::lit);
            ImuNoise {
                density,
                bias_walk,
                start_bias,
            }
        };
        Self {
            gyroscope: noise([2.44e-4, 1.94e-5, 1.75e-2]),
            accelerometer: noise([1.86e-3, 3.0e-3, 0.196]),
        }
    }
}

impl<T: Float> Imu<T> {
    /// Without noise and without a bias.
    pub fn perfect() -> Self {
        let none = ImuNoise {
            density: T::zero(),
            bias_walk: T::zero(),
            start_bias: T::zero(),
        };
        Self {
            gyroscope: none,
            accelerometer: none,
        }
    }
}

/// How it was at the last reading.
///
/// The motion is in `f64` for both types. The turn between two readings is
/// small beside what an `f32` holds of a pose, and its roundings would add up
/// to a tilt. A filter then takes a part of gravity for a push.
#[derive(Clone, Copy, Debug, Default)]
pub struct AtLast<T: Float> {
    /// Where it was in the world.
    pose: Transform3<f64>,
    /// How fast it went, along the world's axes.
    velocity: Vector3<f64>,
    gyroscope_bias: Vector3<T>,
    accelerometer_bias: Vector3<T>,
}

/// A draw for each axis.
fn draws<T: Float>(deviation: T, noise: &mut Rng) -> Vector3<T> {
    Vector3::from_fn(|_, _| noise.gaussian(T::zero(), deviation))
}

/// What one of the two instruments reads, for a mean over so many seconds.
fn read<T: Float>(
    truth: Vector3<T>,
    bias: &mut Vector3<T>,
    settings: &ImuNoise<T>,
    seconds: T,
    noise: &mut Rng,
) -> Vector3<T> {
    *bias += draws(settings.bias_walk * seconds.sqrt(), noise);
    truth + *bias + draws(settings.density / seconds.sqrt(), noise)
}

impl<T: Float> Sensor<T> for Imu<T> {
    type Output = ImuSample<T>;
    type State = AtLast<T>;

    fn validate(&self) -> Result<()> {
        self.gyroscope.validate()?;
        Ok(self.accelerometer.validate()?)
    }

    fn start(&self, scene: &Scene<'_, T>, noise: &mut Rng) -> Result<AtLast<T>> {
        Ok(AtLast {
            pose: scene.pose().cast(),
            velocity: scene.velocity().map(T::to_f64),
            gyroscope_bias: draws(self.gyroscope.start_bias, noise),
            accelerometer_bias: draws(self.accelerometer.start_bias, noise),
        })
    }

    // From the two ends of the time in between, and not by adding up every
    // step. The axes turn from step to step, so the mean of pushes along them
    // is not what sped the sensor up. After a minute at 100 Hz such readings
    // were off by 3 cm/s, where these are exact.
    fn sense(
        &self,
        last: &mut AtLast<T>,
        scene: &Scene<'_, T>,
        noise: &mut Rng,
    ) -> Result<Option<ImuSample<T>>> {
        let pose = scene.pose().cast();
        let velocity = scene.velocity().map(T::to_f64);
        let rate = 1.0 / scene.interval.as_secs::<f64>();
        let turn = pose.minus(&last.pose).angular * rate;
        // It feels every push but that of gravity. At rest that is the floor,
        // which pushes it up.
        let push = (velocity - last.velocity) * rate + Vector3::z() * GRAVITY;
        // Along its axes as they were half way.
        let half_way = last.pose.interpolate(&pose, 0.5);
        let push = half_way.direction_to_child(push);
        (last.pose, last.velocity) = (pose, velocity);

        let seconds = scene.interval.as_secs();
        let mut read = |truth, bias, settings| read(truth, bias, settings, seconds, noise);
        let (turn_bias, push_bias) = (&mut last.gyroscope_bias, &mut last.accelerometer_bias);
        Ok(Some(ImuSample {
            angular_velocity: read(turn.map(T::lit), turn_bias, &self.gyroscope),
            acceleration: read(push.map(T::lit), push_bias, &self.accelerometer),
        }))
    }
}
