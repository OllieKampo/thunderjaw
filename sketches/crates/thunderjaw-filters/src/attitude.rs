use crate::{Error, Result, equations};
use thunderjaw_core::{Duration, Float, GRAVITY, ImuSample, Rotation, Vector3, wrap_angle};

/// Which way a body faces, given what its accelerometer reads while it stands still and a
/// heading from somewhere else.
pub fn level<T: Float>(acceleration: &Vector3<T>, heading: T) -> Rotation<T> {
    let a = acceleration;
    let roll = a.y.atan2(a.z);
    let pitch = (-a.x).atan2((a.y * a.y + a.z * a.z).sqrt());
    Rotation::from_euler_angles(roll, pitch, heading)
}

/// Finds which way a body faces from its IMU alone: the gyroscope for quick turns, and gravity
/// to keep it from drifting. Mahony, Hamel and Pflimlin (2008). It says nothing about how sure
/// it is, and it costs almost nothing.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct ComplementaryAttitude<T: Float = f64> {
    /// How long gravity takes to put a wrong tilt right, in seconds. Longer is calmer, and slower
    /// to find the gyroscope's bias. The paper's two gains are 2/settle and 1/settle².
    pub settle: T,
    /// The accelerometer is left out while it reads this much more or less than gravity, in m/s²,
    /// because it then feels something else as well.
    pub tolerance: T,
}

impl<T: Float> Default for ComplementaryAttitude<T> {
    fn default() -> Self { Self { settle: T::lit(5.0), tolerance: T::lit(1.0) } }
}

/// What it remembers: the answer so far, and the bias it has found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Attitude<T: Float = f64> {
    pub rotation: Rotation<T>, // world to body
    pub gyro_bias: Vector3<T>, // rad/s
}

impl<T: Float> Default for Attitude<T> {
    fn default() -> Self { Self { rotation: Rotation::identity(), gyro_bias: Vector3::zeros() } }
}

impl<T: Float> ComplementaryAttitude<T> {
    /// Takes one reading in, and a heading if something gives one. Without it the heading drifts
    /// with the gyroscope's bias.
    pub fn step(&self, attitude: &mut Attitude<T>, reading: &ImuSample<T>, heading: Option<T>, dt: Duration) -> Result<()> {
        if dt < Duration::ZERO {
            return Err(Error::Backwards);
        }
        let dt = dt.as_secs::<T>();
        let felt = reading.acceleration;
        let strength = felt.norm();
        // How the answer should turn, in the body's axes.
        let up = attitude.rotation.inverse() * Vector3::z();
        let mut error = Vector3::zeros();
        if (strength - T::lit(GRAVITY)).abs() < self.tolerance {
            error += (felt / strength).cross(&up);
        }
        if let Some(heading) = heading {
            let (_, _, yaw) = attitude.rotation.euler_angles();
            error += up * wrap_angle(heading - yaw);
        }
        let pull = T::one() / self.settle;
        let gyro_bias = attitude.gyro_bias - error * (pull * pull * dt);
        let turn = (reading.angular_velocity - gyro_bias + error * (pull + pull)) * dt;
        equations::finite(turn.as_slice())?;
        let rotation = attitude.rotation * Rotation::from_scaled_axis(turn);
        *attitude = Attitude { rotation: Rotation::new_normalize(rotation.into_inner()), gyro_bias };
        Ok(())
    }
}
