use serde::{Deserialize, Serialize};
use super::{Scene, Sensor};
use crate::Result;
use thunderjaw_core::{Float, GRAVITY, ImuNoise, ImuSample, Rng, Transform3, Vector3};

/// A gyroscope and an accelerometer. Each reading is the average since the one before, as a
/// real one gives, so adding readings up gives the true change however slowly it reads.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Imu<T: Float = f64> {
    pub gyro: ImuNoise<T>,          // of rad/s
    pub accelerometer: ImuNoise<T>, // of m/s²
}

/// The true biases, and where the sensor was and how it moved at its last reading.
#[derive(Clone, Copy, Debug, Default)]
pub struct ImuState<T: Float = f64> {
    gyro_bias: Vector3<T>,
    accelerometer_bias: Vector3<T>,
    pose: Transform3<T>,
    velocity: Vector3<T>, // in the world frame
}

/// One reading of one of the two: the truth, its bias and fresh noise.
fn read<T: Float>(noise: &ImuNoise<T>, truth: Vector3<T>, bias: &mut Vector3<T>, dt: T, rng: &mut Rng) -> Vector3<T> {
    *bias += random(noise.bias_walk * dt.sqrt(), rng);
    truth + *bias + random(noise.density / dt.sqrt(), rng)
}

fn random<T: Float>(deviation: T, rng: &mut Rng) -> Vector3<T> {
    Vector3::from_fn(|_, _| rng.gaussian(T::zero(), deviation))
}

impl<T: Float> Default for Imu<T> {
    fn default() -> Self {
        Self { gyro: ImuNoise::small_gyro(), accelerometer: ImuNoise::small_accelerometer() }
    }
}

impl<T: Float> Imu<T> {
    pub fn perfect() -> Self {
        Self { gyro: ImuNoise::none(), accelerometer: ImuNoise::none() }
    }
}

impl<T: Float> Sensor<T> for Imu<T> {
    type Output = ImuSample<T>;
    type State = ImuState<T>;

    fn start(&self, scene: &Scene<'_, T>, noise: &mut Rng) -> Result<ImuState<T>> {
        Ok(ImuState {
            gyro_bias: random(self.gyro.start_bias, noise),
            accelerometer_bias: random(self.accelerometer.start_bias, noise),
            pose: scene.pose(),
            velocity: scene.velocity(),
        })
    }

    fn sense(
        &self,
        last: &mut ImuState<T>,
        scene: &Scene<'_, T>,
        noise: &mut Rng,
        _: Option<&mut Rng>,
    ) -> Result<Option<ImuSample<T>>> {
        let dt = scene.interval.as_secs::<T>();
        let (pose, velocity) = (scene.pose(), scene.velocity());
        let turned = (last.pose.rotation.inverse() * pose.rotation).scaled_axis() / dt;
        // An accelerometer feels every push but gravity's. At rest that is the floor, pushing up.
        let push = (velocity - last.velocity) / dt + Vector3::z() * T::lit(GRAVITY);
        let push = last.pose.interpolate(&pose, T::lit(0.5)).direction_to_child(push);
        (last.pose, last.velocity) = (pose, velocity);
        Ok(Some(ImuSample {
            angular_velocity: read(&self.gyro, turned, &mut last.gyro_bias, dt, noise),
            acceleration: read(&self.accelerometer, push, &mut last.accelerometer_bias, dt, noise),
        }))
    }
}
