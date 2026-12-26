use crate::error_state::{Belief, MeasurementModel, MotionModel, State};
use crate::{Angles, level};
use nalgebra::Matrix3;
use thunderjaw_core::{
    Duration, Float, GRAVITY, ImuNoise, ImuSample, Matrix, Odometry, Point3, PositionFix, Rotation, Transform3, Vector,
    Vector3, wrap_angle,
};

/// Where a body is in space, how it moves, and what its IMU is off by.
///
/// A change of it is fifteen numbers, three for each field in turn, all in the world's axes but
/// the biases. Turning the body turns its velocity along with it. That is what a wrong heading
/// does to a robot that knows its speed over the ground, and with it the filter stays honest
/// where the usual choice, two changes that ignore each other, soon thinks it knows the heading.
/// After Barrau and Bonnabel (2017).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Navigation<T: Float = f64> {
    pub pose: Transform3<T>, // world to IMU
    pub velocity: Vector3<T>,
    pub gyro_bias: Vector3<T>,
    pub accelerometer_bias: Vector3<T>,
}

/// Where each field's three numbers start.
const PLACE: usize = 0;
const TURN: usize = 3;
const VELOCITY: usize = 6;
const GYRO: usize = 9;
const ACCELEROMETER: usize = 12;

impl<T: Float> State<15, T> for Navigation<T> {
    fn plus(&self, change: &Vector<T, 15>) -> Self {
        let part = |at: usize| change.fixed_rows::<3>(at).into_owned();
        let turn = Rotation::from_scaled_axis(part(TURN));
        // Renormalised, so that a million corrections still leave a rotation.
        let rotation = Rotation::new_normalize((turn * self.pose.rotation).into_inner());
        Self {
            pose: Transform3::new(rotation, self.pose.translation + part(PLACE)),
            velocity: turn * self.velocity + part(VELOCITY),
            gyro_bias: self.gyro_bias + part(GYRO),
            accelerometer_bias: self.accelerometer_bias + part(ACCELEROMETER),
        }
    }

    fn minus(&self, from: &Self) -> Vector<T, 15> {
        let turn = self.pose.rotation * from.pose.rotation.inverse();
        let mut change = Vector::<T, 15>::zeros();
        let mut put = |at: usize, part: Vector3<T>| change.fixed_rows_mut::<3>(at).copy_from(&part);
        put(PLACE, self.pose.translation - from.pose.translation);
        put(TURN, turn.scaled_axis());
        put(VELOCITY, self.velocity - turn * from.velocity);
        put(GYRO, self.gyro_bias - from.gyro_bias);
        put(ACCELEROMETER, self.accelerometer_bias - from.accelerometer_bias);
        change
    }
}

/// A body that moves as its IMU says. What drives it is one IMU reading, taken as the average
/// over the step.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Inertial<T: Float = f64> {
    pub gyro: ImuNoise<T>,
    pub accelerometer: ImuNoise<T>,
}

impl<T: Float> Default for Inertial<T> {
    fn default() -> Self {
        Self { gyro: ImuNoise::small_gyro(), accelerometer: ImuNoise::small_accelerometer() }
    }
}

impl<T: Float> Inertial<T> {
    /// A belief to start from, for a body that stands still. Gravity shows which way is up, and
    /// the heading has to come from somewhere else. A mean of many readings is better than one.
    pub fn at_rest(&self, reading: &ImuSample<T>, place: &PositionFix<T>, heading: T, deviation: T) -> Belief<Navigation<T>, 15, T> {
        let rotation = level(&reading.acceleration, heading);
        let zero = Vector3::zeros();
        let pose = Transform3::new(rotation, place.position.coords);
        let state = Navigation { pose, velocity: zero, gyro_bias: zero, accelerometer_bias: zero };

        let square = |d: T| Matrix3::from_diagonal_element(d * d);
        let mut p = Matrix::<T, 15, 15>::zeros();
        let mut put = |row: usize, column: usize, block: Matrix3<T>| p.fixed_view_mut::<3, 3>(row, column).copy_from(&block);
        put(PLACE, PLACE, place.covariance);
        put(VELOCITY, VELOCITY, square(T::lit(0.01)));
        put(GYRO, GYRO, square(self.gyro.start_bias));
        put(ACCELEROMETER, ACCELEROMETER, square(self.accelerometer.start_bias));
        // The accelerometer's bias looks just like a tilt, so the two errors hang together.
        let up = Vector3::<T>::z();
        let tilt: Matrix3<T> = up.cross_matrix() * rotation.to_rotation_matrix().into_inner() / T::lit(GRAVITY);
        let bias = square(self.accelerometer.start_bias);
        let leaning = tilt * bias * tilt.transpose() + square(T::lit(1e-3));
        put(TURN, TURN, leaning + up * up.transpose() * (deviation * deviation));
        put(TURN, ACCELEROMETER, tilt * bias);
        put(ACCELEROMETER, TURN, bias * tilt.transpose());
        Belief { state, covariance: p }
    }

    /// The turn over a step in the body's axes, the rotation halfway through it, and how much
    /// speed the push the body felt has given it, in the world's axes and before gravity.
    fn motion(&self, state: &Navigation<T>, reading: &ImuSample<T>, dt: T) -> (Vector3<T>, Rotation<T>, Vector3<T>) {
        let turn = (reading.angular_velocity - state.gyro_bias) * dt;
        let halfway = state.pose.rotation * Rotation::from_scaled_axis(turn * T::lit(0.5));
        (turn, halfway, halfway * (reading.acceleration - state.accelerometer_bias) * dt)
    }
}

impl<T: Float> MotionModel<Navigation<T>, 15, T> for Inertial<T> {
    type Control = ImuSample<T>;

    fn predict(&self, state: &Navigation<T>, reading: &ImuSample<T>, dt: Duration) -> Navigation<T> {
        let dt = dt.as_secs::<T>();
        let (turn, _, felt) = self.motion(state, reading, dt);
        let gained = felt - Vector3::z() * (T::lit(GRAVITY) * dt);
        let rotation = state.pose.rotation * Rotation::from_scaled_axis(turn);
        let place = state.pose.translation + (state.velocity + gained * T::lit(0.5)) * dt;
        Navigation {
            pose: Transform3::new(Rotation::new_normalize(rotation.into_inner()), place),
            velocity: state.velocity + gained,
            ..*state
        }
    }

    fn jacobian(&self, state: &Navigation<T>, reading: &ImuSample<T>, dt: Duration) -> Matrix<T, 15, 15> {
        let next = self.predict(state, reading, dt);
        let dt = dt.as_secs::<T>();
        let (half, one) = (dt * T::lit(0.5), Matrix3::<T>::identity());
        let (_, halfway, felt) = self.motion(state, reading, dt);
        let world = halfway.to_rotation_matrix().into_inner();
        let gravity = Vector3::z() * (-T::lit(GRAVITY) * dt);
        let by_gyro = felt.cross_matrix() * world * half; // the push points another way

        let mut f = Matrix::<T, 15, 15>::identity();
        let mut put = |row: usize, column: usize, block: Matrix3<T>| f.fixed_view_mut::<3, 3>(row, column).copy_from(&block);
        put(PLACE, VELOCITY, one * dt);
        put(PLACE, TURN, (state.velocity + felt * T::lit(0.5)).cross_matrix() * -dt);
        put(PLACE, GYRO, by_gyro * half);
        put(PLACE, ACCELEROMETER, world * (-dt * half));
        put(TURN, GYRO, world * -dt);
        put(VELOCITY, TURN, gravity.cross_matrix());
        put(VELOCITY, GYRO, by_gyro - next.velocity.cross_matrix() * world * dt);
        put(VELOCITY, ACCELEROMETER, world * -dt);
        f
    }

    fn process_noise(&self, state: &Navigation<T>, _: &ImuSample<T>, dt: Duration) -> Matrix<T, 15, 15> {
        let dt = dt.as_secs::<T>();
        let over = |noise: T| Matrix3::from_diagonal_element(noise * noise * dt);
        let (push, turn) = (over(self.accelerometer.density), over(self.gyro.density));
        let along = state.velocity.cross_matrix(); // a wrong turn takes the velocity with it

        let mut q = Matrix::<T, 15, 15>::zeros();
        let mut put = |row: usize, column: usize, block: Matrix3<T>| q.fixed_view_mut::<3, 3>(row, column).copy_from(&block);
        put(PLACE, PLACE, push * (dt * dt * T::lit(1.0 / 3.0)));
        put(PLACE, VELOCITY, push * (dt * T::lit(0.5)));
        put(VELOCITY, PLACE, push * (dt * T::lit(0.5)));
        put(VELOCITY, VELOCITY, push + along * turn * along.transpose());
        put(VELOCITY, TURN, along * turn);
        put(TURN, VELOCITY, turn * along.transpose());
        put(TURN, TURN, turn);
        put(GYRO, GYRO, over(self.gyro.bias_walk));
        put(ACCELEROMETER, ACCELEROMETER, over(self.accelerometer.bias_walk));
        q
    }
}

/// Reads the place of a sensor that need not sit where the IMU does, such as a GPS antenna on a
/// mast. As the body turns the antenna swings, and that shows the heading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Antenna<T: Float = f64> {
    pub arm: Vector3<T>, // from the IMU, in its axes
    pub covariance: Matrix<T, 3, 3>,
}

impl<T: Float> Antenna<T> {
    pub fn of(fix: &PositionFix<T>, arm: Vector3<T>) -> (Self, Vector<T, 3>) {
        (Self { arm, covariance: fix.covariance }, fix.position.coords)
    }
}

impl<T: Float> MeasurementModel<Navigation<T>, 15, 3, T> for Antenna<T> {
    fn predict(&self, state: &Navigation<T>) -> Vector<T, 3> { state.pose.to_parent(Point3::from(self.arm)).coords }
    fn noise(&self) -> Matrix<T, 3, 3> { self.covariance }
    fn jacobian(&self, state: &Navigation<T>) -> Matrix<T, 3, 15> {
        let mut h = Matrix::<T, 3, 15>::zeros();
        h.fixed_view_mut::<3, 3>(0, PLACE).fill_with_identity();
        h.fixed_view_mut::<3, 3>(0, TURN).copy_from(&-state.pose.direction_to_parent(self.arm).cross_matrix());
        h
    }
}

/// Reads the velocity in the body's own axes, as wheels do. A wheeled robot does not slide
/// sideways or take off, and the zeros its wheels report for those two directions say so.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyVelocity<T: Float = f64> {
    pub covariance: Matrix<T, 3, 3>,
}

impl<T: Float> BodyVelocity<T> {
    pub fn of(wheels: &Odometry<T>) -> (Self, Vector<T, 3>) {
        (Self { covariance: wheels.twist_covariance.fixed_view::<3, 3>(0, 0).into_owned() }, wheels.twist.linear)
    }
}

impl<T: Float> MeasurementModel<Navigation<T>, 15, 3, T> for BodyVelocity<T> {
    fn predict(&self, state: &Navigation<T>) -> Vector<T, 3> { state.pose.direction_to_child(state.velocity) }
    fn noise(&self) -> Matrix<T, 3, 3> { self.covariance }
    fn jacobian(&self, state: &Navigation<T>) -> Matrix<T, 3, 15> {
        // Only the velocity has a slope. The wheels cannot tell which way the world lies.
        let mut h = Matrix::<T, 3, 15>::zeros();
        h.fixed_view_mut::<3, 3>(0, VELOCITY).copy_from(&state.pose.rotation.inverse().to_rotation_matrix().into_inner());
        h
    }
}

/// Reads the heading, as a compass or a map does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Heading<T: Float = f64> {
    pub deviation: T,
}

impl<T: Float> MeasurementModel<Navigation<T>, 15, 1, T> for Heading<T> {
    fn angles(&self) -> Angles { Angles::at(&[0]) }
    fn predict(&self, state: &Navigation<T>) -> Vector<T, 1> { [wrap_angle(state.pose.to_planar().angle)].into() }
    fn noise(&self) -> Matrix<T, 1, 1> { [self.deviation * self.deviation].into() }
}
