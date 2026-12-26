use crate::Result;
use crate::rig::tilt;
use std::collections::VecDeque;
use thunderjaw_core::{Duration, Float, ImuSample, Matrix, Odometry, Rotation, Stamped, Time, Transform2, Transform3, Twist3, Vector3, angle_between};
use thunderjaw_filters::{Attitude, ComplementaryAttitude, level};

/// What the wheels or legs and the IMU have said lately. SLAM and localisation both begin with it.
#[derive(Clone, Debug)]
pub(crate) struct Travel<T: Float> {
    odometry: VecDeque<(Time, Odometry<T>, Matrix<T, 3, 3>)>, // with the variance that has piled up
    attitude: VecDeque<(Time, Attitude<T>, ImuSample<T>)>,
}

/// How far a robot has moved, and how sure that is.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Moved<T: Float> {
    pub by: Transform2<T>,
    pub covariance: Matrix<T, 3, 3>,
}

impl<T: Float> Default for Travel<T> {
    fn default() -> Self { Self { odometry: VecDeque::new(), attitude: VecDeque::new() } }
}

const MEMORY: Duration = Duration::from_millis(2000);

impl<T: Float> Travel<T> {
    pub fn hear_odometry(&mut self, heard: &Stamped<Odometry<T>>) {
        let last = self.odometry.back();
        if last.is_some_and(|last| last.0 >= heard.time) { return }
        let mut piled = last.map_or(Matrix::zeros(), |last| last.2);
        if let Some(last) = last {
            let dt = (heard.time - last.0).as_secs::<T>();
            let c = &heard.value.twist_covariance;
            piled += Matrix::<T, 3, 3>::from_fn(|i, j| c[([0, 1, 5][i], [0, 1, 5][j])]) * (dt * dt);
        }
        self.odometry.push_back((heard.time, heard.value, piled));
        while self.odometry.front().is_some_and(|first| heard.time - first.0 > MEMORY) { self.odometry.pop_front(); }
    }

    /// `turn` is from the body to the IMU.
    pub fn hear_imu(&mut self, heard: &Stamped<ImuSample<T>>, turn: &Rotation<T>, filter: &ComplementaryAttitude<T>) -> Result<()> {
        let angular_velocity = turn * heard.value.angular_velocity;
        // Without this, a robot that speeds up seems to lean back.
        let speeding = self.speeding(heard.time, &angular_velocity);
        let sample = ImuSample { angular_velocity, acceleration: turn * heard.value.acceleration - speeding };
        let mut attitude = match self.attitude.back() {
            Some(last) if last.0 >= heard.time => return Ok(()),
            Some(last) => last.1,
            None => Attitude { rotation: level(&sample.acceleration, T::zero()), ..Attitude::default() },
        };
        if let Some(last) = self.attitude.back() { filter.step(&mut attitude, &sample, None, heard.time - last.0)? }
        self.attitude.push_back((heard.time, attitude, sample));
        while self.attitude.front().is_some_and(|first| heard.time - first.0 > MEMORY) { self.attitude.pop_front(); }
        Ok(())
    }

    /// How the wheels say that the body gathers speed, in its own frame.
    fn speeding(&self, time: Time, turn: &Vector3<T>) -> Vector3<T> {
        let Some((now, last, _)) = self.odometry.back().filter(|last| time - last.0 < Duration::from_millis(200)) else { return Vector3::zeros() };
        let before = self.odometry.iter().rev().find(|heard| *now - heard.0 >= Duration::from_millis(100));
        let gained = before.map_or(Vector3::zeros(), |(then, before, _)| (last.twist.linear - before.twist.linear) / (*now - *then).as_secs::<T>());
        gained + turn.cross(&last.twist.linear)
    }

    /// Between two readings evenly, and after the last one as it went then.
    fn odometry_at(&self, time: Time) -> Option<(Transform3<T>, Twist3<T>, Matrix<T, 3, 3>)> {
        let after = self.odometry.partition_point(|heard| heard.0 <= time);
        let Some(before) = after.checked_sub(1) else { return self.odometry.front().map(|(_, o, piled)| (o.pose, o.twist, *piled)) };
        let (then, o, piled) = &self.odometry[before];
        let since = (time - *then).as_secs::<T>();
        Some(match self.odometry.get(after) {
            Some((next, n, more)) => {
                let part = since / (*next - *then).as_secs::<T>();
                (o.pose.interpolate(&n.pose, part), n.twist, piled + (more - piled) * part)
            }
            // A reading that is long gone says nothing about now.
            None => (o.pose.plus(&(o.twist * since.min(T::lit(0.2)))), o.twist, *piled),
        })
    }

    fn attitude_at(&self, time: Time) -> Option<&(Time, Attitude<T>, ImuSample<T>)> {
        let after = self.attitude.partition_point(|heard| heard.0 <= time);
        self.attitude.get(after.saturating_sub(1))
    }

    /// Which way the body leans: from the IMU, or from legs that know it, or not at all.
    pub fn tilt_at(&self, time: Time) -> Rotation<T> {
        let from_odometry = || self.odometry_at(time).map(|(pose, ..)| pose.rotation);
        let rotation = self.attitude_at(time).map(|heard| heard.1.rotation).or_else(from_odometry);
        rotation.map_or(Rotation::identity(), |rotation| tilt(&rotation))
    }

    pub fn twist_at(&self, time: Time) -> Option<Twist3<T>> { self.odometry_at(time).map(|(_, twist, _)| twist) }

    /// What the gyroscope says the turn rate was, without its bias.
    pub fn turn_rate_at(&self, time: Time) -> Option<Vector3<T>> {
        self.attitude_at(time).map(|(_, attitude, sample)| sample.angular_velocity - attitude.gyro_bias)
    }

    pub fn moved(&self, from: Time, to: Time) -> Option<Moved<T>> {
        let ((a, _, before), (b, _, after)) = (self.odometry_at(from)?, self.odometry_at(to)?);
        Some(Moved { by: a.to_planar().inverse() * b.to_planar(), covariance: after - before })
    }

    /// How far the IMU says that the body has turned.
    pub fn turned(&self, from: Time, to: Time) -> Option<T> {
        let heading = |time| self.attitude_at(time).map(|heard| Transform3::new(heard.1.rotation, Vector3::zeros()).to_planar().angle);
        Some(angle_between(heading(from)?, heading(to)?))
    }

    /// Of the last reading of any kind.
    pub fn time(&self) -> Option<Time> { self.odometry.back().map(|heard| heard.0).max(self.attitude.back().map(|heard| heard.0)) }
}
