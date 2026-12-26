use super::{Drift, Estimate, Kind, PoseFusion, taken};
use crate::{Error, Result};
use nalgebra::Matrix3;
use thunderjaw_core::{
    Duration, Float, ImuNoise, ImuSample, Matrix, Odometry, PositionFix, Time, Transform3, Twist3, Vector, Vector3,
};
use thunderjaw_filters::error_state::{Belief, MeasurementModel, MotionModel, State};
use thunderjaw_filters::{Angles, Antenna, BodyVelocity, ErrorStateEkf, Inertial, Innovation, Navigation};

/// What is known of something that carries an IMU through space. The pose inside is that of the
/// IMU, with the body's axes.
#[derive(Clone, Copy, Debug)]
pub(super) struct Space<T: Float> {
    belief: Belief<Adrift<T>, 18, T>,
    last: ImuSample<T>, // in the body's axes
    standing: Option<Standing<T>>,
}

/// Before a body moves, its accelerometer shows which way is up, and half a second of readings
/// shows it better than one. The means of its two halves tell whether the body moved after all.
#[derive(Clone, Copy, Debug)]
struct Standing<T: Float> {
    since: Time,
    halves: [(Vector3<T>, Vector3<T>, T); 2], // the sums of the turn rate and the push, and of how many
}

const STILL: Duration = Duration::from_millis(500);

/// Where a body is, and how far its GPS has drifted.
#[derive(Clone, Copy, Debug)]
struct Adrift<T: Float> {
    body: Navigation<T>,
    drift: Vector3<T>,
}

impl<T: Float> State<18, T> for Adrift<T> {
    fn plus(&self, change: &Vector<T, 18>) -> Self {
        let body = self.body.plus(&change.fixed_rows::<15>(0).into_owned());
        Self { body, drift: self.drift + change.fixed_rows::<3>(15) }
    }

    fn minus(&self, from: &Self) -> Vector<T, 18> {
        let mut change = Vector::<T, 18>::zeros();
        change.fixed_rows_mut::<15>(0).copy_from(&self.body.minus(&from.body));
        change.fixed_rows_mut::<3>(15).copy_from(&(self.drift - from.drift));
        change
    }
}

impl<T: Float> Space<T> {
    /// Level, until the IMU has shown which way is up.
    pub fn start(imu: &Inertial<T>, place: &PositionFix<T>, heading: T, deviation: T, drift: Option<&Drift<T>>, since: Time) -> Self {
        let level = ImuSample { angular_velocity: Vector3::zeros(), acceleration: Vector3::z() };
        let body = imu.at_rest(&level, place, heading, deviation);
        let mut covariance = Matrix::<T, 18, 18>::zeros();
        covariance.fixed_view_mut::<15, 15>(0, 0).copy_from(&body.covariance);
        covariance.fixed_view_mut::<3, 3>(15, 15).fill_diagonal(drift.map_or(T::zero(), |drift| drift.size * drift.size));
        Self { belief: Belief { state: Adrift { body: body.state, drift: Vector3::zeros() }, covariance }, last: level, standing: Some(Standing { since, halves: [(Vector3::zeros(), Vector3::zeros(), T::zero()); 2] }) }
    }

    pub fn is_ready(&self) -> bool { self.standing.is_none() }

    pub fn step(&mut self, fusion: &PoseFusion<T>, imu: &Inertial<T>, dt: Duration, time: Time, kind: Option<&Kind<T>>) -> Result<()> {
        if self.standing.is_some() {
            return self.stand(fusion, imu, time, kind);
        }
        if let Some(Kind::Imu(new)) = kind {
            self.last = *new;
        }
        ErrorStateEkf.predict(&mut self.belief, &Flying { imu, drift: fusion.drift.as_ref() }, &self.last, dt)?;
        if let Some(Kind::Wheels(wheels)) = kind {
            self.roll(fusion, wheels)?;
        }
        Ok(())
    }

    fn stand(&mut self, fusion: &PoseFusion<T>, imu: &Inertial<T>, time: Time, kind: Option<&Kind<T>>) -> Result<()> {
        let Some(standing) = &mut self.standing else { return Ok(()) };
        let new = match kind {
            Some(Kind::Imu(new)) => new,
            Some(Kind::Wheels(wheels)) if wheels.twist.linear.norm() > T::lit(0.02) => return Err(Error::Moving),
            _ => return Ok(()),
        };
        let gone = time - standing.since;
        let (turn, push, count) = &mut standing.halves[usize::from(gone + gone >= STILL)];
        *turn += new.angular_velocity;
        *push += new.acceleration;
        *count += T::one();
        let [first, second] = standing.halves;
        if gone < STILL || first.2 == T::zero() {
            return Ok(());
        }

        // Five deviations of a mean over a quarter of a second, and a little for a floor that shakes.
        let slack = |noise: &ImuNoise<T>, shakes: f64| noise.density * T::lit(5.0 * 2.0) + T::lit(shakes);
        let differ = |a: Vector3<T>, b: Vector3<T>| (a / first.2 - b / second.2).norm();
        let mean = ImuSample { angular_velocity: (first.0 + second.0) / (first.2 + second.2), acceleration: (first.1 + second.1) / (first.2 + second.2) };
        let turns = mean.angular_velocity.norm() > imu.gyro.start_bias * T::lit(5.0) + slack(&imu.gyro, 0.01);
        if turns || differ(first.1, second.1) > slack(&imu.accelerometer, 0.05) {
            return Err(Error::Moving);
        }
        self.standing = None;
        self.last = mean;
        self.level(fusion, imu);
        Ok(())
    }

    /// What the IMU feels is the floor, pushing up.
    fn level(&mut self, fusion: &PoseFusion<T>, imu: &Inertial<T>) {
        let (pose, spread) = (self.belief.state.body.pose, self.belief.covariance);
        let place = PositionFix { position: pose.translation.into(), covariance: spread.fixed_view::<3, 3>(0, 0).into_owned() };
        let mut body = imu.at_rest(&self.last, &place, pose.to_planar().angle, spread[(5, 5)].sqrt());
        body.state.pose.translation += body.state.pose.rotation * fusion.imu.translation;
        self.belief.state.body = body.state;
        self.belief.covariance.fixed_view_mut::<15, 15>(0, 0).copy_from(&body.covariance);
    }

    /// The wheels tell the velocity of the middle of the body, and the IMU sits beside it.
    fn roll(&mut self, fusion: &PoseFusion<T>, wheels: &Odometry<T>) -> Result<()> {
        let mut wheels = *wheels;
        wheels.twist.linear += wheels.twist.angular.cross(&fusion.imu.translation);
        let (sensor, reading) = BodyVelocity::of(&wheels);
        ErrorStateEkf.update(&mut self.belief, &Of(&sensor), &reading)?;
        Ok(())
    }

    pub fn fix(&mut self, fusion: &PoseFusion<T>, fix: &PositionFix<T>, waited: bool) -> Result<bool> {
        let (antenna, reading) = Antenna::of(fix, fusion.antenna - fusion.imu.translation);
        let innovation = Innovation::new(&ErrorStateEkf.expect(&self.belief, &Wandering(&antenna)), &reading, Angles::NONE)?;
        let Some(wrong) = taken(fusion, &innovation, waited) else { return Ok(false) };
        let mut place = self.belief.covariance.fixed_view_mut::<3, 3>(0, 0);
        place += wrong;
        ErrorStateEkf.update(&mut self.belief, &Wandering(&antenna), &reading)?;
        Ok(true)
    }

    pub fn estimate(&self, fusion: &PoseFusion<T>) -> Estimate<T> {
        let Navigation { pose, velocity, gyro_bias, .. } = self.belief.state.body;
        let arm = pose.rotation * fusion.imu.translation;
        let angular = self.last.angular_velocity - gyro_bias;
        let linear = pose.direction_to_child(velocity) - angular.cross(&fusion.imu.translation);
        // A wrong turn swings the middle of the body about the IMU.
        let mut slope = Matrix::<T, 6, 6>::identity();
        slope.fixed_view_mut::<3, 3>(0, 3).copy_from(&arm.cross_matrix());
        Estimate {
            pose: Transform3::new(pose.rotation, pose.translation - arm),
            twist: Twist3 { linear, angular },
            covariance: slope * self.belief.covariance.fixed_view::<6, 6>(0, 0) * slope.transpose(),
        }
    }
}

/// `Inertial`, with the GPS's drift beside it.
struct Flying<'a, T: Float> {
    imu: &'a Inertial<T>,
    drift: Option<&'a Drift<T>>,
}

impl<T: Float> MotionModel<Adrift<T>, 18, T> for Flying<'_, T> {
    type Control = ImuSample<T>;

    fn predict(&self, state: &Adrift<T>, reading: &ImuSample<T>, dt: Duration) -> Adrift<T> {
        let keep = self.drift.map_or(T::one(), |drift| drift.keep(dt));
        Adrift { body: self.imu.predict(&state.body, reading, dt), drift: state.drift * keep }
    }

    fn jacobian(&self, state: &Adrift<T>, reading: &ImuSample<T>, dt: Duration) -> Matrix<T, 18, 18> {
        let mut f = Matrix::<T, 18, 18>::zeros();
        f.fixed_view_mut::<15, 15>(0, 0).copy_from(&self.imu.jacobian(&state.body, reading, dt));
        f.fixed_view_mut::<3, 3>(15, 15).fill_diagonal(self.drift.map_or(T::one(), |drift| drift.keep(dt)));
        f
    }

    fn process_noise(&self, state: &Adrift<T>, reading: &ImuSample<T>, dt: Duration) -> Matrix<T, 18, 18> {
        let mut q = Matrix::<T, 18, 18>::zeros();
        q.fixed_view_mut::<15, 15>(0, 0).copy_from(&self.imu.process_noise(&state.body, reading, dt));
        q.fixed_view_mut::<3, 3>(15, 15).fill_diagonal(self.drift.map_or(T::zero(), |drift| drift.fresh(dt)));
        q
    }
}

/// A reading of the body, which has nothing to do with the drift.
struct Of<'a, S>(&'a S);

impl<T: Float, S: MeasurementModel<Navigation<T>, 15, 3, T>> MeasurementModel<Adrift<T>, 18, 3, T> for Of<'_, S> {
    fn predict(&self, state: &Adrift<T>) -> Vector<T, 3> { self.0.predict(&state.body) }
    fn noise(&self) -> Matrix<T, 3, 3> { self.0.noise() }
    fn jacobian(&self, state: &Adrift<T>) -> Matrix<T, 3, 18> { beside(self.0.jacobian(&state.body), Matrix3::zeros()) }
}

/// A reading of the body that the drift adds itself to.
struct Wandering<'a, S>(&'a S);

impl<T: Float, S: MeasurementModel<Navigation<T>, 15, 3, T>> MeasurementModel<Adrift<T>, 18, 3, T> for Wandering<'_, S> {
    fn predict(&self, state: &Adrift<T>) -> Vector<T, 3> { self.0.predict(&state.body) + state.drift }
    fn noise(&self) -> Matrix<T, 3, 3> { self.0.noise() }
    fn jacobian(&self, state: &Adrift<T>) -> Matrix<T, 3, 18> { beside(self.0.jacobian(&state.body), Matrix3::identity()) }
}

fn beside<T: Float>(body: Matrix<T, 3, 15>, drift: Matrix3<T>) -> Matrix<T, 3, 18> {
    let mut h = Matrix::<T, 3, 18>::zeros();
    h.fixed_view_mut::<3, 15>(0, 0).copy_from(&body);
    h.fixed_view_mut::<3, 3>(0, 15).copy_from(&drift);
    h
}
