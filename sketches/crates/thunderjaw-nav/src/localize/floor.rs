use super::{Drift, Estimate, Kind, PoseFusion, taken};
use crate::Result;
use thunderjaw_core::{
    Duration, Float, Gaussian, ImuNoise, Matrix, Odometry, PositionFix, Rotation, Time, Transform3, Twist3, Vector,
    Vector2, Vector3,
};
use thunderjaw_filters::{Angles, DeadReckoning, Ekf, Filter, Innovation, MeasurementModel, MotionModel, gate};

/// What is known of a robot on a level floor: x, y, heading, the gyro's bias, and the GPS's
/// drift on x and y.
#[derive(Clone, Copy, Debug)]
pub(super) struct Floor<T: Float> {
    belief: Gaussian<6, T>,
    height: T,
    wheels: Option<Rolled<T>>,
    gyro: Option<Spun<T>>,
}

/// The last reading of the wheels. Until the next one comes, the robot is taken to go on like
/// that. The next one tells how far it really went, and what was taken on credit comes off.
#[derive(Clone, Copy, Debug)]
struct Rolled<T: Float> {
    time: Time,
    reading: Odometry<T>,
    spread: Matrix<T, 3, 3>, // how much less sure each second makes it
    credit: Vector3<T>,      // forward, sideways and turn since then
    turned: Option<T>,       // since then, as the gyro has it
}

/// And the same for the gyro.
#[derive(Clone, Copy, Debug)]
struct Spun<T: Float> {
    time: Time,
    rate: T,   // rad/s
    credit: T, // rad
}

/// How far the robot went over one step.
struct Way<T: Float> {
    along: Vector3<T>, // m forward, m sideways, rad
    spread: Matrix<T, 3, 3>,
}

/// Dead reckoning, with the numbers beside it that make the sensors wrong.
struct Rolling<'a, T: Float> {
    wheels: &'a DeadReckoning<T>,
    gyro: Option<&'a ImuNoise<T>>,
    drift: Option<&'a Drift<T>>,
}

const SECOND: Duration = Duration::from_millis(1000);

fn flat<T: Float>(twist: &Twist3<T>) -> Vector3<T> { Vector3::new(twist.linear.x, twist.linear.y, twist.angular.z) }

impl<T: Float> Floor<T> {
    pub fn start(place: &PositionFix<T>, heading: T, deviation: T, gyro: Option<&ImuNoise<T>>, drift: Option<&Drift<T>>) -> Self {
        let (at, zero) = (place.position, T::zero());
        let bias = gyro.map_or(zero, |gyro| gyro.start_bias);
        let mut covariance = Matrix::<T, 6, 6>::zeros();
        covariance.fixed_view_mut::<2, 2>(0, 0).copy_from(&place.covariance.fixed_view::<2, 2>(0, 0));
        (covariance[(2, 2)], covariance[(3, 3)]) = (deviation * deviation, bias * bias);
        covariance.fixed_view_mut::<2, 2>(4, 4).fill_diagonal(drift.map_or(zero, |drift| drift.size * drift.size));
        let belief = Gaussian { mean: [at.x, at.y, heading, zero, zero, zero].into(), covariance };
        Self { belief, height: at.z, wheels: None, gyro: None }
    }

    pub fn step(
        &mut self,
        fusion: &PoseFusion<T>,
        wheels: &DeadReckoning<T>,
        gyro: Option<&ImuNoise<T>>,
        dt: Duration,
        time: Time,
        kind: Option<&Kind<T>>,
    ) -> Result<()> {
        let model = Rolling { wheels, gyro, drift: fusion.drift.as_ref() };
        let turn = self.spin(gyro, dt, time, kind);
        let last = self.wheels;
        let (mut along, mut spread) = self.roll(wheels, dt, time, kind);
        if let (Some(gyro), Some(turn)) = (gyro, turn) {
            along.z = turn;
            spread.fixed_view_mut::<1, 3>(2, 0).fill(T::zero());
            spread.fixed_view_mut::<3, 1>(0, 2).fill(T::zero());
            spread[(2, 2)] = gyro.density * gyro.density * dt.as_secs();
        }
        Ekf.predict(&mut self.belief, &model, &Way { along, spread }, dt)?;

        // The wheels and the gyro have seen the same turn, and what they differ by shows the bias.
        if let (Some(gyro), Some(Kind::Wheels(new)), Some(last), Some(turn)) = (gyro, kind, last, turn)
            && let Some(turned) = last.turned
        {
            let secs = (time - last.time).as_secs::<T>();
            let turned_wheels = new.pose.minus(&last.reading.pose).angular.z;
            let variance = new.twist_covariance[(5, 5)] * wheels.doubt + gyro.density * gyro.density / secs;
            let reading = Vector::<T, 1>::new((turned + turn - turned_wheels) / secs);
            let expected = Ekf.expect(&self.belief, &Bias { variance })?;
            if Innovation::new(&expected, &reading, Angles::NONE)?.distance_squared <= gate(fusion.gate, 1) {
                Ekf.update(&mut self.belief, &Bias { variance }, &reading)?;
            }
        }
        Ok(())
    }

    /// How far the gyro says the robot turned over this step, bias and all.
    fn spin(&mut self, gyro: Option<&ImuNoise<T>>, dt: Duration, time: Time, kind: Option<&Kind<T>>) -> Option<T> {
        gyro?;
        let turn = match (kind, &mut self.gyro) {
            (Some(Kind::Imu(new)), last) => {
                let rate = new.angular_velocity.z;
                let (since, credit) = last.map_or((dt, T::zero()), |last| (time - last.time, last.credit));
                *last = Some(Spun { time, rate, credit: T::zero() });
                rate * since.as_secs() - credit
            }
            (_, Some(last)) => {
                let turn = last.rate * dt.as_secs();
                last.credit += turn;
                turn
            }
            (_, None) => return None,
        };
        if let Some(wheels) = &mut self.wheels {
            wheels.turned = wheels.turned.map(|turned| turned + turn);
        }
        Some(turn)
    }

    /// How far the wheels say it went, and how sure that is.
    fn roll(&mut self, model: &DeadReckoning<T>, dt: Duration, time: Time, kind: Option<&Kind<T>>) -> (Vector3<T>, Matrix<T, 3, 3>) {
        let secs = dt.as_secs::<T>();
        match (kind, &mut self.wheels) {
            (Some(Kind::Wheels(new)), last) => {
                // From where they had counted to, so that nothing is lost with a lost reading.
                let (along, since) = last.map_or((flat(&new.twist) * secs, dt), |last| {
                    (flat(&new.pose.minus(&last.reading.pose)) - last.credit, time - last.time)
                });
                let places = [0, 1, 5];
                let spread = Matrix::<T, 3, 3>::from_fn(|r, c| new.twist_covariance[(places[r], places[c])]);
                let spread = spread * (model.doubt * since.as_secs());
                let turned = self.gyro.map(|_| T::zero());
                *last = Some(Rolled { time, reading: *new, spread, credit: Vector3::zeros(), turned });
                (along, spread * secs)
            }
            (_, Some(last)) => {
                let along = flat(&last.reading.twist) * secs;
                last.credit += along;
                (along, last.spread * secs)
            }
            (_, None) => (Vector3::zeros(), Matrix::<T, 3, 3>::zeros()),
        }
    }

    pub fn fix(&mut self, fusion: &PoseFusion<T>, fix: &PositionFix<T>, waited: bool) -> Result<bool> {
        let covariance = fix.covariance.fixed_view::<2, 2>(0, 0).into_owned();
        let (sensor, reading) = (Mast { arm: fusion.antenna.xy(), covariance }, fix.position.coords.xy());
        let innovation = Innovation::new(&Ekf.expect(&self.belief, &sensor)?, &reading, Angles::NONE)?;
        let Some(wrong) = taken(fusion, &innovation, waited) else { return Ok(false) };
        let mut place = self.belief.covariance.fixed_view_mut::<2, 2>(0, 0);
        place += wrong;
        Ekf.update(&mut self.belief, &sensor, &reading)?;
        Ok(true)
    }

    pub fn estimate(&self) -> Estimate<T> {
        let ([x, y, heading, bias, ..], zero): ([T; 6], T) = (self.belief.mean.into(), T::zero());
        let mut twist = self.wheels.map_or(Vector3::zeros(), |wheels| flat(&wheels.reading.twist));
        if let Some(gyro) = self.gyro {
            twist.z = gyro.rate - bias;
        }
        let mut covariance = Matrix::<T, 6, 6>::zeros();
        for (r, row) in [0, 1, 5].into_iter().enumerate() {
            for (c, column) in [0, 1, 5].into_iter().enumerate() {
                covariance[(row, column)] = self.belief.covariance[(r, c)];
            }
        }
        let rotation = Rotation::from_euler_angles(zero, zero, heading);
        Estimate { pose: Transform3::new(rotation, Vector3::new(x, y, self.height)), twist: Twist3::planar(twist.x, twist.y, twist.z), covariance }
    }
}

impl<T: Float> Rolling<'_, T> {
    fn body(&self, state: &Vector<T, 6>, way: &Way<T>, dt: Duration) -> (Vector<T, 3>, Odometry<T>) {
        let bias = if self.gyro.is_some() { state[3] * dt.as_secs() } else { T::zero() };
        let twist = Twist3::planar(way.along.x, way.along.y, way.along.z - bias);
        let wheels = Odometry { pose: Transform3::identity(), twist, twist_covariance: Matrix::<T, 6, 6>::zeros() };
        (state.fixed_rows::<3>(0).into_owned(), wheels)
    }

    fn keep(&self, dt: Duration) -> T { self.drift.map_or(T::one(), |drift| drift.keep(dt)) }
}

/// A way is a speed held for one second, which is how `DeadReckoning` takes it.
impl<T: Float> MotionModel<6, T> for Rolling<'_, T> {
    type Control = Way<T>;

    fn angles(&self) -> Angles { Angles::at(&[2]) }

    fn predict(&self, state: &Vector<T, 6>, way: &Way<T>, dt: Duration) -> Vector<T, 6> {
        let (body, wheels) = self.body(state, way, dt);
        let [x, y, heading] = self.wheels.predict(&body, &wheels, SECOND).into();
        let keep = self.keep(dt);
        [x, y, heading, state[3], state[4] * keep, state[5] * keep].into()
    }

    fn jacobian(&self, state: &Vector<T, 6>, way: &Way<T>, dt: Duration) -> Matrix<T, 6, 6> {
        let (body, wheels) = self.body(state, way, dt);
        let mut f = Matrix::<T, 6, 6>::identity();
        f.fixed_view_mut::<3, 3>(0, 0).copy_from(&self.wheels.jacobian(&body, &wheels, SECOND));
        if self.gyro.is_some() {
            let by_turn = self.wheels.by_speeds(&body, &wheels, SECOND).column(2) * -dt.as_secs::<T>();
            f.fixed_view_mut::<3, 1>(0, 3).copy_from(&by_turn);
        }
        f.fixed_view_mut::<2, 2>(4, 4).fill_diagonal(self.keep(dt));
        f
    }

    fn process_noise(&self, state: &Vector<T, 6>, way: &Way<T>, dt: Duration) -> Matrix<T, 6, 6> {
        let (body, wheels) = self.body(state, way, dt);
        let slope = self.wheels.by_speeds(&body, &wheels, SECOND);
        let walk = self.gyro.map_or(T::zero(), |gyro| gyro.bias_walk);
        let mut q = Matrix::<T, 6, 6>::zeros();
        q.fixed_view_mut::<3, 3>(0, 0).copy_from(&(slope * way.spread * slope.transpose()));
        q[(3, 3)] = walk * walk * dt.as_secs();
        q.fixed_view_mut::<2, 2>(4, 4).fill_diagonal(self.drift.map_or(T::zero(), |drift| drift.fresh(dt)));
        q
    }
}

/// Reads the gyro's bias.
struct Bias<T: Float> {
    variance: T,
}

impl<T: Float> MeasurementModel<6, 1, T> for Bias<T> {
    fn predict(&self, state: &Vector<T, 6>) -> Vector<T, 1> { Vector::<T, 1>::new(state[3]) }
    fn noise(&self) -> Matrix<T, 1, 1> { Matrix::<T, 1, 1>::new(self.variance) }
    fn jacobian(&self, _: &Vector<T, 6>) -> Matrix<T, 1, 6> { Matrix::from_fn(|_, c| if c == 3 { T::one() } else { T::zero() }) }
}

/// Reads the place of an antenna, and the GPS's drift with it.
struct Mast<T: Float> {
    arm: Vector2<T>,
    covariance: Matrix<T, 2, 2>,
}

impl<T: Float> Mast<T> {
    fn swung(&self, state: &Vector<T, 6>) -> Vector2<T> {
        let (sin, cos) = state[2].sin_cos();
        Vector2::new(cos * self.arm.x - sin * self.arm.y, sin * self.arm.x + cos * self.arm.y)
    }
}

impl<T: Float> MeasurementModel<6, 2, T> for Mast<T> {
    fn predict(&self, state: &Vector<T, 6>) -> Vector<T, 2> { state.fixed_rows::<2>(0) + self.swung(state) + state.fixed_rows::<2>(4) }
    fn noise(&self) -> Matrix<T, 2, 2> { self.covariance }
    fn jacobian(&self, state: &Vector<T, 6>) -> Matrix<T, 2, 6> {
        let (arm, mut h) = (self.swung(state), Matrix::<T, 2, 6>::zeros());
        for axis in 0..2 {
            (h[(axis, axis)], h[(axis, 4 + axis)]) = (T::one(), T::one());
        }
        (h[(0, 2)], h[(1, 2)]) = (-arm.y, arm.x);
        h
    }
}
