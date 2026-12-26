use serde::{Deserialize, Serialize};
use super::{Scene, Sensor, SensorFrame};
use crate::Result;
use thunderjaw_core::{Float, Matrix, Odometry, Rng, Transform3, Twist3, Vector};

/// Counts wheel turns and adds them up, so its error grows for ever.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct WheelOdometry<T: Float = f64> {
    pub noise: OdometryNoise<T>,
    pub radius_error: T, // 0.01 if the wheels are 1% larger than the robot thinks: it counts
    pub base_error: T,   // too little; and the same for the wheel base, which bends the path
    pub slip: Option<Slip<T>>, // a fault
}

#[derive(Clone, Copy, Debug, Default)]
pub struct OdometryState<T: Float = f64> {
    believed: Transform3<T>, // since the start, which is why it begins at the identity
    truth: Transform3<T>,    // at the last reading
    slipping: T,             // m still to go
}

/// How far the estimate strays, as a standard deviation after one metre or one radian. It grows
/// with the square root of the distance, so it does not depend on how often the sensor reads.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct OdometryNoise<T: Float = f64> {
    pub distance_per_metre: T,  // m
    pub distance_per_radian: T, // m
    pub turn_per_metre: T,      // rad
    pub turn_per_radian: T,     // rad
}

/// Now and then the wheels spin faster than the robot moves.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct Slip<T: Float = f64> {
    pub every: T,  // m between slips, on average
    pub length: T, // m of driving that one slip lasts
    pub extra: T,  // 0.3 counts 30% too much while it lasts
}

impl<T: Float> Default for WheelOdometry<T> {
    fn default() -> Self {
        let l = T::lit;
        let noise = OdometryNoise {
            distance_per_metre: l(0.02),
            distance_per_radian: l(0.005),
            turn_per_metre: l(0.01),
            turn_per_radian: l(0.03),
        };
        Self { noise, ..Self::perfect() }
    }
}

impl<T: Float> WheelOdometry<T> {
    pub fn perfect() -> Self {
        let o = T::zero();
        let noise = OdometryNoise {
            distance_per_metre: o,
            distance_per_radian: o,
            turn_per_metre: o,
            turn_per_radian: o,
        };
        Self { noise, radius_error: o, base_error: o, slip: None }
    }
}

impl<T: Float> Sensor<T> for WheelOdometry<T> {
    type Output = Odometry<T>;
    type State = OdometryState<T>;

    fn frame(&self) -> SensorFrame { SensorFrame::Start }

    fn start(&self, scene: &Scene<'_, T>, _: &mut Rng) -> Result<OdometryState<T>> {
        Ok(OdometryState { truth: scene.body().pose, ..Default::default() })
    }

    fn sense(
        &self,
        state: &mut OdometryState<T>,
        scene: &Scene<'_, T>,
        noise: &mut Rng,
        faults: Option<&mut Rng>,
    ) -> Result<Option<Odometry<T>>> {
        // How the body really moved since the last reading, in its own frame.
        let moved = scene.body().pose.minus(&state.truth);
        state.truth = scene.body().pose;
        let (forward, sideways, turn) = (moved.linear.x, moved.linear.y, moved.angular.z);
        let one = T::one();

        // Errors that are always there: the wheels are not quite the size the robot thinks.
        let mut scale = one / (one + self.radius_error);
        if let (Some(slip), Some(faults)) = (&self.slip, faults) {
            let distance = moved.linear.norm();
            if state.slipping > T::zero() {
                state.slipping -= distance;
                scale *= one + slip.extra;
            } else if faults.happens(distance / slip.every) {
                state.slipping = slip.length;
            }
        }

        // Errors that wander. Variances add up along the way, so each is in proportion to the
        // distance and not to its square.
        let n = &self.noise;
        let variance = |per_metre: T, metres: T, per_radian: T| {
            per_metre * per_metre * metres.abs() + per_radian * per_radian * turn.abs()
        };
        let variances = [
            variance(n.distance_per_metre, forward, n.distance_per_radian),
            variance(n.distance_per_metre, sideways, T::zero()),
            variance(n.turn_per_metre, moved.linear.norm(), n.turn_per_radian),
        ];
        let [a, b, c] = variances.map(|v| noise.gaussian(T::zero(), v.sqrt()));
        let counted = Twist3::planar(
            forward * scale + a,
            sideways * scale + b,
            turn * scale * (one + self.base_error) + c,
        );
        state.believed = state.believed.plus(&counted);

        let rate = one / scene.interval.as_secs::<T>();
        let [a, b, c] = variances.map(|v| v * rate * rate);
        let o = T::zero();
        // Never quite zero, or a filter would trust a standing robot without limit.
        let covariance = Vector::<T, 6>::from([a, b, o, o, o, c]).add_scalar(T::lit(1e-6));
        Ok(Some(Odometry {
            pose: state.believed,
            twist: counted * rate,
            twist_covariance: Matrix::from_diagonal(&covariance),
        }))
    }
}
