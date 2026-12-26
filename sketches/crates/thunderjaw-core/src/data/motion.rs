use crate::{Float, Matrix, Transform3, Twist3};
#[cfg(feature = "alloc")]
use crate::{Duration, Rotation, Vector3};
#[cfg(feature = "alloc")]
use alloc::vec::Vec;

/// A robot's place in its scenario, counted from zero.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct RobotId(pub u16);

/// Where a robot thinks it is by dead reckoning, and how it is moving now.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Odometry<T: Float = f64> {
    pub pose: Transform3<T>, // drifts without bound
    pub twist: Twist3<T>,    // in the body frame
    pub twist_covariance: Matrix<T, 6, 6>,
}

/// What a robot's body is asked to do. Trackers, the local planner and the gym share it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct VelocityCommand<T: Float = f64> {
    pub forward: T,  // m/s
    pub sideways: T, // m/s, positive to the left
    pub up: T,       // m/s, zero for ground robots
    pub turn: T,     // rad/s, positive anticlockwise
}

#[cfg(feature = "alloc")]
#[derive(Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Path<T: Float = f64> {
    pub poses: Vec<Transform3<T>>,
    /// One speed per pose, once a speed profile has been worked out.
    pub speeds: Option<Vec<T>>,
}

#[cfg(feature = "alloc")]
impl<T: Float> Path<T> {
    /// A pose at each place, level and facing the next one. Where the way goes straight up or
    /// ends, the heading stays what it was.
    pub fn through(places: &[Vector3<T>]) -> Self {
        let heading = |i: usize| {
            let along = places.get(i + 1)? - places[i];
            let level = along.xy().norm() > along.norm() * T::lit(1e-3);
            level.then(|| along.y.atan2(along.x))
        };
        let mut yaw = (0..places.len()).find_map(heading).unwrap_or(T::zero());
        let poses = places.iter().enumerate().map(|(i, place)| {
            yaw = heading(i).unwrap_or(yaw);
            Transform3::new(Rotation::from_euler_angles(T::zero(), T::zero(), yaw), *place)
        });
        Self { poses: poses.collect(), speeds: None }
    }

    pub fn length(&self) -> T { self.legs().fold(T::zero(), |sum, leg| sum + leg) }

    /// How long it takes at its speeds, which change evenly from one pose to the next. Nothing
    /// if it has no speeds, or never arrives.
    pub fn duration(&self) -> Option<Duration> {
        let speeds = self.speeds.as_ref()?;
        let took = self.legs().zip(speeds.windows(2)).filter(|(leg, _)| *leg > T::zero());
        let took = took.fold(T::zero(), |sum, (leg, two)| sum + leg * T::lit(2.0) / (two[0] + two[1])).to_f64();
        took.is_finite().then(|| Duration::from_secs(took))
    }

    /// The same way with a pose at least every so many metres.
    pub fn filled(&self, spacing: T) -> Self {
        let mut full = Self { poses: self.poses.first().copied().into_iter().collect(), speeds: None };
        for (two, leg) in self.poses.windows(2).zip(self.legs()) {
            // A hair less than exact, so that rounding does not add a pose.
            let parts = (leg / spacing - T::lit(1e-3)).ceil().to_f64().max(1.0) as usize;
            let between = |i: usize| Transform3::new(two[0].rotation, two[0].translation.lerp(&two[1].translation, T::lit(i as f64 / parts as f64)));
            full.poses.extend((1..parts).map(between));
            full.poses.push(two[1]);
        }
        full
    }

    fn legs(&self) -> impl Iterator<Item = T> { self.poses.windows(2).map(|two| (two[1].translation - two[0].translation).norm()) }
}
