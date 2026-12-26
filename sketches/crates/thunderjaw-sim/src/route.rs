use serde::{Deserialize, Serialize};
use thunderjaw_core::{Duration, Float, Point3, Vector3};

/// Where something is at each moment. Shared by scripted targets and by movers.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", rename_all = "snake_case", deny_unknown_fields)]
pub enum Route<T: Float = f64> {
    Straight { from: Point3<T>, velocity: Vector3<T> },
    /// Corners joined by straight lines, each with the time it is reached. The first is at zero.
    Corners { corners: Vec<(Duration, Point3<T>)>, looped: bool },
}

impl<T: Float> Route<T> {
    /// The position and velocity after some time on the route.
    pub fn at(&self, time: Duration) -> (Point3<T>, Vector3<T>) {
        match self {
            Self::Straight { from, velocity } => (from + velocity * time.as_secs::<T>(), *velocity),
            Self::Corners { corners, looped } => {
                let end = corners[corners.len() - 1].0;
                let time = if *looped && end > Duration::ZERO {
                    Duration::from_nanos(time.as_nanos().rem_euclid(end.as_nanos()))
                } else {
                    time
                };
                let next = corners.partition_point(|(reached, _)| *reached <= time);
                if next == 0 || next == corners.len() {
                    let (_, stand) = corners[next.saturating_sub(1)];
                    return (stand, Vector3::zeros()); // not started yet, or arrived
                }
                let ((t0, from), (t1, to)) = (corners[next - 1], corners[next]);
                let velocity = (to - from) / (t1 - t0).as_secs::<T>();
                (from + velocity * (time - t0).as_secs::<T>(), velocity)
            }
        }
    }
}
