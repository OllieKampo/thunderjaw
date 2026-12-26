use serde::{Deserialize, Serialize};
use crate::Route;
use thunderjaw_core::{Duration, Float, Point3, Rng, Vector3};

/// A point for the trackers to follow. Only the detection sensor sees it. Arrives in 0.3.0.
#[derive(Clone, Debug)]
pub struct Target<T: Float = f64> {
    pub position: Point3<T>,
    pub velocity: Vector3<T>,
    motion: TargetMotion<T>,
    age: Duration,
    rng: Rng, // its own stream, so adding a target never changes another one's path
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", rename_all = "snake_case", deny_unknown_fields)]
pub enum TargetMotion<T: Float = f64> {
    /// Keeps its speed and its turn rate, apart from random pushes. `push` is the same number
    /// as the process noise of the tracker's motion model, so the two can be matched.
    Wander { turn: T, push: T }, // rad/s, and m/s per √s
    Route(Route<T>),
}

impl<T: Float> Target<T> {
    pub fn new(position: Point3<T>, velocity: Vector3<T>, motion: TargetMotion<T>, rng: Rng) -> Self {
        Self { position, velocity, motion, age: Duration::ZERO, rng }
    }

    pub(crate) fn advance(&mut self, dt: Duration) {
        self.age = self.age + dt;
        match &self.motion {
            TargetMotion::Route(route) => (self.position, self.velocity) = route.at(self.age),
            TargetMotion::Wander { turn, push } => {
                let dt = dt.as_secs::<T>();
                let (sin, cos) = (*turn * dt).sin_cos();
                let v = self.velocity;
                self.velocity = Vector3::new(cos * v.x - sin * v.y, sin * v.x + cos * v.y, v.z);
                // √dt, so that the wandering does not depend on the length of a step
                let deviation = *push * dt.sqrt();
                for axis in 0..2 {
                    self.velocity[axis] += self.rng.gaussian(T::zero(), deviation);
                }
                self.position += self.velocity * dt;
            }
        }
    }
}
