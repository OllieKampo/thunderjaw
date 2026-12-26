use thunderjaw_core::{Action, Bounds, Float, Occupancy, Point, TrackedObject, Transform3};

/// Where a robot is to go.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Goal<const D: usize = 2, T: Float = f64> {
    pub place: Point<T, D>,
    pub within: T, // m, how near is near enough
    /// Which way to face in the end. `None` for any way.
    pub heading: Option<T>, // rad
    pub turned: T, // rad, how nearly is nearly enough
}

impl<const D: usize, T: Float> Goal<D, T> {
    pub fn at(place: [T; D]) -> Self { Self { place: place.into(), within: T::lit(0.1), heading: None, turned: T::lit(0.05) } }
    pub fn facing(self, heading: T) -> Self { Self { heading: Some(heading), ..self } }
    pub fn within(self, within: T) -> Self { Self { within, ..self } }

    /// The place and the heading of a pose. What it leans by is left out.
    pub fn pose(pose: &Transform3<T>) -> Self {
        Self::at(std::array::from_fn(|i| pose.translation[i])).facing(pose.to_planar().angle)
    }

    /// The goal that an order names, if it is one that needs a navigator.
    pub fn of(order: &Action<T>) -> Option<Self> {
        match order {
            Action::Waypoint(point) => Some(Self::at(std::array::from_fn(|i| point[i]))),
            Action::Goal(pose) => Some(Self::pose(pose)),
            _ => None,
        }
    }
}

/// What the robot knows about the places around it, for one step.
#[derive(Clone, Copy)]
#[non_exhaustive]
pub struct Around<'a, const D: usize = 2, T: Float = f64> {
    /// The bare world or map. The navigator adds the robot's own size.
    pub world: &'a dyn Occupancy<D, T>,
    /// Boxes that hold every place where the world is not what it was at the last step.
    pub changed: &'a [Bounds<D, T>],
    /// What a sensor hits right now that the map may not know, in the world's frame.
    pub points: &'a [Point<T, D>],
    /// What moves. Leave it out of `world`, or the navigator takes it to stand there as well.
    pub tracks: &'a [TrackedObject<T>],
}

impl<'a, const D: usize, T: Float> Around<'a, D, T> {
    pub fn new(world: &'a dyn Occupancy<D, T>) -> Self { Self { world, changed: &[], points: &[], tracks: &[] } }
    pub fn changed(self, changed: &'a [Bounds<D, T>]) -> Self { Self { changed, ..self } }
    pub fn points(self, points: &'a [Point<T, D>]) -> Self { Self { points, ..self } }
    pub fn tracks(self, tracks: &'a [TrackedObject<T>]) -> Self { Self { tracks, ..self } }
}
