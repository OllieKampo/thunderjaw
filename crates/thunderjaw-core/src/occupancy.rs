//! What planners and sensors ask about free space.

#[cfg(feature = "alloc")]
mod check;

#[cfg(feature = "alloc")]
pub use check::{BrokenRule, OccupancyCheck, OccupancyReport, OccupancyRule};

use crate::{Float, Point};
#[cfg(all(feature = "alloc", target_has_atomic = "ptr"))]
use alloc::sync::Arc;

/// What a map knows about a place.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "snake_case")
)]
pub enum CellState {
    /// Nothing is there.
    Free,
    /// Something is there.
    Occupied,
    /// Nobody has looked there yet, or what was seen does not agree.
    Unknown,
}

/// Free space in `D` dimensions, as the simulator knows it or as a map
/// believes it.
///
/// A planner takes anything that answers these questions, so it runs on a
/// simulated world and on a robot's own map alike. Only the first two need
/// an answer of your own. The others have one that works for every map, and
/// a map that knows better, or can tell faster, gives its own.
///
/// Touching counts as being in the way. A place that is not finite is never
/// free.
///
/// ```
/// use thunderjaw_core::{CellState, Occupancy, Point2};
///
/// /// All is free up to a wall at x = 3.
/// struct Wall;
///
/// impl Occupancy<2> for Wall {
///     fn is_free(&self, point: &Point2<f64>) -> bool {
///         point.x < 3.0 && point.iter().all(|number| number.is_finite())
///     }
///     fn is_segment_free(&self, from: &Point2<f64>, to: &Point2<f64>) -> bool {
///         self.is_free(from) && self.is_free(to)
///     }
///     // Not needed, but a robot that has a width asks for it.
///     fn clearance(&self, point: &Point2<f64>) -> Option<f64> {
///         Some(if self.is_free(point) { 3.0 - point.x } else { 0.0 })
///     }
/// }
///
/// let (start, goal) = (Point2::new(0.0, 0.0), Point2::new(4.0, 4.0));
/// assert_eq!(Wall.state(&goal), CellState::Occupied);
/// let hit = Wall.first_hit(&start, &goal).expect("the wall is between them");
/// assert!((hit - Point2::new(3.0, 3.0)).norm() < 1e-6);
///
/// // A robot 0.5 m wide can go along the wall 0.3 m away, but not 0.2 m.
/// let along = |x| Wall.is_sweep_free(&Point2::new(x, 0.0), &Point2::new(x, 9.0), 0.25);
/// assert!(along(2.7) && !along(2.8));
/// ```
///
/// A map that wraps another has to pass on all seven questions. One that it
/// forgets gets the answer that works for every map, without a word.
///
/// The seven answers have to fit together, as told at each question. An
/// `OccupancyCheck` tries a map and says where they do not.
pub trait Occupancy<const D: usize, T: Float = f64> {
    /// Whether a planner may go there.
    ///
    /// This need not be what [`state`](Self::state) says. A hopeful view of a
    /// map lets a robot into space that it still calls unknown, and a map may
    /// close a place where nothing is. Only a place that it knows to be
    /// occupied is never free.
    fn is_free(&self, point: &Point<T, D>) -> bool;

    /// Whether a planner may go straight from one place to another. Then
    /// both ends and all places between are free, and so is the way back. A
    /// way of no length is free if its place is.
    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool;

    /// What the map knows about a place.
    ///
    /// Unless a map has an answer of its own, a place that is not free is
    /// occupied, and none is unknown.
    fn state(&self, point: &Point<T, D>) -> CellState {
        match self.is_free(point) {
            true => CellState::Free,
            false => CellState::Occupied,
        }
    }

    /// How far it is to the nearest obstacle, in metres, and zero in one. An
    /// obstacle is any place that is not free, also if it is only unknown.
    ///
    /// The answer may be too small but never too large, for a planner walks
    /// that far without asking again. None means that the map cannot say how
    /// far it is, and not that the place is free or blocked. That is the
    /// answer unless a map has one of its own.
    ///
    /// A map that does say refuses no robot with a width that fits by this
    /// with 2% to spare. It refuses no way either on which this is always
    /// over 1% of the way's length.
    fn clearance(&self, point: &Point<T, D>) -> Option<T> {
        let _ = point;
        None
    }

    /// Whether a round robot can go straight from one place to another: a
    /// disc of this radius in the plane, and a ball in space.
    ///
    /// Unless a map has an answer of its own, this asks for the centre line
    /// and then walks along it by the clearance. It never refuses a way that
    /// is wide enough by the clearances that it was told. It may take one
    /// that is too narrow by a hair, 1/20,000 of the radius at the most. For
    /// a robot narrower than 1/10,000 of the way's length it can be more. A
    /// map that does not know its clearance has room for no robot with a
    /// width. A radius below zero never fits.
    fn is_sweep_free(&self, from: &Point<T, D>, to: &Point<T, D>, radius: T) -> bool {
        let long = (to - from).norm();
        let makes_sense = long.is_finite() && radius >= T::zero();
        if !makes_sense || !self.is_segment_free(from, to) {
            return false;
        }
        if radius == T::zero() {
            return true;
        }
        // Nothing is nearer than the radius and the room there is, so the
        // robot may go on by the room, and it goes on by a little more. Then
        // it overlaps an obstacle by little² / 8 radius at the most: in the
        // last half of that little the place ahead keeps the obstacle away,
        // and before it the place behind does. The second part keeps an
        // `f32` going, in which a short step on a long way is rounded away.
        let little = (radius * T::lit(0.02)).larger(long * T::lit(1e-6));
        let mut along = T::zero();
        loop {
            let at = match along < long {
                true => from.lerp(to, along / long),
                false => *to,
            };
            let room = match self.clearance(&at) {
                Some(clearance) if clearance > radius => clearance - radius,
                _ => return false,
            };
            if along >= long {
                return true;
            }
            along += room + little;
        }
    }

    /// Where the way from one place straight to another is first blocked, or
    /// none if it is free.
    ///
    /// Unless a map has an answer of its own, this halves the way until the
    /// free part and the blocked part meet, and gives a place that is past
    /// the edge by a ten-millionth of the way at the most. If the start is
    /// blocked, or an end is not finite, it is the start.
    fn first_hit(&self, from: &Point<T, D>, to: &Point<T, D>) -> Option<Point<T, D>> {
        if !(to - from).norm().is_finite() {
            return Some(*from);
        }
        if self.is_segment_free(from, to) {
            return None;
        }
        if !self.is_free(from) {
            return Some(*from);
        }
        let (mut free, mut blocked) = (T::zero(), T::one());
        // As often as an `f32` can halve it.
        for _ in 0..24 {
            let middle = (free + blocked) * T::lit(0.5);
            match self.is_segment_free(from, &from.lerp(to, middle)) {
                true => free = middle,
                false => blocked = middle,
            }
        }
        Some(from.lerp(to, blocked))
    }

    /// What it costs to pass here beyond the way itself, in metres for each
    /// metre: with a cost of 1, a metre counts as two.
    ///
    /// It is never below zero, and it is finite where a planner may go. It is
    /// zero everywhere unless a map has an answer of its own.
    fn cost(&self, point: &Point<T, D>) -> T {
        let _ = point;
        T::zero()
    }
}

/// Lets a pointer to a map answer as the map does.
macro_rules! passes_on {
    ($($(#[$when:meta])* $pointer:ty;)*) => {$(
        $(#[$when])*
        impl<const D: usize, T: Float, W: Occupancy<D, T> + ?Sized> Occupancy<D, T> for $pointer {
            fn is_free(&self, point: &Point<T, D>) -> bool {
                (**self).is_free(point)
            }
            fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool {
                (**self).is_segment_free(from, to)
            }
            fn state(&self, point: &Point<T, D>) -> CellState {
                (**self).state(point)
            }
            fn clearance(&self, point: &Point<T, D>) -> Option<T> {
                (**self).clearance(point)
            }
            fn is_sweep_free(&self, from: &Point<T, D>, to: &Point<T, D>, radius: T) -> bool {
                (**self).is_sweep_free(from, to, radius)
            }
            fn first_hit(&self, from: &Point<T, D>, to: &Point<T, D>) -> Option<Point<T, D>> {
                (**self).first_hit(from, to)
            }
            fn cost(&self, point: &Point<T, D>) -> T {
                (**self).cost(point)
            }
        }
    )*};
}

passes_on! {
    &W;
    #[cfg(feature = "alloc")]
    alloc::boxed::Box<W>;
    #[cfg(all(feature = "alloc", target_has_atomic = "ptr"))]
    Arc<W>;
}
