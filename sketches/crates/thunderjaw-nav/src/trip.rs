use crate::Goal;
use thunderjaw_control::Following;
use thunderjaw_core::{Vector3, Bounds, Duration, Float, Path, Transform3, VelocityCommand};
use thunderjaw_planning::{Route, Why};

/// One robot on its way to one goal: everything that changes while it drives.
pub struct Trip<const D: usize = 2, T: Float = f64> {
    pub(crate) goal: Goal<D, T>,
    pub(crate) state: State,
    /// What the planner remembers. It is away while a search runs.
    pub(crate) route: Option<Box<dyn Route<D, T> + Send>>,
    pub(crate) way: Option<Following<T>>,
    pub(crate) pose: Transform3<T>, // as last told
    pub(crate) order: VelocityCommand<T>,
    pub(crate) changed: Vec<Bounds<D, T>>, // since the last search began
    pub(crate) since: Duration,            // the same
    pub(crate) at_once: bool,              // the next search should not wait
    pub(crate) unchecked: bool,            // the world has changed since the way was looked for
    pub(crate) forget: bool,               // what the planner remembers can no longer be trusted
    pub(crate) no_way: Option<Why>,        // what the last search said
    pub(crate) still: Duration,            // how long the robot has been where it is
    pub(crate) stood: Transform3<T>,       // and where that is
    pub(crate) searches: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No way has been looked for yet, or the first search still runs.
    Searching,
    Driving,
    /// Something stands in the way, and no other way is known. It drives up to it and waits.
    Blocked,
    /// At the goal, turning to the heading that was asked for.
    Turning,
    Arrived,
    Failed(Failure),
}

/// Why a robot gave up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Failure {
    /// The last search said this, and nothing had changed when its patience ran out.
    NoWay(Why),
    /// It knew a way and was told to drive, but did not move.
    Stuck,
}

/// How a trip is going, for a person or a program to watch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Status<T: Float = f64> {
    pub state: State,
    pub left: T,                // m, along the path
    pub time: Option<Duration>, // to the end of the path, at the speeds it asks for
    pub off: T,                 // m, from the path
    pub searches: u32,
}

impl State {
    pub fn is_over(self) -> bool { matches!(self, Self::Arrived | Self::Failed(_)) }
}

impl<const D: usize, T: Float> Trip<D, T> {
    pub fn goal(&self) -> &Goal<D, T> { &self.goal }
    pub fn state(&self) -> State { self.state }
    /// The path that is being driven, for drawing.
    pub fn path(&self) -> Option<&Path<T>> { self.way.as_ref().map(Following::path) }

    /// The next five metres of it, in steps of 20 cm or more. Nothing when the trip is over.
    pub fn ahead(&self) -> Vec<Vector3<T>> {
        let Some(way) = self.way.as_ref().filter(|_| !self.state.is_over()) else { return vec![] };
        let mut places = crate::navigator::rest(way, way.done() + T::lit(5.0));
        let end = places.pop();
        let mut last = None;
        places.retain(|place| { let far = last.is_none_or(|last: Vector3<T>| (place - last).norm() > T::lit(0.2)); if far { last = Some(*place) } far });
        places.extend(end);
        places
    }

    pub fn status(&self) -> Status<T> {
        let way = self.way.as_ref().filter(|_| !self.state.is_over());
        Status {
            state: self.state,
            left: way.map_or(T::zero(), Following::left),
            time: way.and_then(time_left),
            off: way.map_or(T::zero(), Following::off),
            searches: self.searches,
        }
    }
}

/// How long the rest of a path takes.
fn time_left<T: Float>(way: &Following<T>) -> Option<Duration> {
    let (path, mut far, mut time) = (way.path(), T::zero(), T::zero());
    for (two, speeds) in path.poses.windows(2).zip(path.speeds.as_ref()?.windows(2)) {
        let long = (two[1].translation - two[0].translation).norm();
        far += long;
        let left = (far - way.done()).min(long);
        if left > T::zero() { time += left * T::lit(2.0) / (speeds[0] + speeds[1]) }
    }
    time.is_finite().then(|| Duration::from_secs(time.to_f64()))
}
