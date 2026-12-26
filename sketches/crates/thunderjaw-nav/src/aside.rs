use crate::{Among, Goal, Navigator, Result, Trip};
use std::cmp::Reverse;
use std::collections::BinaryHeap;
use thunderjaw_core::{Bounds, Duration, Float, Grid, Occupancy, Point2, Post, RobotId, Transform3, Vector2};

/// Two robots that meet in a door wait for each other for ever: no small move helps either. So one
/// of them goes back to where there is room, and lets the other one through.
pub(crate) struct Aside<T: Float> {
    pub trip: Trip<2, T>,
    by: RobotId,
    from: Point2<T>, // where it was in the way
    since: Duration,
}

/// How far a place is from a way.
pub(crate) fn off<T: Float>(way: &[Point2<T>], place: &Point2<T>) -> T {
    let mut least = way.first().map_or(T::INFINITY, |first| (place - first).norm());
    for two in way.windows(2) {
        let (along, to) = (two[1] - two[0], place - two[0]);
        let long = along.norm_squared();
        let far = if long > T::zero() { (to.dot(&along) / long).clamp(T::zero(), T::one()) } else { T::zero() };
        least = least.min((to - along * far).norm());
    }
    least
}

/// Another robot, in the frame of this one's map.
struct Other<T: Float> { robot: RobotId, at: Point2<T>, way: Vec<Point2<T>>, stands: bool, near: T }

impl<T: Float> Other<T> {
    fn of(post: &Post<T>, among: &Among<T>, navigator: &Navigator<2, T>) -> Self {
        let map_to_shared = among.shared_to_map.inverse();
        let own = |place: Point2<T>| map_to_shared.to_parent([place.x, place.y, T::zero()].into()).xy();
        // Nearer than this its dynamic window would not take it past us.
        let near = navigator.radius + navigator.window.as_ref().map_or(post.radius + T::lit(0.1), |window| post.radius.max(window.size) + window.room);
        let at = own(Point2::new(post.pose.translation.x, post.pose.translation.y));
        Self {
            robot: post.robot, at, stands: post.velocity.norm() < T::lit(SLOW),
            way: std::iter::once(at).chain(post.way.iter().map(|place| own(*place))).collect(),
            near,
        }
    }

    /// How far a place is from its way.
    fn off(&self, place: &Point2<T>) -> T { off(&self.way, place) }

    /// The nearest place that is out of its way, for a robot that does not push past it.
    fn beside(&self, world: &dyn Occupancy<2, T>, from: &Point2<T>, radius: T, bounds: &Bounds<2, T>) -> Option<Point2<T>> {
        let reach = Vector2::repeat(T::lit(6.0));
        let area = Bounds { low: (from - reach).coords.sup(&bounds.low.coords).into(), high: (from + reach).coords.inf(&bounds.high.coords).into() };
        let grid = Grid::over(&area, T::lit(0.1))?;
        let nearest = self.near.min((from - self.at).norm() - grid.cell);
        let mut away = vec![u32::MAX; grid.len()];
        let start = grid.index(grid.cell_at(from)?);
        away[start] = 0;
        let mut waiting = BinaryHeap::from([Reverse((0, start))]);
        while let Some(Reverse((far, cell))) = waiting.pop() {
            if far > away[cell] { continue }
            let [x, y] = grid.cell(cell);
            let here = grid.center([x, y]);
            if self.off(&here) > self.near + T::lit(0.05) { return Some(here) }
            for (dx, dy, cost) in crate::explore::STEPS {
                let next = [x.wrapping_add_signed(dx), y.wrapping_add_signed(dy)];
                if next[0] >= grid.size[0] || next[1] >= grid.size[1] || away[grid.index(next)] <= far + cost { continue }
                let there = grid.center(next);
                if (there - self.at).norm() < nearest || !world.is_sweep_free(&there, &there, radius) { continue }
                away[grid.index(next)] = far + cost;
                waiting.push(Reverse((far + cost, grid.index(next))));
            }
        }
        None
    }
}

/// Slower than this counts as standing.
pub(crate) const SLOW: f64 = 0.05; // m/s

impl<T: Float> Aside<T> {
    /// For a robot that has been held up for a while, or that stands about: the way out for another
    /// robot that stands before it and wants to pass. The one with the lower number goes first.
    pub fn from_the_way(navigator: &Navigator<2, T>, pose: &Transform3<T>, world: &dyn Occupancy<2, T>, among: &Among<T>, held: Duration, parked: bool) -> Result<Option<Self>> {
        let here = Point2::new(pose.translation.x, pose.translation.y);
        for post in among.board.others(among.me, among.now) {
            let other = Other::of(post, among, navigator);
            let patience = Duration::from_millis(if parked || other.robot < among.me { 1000 } else { 4000 });
            if held < patience || !other.stands || post.way.is_empty() || (other.at - here).norm() > T::lit(3.0) || other.off(&here) > other.near { continue }
            if let Some(place) = other.beside(world, &here, navigator.radius + navigator.room, &navigator.bounds) {
                let trip = navigator.start(Goal::at([place.x, place.y]).within(T::lit(0.1)))?;
                return Ok(Some(Self { trip, by: other.robot, from: here, since: Duration::ZERO }));
            }
        }
        Ok(None)
    }

    /// Whether the other one is through, or has had time enough.
    pub fn is_over(&mut self, among: &Among<T>, navigator: &Navigator<2, T>, dt: Duration) -> bool {
        self.since = self.since + dt;
        let other = among.board.others(among.me, among.now).find(|post| post.robot == self.by).map(|post| Other::of(post, among, navigator));
        other.is_none_or(|other| other.off(&self.from) > other.near) || self.since > Duration::from_millis(20_000)
    }
}
