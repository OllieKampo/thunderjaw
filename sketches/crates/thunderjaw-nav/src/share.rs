use std::collections::{BTreeMap, BTreeSet};
use thunderjaw_core::{Bounds, CellState, Duration, Float, LaserScan, Matrix, Occupancy, Point2, Post, RobotId, Tile, Time, TrackId, TrackedObject, Transform3};

/// What the robots of a group know of each other: where each one is, where it is going to look,
/// and what it has seen. Robots in one program share one board. Otherwise each has its own, and
/// `thunderjaw-link` or anything else carries the posts between them.
#[derive(Clone, Debug, PartialEq)]
pub struct FrontierBoard<T: Float = f64> {
    /// A robot that has been silent for longer is taken to be switched off. Its claim is free
    /// again, but what it has seen stays seen.
    pub keep: Duration,
    posts: Vec<Post<T>>, // one for each robot, with all its tiles
    fresh: BTreeSet<(RobotId, [i32; 2])>, // tiles that `news` has not given out yet
}

impl<T: Float> Default for FrontierBoard<T> {
    fn default() -> Self { Self { keep: Duration::from_millis(10_000), posts: vec![], fresh: BTreeSet::new() } }
}

impl<T: Float> FrontierBoard<T> {
    pub fn put(&mut self, mut post: Post<T>) {
        self.fresh.extend(post.tiles.iter().map(|tile| (post.robot, tile.at)));
        match self.posts.iter_mut().find(|old| old.robot == post.robot) {
            Some(old) => old.merge(post),
            None => { post.tiles.sort_by_key(|tile| tile.at); self.posts.push(post) }
        }
    }

    /// What this robot has to tell the others: its last post, with the tiles that have changed since
    /// the last call. A few times a second is enough, over a link or a radio.
    pub fn news(&mut self, me: RobotId) -> Option<Post<T>> {
        let post = self.posts.iter().find(|post| post.robot == me)?;
        let tiles = post.tiles.iter().filter(|tile| self.fresh.remove(&(me, tile.at))).cloned().collect();
        Some(Post { tiles, robot: me, time: post.time, pose: post.pose, velocity: post.velocity, radius: post.radius, way: post.way.clone(), claim: post.claim })
    }

    /// The last post of every robot, with all that it has seen. A robot that joins needs these.
    pub fn posts(&self) -> &[Post<T>] { &self.posts }

    /// The last posts of the other robots that are still there.
    pub fn others(&self, me: RobotId, now: Time) -> impl Iterator<Item = &Post<T>> {
        self.posts.iter().filter(move |post| post.robot != me && now - post.time <= self.keep)
    }

    /// The other robots as things that move, for a `DynamicWindow` to steer round. A robot says
    /// itself where it is, so no detector and no tracker are needed.
    pub fn tracks(&self, me: RobotId, now: Time) -> Vec<TrackedObject<T>> {
        self.others(me, now).map(|post| TrackedObject {
            id: TrackId(u32::from(post.robot.0)),
            position: (post.pose.translation + post.velocity * (now - post.time).as_secs::<T>()).into(),
            velocity: post.velocity,
            covariance: Matrix::<T, 6, 6>::zeros(),
        }).collect()
    }

    /// Takes the beams that end on another robot out of a scan, so that no map takes it for a wall.
    /// `sensor` is where the lidar is, in the frame that the robots share.
    pub fn without_robots(&self, scan: &mut LaserScan<T>, sensor: &Transform3<T>, me: RobotId, now: Time) {
        let others: Vec<_> = self.others(me, now).map(|post| (post.radius + T::lit(0.15), post.pose.translation + post.velocity * (now - post.time).as_secs::<T>())).collect();
        for beam in 0..scan.ranges.len() {
            let (sin, cos) = scan.angle(beam).sin_cos();
            let range = scan.ranges[beam];
            if !range.is_finite() { continue }
            let end = sensor.to_parent([cos * range, sin * range, T::zero()].into());
            if others.iter().any(|(near, at)| (end.coords - at).xy().norm() < *near) { scan.ranges[beam] = T::lit(f64::NAN) }
        }
    }

    /// What the robots have seen of a place, all but this one. One that has seen something there
    /// counts for more than one that has not.
    pub fn seen_by_others(&self, me: Option<RobotId>, place: &Point2<T>) -> CellState {
        let square = Tile::square(place);
        let mut seen = CellState::Unknown;
        for post in self.posts.iter().filter(|post| Some(post.robot) != me) {
            match post.seen(square) {
                CellState::Occupied => return CellState::Occupied,
                CellState::Free => seen = CellState::Free,
                CellState::Unknown => {}
            }
        }
        seen
    }
}

/// The part of a robot's own map that it has told the others about.
#[derive(Clone, Debug, Default)]
pub(crate) struct Drawn { tiles: BTreeMap<[i32; 2], (bool, Tile)> } // and whether it has changed since

impl Drawn {
    /// Draws an area anew, as the map shows it now.
    pub fn draw<T: Float>(&mut self, known: &dyn Occupancy<2, T>, area: &Bounds<2, T>, shared_to_map: &Transform3<T>) {
        let map_to_shared = shared_to_map.inverse();
        let to = |by: &Transform3<T>, x: T, y: T| by.to_parent([x, y, T::zero()].into()).xy();
        let ([low_x, low_y], [high_x, high_y]) = (area.low.into(), area.high.into());
        let corners = [(low_x, low_y), (low_x, high_y), (high_x, low_y), (high_x, high_y)].map(|(x, y)| Tile::square(&to(shared_to_map, x, y)));
        let range = |axis: usize| corners.iter().map(|c| c[axis]).min().unwrap_or(0)..=corners.iter().map(|c| c[axis]).max().unwrap_or(0);
        let quarter = T::lit(Tile::SQUARE / 4.0);
        for y in range(1) {
            for x in range(0) {
                let middle = Tile::middle::<T>([x, y]);
                let places = [(-quarter, -quarter), (-quarter, quarter), (quarter, -quarter), (quarter, quarter)];
                let states = places.map(|(dx, dy)| known.state(&to(&map_to_shared, middle.x + dx, middle.y + dy)));
                let count = |state| states.iter().filter(|s| **s == state).count();
                let state = if count(CellState::Occupied) > 0 { CellState::Occupied } else if count(CellState::Free) > 1 { CellState::Free } else { continue };
                self.set([x, y], state);
            }
        }
    }

    pub fn set(&mut self, square: [i32; 2], state: CellState) {
        let at = Tile::of(square);
        let (changed, tile) = self.tiles.entry(at).or_insert_with(|| (true, Tile::new(at)));
        *changed |= tile.set(square, state);
    }

    pub fn news(&mut self) -> Vec<Tile> {
        self.tiles.values_mut().filter_map(|(changed, tile)| std::mem::take(changed).then(|| tile.clone())).collect()
    }
}
