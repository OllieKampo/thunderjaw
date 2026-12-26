use std::cell::RefCell;
use crate::share::Drawn;
use crate::{Around, Error, FrontierBoard, Goal, Navigator, Result, State, Trip};
use thunderjaw_core::{CellState, Claim, Duration, Float, Grid, Occupancy, Point2, Post, RobotId, Tile, Time, TrackedObject, Transform3, Vector2, Vector3, VelocityCommand};

/// Sends a robot to where its map ends, again and again, until there is nowhere left to look.
/// As with the navigator it holds settings only, and what changes is in an `Outing`.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Explorer<T: Float = f64> {
    /// The map is looked at in cells of this size, which should be the map's own.
    pub cell: T, // m
    /// A frontier shorter than this is left for the end, and alone unless much lies behind it.
    pub least: T, // m
    /// Behind a frontier lies an unknown square at least this wide. The slits that a lidar leaves
    /// between its beams are narrower.
    pub deep: T, // m
    /// An opening between two walls is at least this wide. In a narrower one the wall goes on, and
    /// the beams of the lidar were too far apart to show it.
    pub gap: T, // m
    /// How far a robot looks past a place that is too tight for it. What is still unknown right
    /// before it from this near will stay so, such as the inside of a wall.
    pub arm: T, // m
    /// How many metres of way it is worth to look where no other robot is going. Right beside
    /// the place of another it counts in full, and 10 m away no more.
    pub spread: T, // m
    /// How often it asks again whether another frontier is better by now.
    pub refresh: Duration,
}

impl<T: Float> Default for Explorer<T> {
    fn default() -> Self {
        Self { cell: T::lit(0.05), least: T::lit(0.3), deep: T::lit(0.5), gap: T::lit(1.0), arm: T::lit(1.0), spread: T::lit(5.0), refresh: Duration::from_millis(1000) }
    }
}

/// An edge between what a map knows to be free and what nobody has seen.
#[derive(Clone, Debug, PartialEq)]
pub struct Frontier<T: Float = f64> {
    /// Its cells, on the free side.
    pub cells: Vec<Point2<T>>,
    pub long: T, // m, about
    /// The cell in the middle of them.
    pub middle: Point2<T>,
    /// The nearest place to it where the robot has room, and how far that is to drive.
    pub from: Point2<T>,
    pub away: T, // m
}

impl<T: Float> Frontier<T> {
    /// Whether two frontiers, of two looks or of two robots, are the same place.
    pub fn touches(&self, other: &Self, within: T) -> bool {
        self.cells.iter().any(|a| other.cells.iter().any(|b| (a - b).norm() < within))
    }
}

/// One robot on its way through an unknown place.
pub struct Outing<T: Float = f64> {
    pub(crate) trip: Option<Trip<2, T>>,
    pub(crate) target: Option<Frontier<T>>,
    pub(crate) frontiers: Vec<Frontier<T>>,
    pub(crate) hopeless: Vec<Point2<T>>, // where the navigator could not get to
    pub(crate) been: Vec<Point2<T>>,     // a step apart
    pub(crate) since: Duration,
    pub(crate) nothing: Duration, // how long there has been nowhere to go
    pub(crate) done: bool,
    pub(crate) drawn: Drawn, // for the others, in the frame that they share
}

/// The robots that a robot explores with.
pub struct Among<'a, T: Float = f64> {
    pub board: &'a mut FrontierBoard<T>,
    pub me: RobotId,
    pub now: Time, // on the clock that all of them share
    /// Where the origin of this robot's map lies in the frame that all of them share.
    pub shared_to_map: Transform3<T>,
}

impl<T: Float> Outing<T> {
    /// Nothing is left that the robot could get to. In a group that can change again, when another
    /// robot opens up more than it can look at alone.
    pub fn is_done(&self) -> bool { self.done }
    /// As the last look at the map found them, the nearest first.
    pub fn frontiers(&self) -> &[Frontier<T>] { &self.frontiers }
    pub fn target(&self) -> Option<&Frontier<T>> { self.target.as_ref() }
    pub fn trip(&self) -> Option<&Trip<2, T>> { self.trip.as_ref() }
}

impl<T: Float> Among<'_, T> {
    /// The other robots, in the frame of this one's map, and what else moves there.
    pub(crate) fn tracks(&self, more: &[TrackedObject<T>]) -> Vec<TrackedObject<T>> {
        let map_to_shared = self.shared_to_map.inverse();
        let mut tracks = self.board.tracks(self.me, self.now);
        for track in &mut tracks {
            (track.position, track.velocity) = (map_to_shared.to_parent(track.position), map_to_shared.direction_to_parent(track.velocity));
        }
        tracks.extend_from_slice(more);
        tracks
    }

    /// Puts this robot's own post on the board.
    pub(crate) fn tell(&mut self, pose: &Transform3<T>, order: &VelocityCommand<T>, radius: T, trip: Option<&Trip<2, T>>, target: Option<&Frontier<T>>, tiles: Vec<Tile>) {
        let shared = &self.shared_to_map;
        let flat = |x: T, y: T| shared.to_parent([x, y, T::zero()].into()).xy();
        self.board.put(Post {
            robot: self.me,
            time: self.now,
            pose: *shared * *pose,
            velocity: shared.direction_to_parent(pose.direction_to_parent(Vector3::new(order.forward, order.sideways, order.up))),
            radius,
            way: trip.map_or(vec![], |trip| trip.ahead().into_iter().map(|place| flat(place.x, place.y)).collect()),
            claim: target.map(|target| Claim { place: flat(target.middle.x, target.middle.y), away: target.away }),
            tiles,
        });
    }
}

impl<T: Float> Explorer<T> {
    pub fn start(&self) -> Outing<T> {
        Outing { trip: None, target: None, frontiers: vec![], hopeless: vec![], been: vec![], since: Duration::ZERO, nothing: Duration::ZERO, done: false, drawn: Drawn::default() }
    }

    /// All frontiers that a robot of this radius can get to and look over, the nearest first.
    /// `known` says what is unknown, and `room` how near the walls are. `old` is given a cell and
    /// the middle of an unknown square beside it, and says if that is nothing to go for all the same.
    pub fn frontiers(&self, known: &dyn Occupancy<2, T>, room: &dyn Occupancy<2, T>, grid: &Grid<2, T>, radius: T, from: &Point2<T>, old: &dyn Fn(&Point2<T>, &Point2<T>) -> bool) -> Vec<Frontier<T>> {
        let mut all = self.edges(known, room, grid, radius, from, old);
        all.retain(|frontier| frontier.long >= self.least);
        all
    }

    /// The same, however short they are.
    fn edges(&self, known: &dyn Occupancy<2, T>, room: &dyn Occupancy<2, T>, grid: &Grid<2, T>, radius: T, from: &Point2<T>, old: &dyn Fn(&Point2<T>, &Point2<T>) -> bool) -> Vec<Frontier<T>> {
        let Some(start) = grid.cell_at(from) else { return vec![] };
        let [wide, high] = grid.size;
        const FAR: u32 = u32::MAX;
        let radius = radius.max(T::zero());
        let mut away = vec![FAR; grid.len()]; // in fifths of a cell
        let mut parent = vec![FAR; grid.len()]; // the last cell with room on the way to one without
        let mut edge = vec![false; grid.len()];
        let mut edges = vec![];
        // Both maps are asked once for each cell.
        let mut told: Vec<Option<(CellState, bool)>> = vec![None; grid.len()];
        let mut ask = |cell: usize| *told[cell].get_or_insert_with(|| {
            let center = grid.center(grid.cell(cell));
            let state = known.state(&center);
            (state, state == CellState::Free && room.clearance(&center).is_none_or(|far| far > radius))
        });
        let start = grid.index(start);
        let tight = !ask(start).1; // too near to something, as a robot is that somebody has walked up to
        // A way of 5 to the side and 7 across is right to 8 % at worst, and whole numbers can wait
        // in a ring of short lists instead of in a heap.
        let mut waiting: [Vec<u32>; 8] = Default::default();
        away[start] = 0;
        waiting[0].push(start as u32);
        let arm = (self.arm / self.cell).to_f64() as u32 * 5;
        let (mut at, mut empty) = (0u32, 0);
        while empty < 8 {
            let Some(cell) = waiting[at as usize % 8].pop() else { (at, empty) = (at + 1, empty + 1); continue };
            empty = 0;
            let cell = cell as usize;
            if away[cell] != at { continue }
            let own = if cell == start || ask(cell).1 { cell as u32 } else { parent[cell] };
            parent[cell] = own;
            if own != cell as u32 && at - away[own as usize] >= arm { continue }
            let (x, y) = (cell % wide, cell / wide);
            for (dx, dy, cost) in STEPS {
                let (x, y) = (x.wrapping_add_signed(dx), y.wrapping_add_signed(dy));
                if x >= wide || y >= high { continue }
                let next = y * wide + x;
                if away[next] <= at + cost { continue }
                let (state, roomy) = ask(next);
                match state {
                    CellState::Free => {}
                    CellState::Occupied => continue,
                    CellState::Unknown => {
                        if cost == 5 && !edge[cell] && self.is_open(known, &grid.center([x, y]), dx, dy, self.deep, old) {
                            edge[cell] = true;
                            edges.push(cell);
                        }
                        continue;
                    }
                }
                // Out of a tight place there is no way on, only a look, unless it stands there already.
                if own != cell as u32 && !(tight && own == start as u32) && roomy { continue }
                away[next] = at + cost;
                parent[next] = own;
                waiting[(at + cost) as usize % 8].push(next as u32);
            }
        }
        // Edges a short way apart are one frontier, since far from the robot its beams lie apart too.
        let apart = (self.deep / self.cell).round().to_f64().max(1.0) as isize;
        let mut all = vec![];
        for &first in &edges {
            if !std::mem::replace(&mut edge[first], false) { continue }
            let mut cells = vec![first];
            let mut next = 0;
            while next < cells.len() {
                let (x, y) = (cells[next] % wide, cells[next] / wide);
                next += 1;
                for y in y.saturating_add_signed(-apart)..=y.saturating_add_signed(apart).min(high - 1) {
                    for x in x.saturating_add_signed(-apart)..=x.saturating_add_signed(apart).min(wide - 1) {
                        if std::mem::replace(&mut edge[y * wide + x], false) { cells.push(y * wide + x) }
                    }
                }
            }
            let long = T::lit(cells.len() as f64) * grid.cell;
            // A look past a tight place is for frontiers that it cannot drive up to.
            let nearest = cells.iter().copied().min_by_key(|&cell| (parent[cell] != cell as u32, away[cell], cell)).expect("it has cells");
            let from = parent[nearest] as usize;
            let cells: Vec<_> = cells.iter().map(|&cell| grid.center(grid.cell(cell))).collect();
            let mean = cells.iter().fold(Vector2::zeros(), |sum, cell| sum + cell.coords) / T::lit(cells.len() as f64);
            let off = |cell: &Point2<T>| (cell.coords - mean).norm_squared().to_f64();
            all.push(Frontier {
                middle: *cells.iter().min_by(|a, b| off(a).total_cmp(&off(b))).expect("it has cells"),
                cells,
                long,
                from: grid.center(grid.cell(from)),
                away: T::lit(f64::from(away[from]) / 5.0) * grid.cell,
            });
        }
        all.sort_by(|a, b| a.away.to_f64().total_cmp(&b.away.to_f64()));
        all
    }

    /// One step of everything: looks where the map ends, sends the navigator there and drives.
    /// `known` is the map, which says what is unknown. The world in `around` takes that to be free.
    pub fn step(&self, outing: &mut Outing<T>, navigator: &Navigator<2, T>, pose: &Transform3<T>, known: &dyn Occupancy<2, T>, around: &Around<2, T>, dt: Duration) -> Result<VelocityCommand<T>> {
        self.go(outing, navigator, pose, known, around, None, dt)
    }

    /// The same for one robot of several. It keeps out of the others' way, leaves them the places
    /// that they have claimed or seen, and puts its own post on the board.
    #[allow(clippy::too_many_arguments)]
    pub fn step_among(&self, outing: &mut Outing<T>, navigator: &Navigator<2, T>, pose: &Transform3<T>, known: &dyn Occupancy<2, T>, around: &Around<2, T>, mut among: Among<T>, dt: Duration) -> Result<VelocityCommand<T>> {
        let tracks = among.tracks(around.tracks);
        for area in around.changed { outing.drawn.draw(known, area, &among.shared_to_map) }
        let order = self.go(outing, navigator, pose, known, &around.tracks(&tracks), Some(&among), dt)?;
        // The map is the large part, and once with every look is often enough.
        let tiles = if outing.since == Duration::ZERO { outing.drawn.news() } else { vec![] };
        among.tell(pose, &order, navigator.radius, outing.trip.as_ref(), outing.target.as_ref(), tiles);
        Ok(order)
    }

    #[allow(clippy::too_many_arguments)]
    fn go(&self, outing: &mut Outing<T>, navigator: &Navigator<2, T>, pose: &Transform3<T>, known: &dyn Occupancy<2, T>, around: &Around<2, T>, among: Option<&Among<T>>, dt: Duration) -> Result<VelocityCommand<T>> {
        outing.since = outing.since + dt;
        let here = pose.translation.xy();
        if outing.been.last().is_none_or(|last| (last.coords - here).norm() > T::lit(0.25)) { outing.been.push(here.into()) }
        let known = &Together { own: known, among };
        if self.is_due(outing, known, around, among.is_some()) { self.look(outing, navigator, pose, known, around.world, among)? }
        match &mut outing.trip {
            Some(trip) => navigator.step(trip, pose, around, dt),
            None => Ok(VelocityCommand::default()),
        }
    }

    /// Whether it has to look for frontiers again.
    fn is_due(&self, outing: &Outing<T>, known: &Together<T>, around: &Around<2, T>, in_group: bool) -> bool {
        if outing.done && !in_group { return false }
        let Some(trip) = &outing.trip else { return outing.been.len() == 1 && outing.nothing == Duration::ZERO || outing.since >= self.refresh };
        if outing.since >= self.refresh || matches!(trip.state(), State::Failed(_)) { return true }
        // Before it has to slow down for a place, it looks whether that is still where to go.
        if outing.since >= Duration::from_millis(200) && trip.status().left < T::lit(0.7) { return true }
        // From afar a robot sees most of what it was sent to look at, and need not go there.
        !around.changed.is_empty() && outing.target.as_ref().is_some_and(|target| !self.is_left(target, known, &self.old(&outing.been, known)))
    }

    /// Whether enough of a frontier still is one.
    fn is_left(&self, frontier: &Frontier<T>, known: &dyn Occupancy<2, T>, old: &dyn Fn(&Point2<T>, &Point2<T>) -> bool) -> bool {
        self.left_of(frontier, self.deep, known, old) >= if frontier.long < self.least { self.cell } else { self.least }
    }

    /// How much of a frontier has an unknown square of this width behind it.
    fn left_of(&self, frontier: &Frontier<T>, deep: T, known: &dyn Occupancy<2, T>, old: &dyn Fn(&Point2<T>, &Point2<T>) -> bool) -> T {
        let beside = |cell: &Point2<T>, (dx, dy, _): (isize, isize, u32)| {
            let next = Point2::new(cell.x + T::lit(dx as f64) * self.cell, cell.y + T::lit(dy as f64) * self.cell);
            self.is_open(known, &next, dx, dy, deep, old)
        };
        T::lit(frontier.cells.iter().filter(|cell| STEPS[..4].iter().any(|step| beside(cell, *step))).count() as f64) * self.cell
    }

    /// Whether an unknown square has this cell as a corner, and goes on in this direction.
    fn is_open(&self, known: &dyn Occupancy<2, T>, cell: &Point2<T>, dx: isize, dy: isize, deep: T, old: &dyn Fn(&Point2<T>, &Point2<T>) -> bool) -> bool {
        let wide = (deep / self.cell).round().to_f64().max(1.0) as i32;
        let (dx, dy) = (T::lit(dx as f64) * self.cell, T::lit(dy as f64) * self.cell);
        let place = |on: f64, off: f64| Point2::new(cell.x + dx * T::lit(on) - dy * T::lit(off), cell.y + dy * T::lit(on) + dx * T::lit(off));
        let middle = f64::from(wide - 1) * 0.5;
        [1.0, -1.0].into_iter().any(|side| {
            (0..wide * wide).all(|i| known.state(&place(f64::from(i / wide), f64::from(i % wide) * side)) == CellState::Unknown)
                && !old(&place(-1.0, 0.0), &place(middle, middle * side))
        }) && !self.is_between(known, &place(-1.0, 0.0))
    }

    /// Whether a cell lies between two occupied ones that have no room for an opening between them.
    fn is_between(&self, known: &dyn Occupancy<2, T>, cell: &Point2<T>) -> bool {
        let far = (self.gap / self.cell).round().to_f64() as i32;
        let mut nearest = [f64::INFINITY; 16]; // in each direction
        let mut look = |from: i32, to: i32| {
            for (x, y) in (-to..=to).flat_map(|y| (-to..=to).map(move |x| (x, y))) {
                let away = f64::from(x * x + y * y);
                if away <= f64::from(from * from) || away > f64::from(to * to) { continue }
                if known.state(&Point2::new(cell.x + T::lit(f64::from(x)) * self.cell, cell.y + T::lit(f64::from(y)) * self.cell)) != CellState::Occupied { continue }
                let way = (T::lit(f64::from(y)).atan2(T::lit(f64::from(x))).to_f64() * 16.0 / std::f64::consts::TAU).round() as i32;
                let way = &mut nearest[way.rem_euclid(16) as usize];
                *way = way.min(away.sqrt());
            }
            nearest
        };
        // One of the two is no further than half the gap.
        if look(0, far / 2).iter().all(|away| away.is_infinite()) { return false }
        let nearest = look(far / 2, far);
        (0..16).any(|i| [7, 8, 9].iter().any(|across| nearest[i] + nearest[(i + across) % 16] <= f64::from(far)))
    }

    /// Whether an unknown place is nothing to go for, because the robot has had the cell beside it
    /// right before it.
    fn old<'a>(&'a self, been: &'a [Point2<T>], known: &'a dyn Occupancy<2, T>) -> impl Fn(&Point2<T>, &Point2<T>) -> bool + 'a {
        move |cell, _| been.iter().any(|been| (been - cell).norm() < self.arm && known.is_segment_free(been, cell))
    }

    fn look(&self, outing: &mut Outing<T>, navigator: &Navigator<2, T>, pose: &Transform3<T>, known: &Together<T>, room: &dyn Occupancy<2, T>, among: Option<&Among<T>>) -> Result<()> {
        outing.since = Duration::ZERO;
        let here = Point2::new(pose.translation.x, pose.translation.y);
        if !(here.x.is_finite() && here.y.is_finite()) { return Err(Error::NotFinite) }
        let Some(grid) = Grid::over(&navigator.bounds, self.cell) else { return Err(Error::NotFinite) };
        // What another robot need not look at either, because this one has been right before it.
        let looked = RefCell::new(vec![]);
        let by_now = self.old(&outing.been, known);
        let old = |cell: &Point2<T>, place: &Point2<T>| by_now(cell, place) && { looked.borrow_mut().push(*place); true };
        // A place that the navigator did not get to, or that shows nothing new once it is there.
        let missed = match (&outing.trip, &outing.target) {
            (Some(trip), Some(target)) if trip.state().is_over() && self.is_left(target, known, &old) => Some(target.from),
            _ => None,
        };
        let edges = self.edges(known, &Roomy { own: room, known, radius: navigator.radius + navigator.room }, &grid, navigator.radius + navigator.room, &here, &old);
        if let Some(among) = among {
            for place in looked.into_inner() {
                let place = among.shared_to_map.to_parent([place.x, place.y, T::zero()].into()).xy();
                outing.drawn.set(Tile::square(&place), CellState::Occupied);
            }
        }
        outing.hopeless.extend(missed);
        let near = |a: &Point2<T>, b: &Point2<T>| (a - b).norm() < T::lit(0.3);
        let others = Others::of(among);
        let price = |frontier: &Frontier<T>| (frontier.away + self.spread * others.crowd(&frontier.middle)).to_f64();
        let pick = |from: &[Frontier<T>]| {
            let open = from.iter().filter(|frontier| !outing.hopeless.iter().any(|place| near(place, &frontier.from)) && !others.have(frontier));
            open.min_by(|a, b| price(a).total_cmp(&price(b))).cloned()
        };
        // From across a room a door may show through a few beams only, and what lies behind it as a
        // few short edges. So once nothing better is left it looks at those too, if a good deal of
        // unknown space lies behind them.
        let (long, mut short): (Vec<_>, Vec<_>) = edges.into_iter().partition(|frontier| frontier.long >= self.least);
        short.retain(|frontier| self.left_of(frontier, self.deep * T::lit(3.0), known, &by_now) > T::zero());
        let (best, frontiers) = match pick(&long) { None => (pick(&short), short), best => (best, long) };
        outing.frontiers = frontiers;
        match &best {
            None => {
                // The first scans show little, so it looks a few times before it is sure.
                outing.nothing = outing.nothing + self.refresh;
                (outing.trip, outing.done) = (None, !others.are_busy && outing.nothing.as_secs::<T>() >= T::lit(3.0));
            }
            Some(best) => {
                (outing.nothing, outing.done) = (Duration::ZERO, false);
                let goal = Goal::at([best.from.x, best.from.y]).within(T::lit(0.2));
                match &mut outing.trip {
                    Some(trip) if !trip.state().is_over() => if !near(&trip.goal().place, &goal.place) { navigator.redirect(trip, goal)? },
                    trip => *trip = Some(navigator.start(goal)?),
                }
            }
        }
        outing.target = best;
        Ok(())
    }
}

/// The robot's own map, and where that says nothing, what others have seen there.
struct Together<'a, T: Float> { own: &'a dyn Occupancy<2, T>, among: Option<&'a Among<'a, T>> }

impl<T: Float> Together<'_, T> {
    fn others(&self, place: &Point2<T>) -> CellState {
        let Some(among) = self.among else { return CellState::Unknown };
        let place = among.shared_to_map.to_parent([place.x, place.y, T::zero()].into()).xy();
        among.board.seen_by_others(Some(among.me), &place)
    }
}

impl<T: Float> Occupancy<2, T> for Together<'_, T> {
    fn is_free(&self, place: &Point2<T>) -> bool { self.state(place) == CellState::Free }
    fn state(&self, place: &Point2<T>) -> CellState {
        match self.own.state(place) { CellState::Unknown => self.others(place), state => state }
    }
    fn is_segment_free(&self, from: &Point2<T>, to: &Point2<T>) -> bool { self.own.is_segment_free(from, to) }
    fn first_hit(&self, from: &Point2<T>, to: &Point2<T>) -> Option<Point2<T>> { self.own.first_hit(from, to) }
}

/// How much room a robot has, with the walls that only others have seen. Their squares say no more
/// than that something is there, so a few places around are asked.
struct Roomy<'a, T: Float> { own: &'a dyn Occupancy<2, T>, known: &'a Together<'a, T>, radius: T }

impl<T: Float> Occupancy<2, T> for Roomy<'_, T> {
    fn is_free(&self, place: &Point2<T>) -> bool { self.own.is_free(place) }
    fn is_segment_free(&self, from: &Point2<T>, to: &Point2<T>) -> bool { self.own.is_segment_free(from, to) }
    fn first_hit(&self, from: &Point2<T>, to: &Point2<T>) -> Option<Point2<T>> { self.own.first_hit(from, to) }
    fn clearance(&self, place: &Point2<T>) -> Option<T> {
        let own = self.own.clearance(place);
        if self.known.among.is_none() || own.is_some_and(|own| own <= self.radius) || self.known.own.state(place) != CellState::Unknown { return own }
        let near = [0.5, 1.0].into_iter().any(|far| STEPS.iter().any(|&(dx, dy, long)| {
            let far = self.radius * T::lit(far * 5.0 / f64::from(long));
            self.known.others(&Point2::new(place.x + T::lit(dx as f64) * far, place.y + T::lit(dy as f64) * far)) == CellState::Occupied
        }));
        if near { Some(T::zero()) } else { own }
    }
}

/// Where the other robots are going, in the frame of this robot's map.
struct Others<T: Float> { claims: Vec<(RobotId, Claim<T>)>, me: RobotId, are_busy: bool }

impl<T: Float> Others<T> {
    fn of(among: Option<&Among<T>>) -> Self {
        let Some(among) = among else { return Self { claims: vec![], me: RobotId(0), are_busy: false } };
        let map_to_shared = among.shared_to_map.inverse();
        let own = |claim: &Claim<T>| Claim { place: map_to_shared.to_parent([claim.place.x, claim.place.y, T::zero()].into()).xy(), ..*claim };
        let claims: Vec<_> = among.board.others(among.me, among.now).filter_map(|post| Some((post.robot, own(post.claim.as_ref()?)))).collect();
        Self { me: among.me, are_busy: !claims.is_empty(), claims }
    }

    /// Whether another robot is on its way to this frontier and is the one that should go there: the
    /// nearer one, or the one with the lower number.
    fn have(&self, frontier: &Frontier<T>) -> bool {
        self.claims.iter().any(|(robot, claim)| {
            let same = frontier.cells.iter().any(|cell| (cell - claim.place).norm() < T::lit(0.5));
            same && (claim.away.to_f64(), *robot) < (frontier.away.to_f64(), self.me)
        })
    }

    /// From nobody near (0) to right beside the place where another robot is going (1).
    fn crowd(&self, place: &Point2<T>) -> T {
        let near = |claim: &Claim<T>| (T::one() - (claim.place - place).norm() / T::lit(10.0)).max(T::zero());
        self.claims.iter().fold(T::zero(), |sum, (_, claim)| sum + near(claim))
    }
}

pub(crate) const STEPS: [(isize, isize, u32); 8] = [(1, 0, 5), (-1, 0, 5), (0, 1, 5), (0, -1, 5), (1, 1, 7), (-1, 1, 7), (1, -1, 7), (-1, -1, 7)];
