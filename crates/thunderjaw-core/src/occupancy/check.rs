//! A test for maps: whether the answers of one fit together.
//!
//! No list of right answers is needed. Each rule of [`Occupancy`] ties two
//! questions together, or the same question asked twice, so a map that gets
//! one of them wrong contradicts itself. What this cannot find is a map that
//! is wrong everywhere in the same way, such as one that is a metre off.

use super::{CellState, Occupancy};
use crate::{Float, Point, Rng, Vector};
use alloc::{format, string::String, vec::Vec};
use core::fmt;

/// Tries a map at many places and says which rules of [`Occupancy`] its
/// answers break. It is meant for the tests of whoever writes a map.
///
/// ```
/// use thunderjaw_core::{Occupancy, OccupancyCheck, OccupancyRule, Point2};
///
/// /// A post with a radius of 1 m. This map looks only at the ends of a way.
/// struct Post;
///
/// impl Occupancy<2> for Post {
///     fn is_free(&self, point: &Point2<f64>) -> bool {
///         let far = point.coords.norm();
///         far > 1.0 && far.is_finite()
///     }
///     fn is_segment_free(&self, from: &Point2<f64>, to: &Point2<f64>) -> bool {
///         self.is_free(from) && self.is_free(to)
///     }
/// }
///
/// let check = OccupancyCheck::new(Point2::new(-5.0, -5.0), Point2::new(5.0, 5.0));
/// let report = check.run(&Post);
/// assert_eq!(report.broken[0].rule, OccupancyRule::Way);
/// // In a test: assert!(report.broken.is_empty(), "{report}");
/// println!("{report}");
/// ```
///
/// Two answers that part only at the very edge of an obstacle count as the
/// same, for there the rounding decides. How near that is, is the `slack`.
///
/// The default settings ask some tens of thousands of questions. The same
/// settings always ask the same ones.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OccupancyCheck<const D: usize, T: Float = f64> {
    /// The lowest corner of the area to ask about. An obstacle that no try
    /// meets is not checked, so the area should be little larger than what
    /// the map holds.
    pub low: Point<T, D>,
    /// The highest corner.
    pub high: Point<T, D>,
    /// How many places to try, and how many ways. If hardly any of the places
    /// is in an obstacle, it looks at up to ten times as many.
    pub tries: usize,
    /// How far from the edge of an obstacle an answer may be wrong, in
    /// metres. A map that measures its distances only roughly needs more.
    pub slack: T,
    /// Where the random places come from.
    pub seed: u64,
}

/// What an [`OccupancyCheck`] found.
///
/// As text it has a line for each broken rule, with an example.
#[derive(Clone, Debug, PartialEq)]
pub struct OccupancyReport {
    /// The rules that were broken, each once, in the order in which they were
    /// found.
    pub broken: Vec<BrokenRule>,
    /// How many of the places that were tried are free.
    pub free: usize,
    /// How many are not. If there are none, little was checked.
    pub blocked: usize,
}

/// A rule whose two sides did not fit together, and where.
#[derive(Clone, Debug, PartialEq)]
pub struct BrokenRule {
    /// Which rule it is.
    pub rule: OccupancyRule,
    /// How often it was broken.
    pub times: usize,
    /// The first time: what was asked and what the answers were, with every
    /// digit, so that it can be asked again.
    pub example: String,
}

/// What must hold for the answers of every map. As text, each says it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum OccupancyRule {
    /// A place that is not finite is never free, and no way to one is.
    NotFinite,
    /// A place that is known to be occupied is not free.
    State,
    /// It costs zero or more to pass a place, and a finite amount if the
    /// place is free.
    Cost,
    /// A way of no length is free if its place is, and only then.
    NoLength,
    /// A way is free only if every place on it is.
    Way,
    /// The way back is free if the way there is.
    WayBack,
    /// The clearance is a number of metres, zero or more.
    Clearance,
    /// The clearance is zero in an obstacle.
    ClearanceInside,
    /// No obstacle is nearer than the clearance.
    ClearanceTooLarge,
    /// A way or a robot is not refused where the clearance leaves room to
    /// spare.
    Room,
    /// The first hit is none if the way is free, and only then.
    Hit,
    /// The first hit is on the way, where the way is first blocked.
    HitPlace,
    /// A radius that is below zero or not finite never fits.
    Radius,
    /// A robot without a width can go where the way is free, and only there.
    NoWidth,
    /// A robot with a width goes only where no obstacle is within its radius.
    Width,
}

impl fmt::Display for OccupancyRule {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NotFinite => "a place that is not finite is never free, and no way to one is",
            Self::State => "a place that is known to be occupied is not free",
            Self::Cost => "a cost is zero or more, and finite where a place is free",
            Self::NoLength => "a way of no length is free if its place is, and only then",
            Self::Way => "a way is free only if every place on it is",
            Self::WayBack => "the way back is free if the way there is",
            Self::Clearance => "a clearance is zero or more",
            Self::ClearanceInside => "the clearance is zero in an obstacle",
            Self::ClearanceTooLarge => "no obstacle is nearer than the clearance",
            Self::Room => "what the clearance leaves room for is not refused",
            Self::Hit => "the first hit is none if the way is free, and only then",
            Self::HitPlace => "the first hit is on the way, where it is first blocked",
            Self::Radius => "a radius that is below zero or not finite never fits",
            Self::NoWidth => "without a width a robot can go where the way is free, and only there",
            Self::Width => "no obstacle is within the radius of a robot that can go",
        })
    }
}

impl fmt::Display for OccupancyReport {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (count, free, blocked) = (self.broken.len(), self.free, self.blocked);
        write!(
            f,
            "Broken rules: {count}. Free places: {free}. Blocked places: {blocked}."
        )?;
        for broken in &self.broken {
            write!(f, "\n- {broken}")?;
        }
        Ok(())
    }
}

impl fmt::Display for BrokenRule {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (rule, times, example) = (self.rule, self.times, &self.example);
        write!(f, "Broken: {rule}. Times: {times}. First: {example}.")
    }
}

impl<const D: usize, T: Float> OccupancyCheck<D, T> {
    /// A check of the area between two corners, with 1,000 tries.
    ///
    /// The slack is a millionth of how far the area reaches, from corner to
    /// corner or from the origin, and four millionths in `f32`.
    pub fn new(low: Point<T, D>, high: Point<T, D>) -> Self {
        let far = (high - low).norm();
        let far = far.larger(low.coords.norm()).larger(high.coords.norm());
        let rounding = T::default_epsilon() * T::lit(32.0);
        Self {
            low,
            high,
            tries: 1000,
            slack: far * rounding.larger(T::lit(1e-6)),
            seed: 0,
        }
    }

    /// Asks the map, and says what does not fit together.
    ///
    /// # Panics
    ///
    /// If the area or the slack is not finite, or the slack is below zero, or
    /// a corner is not where it should be.
    pub fn run<W: Occupancy<D, T> + ?Sized>(&self, map: &W) -> OccupancyReport {
        let (low, high) = (&self.low, &self.high);
        assert!(
            (0..D).all(|i| low[i] <= high[i] && (high[i] - low[i]).is_finite()),
            "the area must go from its lowest corner to its highest, not from {low:?} to {high:?}"
        );
        assert!(
            self.slack >= T::zero() && self.slack.is_finite(),
            "the slack must be finite and zero or more, not {:?}",
            self.slack
        );
        let mut run = Run {
            check: self,
            map,
            // A map that was made from the same seed has other numbers.
            rng: Rng::new(self.seed).named("occupancy check"),
            report: OccupancyReport {
                broken: Vec::new(),
                free: 0,
                blocked: 0,
            },
            open: Vec::new(),
            inside: Vec::new(),
            obstacles: Vec::new(),
            free_ways: Vec::new(),
        };
        run.try_what_is_not_finite();
        for _ in 0..self.tries {
            run.try_a_place();
        }
        // Where obstacles are few or small, most of those met none.
        for _ in 0..self.tries.saturating_mul(10) {
            if run.inside.len() >= 10 {
                break;
            }
            run.look_at_a_place();
        }
        for i in 0..self.tries {
            run.try_a_way(i);
        }
        // Last, for they need every obstacle that was found.
        run.try_the_clearances();
        run.try_the_widths();
        run.report
    }
}

/// One run of a check, and what it has found so far.
struct Run<'a, W: ?Sized, const D: usize, T: Float> {
    check: &'a OccupancyCheck<D, T>,
    map: &'a W,
    rng: Rng,
    report: OccupancyReport,
    /// Free places, each with its clearance.
    open: Vec<(Point<T, D>, T)>,
    /// Places that are blocked, and so is a hair to every side.
    inside: Vec<Point<T, D>>,
    obstacles: Vec<Obstacle<D, T>>,
    free_ways: Vec<Way<D, T>>,
}

type Way<const D: usize, T> = [Point<T, D>; 2];

/// A place in an obstacle or at its edge, and how it was found: by asking
/// for the place, or for the first hit on a way.
struct Obstacle<const D: usize, T: Float> {
    at: [T; D],
    on: Option<Way<D, T>>,
}

impl<const D: usize, T: Float> fmt::Display for Obstacle<D, T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let at = &self.at;
        match &self.on {
            None => write!(f, "`is_free` is false at {at:?}"),
            Some([from, to]) => write!(f, "`first_hit` is {at:?} from {from:?} to {to:?}"),
        }
    }
}

/// A map whose clearance is that of another, and whose other answers are the
/// ones that work for every map.
struct ByClearance<'a, W: ?Sized>(&'a W);

impl<const D: usize, T: Float, W: Occupancy<D, T> + ?Sized> Occupancy<D, T> for ByClearance<'_, W> {
    fn is_free(&self, _: &Point<T, D>) -> bool {
        true
    }
    fn is_segment_free(&self, _: &Point<T, D>, _: &Point<T, D>) -> bool {
        true
    }
    fn clearance(&self, point: &Point<T, D>) -> Option<T> {
        self.0.clearance(point)
    }
}

impl<W: Occupancy<D, T> + ?Sized, const D: usize, T: Float> Run<'_, W, D, T> {
    fn broken(&mut self, rule: OccupancyRule, example: impl FnOnce() -> String) {
        let broken = &mut self.report.broken;
        match broken.iter_mut().find(|broken| broken.rule == rule) {
            Some(broken) => broken.times += 1,
            None => broken.push(BrokenRule {
                rule,
                times: 1,
                example: example(),
            }),
        }
    }

    /// Any place in the area.
    fn place(&mut self) -> Point<T, D> {
        let (low, high) = (self.check.low, self.check.high);
        let along = |i, _| low[i] + (high[i] - low[i]) * self.rng.uniform();
        Point::from(Vector::<T, D>::from_fn(along))
    }

    /// Whether this holds for a way, and for the same way moved a little to
    /// either side along every axis. At an edge it does not, for one of those
    /// is well inside or well outside, where no answer may be wrong.
    ///
    /// It almost never does, so what is asked first should say so.
    fn holds(&self, way: &Way<D, T>, what: impl Fn(&Point<T, D>, &Point<T, D>) -> bool) -> bool {
        // Two would do straight across an edge, and the axes may be askew.
        let aside = self.check.slack * T::lit(4.0);
        what(&way[0], &way[1])
            && (0..D).all(|axis| {
                [aside, -aside].iter().all(|&by| {
                    let mut moved = *way;
                    moved[0][axis] += by;
                    moved[1][axis] += by;
                    what(&moved[0], &moved[1])
                })
            })
    }

    /// Whether a place is in an obstacle, and not just at its edge.
    fn is_inside(&self, place: &Point<T, D>) -> bool {
        self.holds(&[*place; 2], |place, _| !self.map.is_free(place))
    }

    fn try_what_is_not_finite(&mut self) {
        let map = self.map;
        let zero = T::zero();
        for axis in 0..D {
            for bad in [T::lit(f64::NAN), T::INFINITY, -T::INFINITY] {
                let here = self.place();
                let mut there = here;
                there[axis] = bad;
                // Zero, or not known.
                let is_far = map.clearance(&there).is_some_and(|far| far != zero);
                for (wrong, question) in [
                    (map.is_free(&there), "is_free"),
                    (map.state(&there) == CellState::Free, "state"),
                    (is_far, "clearance"),
                ] {
                    if wrong {
                        self.broken(OccupancyRule::NotFinite, || {
                            format!("`{question}` takes {there:?} to be free")
                        });
                    }
                }
                for [from, to] in [[here, there], [there, here], [there; 2]] {
                    for (wrong, question) in [
                        (map.is_segment_free(&from, &to), "is_segment_free"),
                        (map.first_hit(&from, &to).is_none(), "first_hit"),
                        (map.is_sweep_free(&from, &to, zero), "is_sweep_free"),
                    ] {
                        if wrong {
                            self.broken(OccupancyRule::NotFinite, || {
                                format!(
                                    "`{question}` takes the way from {from:?} to {to:?} to be free"
                                )
                            });
                        }
                    }
                }
            }
        }
    }

    /// Finds out whether some place is free.
    fn look_at_a_place(&mut self) -> (Point<T, D>, bool) {
        let place = self.place();
        let free = self.map.is_free(&place);
        match free {
            true => self.report.free += 1,
            false => self.report.blocked += 1,
        }
        if !free && self.is_inside(&place) {
            self.add_inside(place);
        }
        (place, free)
    }

    fn try_a_place(&mut self) {
        let map = self.map;
        let (place, free) = self.look_at_a_place();

        let is_open = |place: &Point<T, D>, _: &_| {
            map.state(place) == CellState::Occupied && map.is_free(place)
        };
        if free && self.holds(&[place; 2], is_open) {
            self.broken(OccupancyRule::State, || {
                format!("`is_free` is true at {place:?}, and `state` is Occupied")
            });
        }

        let cost = map.cost(&place);
        // False for NaN as well.
        let is_cost = cost >= T::zero();
        let is_closed =
            |place: &Point<T, D>, _: &_| !map.cost(place).is_finite() && map.is_free(place);
        if !is_cost || self.holds(&[place; 2], is_closed) {
            self.broken(OccupancyRule::Cost, || {
                format!("`cost` is {cost:?} at {place:?}, where `is_free` is {free}")
            });
        }

        let way_differs = |place: &Point<T, D>, _: &_| {
            map.is_segment_free(place, place) != free && map.is_free(place) == free
        };
        if self.holds(&[place; 2], way_differs) {
            self.broken(OccupancyRule::NoLength, || {
                let way = !free;
                format!("`is_free` is {free} at {place:?}, and `is_segment_free` from there to there is {way}")
            });
        }

        if free && let Some(clearance) = self.clearance(&place) {
            self.open.push((place, clearance));
        }
    }

    /// How far it is to an obstacle, if the map says so and it makes sense.
    fn clearance(&mut self, place: &Point<T, D>) -> Option<T> {
        let clearance = self.map.clearance(place)?;
        // This way around, so that NaN is wrong as well.
        if clearance >= T::zero() {
            return Some(clearance);
        }
        self.broken(OccupancyRule::Clearance, || {
            format!("`clearance` is {clearance:?} at {place:?}")
        });
        None
    }

    /// Notes a place that is in an obstacle.
    fn add_inside(&mut self, place: Point<T, D>) {
        if let Some(clearance) = self.clearance(&place)
            && clearance > self.check.slack
        {
            self.broken(OccupancyRule::ClearanceInside, || {
                format!("`clearance` is {clearance:?} at {place:?}, where `is_free` is false")
            });
        }
        self.inside.push(place);
        self.obstacles.push(Obstacle {
            at: place.into(),
            on: None,
        });
    }

    /// Any of the places that are in an obstacle.
    fn any_inside(&mut self) -> Option<Point<T, D>> {
        match self.inside.len() {
            0 => None,
            some => Some(self.inside[self.rng.below(some as u64) as usize]),
        }
    }

    /// A way through a place in an obstacle to some way beyond it, which must
    /// not be free.
    fn try_a_way_through(&mut self) -> Option<Way<D, T>> {
        let middle = self.any_inside()?;
        let from = self.place();
        let to = middle + (middle - from) * (self.rng.uniform::<T>() * T::lit(0.5));
        if self.map.is_segment_free(&from, &to) {
            self.broken(OccupancyRule::Way, || {
                format!(
                    "`is_segment_free` is true from {from:?} to {to:?}, \
                     and `is_free` is false at {middle:?}"
                )
            });
        }
        Some([from, to])
    }

    fn try_a_way(&mut self, i: usize) {
        let map = self.map;
        // A thin obstacle is easily stepped over, so there are more of these.
        for _ in 0..2 {
            self.try_a_way_through();
        }
        let mut from = self.place();
        let mut to = self.place();
        match i % 8 {
            // Through an obstacle.
            0 | 4 => [from, to] = self.try_a_way_through().unwrap_or([from, to]),
            // Out of one.
            1 => from = self.any_inside().unwrap_or(from),
            _ => {}
        }
        let way = [from, to];
        let long = (to - from).norm();
        if long <= self.check.slack {
            return;
        }

        let free = map.is_segment_free(&from, &to);
        let back_differs = |from: &_, to: &_| {
            map.is_segment_free(to, from) != free && map.is_segment_free(from, to) == free
        };
        if self.holds(&way, back_differs) {
            self.broken(OccupancyRule::WayBack, || {
                let back = !free;
                format!("`is_segment_free` is {free} from {from:?} to {to:?}, and {back} on the way back")
            });
        }

        let zero = T::zero();
        let sweep_differs = |from: &_, to: &_| {
            map.is_sweep_free(from, to, zero) != free && map.is_segment_free(from, to) == free
        };
        if self.holds(&way, sweep_differs) {
            self.broken(OccupancyRule::NoWidth, || {
                let sweep = !free;
                format!(
                    "`is_segment_free` is {free} from {from:?} to {to:?}, \
                     and `is_sweep_free` is {sweep} with a radius of 0"
                )
            });
        }

        let hit = map.first_hit(&from, &to);
        let hit_differs = |from: &_, to: &_| {
            map.is_segment_free(from, to) == free && map.first_hit(from, to).is_none() != free
        };
        if hit.is_none() != free && self.holds(&way, hit_differs) {
            self.broken(OccupancyRule::Hit, || {
                format!("`is_segment_free` is {free} from {from:?} to {to:?}, and `first_hit` is {hit:?}")
            });
        }

        if free {
            self.free_ways.push(way);
            for end in way {
                if self.is_inside(&end) {
                    self.broken(OccupancyRule::Way, || {
                        format!(
                            "`is_segment_free` is true from {from:?} to {to:?}, \
                             and `is_free` is false at {end:?}"
                        )
                    });
                }
            }
            return;
        }
        let room = long * T::lit(0.01) + self.margin();
        if ByClearance(map).is_sweep_free(&from, &to, room) {
            self.broken(OccupancyRule::Room, || {
                format!(
                    "`is_segment_free` is false from {from:?} to {to:?}, \
                     and `clearance` is more than {room:?} all along"
                )
            });
        }
        if let Some(hit) = hit {
            self.try_a_hit(way, hit);
        }
    }

    /// How much too far away an obstacle that was noted may seem to be: the
    /// six of a first hit, one for the answer there, and one for the answer
    /// that is held against it.
    fn margin(&self) -> T {
        self.check.slack * T::lit(8.0)
    }

    fn try_a_hit(&mut self, way: Way<D, T>, hit: Point<T, D>) {
        let [from, to] = way;
        let is_wrong = |from: &_, to: &_| {
            let hit = self.map.first_hit(from, to);
            hit.is_some_and(|hit| self.why_not_there(from, to, &hit).is_some())
        };
        if let Some(why) = self.why_not_there(&from, &to, &hit) {
            if self.holds(&way, is_wrong) {
                self.broken(OccupancyRule::HitPlace, || {
                    format!("`first_hit` is {hit:?} from {from:?} to {to:?}, and {why}")
                });
            }
            return;
        }
        // Where a way only grazes something, rounding decides where the first
        // hit is. There is an obstacle if the way is blocked right there, and
        // not only by a hair. The piece is long enough to be moved.
        let near_by = (to - from).normalize() * (self.check.slack * T::lit(6.0));
        let piece = [hit - near_by, hit + near_by];
        if self.holds(&piece, |from, to| !self.map.is_segment_free(from, to)) {
            self.obstacles.push(Obstacle {
                at: hit.into(),
                on: Some(way),
            });
        }
        // Random places are rarely in a small obstacle, and this is in one.
        let beyond = hit + (to - from) * T::lit(0.01);
        if self.inside.len() < 50 && self.is_inside(&beyond) {
            self.add_inside(beyond);
        }
    }

    /// What is wrong with the first hit on a way.
    fn why_not_there(
        &self,
        from: &Point<T, D>,
        to: &Point<T, D>,
        hit: &Point<T, D>,
    ) -> Option<&'static str> {
        let margin = self.margin();
        let long = (to - from).norm();
        let along = (hit - from).dot(&(to - from)) / long;
        let along = along.larger(T::zero()).smaller(long);
        let at = |along: T| from.lerp(to, along / long);
        let is_free_to = |along| self.map.is_segment_free(from, &at(along));

        // Turned around, so that a hit that is NaN is wrong as well.
        let is_on_the_way = (hit - at(along)).norm() <= margin;
        if !is_on_the_way {
            return Some("that is not on the way");
        }
        if along > margin && !is_free_to(along - margin) {
            return Some("the way is blocked before that");
        }
        if is_free_to((along + margin).smaller(long)) {
            return Some("the way is free to beyond that");
        }
        None
    }

    fn try_the_clearances(&mut self) {
        for (place, clearance) in core::mem::take(&mut self.open) {
            let from = place.into();
            let apart = |obstacle: &Obstacle<D, T>| squared(&obstacle.at, &from);
            let Some((obstacle, far)) = nearest(&self.obstacles, apart) else {
                return;
            };
            if clearance > far + self.margin() {
                let example = format!(
                    "`clearance` is {clearance:?} at {place:?}, and {obstacle}, which is {far:?} away"
                );
                self.broken(OccupancyRule::ClearanceTooLarge, || example);
            }
        }
    }

    fn try_the_widths(&mut self) {
        let map = self.map;
        let margin = self.margin();
        let ways = core::mem::take(&mut self.free_ways);
        for (i, [from, to]) in ways.into_iter().enumerate() {
            let bad = [T::lit(f64::NAN), T::INFINITY, -T::one()][i % 3];
            if map.is_sweep_free(&from, &to, bad) {
                self.broken(OccupancyRule::Radius, || {
                    format!(
                        "`is_sweep_free` is true from {from:?} to {to:?} with a radius of {bad:?}"
                    )
                });
            }
            let (start, end) = (from.into(), to.into());
            let apart = |obstacle: &Obstacle<D, T>| from_way(&start, &end, &obstacle.at);
            let Some((obstacle, far)) = nearest(&self.obstacles, apart) else {
                continue;
            };
            let wide = far * T::lit(1.02) + margin * T::lit(2.0);
            if map.is_sweep_free(&from, &to, wide) {
                let example = format!(
                    "`is_sweep_free` is true from {from:?} to {to:?} with a radius of {wide:?}, \
                     and {obstacle}, which is {far:?} from the way"
                );
                self.broken(OccupancyRule::Width, || example);
            }
            // This one fits, unless there is something that was not found.
            let narrow = far * T::lit(0.9);
            let room = narrow * T::lit(1.02) + margin;
            if !map.is_sweep_free(&from, &to, narrow)
                && ByClearance(map).is_sweep_free(&from, &to, room)
            {
                self.broken(OccupancyRule::Room, || {
                    format!(
                        "`is_sweep_free` is false from {from:?} to {to:?} with a radius of \
                         {narrow:?}, and `clearance` is more than {room:?} all along"
                    )
                });
            }
        }
    }
}

/// The nearest obstacle and how far it is, by a function for the square of
/// that.
fn nearest<const D: usize, T: Float>(
    obstacles: &[Obstacle<D, T>],
    squared: impl Fn(&Obstacle<D, T>) -> T,
) -> Option<(&Obstacle<D, T>, T)> {
    let all = obstacles
        .iter()
        .map(|obstacle| (obstacle, squared(obstacle)));
    let nearest = all.reduce(|a, b| if b.1 < a.1 { b } else { a });
    nearest.map(|(obstacle, squared)| (obstacle, squared.sqrt()))
}

/// The square of the distance between two places. On plain numbers, for it
/// is asked a million times, and nalgebra is slow in a debug build.
fn squared<const D: usize, T: Float>(a: &[T; D], b: &[T; D]) -> T {
    let mut sum = T::zero();
    for i in 0..D {
        let off = a[i] - b[i];
        sum += off * off;
    }
    sum
}

/// The square of the distance of a place from a way.
fn from_way<const D: usize, T: Float>(from: &[T; D], to: &[T; D], place: &[T; D]) -> T {
    let (mut dot, mut long) = (T::zero(), T::zero());
    for i in 0..D {
        let along = to[i] - from[i];
        dot += (place[i] - from[i]) * along;
        long += along * along;
    }
    let share = (dot / long).larger(T::zero()).smaller(T::one());
    let mut on_way = *from;
    for i in 0..D {
        on_way[i] += (to[i] - from[i]) * share;
    }
    squared(&on_way, place)
}
