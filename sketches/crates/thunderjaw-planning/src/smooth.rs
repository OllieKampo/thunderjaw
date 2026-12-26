use crate::plan::{path, way, Plan};
use crate::sample::in_ball;
use crate::SpeedLimits;
use thunderjaw_core::{Float, Occupancy, Path, Point, Rng, Vector};

/// Makes a planner's path one that a robot drives quickly: short, with few turns, and a wide
/// curve at each. It changes the path at random, a little at a time, and keeps what is quicker
/// and still free. The shortcuts are those of Geraerts and Overmars (2007).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default, bound = ""))]
pub struct Smooth<T: Float = f64> {
    /// How many changes are tried.
    pub tries: u32,
    pub seed: u64,
    /// How far before a turn its curve may begin at most, and how far after it end.
    pub curve: T, // m
    pub spacing: T, // m, between the poses in a curve
}

impl<T: Float> Default for Smooth<T> {
    fn default() -> Self { Self { tries: 500, seed: 0, curve: T::lit(2.0), spacing: T::lit(0.05) } }
}

/// The places where a path turns, and what is known about them.
#[derive(Clone)]
struct Turns<const D: usize, T: Float> {
    points: Vec<Point<T, D>>,
    legs: Vec<Option<T>>,  // what the way from each point to the next costs, once it is known to be free
    sizes: Vec<Option<T>>, // how large the curve at each point is, once that is free too
    moving: T,             // how fast the robot is at the first one
}

impl<T: Float> Smooth<T> {
    pub fn path<const D: usize>(&self, plan: &Plan<D, T>, limits: &SpeedLimits<T>, world: &dyn Occupancy<D, T>) -> Path<T> {
        self.path_from(T::zero(), plan, limits, world)
    }

    /// The same for a robot that already moves along the first leg of the plan, at this speed. The
    /// path sets out in that direction, and its first turn comes no sooner than the robot can
    /// slow down for it, unless the plan leaves no such room.
    pub fn path_from<const D: usize>(&self, moving: T, plan: &Plan<D, T>, limits: &SpeedLimits<T>, world: &dyn Occupancy<D, T>) -> Path<T> {
        let mut rng = Rng::new(self.seed);
        let count = plan.points.len();
        if count < 3 { return plan.path() }
        let mut now = Turns { points: plan.points.clone(), legs: vec![None; count - 1], sizes: vec![None; count], moving };
        let mut best = self.settle(&mut now, T::INFINITY, limits, world, true).unwrap();
        let ahead = (now.points[1] - now.points[0]).normalize();
        for _ in 0..self.tries {
            let last = now.points.len() - 1;
            if last < 2 { break }
            // The points from `low` up to `high` make place for new ones.
            let (low, high, new) = if moving > T::zero() && rng.happens(0.1) {
                // The first turn, sooner or later. A moving robot is in a hurry to know.
                (1, 2, vec![now.points[0] + (now.points[1] - now.points[0]) * (rng.uniform::<T>() * T::lit(1.5))])
            } else if rng.happens(0.3) {
                let long = now.points.windows(2).fold(T::zero(), |sum, two| sum + (two[1] - two[0]).norm());
                let (a, b) = (rng.uniform::<T>() * long, rng.uniform::<T>() * long);
                let ((i, from), (k, to)) = (along(&now.points, a.min(b)), along(&now.points, a.max(b)));
                if i == k { continue }
                (i + 1, k + 1, vec![from, to])
            } else {
                let i = 1 + rng.below(last as u64 - 1) as usize;
                let one = rng.happens(0.5) || i + 1 == last;
                let at = if one { now.points[i] } else { now.points[i].lerp(&now.points[i + 1], T::lit(0.5)) };
                let far = rng.uniform::<T>();
                let by: Vector<T, D> = in_ball(&mut rng);
                let end = if one { i + 1 } else { i + 2 };
                (i, end, if rng.happens(0.1) { vec![] } else { vec![at + by * (far * far * self.curve)] })
            };
            if !new.iter().all(|point| plan.bounds.contains(point)) { continue }
            let mut other = now.clone();
            let count = new.len();
            other.points.splice(low..high, new);
            let first = other.points[1] - other.points[0];
            if moving > T::zero() && first.dot(&ahead) < first.norm() * T::lit(1.0 - 1e-6) { continue }
            other.legs.splice(low - 1..high, vec![None; count + 1]);
            other.sizes.splice(low..high, vec![None; count]);
            other.sizes[low - 1] = None;
            other.sizes[low + count] = None;
            if let Some(time) = self.settle(&mut other, best, limits, world, false) { (now, best) = (other, time) }
        }
        self.draw(&now)
    }

    /// Finds the largest free curve for every turn that has none yet, and says how long the path
    /// takes. Nothing if that is not under `best`, or a leg is blocked.
    fn settle<const D: usize>(&self, turns: &mut Turns<D, T>, best: T, limits: &SpeedLimits<T>, world: &dyn Occupancy<D, T>, known: bool) -> Option<T> {
        let last = turns.points.len() - 1;
        // First as if everything were free, which costs no question.
        let legs: Vec<_> = turns.points.windows(2).map(|two| two[1] - two[0]).collect();
        let long: Vec<T> = legs.iter().map(|leg| leg.norm()).collect();
        if long.iter().any(|long| *long == T::zero()) { return None }
        let most = |i: usize| self.curve.min(long[i - 1] * T::lit(0.5)).min(long[i] * T::lit(0.5));
        // The curves at both ends of a leg may leave half of it.
        let moving = turns.moving;
        let delay = |i: usize, size: T| {
            let (before, after) = (legs[i - 1] * T::lit(0.5), legs[i] * T::lit(0.5));
            let took = limits.delay(&before, &after, size);
            if i > 1 || moving == T::zero() { return took }
            // Every metre per second too much at the first turn counts as ten seconds.
            took + limits.too_fast(moving, long[0], &before, &after, size) * T::lit(10.0)
        };
        let hope = |i: usize| delay(i, most(i)).min(delay(i, T::zero()));
        let mut time = T::zero();
        for (known, long) in turns.legs.iter().zip(&long) { time += known.unwrap_or(*long) / limits.top }
        for i in 1..last { time += turns.sizes[i].map_or_else(|| hope(i), |size| delay(i, size)) }
        if time >= best { return None }
        for ((leg, two), long) in turns.legs.iter_mut().zip(turns.points.windows(2)).zip(&long) {
            if leg.is_some() { continue }
            if !known && !world.is_segment_free(&two[0], &two[1]) { return None }
            let cost = way(&two[0], &two[1], self.spacing * T::lit(2.0), world);
            time += (cost - *long) / limits.top;
            *leg = Some(cost);
            if time >= best { return None }
        }
        for i in 1..last {
            if turns.sizes[i].is_some() { continue }
            let (mut size, sharp, hoped) = (most(i), delay(i, T::zero()), hope(i));
            loop {
                let took = delay(i, size);
                if took >= sharp { size = T::zero(); break }
                if time - hoped + took >= best { return None }
                // A few points are enough to see most of what is in the way.
                let curve = |parts| curve(&turns.points[i], &(legs[i - 1] / long[i - 1]), &(legs[i] / long[i]), size, parts);
                if is_free(&curve(4), world) && is_free(&curve(self.parts(size)), world) { break }
                size *= T::lit(0.7);
            }
            time += delay(i, size) - hoped;
            if time >= best { return None }
            turns.sizes[i] = Some(size);
        }
        Some(time)
    }

    fn parts(&self, size: T) -> u32 { (size / self.spacing * T::lit(2.0)).ceil().to_f64().max(8.0) as u32 }

    fn draw<const D: usize>(&self, turns: &Turns<D, T>) -> Path<T> {
        let points = &turns.points;
        let last = points.len() - 1;
        let legs: Vec<_> = points.windows(2).map(|two| (two[1] - two[0]).normalize()).collect();
        let mut way = vec![points[0]];
        for i in 1..last {
            match turns.sizes[i].filter(|size| *size > T::zero()) {
                Some(size) => way.extend(curve(&points[i], &legs[i - 1], &legs[i], size, self.parts(size))),
                None => way.push(points[i]),
            }
        }
        way.push(points[last]);
        // Two curves that meet in the middle of a leg end in the same place, but for the rounding.
        way.dedup_by(|b, a| (*b - *a).norm() < self.spacing * T::lit(1e-3));
        path(&way)
    }
}

fn is_free<const D: usize, T: Float>(curve: &[Point<T, D>], world: &dyn Occupancy<D, T>) -> bool {
    curve.windows(2).all(|two| world.is_segment_free(&two[0], &two[1]))
}

/// A Bézier curve of the fifth degree inside a turn. Its bend grows from nothing and fades to
/// nothing, so a robot never has to jerk its wheel, because three of its handles lie on each leg.
/// With these places its sharpest bend is within a fifth of that of a circle that touches both
/// legs at the same distance.
fn curve<const D: usize, T: Float>(turn: &Point<T, D>, before: &Vector<T, D>, after: &Vector<T, D>, size: T, parts: u32) -> Vec<Point<T, D>> {
    let half = (before + after).norm() * T::lit(0.5); // the cosine of half the turn
    let inner = T::lit(0.85) - T::lit(0.6) * half;
    let handles = [-size, -size * T::lit(0.85), -size * inner, size * inner, size * T::lit(0.85), size];
    let handles: [_; 6] = std::array::from_fn(|i| if i < 3 { before * handles[i] } else { after * handles[i] });
    let place = |i: u32| {
        let s = T::lit(f64::from(i) / f64::from(parts));
        let mut left = handles;
        for level in (0..5).rev() {
            for k in 0..=level { left[k] = left[k].lerp(&left[k + 1], s) } // de Casteljau
        }
        turn + left[0]
    };
    (0..=parts).map(place).collect()
}

/// The place so many metres along, and the leg that it is on.
fn along<const D: usize, T: Float>(points: &[Point<T, D>], mut far: T) -> (usize, Point<T, D>) {
    for (i, two) in points.windows(2).enumerate() {
        let leg = (two[1] - two[0]).norm();
        if far <= leg { return (i, if leg > T::zero() { two[0].lerp(&two[1], far / leg) } else { two[0] }) }
        far -= leg;
    }
    (points.len() - 2, points[points.len() - 1])
}
