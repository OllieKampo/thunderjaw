use super::{anywhere, begin, enough_neighbours};
use crate::near::Near;
use crate::plan::{way, Again, Budget, NoPlan, Outcome, Plan, Planner, Request, Route, SearchStats, Step, Why};
use crate::waiting::Waiting;
use std::collections::BinaryHeap;
use thunderjaw_core::{Bounds, Float, Occupancy, Point, Rng};

/// Scatters places, joins each to its neighbours, and searches the roads between them.
/// Kavraki, Švestka, Latombe and Overmars (1996).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default))]
pub struct Prm {
    pub samples: u32,
    pub seed: u64,
}

impl Default for Prm {
    fn default() -> Self { Self { samples: 2000, seed: 0 } }
}

/// The roads through one world, built once. It is a planner itself, for any number of robots and
/// goals.
#[derive(Clone)]
pub struct Roadmap<const D: usize, T: Float = f64> {
    bounds: Bounds<D, T>,
    near: Near<D, T>,
    roads: Vec<Vec<Road<T>>>,
    clear: Vec<T>,
    detail: T, // m, how finely the world's cost is looked up
    seed: u64,
    pub built: SearchStats,
}

#[derive(Clone, Copy)]
struct Road<T> { to: u32, way: T, open: bool }

impl Prm {
    /// The bounds have to hold every start and goal that will be asked for. A budget that ends
    /// early leaves fewer places.
    pub fn build<const D: usize, T: Float>(
        &self, bounds: &Bounds<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>),
    ) -> (Roadmap<D, T>, Option<Why>) {
        let mut rng = Rng::new(self.seed);
        let across = (bounds.high - bounds.low).norm();
        let mut map = Roadmap { bounds: *bounds, near: Near::new(), roads: vec![], clear: vec![], detail: across * T::lit(0.005), seed: self.seed, built: SearchStats::default() };
        let mut ended = None;
        for _ in 0..self.samples {
            ended = budget.over(map.built.opened);
            if ended.is_some() { break }
            map.built.opened += 1;
            let place = anywhere(bounds, &mut rng);
            map.built.asked += 1;
            let clear = world.clearance(&place);
            if clear.map_or(world.is_free(&place), |clear| clear > T::zero()) {
                map.near.add(place);
                map.clear.push(clear.unwrap_or(T::zero()));
            }
        }
        map.roads = vec![vec![]; map.near.len()];
        let count = enough_neighbours::<D, T>(map.near.len()) + 1; // the nearest is the place itself
        let mut near = vec![];
        for from in 0..map.near.len() as u32 {
            let place = map.near.points[from as usize];
            map.near.nearest_few(&place, count, &mut near);
            for (far, to) in near.iter().copied() {
                if to == from || map.roads[to as usize].iter().any(|road| road.to == from) { continue }
                if map.sees(&place, map.clear[from as usize], far, to, world) {
                    let there = map.near.points[to as usize];
                    let way = way(&place, &there, map.detail, world);
                    map.roads[from as usize].push(Road { to, way, open: true });
                    map.roads[to as usize].push(Road { to: from, way, open: true });
                    watch(Step { at: there, from: place });
                }
            }
        }
        (map, ended)
    }
}

impl<const D: usize, T: Float> Roadmap<D, T> {
    fn sees(&mut self, from: &Point<T, D>, clear: T, far: T, to: u32, world: &dyn Occupancy<D, T>) -> bool {
        if far < clear || far < self.clear[to as usize] { return true }
        self.built.asked += 1;
        world.is_segment_free(from, &self.near.points[to as usize])
    }

    /// Closes the roads that a change has blocked, and opens those that are free again. No new
    /// roads are built.
    pub fn update(&mut self, changed: &[Bounds<D, T>], world: &dyn Occupancy<D, T>) {
        for from in 0..self.roads.len() {
            for area in changed { self.clear[from] = self.clear[from].min(area.distance(&self.near.points[from])) }
            for road in &mut self.roads[from] {
                let (a, b) = (&self.near.points[from], &self.near.points[road.to as usize]);
                if changed.iter().any(|area| area.may_meet(a, b)) {
                    road.open = world.is_segment_free(a, b);
                    road.way = way(a, b, self.detail, world);
                }
            }
        }
    }

    pub fn len(&self) -> usize { self.near.len() }
    pub fn is_empty(&self) -> bool { self.len() == 0 }
    /// Every open road, once, for drawing.
    pub fn roads(&self) -> impl Iterator<Item = [Point<T, D>; 2]> {
        let all = self.roads.iter().enumerate().flat_map(|(from, roads)| roads.iter().map(move |road| (from as u32, road)));
        all.filter(|(from, road)| road.open && *from < road.to).map(|(from, road)| [from, road.to].map(|i| self.near.points[i as usize]))
    }
}

impl<const D: usize, T: Float> Planner<D, T> for Roadmap<D, T> {
    fn plan_watched(
        &self, request: &Request<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T> {
        let aim = match begin(request, self.seed, world) { Ok(aim) => aim, Err(done) => return done };
        let mut stats = SearchStats { opened: 0, asked: 2 };
        // The start and the goal are two more places, joined to their neighbours for this search.
        let (start, goal) = (self.len() as u32, self.len() as u32 + 1);
        let point = |node: u32| if node == start { request.start } else if node == goal { aim } else { self.near.points[node as usize] };
        let mut join = |place: &Point<T, D>| {
            let mut near = vec![];
            self.near.nearest_few(place, enough_neighbours::<D, T>(self.len()), &mut near);
            near.retain(|(far, to)| {
                stats.asked += 1;
                *far < self.clear[*to as usize] || world.is_segment_free(place, &self.near.points[*to as usize])
            });
            near.into_iter().map(|(_, to)| (to, way(place, &self.near.points[to as usize], self.detail, world))).collect::<Vec<_>>()
        };
        let (mut first, last) = (join(&request.start), join(&aim));
        stats.asked += 1;
        if world.is_segment_free(&request.start, &aim) { first.push((goal, way(&request.start, &aim, self.detail, world))) }

        let mut best = vec![(T::INFINITY, start); self.len() + 2]; // the cost to each node, and the one before it
        let mut waiting = BinaryHeap::new();
        best[start as usize].0 = T::zero();
        waiting.push(Waiting { promise: T::zero(), come: T::zero(), node: start });
        let mut nearest = ((aim - request.start).norm(), start);
        let trace = |best: &[(T, u32)], mut at: u32, stats| {
            let cost = best[at as usize].0;
            let mut points = vec![point(at)];
            while at != start { at = best[at as usize].1; points.push(point(at)) }
            points.reverse();
            Plan::new(&request.bounds, points, cost, stats)
        };
        let why = loop {
            // Places run out before the ways do, so nobody can say that there is none.
            let Some(next) = waiting.pop() else { break Why::Budget };
            let at = next.node;
            if next.come != best[at as usize].0 { continue }
            let left = (aim - point(at)).norm();
            if at == goal || (request.goal - point(at)).norm() <= request.tolerance { return Ok(trace(&best, at, stats)) }
            if let Some(why) = budget.over(stats.opened) { break why }
            stats.opened += 1;
            if at != start { watch(Step { at: point(at), from: point(best[at as usize].1) }) }
            if left < nearest.0 { nearest = (left, at) }
            let roads: Vec<(u32, T)> = if at == start { first.clone() } else {
                let roads = self.roads[at as usize].iter().filter(|road| road.open).map(|road| (road.to, road.way));
                roads.chain(last.iter().filter(|(node, _)| *node == at).map(|(_, way)| (goal, *way))).collect()
            };
            for (to, way) in roads {
                let cost = next.come + way;
                if cost < best[to as usize].0 {
                    best[to as usize] = (cost, at);
                    let left = ((request.goal - point(to)).norm() - request.tolerance).max(T::zero());
                    waiting.push(Waiting { promise: cost + left, come: cost, node: to });
                }
            }
        };
        Err(NoPlan { why, toward: (nearest.1 != start).then(|| trace(&best, nearest.1, stats)), stats })
    }

    fn route(&self) -> Box<dyn Route<D, T> + Send> { Box::new(Again(self.clone())) }
}

impl<const D: usize, T: Float> Planner<D, T> for Prm {
    fn plan_watched(
        &self, request: &Request<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T> {
        Kept { settings: *self, map: None }.replan_watched(request, &[], world, budget, watch)
    }

    /// Keeps the roadmap for the next search, also when the goal is another one.
    fn route(&self) -> Box<dyn Route<D, T> + Send> { Box::new(Kept { settings: *self, map: None }) }
}

struct Kept<const D: usize, T: Float> {
    settings: Prm,
    map: Option<Roadmap<D, T>>,
}

impl<const D: usize, T: Float> Route<D, T> for Kept<D, T> {
    fn replan_watched(
        &mut self, request: &Request<D, T>, changed: &[Bounds<D, T>], world: &dyn Occupancy<D, T>, budget: &Budget<'_>,
        watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T> {
        let mut spent = SearchStats::default();
        // First of all the changes, which nobody will tell again.
        if let Some(map) = &mut self.map { map.update(changed, world) }
        // A roadmap is not built for a start or a goal that is blocked.
        if let Err(done) = begin(request, self.settings.seed, world) { return done }
        match &mut self.map {
            Some(map) if map.bounds == request.bounds => {}
            map => {
                let (built, ended) = self.settings.build(&request.bounds, world, budget, watch);
                spent = built.built;
                if let Some(why) = ended { return Err(NoPlan { why, toward: None, stats: spent }) }
                *map = Some(built);
            }
        }
        let left = Budget { nodes: budget.nodes - spent.opened, ..*budget };
        let add = |stats: &mut SearchStats| { stats.opened += spent.opened; stats.asked += spent.asked };
        let mut outcome = self.map.as_ref().unwrap().plan_watched(request, world, &left, watch);
        match &mut outcome { Ok(plan) => add(&mut plan.stats), Err(no) => add(&mut no.stats) }
        outcome
    }
}
