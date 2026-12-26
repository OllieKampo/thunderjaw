use super::lattice::{Lattice, Pages, by_moves, no};
use crate::plan::{Budget, Outcome, Plan, Planner, Request, Route, SearchStats, Step, Why};
use crate::waiting::Waiting;
use std::collections::BinaryHeap;
use thunderjaw_core::{Bounds, Float, Occupancy, Point};

/// The same path as A*, searched from the goal, so that most of the search still holds when the
/// robot has moved on or the map has changed. Koenig and Likhachev (2002).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default, bound = ""))]
pub struct DStarLite<T: Float = f64> {
    pub cell: T, // m
}

impl<T: Float> Default for DStarLite<T> {
    fn default() -> Self { Self { cell: T::lit(0.1) } }
}

impl<const D: usize, T: Float> Planner<D, T> for DStarLite<T> {
    fn plan_watched(
        &self, request: &Request<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T> {
        Kept { cell: self.cell, search: None }.replan_watched(request, &[], world, budget, watch)
    }

    fn route(&self) -> Box<dyn Route<D, T> + Send> { Box::new(Kept { cell: self.cell, search: None }) }
}

struct Kept<const D: usize, T: Float> {
    cell: T,
    search: Option<Search<D, T>>,
}

struct Search<const D: usize, T: Float> {
    request: Request<D, T>, // of the last call
    lattice: Lattice<D, T>,
    goals: Vec<(u32, T)>,
    nodes: Pages<Node<T>>,
    waiting: BinaryHeap<Waiting<T>>,
    /// How far the robot has moved since the first call. Added to new promises, so that the old
    /// ones need not be sorted again.
    moved: T,
}

#[derive(Clone, Copy)]
struct Node<T> {
    /// The way to the goal, as it was when the node was last opened.
    left: T,
    /// The same, by what the nodes beside it say now. A node waits while the two differ.
    now: T,
    next: u32,        // the one of them that is on that way, or `GOAL`
    waits: Option<T>, // the promise it waits with
}

const GOAL: u32 = u32::MAX;

impl<const D: usize, T: Float> Route<D, T> for Kept<D, T> {
    fn replan_watched(
        &mut self, request: &Request<D, T>, changed: &[Bounds<D, T>], world: &dyn Occupancy<D, T>, budget: &Budget<'_>,
        watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T> {
        let mut stats = SearchStats { opened: 0, asked: 1 };
        // What has changed is taken in even when the robot stands somewhere it cannot plan from.
        self.search = self.search.take().and_then(|search| search.still_good(request, changed, world));
        let start = &request.start;
        if !request.bounds.contains(start) || !world.is_free(start) { return Err(no(Why::StartBlocked, stats)) }
        if (request.goal - start).norm() <= request.tolerance { return Ok(Plan::new(&request.bounds, vec![*start], T::zero(), stats)) }
        if self.search.is_none() { self.search = Some(Search::new(request, world, self.cell)?) }
        self.search.as_mut().unwrap().run(world, budget, watch, &mut stats)
    }
}

impl<const D: usize, T: Float> Search<D, T> {
    fn new(request: &Request<D, T>, world: &dyn Occupancy<D, T>, cell: T) -> Result<Self, crate::NoPlan<D, T>> {
        let mut lattice = Lattice::new(request, cell)?;
        let goals = lattice.goals(request, world).map_err(|why| no(why, SearchStats { opened: 0, asked: lattice.asked }))?;
        let nodes = Pages::new(lattice.grid.len(), Node { left: T::INFINITY, now: T::INFINITY, next: GOAL, waits: None });
        let mut search = Self { request: *request, lattice, goals, nodes, waiting: BinaryHeap::new(), moved: T::zero() };
        for (node, way) in search.goals.clone() {
            search.nodes.get_mut(node).now = way;
            search.sort(node);
        }
        Ok(search)
    }

    /// Takes in what has changed. Nothing is left if the goal is another one, or if something
    /// has changed around it.
    fn still_good(mut self, request: &Request<D, T>, changed: &[Bounds<D, T>], world: &dyn Occupancy<D, T>) -> Option<Self> {
        let same = Request { start: request.start, ..self.request } == *request;
        let near = |area: &Bounds<D, T>| area.grown(self.lattice.reach + request.tolerance).contains(&request.goal);
        if !same || changed.iter().any(near) { return None }
        self.moved += by_moves(&(request.start - self.request.start));
        self.request.start = request.start;

        let grid = self.lattice.grid;
        let near = changed.iter().flat_map(|area| grid.cells_in(&area.grown(self.lattice.reach)));
        let mut cells: Vec<u32> = near.map(|cell| grid.index(cell) as u32).collect();
        cells.sort_unstable();
        cells.dedup();
        for node in &cells { self.lattice.forget(*node) }
        for node in &cells { self.look_again(*node, world) }
        Some(self)
    }

    fn run(
        &mut self, world: &dyn Occupancy<D, T>, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>), stats: &mut SearchStats,
    ) -> Outcome<D, T> {
        let request = self.request;
        let asked = self.lattice.asked;
        let around = self.lattice.around(&request.start, world);
        let direct = self.lattice.direct(&request, world);
        let why = loop {
            if around.is_empty() && direct.is_none() { break Why::NoPath }
            // The best way from the robot, if nothing that still waits can make it better.
            let best = around.iter().map(|(node, way)| (*way + self.nodes.get(*node).left, *node));
            let best = best.fold((T::INFINITY, u32::MAX), |a, b| if b.0 < a.0 { b } else { a });
            while self.waiting.peek().is_some_and(|w| self.nodes.get(w.node).waits != Some(w.promise)) { self.waiting.pop(); }
            let top = self.waiting.peek().filter(|top| top.promise <= best.0.min(direct.unwrap_or(T::INFINITY)) + self.moved);
            let Some(&Waiting { promise, node: at, .. }) = top else {
                stats.asked += self.lattice.asked - asked;
                match direct {
                    Some(way) if way <= best.0 => return Ok(Plan::new(&request.bounds, vec![request.start, request.goal], way, *stats)),
                    _ if best.1 == u32::MAX => break Why::NoPath,
                    _ => return Ok(self.plan(best.1, best.0, *stats)),
                }
            };
            if let Some(why) = budget.over(stats.opened) { break why }
            self.waiting.pop();
            let node = self.nodes.get(at);
            self.nodes.get_mut(at).waits = None;
            if promise < self.promise(at) {
                self.sort(at); // the robot has moved, and this one can wait longer
                continue;
            }
            stats.opened += 1;
            watch(Step { at: self.lattice.point(at), from: self.point(node.next) });
            if node.left > node.now {
                self.nodes.get_mut(at).left = node.now;
            } else {
                // The way it had is gone. Everything that led through it has to look again.
                self.nodes.get_mut(at).left = T::INFINITY;
                self.look_again(at, world);
            }
            self.tell(at, node.left, world);
        };
        stats.asked += self.lattice.asked - asked;
        Err(no(why, *stats))
    }

    /// Passes a node's new value on to the nodes beside it.
    fn tell(&mut self, at: u32, before: T, world: &dyn Occupancy<D, T>) {
        let left = self.nodes.get(at).left;
        let open = self.lattice.open(at, world);
        for by in 0..self.lattice.moves.len() {
            if open >> by & 1 == 0 { continue }
            let to = self.lattice.after(at, by);
            let way = self.way(at, to, by, world);
            let now = self.nodes.get(to).now;
            if way + left < now {
                let node = self.nodes.get_mut(to);
                (node.now, node.next) = (way + left, at);
                self.sort(to);
            } else if now == way + before && before < left {
                self.look_again(to, world);
            }
        }
    }

    /// Works out a node's way to the goal from the nodes beside it.
    fn look_again(&mut self, at: u32, world: &dyn Occupancy<D, T>) {
        let open = self.lattice.open(at, world);
        let mut now = self.goals.iter().find(|(goal, _)| *goal == at).map_or(T::INFINITY, |(_, way)| *way);
        let mut next = GOAL;
        for by in 0..self.lattice.moves.len() {
            if open >> by & 1 == 0 { continue }
            let to = self.lattice.after(at, by);
            let way = self.way(at, to, by, world) + self.nodes.get(to).left;
            if way < now { (now, next) = (way, to) }
        }
        let node = self.nodes.get_mut(at);
        (node.now, node.next) = (now, next);
        self.sort(at);
    }

    fn way(&mut self, at: u32, to: u32, by: usize, world: &dyn Occupancy<D, T>) -> T {
        self.lattice.moves[by].length * (T::one() + (self.lattice.cost(at, world) + self.lattice.cost(to, world)) * T::lit(0.5))
    }

    /// The least that a way through a node may cost, rounded down. Without obstacles a great many
    /// nodes promise the same but for the last digit, and only as equals do they go in the order
    /// that `sort` relies on.
    fn promise(&self, at: u32) -> T {
        let node = self.nodes.get(at);
        let to_robot = self.lattice.at_least(&self.request.start, &self.lattice.point(at), T::zero());
        let unit = self.lattice.grid.cell * T::lit(1.0 / 16.0);
        ((node.left.min(node.now) + to_robot + self.moved) / unit).floor() * unit
    }

    /// Puts a node in the queue, or takes it out if it is settled.
    fn sort(&mut self, at: u32) {
        let node = self.nodes.get(at);
        let waits = (node.left != node.now).then(|| self.promise(at));
        self.nodes.get_mut(at).waits = waits;
        // Of two equal ones the nearer to the goal goes first here, so that what has come loose
        // is found before it is built on.
        if let Some(promise) = waits { self.waiting.push(Waiting { promise, come: -node.left.min(node.now), node: at }) }
    }

    fn point(&self, node: u32) -> Point<T, D> { if node == GOAL { self.request.goal } else { self.lattice.point(node) } }

    fn plan(&self, first: u32, cost: T, stats: SearchStats) -> Plan<D, T> {
        let mut points = vec![self.request.start, self.lattice.point(first)];
        let mut at = first;
        while self.nodes.get(at).next != GOAL {
            at = self.nodes.get(at).next;
            points.push(self.lattice.point(at));
        }
        // With a tolerance the path may end on a cell beside the goal.
        if self.goals.iter().any(|(goal, way)| *goal == at && *way > T::zero()) { points.push(self.request.goal) }
        Plan::new(&self.request.bounds, points, cost, stats)
    }
}
