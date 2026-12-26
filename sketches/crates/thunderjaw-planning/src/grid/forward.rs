use super::lattice::{Lattice, Pages, no};
use crate::waiting::Waiting;
use crate::{Budget, NoPlan, Outcome, Plan, Request, SearchStats, Step, Why};
use std::collections::BinaryHeap;
use thunderjaw_core::{Float, Occupancy, Point};

/// The search from the start to the goal that A* and Theta* share.
pub(super) struct Forward<'a, const D: usize, T: Float> {
    request: &'a Request<D, T>,
    world: &'a dyn Occupancy<D, T>,
    lattice: Lattice<D, T>,
    nodes: Pages<Node<T>>,
    waiting: BinaryHeap<Waiting<T>>,
    weight: T,
    straight: bool, // whether a node may hang on its parent's parent
    goal: u32, // the numbers after the last cell
    start: u32,
}

#[derive(Clone, Copy)]
struct Node<T> {
    cost: T,
    from: u32,
    done: bool,
}

pub(super) fn search<const D: usize, T: Float>(
    request: &Request<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>), cell: T,
    weight: T, straight: bool,
) -> Outcome<D, T> {
    let lattice = Lattice::new(request, cell)?;
    let len = lattice.grid.len();
    let blank = Node { cost: T::INFINITY, from: u32::MAX, done: false };
    let nodes = Pages::new(len + 2, blank);
    let (goal, start) = (len as u32, len as u32 + 1);
    let waiting = BinaryHeap::new();
    Forward { request, world, lattice, nodes, waiting, weight, straight, goal, start }.run(budget, watch)
}

impl<const D: usize, T: Float> Forward<'_, D, T> {
    fn run(mut self, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>)) -> Outcome<D, T> {
        let (request, world) = (self.request, self.world);
        let mut stats = SearchStats { opened: 0, asked: 1 };
        if !request.bounds.contains(&request.start) || !world.is_free(&request.start) { return Err(no(Why::StartBlocked, stats)) }
        if (request.goal - request.start).norm() <= request.tolerance {
            return Ok(Plan::new(&request.bounds, vec![request.start], T::zero(), stats));
        }
        let goals = self.lattice.goals(request, world).map_err(|why| no(why, stats))?;

        *self.nodes.get_mut(self.start) = Node { cost: T::zero(), from: self.start, done: true };
        for (node, way) in self.lattice.around(&request.start, world) { self.offer(node, self.start, way) }
        let direct = match self.straight {
            false => self.lattice.direct(request, world),
            true => self.lattice.sees(&request.start, &request.goal, world).then(|| self.lattice.way(&request.start, &request.goal, world)),
        };
        if let Some(way) = direct { self.offer(self.goal, self.start, way) }

        let mut nearest = (self.estimate(self.start), self.start);
        let why = loop {
            let Some(next) = self.waiting.pop() else { break Why::NoPath };
            let at = next.node;
            let node = self.nodes.get(at);
            if node.done || node.cost != next.come { continue }
            let end = goals.iter().find(|(goal, _)| *goal == at).map(|(_, way)| *way);
            stats.asked = self.lattice.asked + 1;
            if at == self.goal || end == Some(T::zero()) { return Ok(self.plan(at, stats)) }

            if let Some(why) = budget.over(stats.opened) { break why }
            stats.opened += 1;
            self.nodes.get_mut(at).done = true;
            watch(Step { at: self.point(at), from: self.point(node.from) });
            let left = self.estimate(at);
            if left < nearest.0 { nearest = (left, at) }

            if let Some(way) = end { self.reach(at, self.goal, way) }
            let open = self.lattice.open(at, world);
            let here = self.lattice.cost(at, world);
            for by in 0..self.lattice.moves.len() {
                if open >> by & 1 == 0 { continue }
                let to = self.lattice.after(at, by);
                if self.nodes.get(to).done { continue }
                let there = self.lattice.cost(to, world);
                let way = self.lattice.moves[by].length * (T::one() + (here + there) * T::lit(0.5));
                self.reach(at, to, way);
            }
        };
        stats.asked = self.lattice.asked + 1;
        Err(NoPlan { why, toward: (nearest.1 != self.start).then(|| self.plan(nearest.1, stats)), stats })
    }

    fn point(&self, node: u32) -> Point<T, D> {
        if node == self.goal { self.request.goal } else if node == self.start { self.request.start } else { self.lattice.point(node) }
    }

    /// The least that is still to go. Never too much, or the first way found would not be the best.
    fn estimate(&self, node: u32) -> T {
        let (here, goal, near) = (self.point(node), &self.request.goal, self.request.tolerance);
        match self.straight {
            false => self.lattice.at_least(&here, goal, near),
            true => ((goal - here).norm() - near).max(T::zero()),
        }
    }

    /// A move from an open node to one beside it. Theta* also tries the straight line from the
    /// place this node was reached from, which skips the node.
    fn reach(&mut self, at: u32, to: u32, way: T) {
        let here = self.nodes.get(at);
        let by_move = here.cost + way;
        if self.straight {
            let (from, end) = (self.point(here.from), self.point(to));
            let before = self.nodes.get(here.from).cost;
            let hair = T::one() + T::lit(8.0) * T::default_epsilon();
            // Most lines are too long already, and need not be asked about.
            let least = before + (end - from).norm();
            if least < self.nodes.get(to).cost && least <= by_move * hair && self.lattice.sees(&from, &end, self.world) {
                let straight = self.lattice.way(&from, &end, self.world);
                if before + straight <= by_move * hair { return self.offer(to, here.from, straight) }
            }
        }
        self.offer(to, at, way);
    }

    fn offer(&mut self, to: u32, from: u32, way: T) {
        let cost = self.nodes.get(from).cost + way;
        let node = self.nodes.get_mut(to);
        if cost < node.cost {
            *node = Node { cost, from, done: false };
            self.waiting.push(Waiting { promise: cost + self.weight * self.estimate(to), come: cost, node: to });
        }
    }

    fn plan(&self, end: u32, stats: SearchStats) -> Plan<D, T> {
        let mut points = vec![];
        let mut at = end;
        while at != self.start {
            points.push(self.point(at));
            at = self.nodes.get(at).from;
        }
        points.push(self.request.start);
        points.reverse();
        Plan::new(&self.request.bounds, points, self.nodes.get(end).cost, stats)
    }
}
