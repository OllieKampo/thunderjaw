use super::{anywhere, begin, enough_neighbours, in_ball};
use crate::near::Near;
use crate::plan::{way, Budget, NoPlan, Outcome, Plan, Planner, Request, Route, SearchStats, Step, Why};
use thunderjaw_core::{Bounds, Float, Occupancy, Point, Rng, Vector};

/// A tree that keeps rearranging itself, so that its path gets shorter with every sample.
/// Karaman and Frazzoli (2011), sampling only where a shorter path can lie, Gammell, Srinivasa
/// and Barfoot (2014).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default, bound = ""))]
pub struct RrtStar<T: Float = f64> {
    pub step: T, // m, how far a new branch may reach from the nearest place
    /// Until it has a path, the share of the branches that grow straight for the robot.
    pub toward_start: T,
    /// It is done after drawing this many places. A budget that ends earlier gives the best path
    /// so far.
    pub samples: u64,
    pub seed: u64,
}

impl<T: Float> Default for RrtStar<T> {
    fn default() -> Self { Self { step: T::lit(2.0), toward_start: T::lit(0.1), samples: 5000, seed: 0 } }
}

impl<const D: usize, T: Float> Planner<D, T> for RrtStar<T> {
    fn plan_watched(
        &self, request: &Request<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T> {
        Kept { settings: *self, tree: None }.replan_watched(request, &[], world, budget, watch)
    }

    /// Goes on improving the same tree, also while the robot moves. What a change cuts off is
    /// thrown away and drawn again. Only a new goal begins a new tree.
    fn route(&self) -> Box<dyn Route<D, T> + Send> { Box::new(Kept { settings: *self, tree: None }) }
}

struct Kept<const D: usize, T: Float> {
    settings: RrtStar<T>,
    tree: Option<Tree<D, T>>,
}

/// Grown from the goal, so that it still holds when the robot has moved.
struct Tree<const D: usize, T: Float> {
    request: Request<D, T>,
    rng: Rng,
    drawn: u64,
    near: Near<D, T>,
    nodes: Vec<Node<T>>,
    start: Option<u32>, // the robot's place, once a branch has reached it
}

struct Node<T> {
    parent: u32,
    left: T,  // the cost from here to the goal
    clear: T, // nothing is nearer than this, or zero if the world does not say
    children: Vec<u32>,
}

impl<const D: usize, T: Float> Route<D, T> for Kept<D, T> {
    fn replan_watched(
        &mut self, request: &Request<D, T>, changed: &[Bounds<D, T>], world: &dyn Occupancy<D, T>, budget: &Budget<'_>,
        watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T> {
        let mut stats = SearchStats { opened: 0, asked: 2 };
        // First of all the changes, which nobody will tell again.
        if let Some(tree) = self.tree.as_mut().filter(|_| !changed.is_empty()) { tree.cut(changed, self.settings.step, world, &mut stats) }
        let aim = match begin(request, self.settings.seed, world) { Ok(aim) => aim, Err(done) => return done };
        let same = |tree: &Tree<D, T>| Request { start: request.start, ..tree.request } == *request && tree.near.points[0] == aim;
        let tree = self.tree.take().filter(same).unwrap_or_else(|| Tree::new(request, aim, self.settings.seed, world));
        let tree = self.tree.insert(tree);
        // The robot has moved, or a change has cut its place off.
        if tree.request.start != request.start || (tree.start.is_none() && tree.drawn > 0) {
            tree.request.start = request.start;
            tree.start = tree.join(request.start, &self.settings, world, &mut stats);
            // From here it sees nothing of the tree, so more has to grow.
            if tree.start.is_none() { tree.drawn /= 2 }
        }
        let ended = loop {
            if tree.drawn >= self.settings.samples { break None }
            if let Some(why) = budget.over(stats.opened) { break Some(why) }
            stats.opened += 1;
            tree.grow(&self.settings, world, &mut stats, watch);
        };
        match tree.start {
            Some(start) => Ok(Plan { early: ended, ..Plan::new(&request.bounds, tree.way_from(start), tree.nodes[start as usize].left, stats) }),
            None => Err(NoPlan { why: ended.unwrap_or(Why::Budget), toward: None, stats }),
        }
    }
}

impl<const D: usize, T: Float> Tree<D, T> {
    fn new(request: &Request<D, T>, aim: Point<T, D>, seed: u64, world: &dyn Occupancy<D, T>) -> Self {
        let mut near = Near::new();
        near.add(aim);
        let clear = world.clearance(&aim).unwrap_or(T::zero());
        let nodes = vec![Node { parent: 0, left: T::zero(), clear, children: vec![] }];
        Self { request: *request, rng: Rng::new(seed), drawn: 0, near, nodes, start: None }
    }

    /// Throws away every branch that a change has cut off.
    fn cut(&mut self, changed: &[Bounds<D, T>], detail: T, world: &dyn Occupancy<D, T>, stats: &mut SearchStats) {
        let (old, near) = (std::mem::take(&mut self.nodes), std::mem::replace(&mut self.near, Near::new()));
        let mut all = vec![(0u32, 0u32, T::zero())]; // a branch, its new parent and its new cost
        let start = self.start.take();
        while let Some((node, parent, left)) = all.pop() {
            let (place, was) = (near.points[node as usize], &old[node as usize]);
            let new = self.near.add(place);
            if start == Some(node) { self.start = Some(new) }
            let clear = changed.iter().fold(was.clear, |clear, area| clear.min(area.distance(&place)));
            self.nodes.push(Node { parent, left, clear, children: vec![] });
            if new != parent { self.nodes[parent as usize].children.push(new) }
            for child in &was.children {
                let end = &near.points[*child as usize];
                let mut added = old[*child as usize].left - was.left;
                if changed.iter().any(|area| area.may_meet(&place, end)) {
                    stats.asked += 1;
                    if !world.is_segment_free(&place, end) { continue }
                    added = way(end, &place, detail * T::lit(0.125), world);
                }
                all.push((*child, new, left + added));
            }
        }
        self.drawn = (self.drawn as f64 * self.nodes.len() as f64 / old.len() as f64) as u64;
    }

    fn grow(&mut self, settings: &RrtStar<T>, world: &dyn Occupancy<D, T>, stats: &mut SearchStats, watch: &mut dyn FnMut(Step<D, T>)) {
        self.drawn += 1;
        let target = match self.start {
            None if self.rng.happens(settings.toward_start) => self.request.start,
            None => anywhere(&self.request.bounds, &mut self.rng),
            Some(start) => {
                let inside = self.where_shorter(self.nodes[start as usize].left);
                if !self.request.bounds.contains(&inside) { return }
                inside
            }
        };
        let (far, nearest) = self.near.nearest(&target);
        let from = self.near.points[nearest as usize];
        let next = if far > settings.step { from + (target - from) * (settings.step / far) } else { target };
        if next == from { return }
        if let Some(new) = self.join(next, settings, world, stats) {
            watch(Step { at: next, from: self.near.points[self.nodes[new as usize].parent as usize] });
            if next == self.request.start { self.start = Some(new) }
        }
    }

    /// Adds a place by the cheapest way there is through its neighbours, and then sees which of
    /// them had better go through it.
    fn join(&mut self, place: Point<T, D>, settings: &RrtStar<T>, world: &dyn Occupancy<D, T>, stats: &mut SearchStats) -> Option<u32> {
        stats.asked += 1;
        let clear = match world.clearance(&place) {
            Some(clear) if clear <= T::zero() => return None,
            clear => clear.unwrap_or(T::zero()),
        };
        let mut near = vec![];
        self.near.nearest_few(&place, enough_neighbours::<D, T>(self.nodes.len()), &mut near);
        let detail = settings.step * T::lit(0.125);
        // No way is cheaper than it is long, so most of them need not be priced.
        let mut order: Vec<(T, T, u32)> = near.iter().map(|(far, node)| (self.nodes[*node as usize].left + *far, *far, *node)).collect();
        order.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let mut sees = |tree: &Self, far: T, node: u32| {
            // A circle with nothing in it, around either end, needs no question.
            if far < clear || far < tree.nodes[node as usize].clear { return true }
            stats.asked += 1;
            world.is_segment_free(&place, &tree.near.points[node as usize])
        };
        let (mut left, mut parent) = (T::INFINITY, None);
        for (least, far, node) in order {
            if least >= left { break }
            let cost = self.nodes[node as usize].left + way(&place, &self.near.points[node as usize], detail, world);
            if cost < left && sees(self, far, node) { (left, parent) = (cost, Some(node)) }
        }
        let parent = parent?;
        let new = self.near.add(place);
        self.nodes.push(Node { parent, left, clear, children: vec![] });
        self.nodes[parent as usize].children.push(new);
        for (far, node) in near {
            // Looked up anew each time, because the one before may have taken this one along.
            let now = self.nodes[node as usize].left;
            if node == parent || left + far >= now { continue }
            let through = left + way(&place, &self.near.points[node as usize], detail, world);
            if through < now && sees(self, far, node) { self.hang(node, new, through) }
        }
        Some(new)
    }

    /// Hangs a branch somewhere else, and tells everything on it what that saves.
    fn hang(&mut self, node: u32, parent: u32, left: T) {
        let old = self.nodes[node as usize].parent;
        self.nodes[old as usize].children.retain(|child| *child != node);
        self.nodes[parent as usize].children.push(node);
        self.nodes[node as usize].parent = parent;
        let saved = self.nodes[node as usize].left - left;
        let mut all = vec![node];
        while let Some(at) = all.pop() {
            self.nodes[at as usize].left -= saved;
            all.extend(&self.nodes[at as usize].children);
        }
    }

    /// Somewhere inside the ellipse, or ellipsoid, outside which every way from the start to the
    /// goal is longer than the one there is.
    fn where_shorter(&mut self, longest: T) -> Point<T, D> {
        let along = self.near.points[0] - self.request.start;
        let least = along.norm();
        let across = (longest * longest - least * least).max(T::zero()).sqrt() * T::lit(0.5);
        let ball: Vector<T, D> = in_ball(&mut self.rng);
        let mut place = ball * across;
        place[0] = ball[0] * longest * T::lit(0.5);
        // A mirror that swaps the first axis with the line from start to goal.
        let mut mirror = along / least;
        mirror[0] -= T::one();
        let size = mirror.norm_squared();
        if size > T::zero() { place -= mirror * (mirror.dot(&place) * T::lit(2.0) / size) }
        self.request.start + along * T::lit(0.5) + place
    }

    fn way_from(&self, mut at: u32) -> Vec<Point<T, D>> {
        let mut points = vec![self.near.points[at as usize]];
        while at != 0 {
            at = self.nodes[at as usize].parent;
            points.push(self.near.points[at as usize]);
        }
        points
    }
}
