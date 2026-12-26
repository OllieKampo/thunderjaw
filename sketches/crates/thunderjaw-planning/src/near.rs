use thunderjaw_core::{Float, Point};

/// Finds the nearest of a growing set of points. A k-d tree, Bentley (1975), that is built anew
/// whenever it has grown lopsided. Of two points equally far, the one that came first is nearer.
#[derive(Clone)]
pub(crate) struct Near<const D: usize, T: Float> {
    pub points: Vec<Point<T, D>>,
    root: u32,
    sides: Vec<[u32; 2]>, // for each point, the first one on its low side and on its high side
}

const NONE: u32 = u32::MAX;

impl<const D: usize, T: Float> Near<D, T> {
    pub fn new() -> Self { Self { points: vec![], root: NONE, sides: vec![] } }
    pub fn len(&self) -> usize { self.points.len() }

    pub fn add(&mut self, point: Point<T, D>) -> u32 {
        let new = self.points.len() as u32;
        self.points.push(point);
        self.sides.push([NONE; 2]);
        let (mut depth, mut at) = (0, self.root);
        if at == NONE { self.root = new }
        while at != NONE {
            let axis = depth % D;
            let side = &mut self.sides[at as usize][usize::from(point[axis] >= self.points[at as usize][axis])];
            at = *side;
            if at == NONE { *side = new }
            depth += 1;
        }
        // A tree that random points grow is about twice as deep as it has to be.
        if depth > 16 + 4 * (new + 1).ilog2() as usize {
            let mut all: Vec<u32> = (0..=new).collect();
            self.root = self.build(&mut all, 0);
        }
        new
    }

    fn build(&mut self, all: &mut [u32], axis: usize) -> u32 {
        if all.is_empty() { return NONE }
        let place = |i: &u32| self.points[*i as usize][axis];
        let middle = all.len() / 2;
        all.select_nth_unstable_by(middle, |a, b| place(a).partial_cmp(&place(b)).unwrap().then(a.cmp(b)));
        let top = all[middle];
        let (low, high) = all.split_at_mut(middle);
        let next = (axis + 1) % D;
        self.sides[top as usize] = [self.build(low, next), self.build(&mut high[1..], next)];
        top
    }

    pub fn nearest(&self, to: &Point<T, D>) -> (T, u32) {
        let mut found = vec![];
        self.nearest_few(to, 1, &mut found);
        found[0]
    }

    /// The `count` nearest points, the nearest first, with how far they are.
    pub fn nearest_few(&self, to: &Point<T, D>, count: usize, found: &mut Vec<(T, u32)>) {
        found.clear();
        if self.root != NONE { self.look(self.root, 0, to, count, found) }
        for (far, _) in found { *far = far.sqrt() }
    }

    fn look(&self, at: u32, axis: usize, to: &Point<T, D>, count: usize, found: &mut Vec<(T, u32)>) {
        let here = &self.points[at as usize];
        let far = (here - to).norm_squared();
        let full = found.len() == count;
        if !full || (far, at) < found[count - 1] {
            if full { found.pop(); }
            let place = found.partition_point(|other| *other < (far, at));
            found.insert(place, (far, at));
        }
        let off = to[axis] - here[axis];
        let [low, high] = self.sides[at as usize];
        let (near, other) = if off >= T::zero() { (high, low) } else { (low, high) };
        let next = (axis + 1) % D;
        if near != NONE { self.look(near, next, to, count, found) }
        // Points in one plane can lie on either side of it after a rebuild, so equal counts too.
        if other != NONE && (found.len() < count || off * off <= found[count - 1].0) { self.look(other, next, to, count, found) }
    }
}
