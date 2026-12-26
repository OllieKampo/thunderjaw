use super::Contact;
use crate::algorithm::{half, rest, split};
use crate::model::JointKind;
use crate::{ArticulatedBody, Scratch, Site, Snapshot};
use nalgebra::DMatrix;
use thunderjaw_core::{Float, Rotation, Transform3, Vector3};

/// What a solver settles together. Each row is a direction in which something may not move freely.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Block<T: Float = f64> {
    /// Three rows: out of the surface, and two along it.
    Contact { gap: T, friction: T },
    /// One row: a joint that nears the end of its range, and may not go past it.
    End { gap: T },
    /// One row: dry friction in a joint, which holds it still up to this torque.
    Dry { most: T },
}

impl<T: Float> Block<T> {
    pub fn rows(&self) -> usize { if let Self::Contact { .. } = self { 3 } else { 1 } }
}

/// One step as a solver sees it: only speeds along the rows, and impulses along them.
#[derive(Clone, Debug)]
pub struct Problem<T: Float = f64> {
    pub blocks: Vec<Block<T>>,
    /// The speed that an impulse of one along a row gives another row: 1/kg, or 1/(kg·m²).
    pub coupling: DMatrix<T>,
    /// The speed of every row as the step begins, and what it would end with if no row pushed.
    pub before: Vec<T>,
    pub free: Vec<T>,
    /// About what stands on the diagonal of `coupling` for each block, whatever the body's posture.
    pub nominal: Vec<T>,
    pub dt: T, // s
}

impl<T: Float> Problem<T> {
    /// How fast a row ends the step with these impulses.
    pub fn speed(&self, row: usize, impulses: &[T]) -> T {
        self.free[row] + dot(&self.coupling.as_slice()[row * impulses.len()..][..impulses.len()], impulses)
    }
}

/// Finds the impulses that keep a body out of the ground and its joints in their range.
pub trait ContactSolver<T: Float>: core::fmt::Debug + Send + Sync {
    /// How near a part has to come to be looked at. Of those, the ones that will still be more than
    /// a quarter of it away when the step ends are left for the next step.
    fn reach(&self) -> T;
    /// `impulses` holds those of the step before, and is to hold those of this one. The body moves
    /// on with them. `kept` is what its speed keeps, where that is not the same.
    fn solve(&self, problem: &Problem<T>, impulses: &mut [T], kept: &mut [T]);
}

/// The rows of one step, and the room to work them out in.
#[derive(Clone, Debug)]
pub(crate) struct Rows<T: Float> {
    pub problem: Problem<T>,
    pub impulses: Vec<T>,
    pub kept: Vec<T>,
    /// Each row over the body's freedoms, and what is left of it halfway through the mass matrix.
    across: Vec<T>,
    halfway: Vec<T>,
}

impl<T: Float> Default for Rows<T> {
    fn default() -> Self {
        let problem = Problem { blocks: vec![], coupling: DMatrix::zeros(0, 0), before: vec![], free: vec![], nominal: vec![], dt: T::zero() };
        Self { problem, impulses: vec![], kept: vec![], across: vec![], halfway: vec![] }
    }
}

/// Two directions along a surface, always the same for the same normal.
pub(crate) fn along<T: Float>(normal: &Vector3<T>) -> [Vector3<T>; 2] {
    let aside = if normal.x.abs() < T::lit(0.7) { Vector3::x() } else { Vector3::y() };
    let first = (aside - normal * normal.dot(&aside)).normalize();
    [first, normal.cross(&first)]
}

impl<T: Float> Rows<T> {
    pub fn clear(&mut self) {
        let Problem { blocks, before, free, nominal, .. } = &mut self.problem;
        blocks.clear();
        for list in [before, free, nominal, &mut self.impulses, &mut self.kept, &mut self.across, &mut self.halfway] { list.clear() }
    }

    /// Three rows for a contact, that start from the force it has. None at all, and `false`, if it
    /// would still be further off than `near` when the step ends.
    #[allow(clippy::too_many_arguments)]
    pub fn contact(&mut self, now: &Snapshot<T>, contact: &Contact<T>, link: Option<usize>, nominal: T, free: &[T], near: T, dt: T) -> bool {
        let start = self.across.len();
        now.row(link, &contact.point.coords, &contact.normal, &mut self.across);
        if contact.gap + dot(&self.across[start..], free).min(T::zero()) * dt > near {
            self.across.truncate(start);
            return false;
        }
        let [first, second] = along(&contact.normal);
        for direction in [first, second] { now.row(link, &contact.point.coords, &direction, &mut self.across) }
        for direction in [contact.normal, first, second] { self.impulses.push(contact.force.dot(&direction) * dt) }
        self.problem.blocks.push(Block::Contact { gap: contact.gap, friction: contact.friction });
        self.problem.nominal.push(nominal);
        true
    }

    /// One row for a joint. `way` is one or minus one.
    pub fn joint(&mut self, block: Block<T>, freedom: usize, freedoms: usize, way: T, last: T, nominal: T) {
        let start = self.across.len();
        self.across.resize(start + freedoms, T::zero());
        self.across[start + freedom] = way;
        self.impulses.push(last);
        self.problem.blocks.push(block);
        self.problem.nominal.push(nominal);
    }

    /// Everything a solver needs, once every row is there. `mass` is the mass matrix, split.
    pub fn finish(&mut self, mass: &DMatrix<T>, before: &[Option<usize>], speed: &[T], free: &[T], dt: T) {
        let (n, k) = (speed.len(), self.impulses.len());
        self.problem.dt = dt;
        self.halfway.extend_from_slice(&self.across);
        for (row, moved) in self.across.chunks(n).zip(self.halfway.chunks_mut(n)) {
            self.problem.before.push(dot(row, speed));
            self.problem.free.push(dot(row, free));
            half(mass, before, moved);
        }
        let a = &mut self.problem.coupling;
        crate::algorithm::clear(a, k, k);
        for i in 0..k {
            for j in 0..=i {
                let one = dot(&self.halfway[i * n..][..n], &self.halfway[j * n..][..n]);
                (a[(i, j)], a[(j, i)]) = (one, one);
            }
        }
        self.kept.extend_from_slice(&self.impulses);
    }

    /// The body's speed, once these impulses are added to what it would have been.
    pub fn pushed(&self, impulses: &[T], mass: &DMatrix<T>, before: &[Option<usize>], free: &[T], into: &mut Vec<T>) {
        into.clear();
        into.resize(free.len(), T::zero());
        for (row, &impulse) in self.halfway.chunks(free.len()).zip(impulses) {
            for (sum, &part) in into.iter_mut().zip(row) { *sum += part * impulse }
        }
        rest(mass, before, into);
        for (speed, &free) in into.iter_mut().zip(free) { *speed += free }
    }
}

/// The least of `y·Ay/2 + b·y` with `y` no longer than `most`, which is how friction holds: it takes
/// away all the motion it can. `a` is the first, the mixed and the last of a 2 × 2 matrix.
/// Moré and Sorensen (1983).
pub(crate) fn hold<T: Float>([first, mixed, last]: [T; 3], b: [T; 2], most: T) -> [T; 2] {
    let mut more = T::zero();
    let mut y = [T::zero(); 2];
    if !(most > T::zero()) { return y }
    for _ in 0..12 {
        let (p, q) = (first + more, last + more);
        let whole = p * q - mixed * mixed;
        let solve = |[x, y]: [T; 2]| [(q * x - mixed * y) / whole, (p * y - mixed * x) / whole];
        y = solve([-b[0], -b[1]]);
        let length = (y[0] * y[0] + y[1] * y[1]).sqrt();
        if length <= most { if more == T::zero() { return y } else { break } }
        if length - most <= most * T::default_epsilon() * T::lit(64.0) { break }
        let steep = solve(y);
        more += (length - most) / most * length * length / (y[0] * steep[0] + y[1] * steep[1]);
    }
    let scale = most / (y[0] * y[0] + y[1] * y[1]).sqrt();
    [y[0] * scale, y[1] * scale]
}

fn dot<T: Float>(a: &[T], b: &[T]) -> T { a.iter().zip(b).fold(T::zero(), |sum, (&a, &b)| sum + a * b) }

/// How easily each link and each joint is moved with every joint at zero: the speed that an impulse
/// of one gives a link's centre of mass, as the mean of three directions, and a joint. MuJoCo
/// measures the softness of its contacts by these.
pub(crate) fn nominal<T: Float>(body: &ArticulatedBody<T>) -> Option<(Vec<T>, Vec<T>)> {
    let (rest, mut scratch) = (body.at_rest(Transform3::identity()), Scratch::default());
    let mut now = body.look(&rest, &mut scratch).ok()?;
    now.mass_matrix();
    if !split(&mut now.scratch.matrix, body.chain()) { return None }
    let size = |row: &mut [T]| { half(&now.scratch.matrix, body.chain(), row); dot(row, row) };
    let link = |link: Option<usize>| {
        let center = now.point(&Site { link, place: Transform3::new(Rotation::identity(), body.inertia(link).center) }).coords;
        [Vector3::x(), Vector3::y(), Vector3::z()].iter().fold(T::zero(), |sum, way| {
            let mut row = vec![];
            now.row(link, &center, way, &mut row);
            sum + size(&mut row)
        }) / T::lit(3.0)
    };
    let joint = |i: usize| { let mut row = vec![T::zero(); body.freedoms()]; row[body.first() + i] = T::one(); size(&mut row) };
    let count = body.links().len();
    Some(((0..count).map(Some).chain([None]).map(link).collect(), (0..count).map(joint).collect()))
}

impl<T: Float> Snapshot<'_, T> {
    /// How fast a point of a link moves in one direction, for each freedom of the body.
    fn row(&self, link: Option<usize>, point: &Vector3<T>, direction: &Vector3<T>, into: &mut Vec<T>) {
        let (_, links) = self.body.data();
        let (start, first) = (into.len(), self.body.freedoms() - links.len());
        into.resize(start + self.body.freedoms(), T::zero());
        let row = &mut into[start..];
        let mut next = link;
        while let Some(link) = next {
            let (hinge, at) = (&links[link].hinge, &self.scratch.looks[link].world);
            let axis = at.turn * hinge.axis;
            row[first + link] = match hinge.kind {
                JointKind::Revolute => axis.dot(&(point - at.shift).cross(direction)),
                JointKind::Prismatic => axis.dot(direction),
            };
            next = links[link].parent;
        }
        if first > 0 {
            let (linear, angular) = (self.base.turn.tr_mul(direction), self.base.turn.tr_mul(&(point - self.base.shift).cross(direction)));
            row[..3].copy_from_slice(linear.as_slice());
            row[3..6].copy_from_slice(angular.as_slice());
        }
    }
}
