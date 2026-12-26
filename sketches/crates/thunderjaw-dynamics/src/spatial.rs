use crate::{Error, Result};
use nalgebra::Matrix3;
use thunderjaw_core::{Float, Transform3, Twist3, Vector3};

/// A push and a twist on a body, at one point. The partner of `Twist3`: together they give power.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Wrench3<T: Float = f64> {
    pub force: Vector3<T>,  // N
    pub torque: Vector3<T>, // N·m
}

impl<T: Float> Wrench3<T> {
    pub fn zero() -> Self { Self { force: Vector3::zeros(), torque: Vector3::zeros() } }
    pub fn power(&self, twist: &Twist3<T>) -> T { self.force.dot(&twist.linear) + self.torque.dot(&twist.angular) }
}

/// How hard a body is to move and to turn.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Inertia<T: Float = f64> {
    pub mass: T, // kg
    /// The centre of mass, in the link's frame.
    pub center: Vector3<T>, // m
    /// About the centre of mass, along the link's axes.
    pub moment: Matrix3<T>, // kg·m²
}

impl<T: Float> Inertia<T> {
    pub fn none() -> Self { Self::point(T::zero(), Vector3::zeros()) }
    pub fn point(mass: T, center: Vector3<T>) -> Self { Self { mass, center, moment: Matrix3::zeros() } }

    fn solid(mass: T, x: T, y: T, z: T) -> Self {
        Self { mass, center: Vector3::zeros(), moment: Matrix3::from_diagonal(&(Vector3::new(x, y, z) * mass)) }
    }
    pub fn sphere(mass: T, radius: T) -> Self { Self::ellipsoid(mass, Vector3::repeat(radius)) }
    pub fn ellipsoid(mass: T, half: Vector3<T>) -> Self {
        let [x, y, z] = (half.component_mul(&half) * T::lit(0.2)).into();
        Self::solid(mass, y + z, x + z, x + y)
    }
    /// A box, by the lengths of its sides.
    pub fn cuboid(mass: T, size: Vector3<T>) -> Self {
        let [x, y, z] = (size.component_mul(&size) / T::lit(12.0)).into();
        Self::solid(mass, y + z, x + z, x + y)
    }
    /// Along z, as in every shape of the simulator.
    pub fn cylinder(mass: T, radius: T, length: T) -> Self {
        let (r, l) = (radius * radius * T::lit(0.25), length * length / T::lit(12.0));
        Self::solid(mass, r + l, r + l, r + r)
    }
    /// A cylinder with a round cap at both ends. The length is without them.
    pub fn capsule(mass: T, radius: T, length: T) -> Self {
        let l = T::lit;
        let caps = radius * l(4.0 / 3.0) / (length + radius * l(4.0 / 3.0)); // their share of the mass
        let (tube, r) = (Self::cylinder(T::one() - caps, radius, length), radius * radius);
        // Each half ball is 3/8 of a radius beyond the end of the tube.
        let across = (r * l(0.4) + length * length * l(0.25) + length * radius * l(0.375)) * caps;
        let [x, y, z] = [tube.moment.m11 + across, tube.moment.m22 + across, tube.moment.m33 + r * l(0.4) * caps];
        Self::solid(mass, x, y, z)
    }

    /// The same body in the frame that `place` leads from.
    pub fn moved(&self, place: &Transform3<T>) -> Self {
        let turn = place.rotation.to_rotation_matrix().into_inner();
        Self { mass: self.mass, center: place.to_parent(self.center.into()).coords, moment: turn * self.moment * turn.transpose() }
    }

    /// Two bodies fixed to one another.
    pub fn with(&self, other: &Self) -> Self {
        let mass = self.mass + other.mass;
        if mass == T::zero() { return Self { moment: self.moment + other.moment, ..Self::none() } }
        let center = (self.center * self.mass + other.center * other.mass) / mass;
        let about = |part: &Self| part.moment + steiner(part.mass, &(part.center - center));
        Self { mass, center, moment: about(self) + about(other) }
    }

    /// Whether anything could be made that has these numbers.
    pub fn check(&self, link: &str) -> Result<()> {
        let bad = |why| Err(Error::Impossible { link: link.to_owned(), why });
        let m = &self.moment;
        if !(self.mass.is_finite() && self.center.iter().chain(m.iter()).all(|v| v.is_finite())) { return bad("its inertia is not finite") }
        if self.mass < T::zero() { return bad("its mass is negative") }
        let size = m.trace().abs() * T::lit(1e-5);
        if (m - m.transpose()).amax() > size { return bad("its inertia is not symmetric") }
        let mut along: [T; 3] = m.symmetric_eigenvalues().into();
        along.sort_by(|a, b| a.partial_cmp(b).unwrap());
        if along[0] < -size { return bad("its inertia is negative about some axis") }
        if along[0] + along[1] < along[2] - size { return bad("its inertia about one axis is more than about the other two together") }
        Ok(())
    }
}

/// What a point mass away from an axis adds to the inertia about it.
fn steiner<T: Float>(mass: T, away: &Vector3<T>) -> Matrix3<T> {
    (Matrix3::from_diagonal_element(away.norm_squared()) - away * away.transpose()) * mass
}

// From here on, what the algorithms work with. Every quantity of a link is given in the link's own
// frame and at its origin, which is what makes them short. Featherstone (2008), chapter 2.

/// The step from a parent to a child, with its rotation as a matrix.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Step<T: Float> {
    pub turn: Matrix3<T>, // the child's axes, seen from the parent
    pub shift: Vector3<T>,
}

impl<T: Float> Step<T> {
    /// A parent's motion, seen from the child's origin.
    pub fn motion_to_child(&self, m: &Twist3<T>) -> Twist3<T> {
        Twist3 { linear: self.turn.tr_mul(&(m.linear + m.angular.cross(&self.shift))), angular: self.turn.tr_mul(&m.angular) }
    }
    /// What pushes the child pushes the parent just as much.
    pub fn wrench_to_parent(&self, w: &Wrench3<T>) -> Wrench3<T> {
        let force = self.turn * w.force;
        Wrench3 { force, torque: self.turn * w.torque + self.shift.cross(&force) }
    }
    pub fn then(&self, next: &Self) -> Self { Self { turn: self.turn * next.turn, shift: self.turn * next.shift + self.shift } }
}

impl<T: Float> From<&Transform3<T>> for Step<T> {
    fn from(t: &Transform3<T>) -> Self { Self { turn: t.rotation.to_rotation_matrix().into_inner(), shift: t.translation } }
}

impl<T: Float> core::ops::AddAssign for Wrench3<T> {
    fn add_assign(&mut self, w: Self) {
        self.force += w.force;
        self.torque += w.torque;
    }
}

/// The turning part of a motion bends the rest of it along.
pub(crate) fn motion_cross<T: Float>(v: &Twist3<T>, m: &Twist3<T>) -> Twist3<T> {
    Twist3 { linear: v.linear.cross(&m.angular) + v.angular.cross(&m.linear), angular: v.angular.cross(&m.angular) }
}

/// How fast a momentum that is carried along changes.
pub(crate) fn wrench_cross<T: Float>(v: &Twist3<T>, w: &Wrench3<T>) -> Wrench3<T> {
    Wrench3 { force: v.angular.cross(&w.force), torque: v.angular.cross(&w.torque) + v.linear.cross(&w.force) }
}

/// An inertia as the algorithms use it: about the link's origin.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Rigid<T: Float> {
    pub mass: T,
    pub lever: Vector3<T>,  // mass times the centre of mass
    pub moment: Matrix3<T>, // about the origin
}

impl<T: Float> From<&Inertia<T>> for Rigid<T> {
    fn from(i: &Inertia<T>) -> Self { Self { mass: i.mass, lever: i.center * i.mass, moment: i.moment + steiner(i.mass, &i.center) } }
}

impl<T: Float> Rigid<T> {
    /// The momentum of this motion, or the push behind this acceleration.
    pub fn times(&self, m: &Twist3<T>) -> Wrench3<T> {
        Wrench3 { force: m.linear * self.mass - self.lever.cross(&m.angular), torque: self.moment * m.angular + self.lever.cross(&m.linear) }
    }

    pub fn to_parent(self, step: &Step<T>) -> Self {
        let (turned, p) = (step.turn * self.lever, &step.shift);
        let lever = turned + p * self.mass;
        // Steiner's rule twice: from the child's origin to the centre and on to the parent's.
        let mut moment = step.turn * self.moment * step.turn.transpose();
        moment -= turned * p.transpose() + p * lever.transpose();
        let away = turned.dot(p) + p.dot(&lever);
        for i in 0..3 { moment[(i, i)] += away }
        Self { mass: self.mass, lever, moment }
    }

    pub fn add(&mut self, other: &Self) {
        self.mass += other.mass;
        self.lever += other.lever;
        self.moment += other.moment;
    }
}
