use crate::algorithm::{Articulated, Given};
use crate::model::{Acceleration, ArticulatedBody, Base, JointKind, Part, Site, State};
use crate::machine::Room;
use crate::spatial::{Rigid, Step, Wrench3};
use crate::{Error, Result};
use nalgebra::DMatrix;
use thunderjaw_core::{Float, Point3, Solid, Transform3, Twist3, Vector3};

/// Room to work in, so that a step allocates nothing. One for each thread is enough, for any
/// number of bodies of any size. Nothing in it lasts from one call to the next.
#[derive(Clone, Debug)]
pub struct Scratch<T: Float = f64> {
    pub(crate) looks: Vec<Look<T>>,
    pub(crate) wrenches: Vec<Wrench3<T>>, // one for each link, and the base's last
    pub(crate) inward: Vec<Articulated<T>>,
    pub(crate) given: Vec<Given<T>>,
    pub(crate) accelerations: Vec<Twist3<T>>,
    pub(crate) answer: Acceleration<T>,
    pub(crate) torques: Vec<T>,
    pub(crate) matrix: DMatrix<T>,
    pub(crate) whole: Vec<Rigid<T>>,
    pub(crate) room: Room<T>,
}

impl<T: Float> Default for Scratch<T> {
    fn default() -> Self {
        let answer = Acceleration { base: Twist3::zero(), joints: vec![] };
        Self { looks: vec![], wrenches: vec![], inward: vec![], given: vec![], accelerations: vec![], answer, torques: vec![], matrix: DMatrix::zeros(0, 0), whole: vec![], room: Room::default() }
    }
}

/// Where a link is and how it moves.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Look<T: Float> {
    pub step: Step<T>,  // from its parent
    pub world: Step<T>, // from the world
    pub twist: Twist3<T>, // in its own frame
    pub joint: Twist3<T>, // the part of it that its own joint adds
}

/// A push on a body from outside, given in the world's axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Push<T: Float = f64> {
    /// What it acts on, and where.
    pub site: Site<T>,
    pub wrench: Wrench3<T>,
}

/// A body in one state. Everything that depends on the state is asked of this, so an answer can
/// never belong to another state than the question.
#[derive(Debug)]
pub struct Snapshot<'a, T: Float = f64> {
    pub body: &'a ArticulatedBody<T>,
    pub state: &'a State<T>,
    pub(crate) scratch: &'a mut Scratch<T>,
    pub(crate) base: Step<T>, // from the world
}

impl<T: Float> ArticulatedBody<T> {
    /// Works out where every link is and how it moves.
    pub fn look<'a>(&'a self, state: &'a State<T>, scratch: &'a mut Scratch<T>) -> Result<Snapshot<'a, T>> {
        let (_, links) = self.data();
        for (what, given) in [("positions", state.positions.len()), ("velocities", state.velocities.len())] {
            if given != links.len() { return Err(Error::WrongSize { what, given, wanted: links.len() }) }
        }
        let base = Step::from(&state.pose);
        let twist = if self.is_floating() { state.twist } else { Twist3::zero() };
        scratch.looks.clear();
        for ((link, &position), &speed) in links.iter().zip(&state.positions).zip(&state.velocities) {
            let (world, carried) = link.parent.map_or((base, twist), |p| (scratch.looks[p].world, scratch.looks[p].twist));
            let (step, joint) = (link.hinge.step(position), link.hinge.motion(speed));
            let carried = step.motion_to_child(&carried);
            let twist = Twist3 { linear: carried.linear + joint.linear, angular: carried.angular + joint.angular };
            scratch.looks.push(Look { step, world: world.then(&step), twist, joint });
        }
        Ok(Snapshot { body: self, state, scratch, base })
    }
}

impl<T: Float> Snapshot<'_, T> {
    fn world(&self, link: Option<usize>) -> &Step<T> { link.map_or(&self.base, |link| &self.scratch.looks[link].world) }

    pub fn point(&self, site: &Site<T>) -> Point3<T> {
        let at = self.world(site.link);
        Point3::from(at.turn * site.place.translation + at.shift)
    }

    /// In the world.
    pub fn pose(&self, site: &Site<T>) -> Transform3<T> {
        // Through the matrix, because that is what the joints gave.
        let turn = nalgebra::Rotation3::from_matrix_unchecked(self.world(site.link).turn);
        let rotation = thunderjaw_core::Rotation::from_rotation_matrix(&turn);
        Transform3::new(rotation * site.place.rotation, self.point(site).coords)
    }

    /// A part of the body, in the world.
    pub fn solid(&self, part: &Part<T>) -> Solid<T> {
        let at = self.pose(&Site { link: part.link, place: part.solid.at });
        Solid { at, ..part.solid }
    }

    /// In the site's own frame, as an IMU there would feel it.
    pub fn twist(&self, site: &Site<T>) -> Twist3<T> {
        let still = || if self.body.is_floating() { self.state.twist } else { Twist3::zero() };
        Step::from(&site.place).motion_to_child(&site.link.map_or_else(still, |link| self.scratch.looks[link].twist))
    }

    pub fn center_of_mass(&self) -> Point3<T> {
        let (base, links) = self.body.data();
        let looks = links.iter().zip(&self.scratch.looks).map(|(link, look)| (&link.rigid, &look.world));
        let (sum, mass) = looks.chain([(base, &self.base)]).fold((Vector3::zeros(), T::zero()), |(sum, mass), (rigid, at)| {
            (sum + at.turn * rigid.lever + at.shift * rigid.mass, mass + rigid.mass)
        });
        Point3::from(sum / mass)
    }

    /// Of motion, with that of the rotors. J.
    pub fn kinetic_energy(&self) -> T {
        let (base, links) = self.body.data();
        let half = T::lit(0.5);
        let moving = links.iter().zip(&self.scratch.looks).zip(&self.state.velocities).fold(T::zero(), |sum, ((link, look), &speed)| {
            sum + link.rigid.times(&look.twist).power(&look.twist) + link.hinge.rotor_inertia * speed * speed
        });
        (if self.body.is_floating() { moving + base.times(&self.state.twist).power(&self.state.twist) } else { moving }) * half
    }

    /// Of height. Zero with the centre of mass at the world's origin. J.
    pub fn potential_energy(&self) -> T { -self.body.gravity.dot(&self.center_of_mass().coords) * self.body.mass() }

    /// Of all that moves, about the centre of mass and along the world's axes. Without a push from
    /// outside it stays what it is, whatever the joints do. The rotors' own spin is not in it.
    pub fn momentum(&self) -> Wrench3<T> {
        let (base, links) = self.body.data();
        let mut sum = Wrench3::zero();
        if self.body.is_floating() { sum += self.base.wrench_to_parent(&base.times(&self.state.twist)) }
        for (link, look) in links.iter().zip(&self.scratch.looks) { sum += look.world.wrench_to_parent(&link.rigid.times(&look.twist)) }
        Wrench3 { torque: sum.torque - self.center_of_mass().coords.cross(&sum.force), ..sum }
    }

    /// How the velocity of a place follows from the body's: rows of a `Twist3` along the world's
    /// axes, and a column for each number of the body's velocity.
    pub fn jacobian(&self, site: &Site<T>, into: &mut DMatrix<T>) {
        let first = self.body.freedoms() - self.scratch.looks.len();
        crate::algorithm::clear(into, 6, self.body.freedoms());
        let point = self.point(site).coords;
        let (_, links) = self.body.data();
        let mut next = site.link;
        while let Some(link) = next {
            let (hinge, at) = (&links[link].hinge, &self.scratch.looks[link].world);
            let axis = at.turn * hinge.axis;
            let (linear, angular) = match hinge.kind {
                JointKind::Revolute => (axis.cross(&(point - at.shift)), axis),
                JointKind::Prismatic => (axis, Vector3::zeros()),
            };
            into.fixed_view_mut::<3, 1>(0, first + link).copy_from(&linear);
            into.fixed_view_mut::<3, 1>(3, first + link).copy_from(&angular);
            next = links[link].parent;
        }
        if let Base::Floating(_) = self.body.base() {
            let turn = &self.base.turn;
            into.fixed_view_mut::<3, 3>(0, 0).copy_from(turn);
            into.fixed_view_mut::<3, 3>(0, 3).copy_from(&(-(point - self.base.shift).cross_matrix() * turn));
            into.fixed_view_mut::<3, 3>(3, 3).copy_from(turn);
        }
    }

    /// Every push, brought to the origin of the link that it acts on. The base's comes last.
    pub(crate) fn gather(&mut self, pushes: &[Push<T>]) {
        let count = self.scratch.looks.len();
        self.scratch.wrenches.clear();
        self.scratch.wrenches.resize(count + 1, Wrench3::zero());
        for push in pushes {
            let at = self.world(push.site.link);
            let (force, torque) = (at.turn.tr_mul(&push.wrench.force), at.turn.tr_mul(&push.wrench.torque));
            self.scratch.wrenches[push.site.link.unwrap_or(count)] += Wrench3 { force, torque: torque + push.site.place.translation.cross(&force) };
        }
    }
}
