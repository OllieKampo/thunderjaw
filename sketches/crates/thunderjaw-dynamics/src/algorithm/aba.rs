use crate::spatial::{Rigid, Step, motion_cross, wrench_cross};
use crate::{Acceleration, Error, Push, Result, Snapshot, Wrench3};
use nalgebra::Matrix3;
use thunderjaw_core::{Float, Matrix, Twist3, Vector, Vector3};

/// The inertia that a link seems to have when all that hangs on it is free to give way, and the
/// push that it feels with that. It is a full 6 × 6 matrix, in blocks.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Articulated<T: Float> {
    linear: Matrix3<T>,  // force from a linear acceleration
    mixed: Matrix3<T>,   // torque from a linear one, and across the diagonal force from an angular one
    angular: Matrix3<T>, // torque from an angular one
    push: Wrench3<T>,
}

impl<T: Float> Articulated<T> {
    fn new(rigid: &Rigid<T>, twist: &Twist3<T>, pushed: &Wrench3<T>) -> Self {
        let w = wrench_cross(twist, &rigid.times(twist));
        Self {
            linear: Matrix3::from_diagonal_element(rigid.mass), mixed: rigid.lever.cross_matrix(), angular: rigid.moment,
            push: Wrench3 { force: w.force - pushed.force, torque: w.torque - pushed.torque },
        }
    }

    fn times(&self, m: &Twist3<T>) -> Wrench3<T> {
        Wrench3 { force: self.linear * m.linear + self.mixed.tr_mul(&m.angular), torque: self.mixed * m.linear + self.angular * m.angular }
    }

    fn add_to_parent(&self, step: &Step<T>, parent: &mut Self) {
        let turned = |m: &Matrix3<T>| step.turn * m * step.turn.transpose();
        let (linear, mixed, p) = (turned(&self.linear), turned(&self.mixed), step.shift.cross_matrix());
        let moved = mixed + p * linear;
        parent.linear += linear;
        parent.mixed += moved;
        parent.angular += turned(&self.angular) + p * moved.transpose() - mixed * p;
        parent.push += step.wrench_to_parent(&self.push);
    }
}

/// What is left of a link's joint after the way in: enough to find its acceleration on the way out.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Given<T: Float> { load: Wrench3<T>, size: T, rest: T }

impl<T: Float> Snapshot<'_, T> {
    /// How the body accelerates with these torques on its joints and these pushes on its links.
    /// The articulated body algorithm: Featherstone (1983). It never writes the mass matrix down.
    pub fn forward_dynamics(&mut self, torques: &[T], pushes: &[Push<T>]) -> Result<&Acceleration<T>> {
        self.accelerate(torques, &[], pushes, T::zero())
    }

    /// With the damping as it will be this much later, for the integrator. `yielding` is how much
    /// less a torque becomes for every rad/s that its joint gains until then.
    pub(crate) fn accelerate(&mut self, torques: &[T], yielding: &[T], pushes: &[Push<T>], later: T) -> Result<&Acceleration<T>> {
        let (base, links) = self.body.data();
        let count = links.len();
        if torques.len() != count { return Err(Error::WrongSize { what: "torques", given: torques.len(), wanted: count }) }
        self.gather(pushes);
        let floating = self.body.is_floating();
        let gravity = self.base.turn.tr_mul(&self.body.gravity);
        let s = &mut *self.scratch;

        let twist = if floating { self.state.twist } else { Twist3::zero() };
        s.inward.clear();
        s.inward.extend(links.iter().zip(&s.looks).zip(&s.wrenches).map(|((link, look), pushed)| Articulated::new(&link.rigid, &look.twist, pushed)));
        s.inward.push(Articulated::new(base, &twist, &s.wrenches[count]));

        // Inward: what each link seems to weigh once its own joint gives way.
        s.given.clear();
        for i in (0..count).rev() {
            let (hinge, look, mut this) = (&links[i].hinge, &s.looks[i], s.inward[i]);
            let load = this.times(&hinge.motion(T::one()));
            let size = hinge.along(&load) + hinge.rotor_inertia + (hinge.damping + yielding.get(i).copied().unwrap_or_default()) * later;
            if size <= T::zero() { return Err(Error::MovesNothing(self.body.links()[i].joint.name.clone())) }
            let rest = torques[i] - hinge.damping * self.state.velocities[i] - hinge.along(&this.push);
            let part = load.force / size;
            this.linear -= part * load.force.transpose();
            this.mixed -= load.torque * part.transpose();
            this.angular -= load.torque * (load.torque / size).transpose();
            let bent = this.times(&motion_cross(&look.twist, &look.joint));
            let share = rest / size;
            this.push += Wrench3 { force: bent.force + load.force * share, torque: bent.torque + load.torque * share };
            this.add_to_parent(&look.step, &mut s.inward[links[i].parent.unwrap_or(count)]);
            s.given.push(Given { load, size, rest });
        }

        // Outward: the accelerations. They are counted from free fall, where gravity is not felt.
        let start = if floating { s.inward[count].solve()? } else { Twist3 { linear: -gravity, angular: Vector3::zeros() } };
        s.answer.base = if floating { Twist3 { linear: start.linear + gravity, ..start } } else { Twist3::zero() };
        s.answer.joints.clear();
        s.accelerations.clear();
        for (i, link) in links.iter().enumerate() {
            let (look, given) = (&s.looks[i], &s.given[count - 1 - i]);
            let mut a = look.step.motion_to_child(link.parent.map_or(&start, |p| &s.accelerations[p]));
            let bent = motion_cross(&look.twist, &look.joint);
            a = Twist3 { linear: a.linear + bent.linear, angular: a.angular + bent.angular };
            let own = (given.rest - given.load.power(&a)) / given.size;
            let moved = link.hinge.motion(own);
            s.accelerations.push(Twist3 { linear: a.linear + moved.linear, angular: a.angular + moved.angular });
            s.answer.joints.push(own);
        }
        let a = &s.answer;
        let finite = a.joints.iter().chain(a.base.linear.iter()).chain(a.base.angular.iter()).all(|v| v.is_finite());
        if finite { Ok(a) } else { Err(Error::NotFinite) }
    }
}

impl<T: Float> Articulated<T> {
    /// The acceleration at which the push is used up.
    fn solve(&self) -> Result<Twist3<T>> {
        let mut m = Matrix::<T, 6, 6>::zeros();
        m.fixed_view_mut::<3, 3>(0, 0).copy_from(&self.linear);
        m.fixed_view_mut::<3, 3>(3, 0).copy_from(&self.mixed);
        m.fixed_view_mut::<3, 3>(3, 3).copy_from(&self.angular);
        let (f, t) = (&self.push.force, &self.push.torque);
        let push = Vector::<T, 6>::from([-f.x, -f.y, -f.z, -t.x, -t.y, -t.z]);
        let whole = m.cholesky().ok_or(Error::NotFinite)?; // reads the lower half only
        Ok(Twist3::from_vector(&whole.solve(&push)))
    }
}
