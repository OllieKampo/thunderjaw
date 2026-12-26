use crate::spatial::{motion_cross, wrench_cross};
use crate::{Acceleration, Error, Push, Result, Snapshot, Wrench3};
use thunderjaw_core::{Float, Twist3};

impl<T: Float> Snapshot<'_, T> {
    /// What the joints have to do for this acceleration, against gravity, damping and the pushes.
    /// The wrench is what the base needs besides: what holds the bolts of a fixed one, and zero on
    /// a floating one whose acceleration is right.
    /// The recursive Newton-Euler algorithm: Luh, Walker and Paul (1980).
    pub fn inverse_dynamics(&mut self, wanted: &Acceleration<T>, pushes: &[Push<T>]) -> Result<(Wrench3<T>, &[T])> {
        let (base, links) = self.body.data();
        if wanted.joints.len() != links.len() { return Err(Error::WrongSize { what: "joint accelerations", given: wanted.joints.len(), wanted: links.len() }) }
        self.gather(pushes);
        let gravity = self.base.turn.tr_mul(&self.body.gravity);
        // To stand still under gravity is to be accelerated upward.
        let floating = self.body.is_floating();
        let start = if floating { wanted.base } else { Twist3::zero() };
        let start = Twist3 { linear: start.linear - gravity, angular: start.angular };
        let s = &mut *self.scratch;

        // Outward: how every link accelerates, and what that takes.
        s.accelerations.clear();
        for (i, link) in links.iter().enumerate() {
            let look = &s.looks[i];
            let carried = look.step.motion_to_child(link.parent.map_or(&start, |p| &s.accelerations[p]));
            let (own, bent) = (link.hinge.motion(wanted.joints[i]), motion_cross(&look.twist, &look.joint));
            let a = Twist3 { linear: carried.linear + own.linear + bent.linear, angular: carried.angular + own.angular + bent.angular };
            s.wrenches[i] = needed(link.rigid.times(&a), wrench_cross(&look.twist, &link.rigid.times(&look.twist)), &s.wrenches[i]);
            s.accelerations.push(a);
        }
        let count = links.len();
        let twist = if floating { self.state.twist } else { Twist3::zero() };
        s.wrenches[count] = needed(base.times(&start), wrench_cross(&twist, &base.times(&twist)), &s.wrenches[count]);

        // Inward: every link also carries what hangs on it.
        s.torques.clear();
        s.torques.resize(count, T::zero());
        for (i, link) in links.iter().enumerate().rev() {
            let w = s.wrenches[i];
            s.torques[i] = link.hinge.along(&w) + link.hinge.rotor_inertia * wanted.joints[i] + link.hinge.damping * self.state.velocities[i];
            s.wrenches[link.parent.unwrap_or(count)] += s.looks[i].step.wrench_to_parent(&w);
        }
        Ok((s.wrenches[count], &s.torques))
    }
}

fn needed<T: Float>(speeding: Wrench3<T>, turning: Wrench3<T>, pushed: &Wrench3<T>) -> Wrench3<T> {
    Wrench3 { force: speeding.force + turning.force - pushed.force, torque: speeding.torque + turning.torque - pushed.torque }
}
