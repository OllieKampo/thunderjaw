use crate::algorithm::split;
use crate::contact::{Block, Contact, ContactSolver, Impulses, Rows, Surroundings, along, nominal};
use crate::motor::{Drive, Motor};
use crate::{ArticulatedBody, Error, Push, Result, Scratch, State};
use std::collections::VecDeque;
use std::sync::Arc;
use thunderjaw_core::{Duration, Float, JointCommand, Vector3};

/// A body with its motors, and how it meets the world. All that stays as it is while the machine
/// moves, so that one serves thousands of `Motion`s.
#[derive(Clone, Debug)]
pub struct Machine<T: Float = f64> {
    body: ArticulatedBody<T>,
    /// One for each joint.
    pub motors: Vec<Motor<T>>,
    pub contact: Arc<dyn ContactSolver<T>>,
    /// How easily every link, the base last, and every joint is moved.
    ease: (Vec<T>, Vec<T>),
}

/// All that changes: the state, and what the next step has to know of the last one.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Motion<T: Float = f64> {
    pub state: State<T>,
    /// Where the last step touched something, or nearly did.
    pub contacts: Vec<Contact<T>>,
    /// What each motor gave in it.
    pub torques: Vec<T>,
    /// What held each joint at the end of its range, and what dry friction took.
    ends: Vec<T>,
    dry: Vec<T>,
    /// Orders that some motor has yet to hear, the newest last.
    orders: VecDeque<JointCommand<T>>,
}

/// Room for a step of a whole machine.
#[derive(Clone, Debug)]
pub(crate) struct Room<T: Float> {
    torques: Vec<T>,
    yielding: Vec<T>,
    before: Vec<T>,
    pub free: Vec<T>,
    moves: Vec<T>,
    kept: Vec<T>,
    contacts: Vec<Contact<T>>,
    /// The joint of each row that belongs to one, and which way it pushes.
    joints: Vec<(usize, T)>,
    rows: Rows<T>,
}

impl<T: Float> Default for Room<T> {
    fn default() -> Self {
        Self { torques: vec![], yielding: vec![], before: vec![], free: vec![], moves: vec![], kept: vec![], contacts: vec![], joints: vec![], rows: Rows::default() }
    }
}

impl<T: Float> Motion<T> {
    pub fn new(state: State<T>) -> Self {
        let zeros = vec![T::zero(); state.positions.len()];
        Self { state, contacts: vec![], torques: zeros.clone(), ends: zeros.clone(), dry: zeros, orders: VecDeque::new() }
    }

    /// Begins again from this state, as if it had just been made, in the memory that it has.
    pub fn restart(&mut self, state: &State<T>) {
        let State { pose, twist, positions, velocities } = state;
        (self.state.pose, self.state.twist) = (*pose, *twist);
        self.state.positions.clone_from(positions);
        self.state.velocities.clone_from(velocities);
        (self.contacts.clear(), self.orders.clear());
        for list in [&mut self.torques, &mut self.ends, &mut self.dry] {
            (list.clear(), list.resize(state.positions.len(), T::zero()));
        }
    }

    /// All that the world pushes one of the body's parts with.
    pub fn force_on(&self, part: usize) -> Vector3<T> {
        self.contacts.iter().filter(|contact| contact.part == part).fold(Vector3::zeros(), |sum, contact| sum + contact.force)
    }
}

/// A body that moves nothing somewhere has no answer here, and the first step says why.
fn ease<T: Float>(body: &ArticulatedBody<T>) -> (Vec<T>, Vec<T>) {
    nominal(body).unwrap_or_else(|| (vec![T::one(); body.links().len() + 1], vec![T::one(); body.links().len()]))
}

impl<T: Float> Machine<T> {
    /// With hard contact, and motors that give whatever is asked.
    pub fn new(body: ArticulatedBody<T>) -> Self {
        let motors = vec![Motor::default(); body.links().len()];
        let ease = ease(&body);
        Self { body, motors, contact: Arc::new(Impulses::default()), ease }
    }

    pub fn body(&self) -> &ArticulatedBody<T> { &self.body }

    /// Makes the body another one: heavier, or with worn joints. What was worked out from the old
    /// one is worked out again.
    pub fn change(&mut self, change: impl FnOnce(&mut ArticulatedBody<T>)) {
        change(&mut self.body);
        self.ease = ease(&self.body);
    }

    /// One step. An error leaves the motion as it was.
    pub fn step(&self, motion: &mut Motion<T>, order: &JointCommand<T>, pushes: &[Push<T>], around: &dyn Surroundings<T>, dt: Duration, scratch: &mut Scratch<T>) -> Result<()> {
        let mut room = core::mem::take(&mut scratch.room);
        let done = self.through(motion, order, pushes, around, dt, scratch, &mut room);
        scratch.room = room;
        done
    }

    #[allow(clippy::too_many_arguments)]
    fn through(&self, motion: &mut Motion<T>, order: &JointCommand<T>, pushes: &[Push<T>], around: &dyn Surroundings<T>, step: Duration, scratch: &mut Scratch<T>, room: &mut Room<T>) -> Result<()> {
        let (body, dt, zero, one) = (&self.body, step.as_secs::<T>(), T::zero(), T::one());
        let (first, freedoms) = (body.first(), body.freedoms());

        // 1. The motors: what each one has heard, and what it can give.
        self.drive(motion, order, step, room)?;

        // 2. Where everything goes if it meets nothing.
        let mut now = body.look(&motion.state, scratch)?;
        now.accelerate(&room.torques, &room.yielding, pushes, dt)?;
        body.speed_after(&motion.state, now.scratch, dt, &mut room.free);

        // 3. What is in the way.
        let (rows, reach) = (&mut room.rows, self.contact.reach());
        rows.clear();
        (room.contacts.clear(), room.joints.clear());
        for (part, of) in body.parts().iter().enumerate() {
            around.meet(&now.solid(of), reach, &mut |m| {
                let friction = m.friction.unwrap_or(of.friction);
                // The nearest contact of the last step between the same two.
                let same = motion.contacts.iter().filter(|old| (old.part, old.solid) == (part, m.solid));
                let last = same.min_by(|a, b| (a.point - m.point).norm().partial_cmp(&(b.point - m.point).norm()).expect("a finite state"));
                let force = last.map_or(Vector3::zeros(), |old| old.force);
                let contact = Contact { part, solid: m.solid, point: m.point, normal: m.normal, gap: m.gap, friction, force };
                let ease = self.ease.0[of.link.unwrap_or(body.links().len())];
                if rows.contact(&now, &contact, of.link, ease, &room.free, reach * T::lit(0.25), dt) { room.contacts.push(contact) }
            });
        }
        for (i, link) in body.links().iter().enumerate() {
            let (joint, position, free) = (&link.joint, motion.state.positions[i], room.free[first + i]);
            if let Some([low, high]) = joint.range {
                let (gap, way) = if position - low < high - position { (position - low, one) } else { (high - position, -one) };
                // Also one that is still some way off, and would be past it by the end of the step.
                let ahead = if reach > zero { reach - free * way * dt } else { zero };
                if gap < ahead.max(reach) {
                    rows.joint(Block::End { gap }, first + i, freedoms, way, (motion.ends[i] * way).max(zero) * dt, self.ease.1[i]);
                    room.joints.push((i, way));
                }
            }
            if joint.friction > zero {
                rows.joint(Block::Dry { most: joint.friction }, first + i, freedoms, one, motion.dry[i] * dt, self.ease.1[i]);
                room.joints.push((i, one));
            }
        }

        // 4. What keeps it from going there.
        room.before.clear();
        if first > 0 { room.before.extend(motion.state.twist.linear.iter().chain(motion.state.twist.angular.iter())) }
        room.before.extend(&motion.state.velocities);
        if rows.problem.blocks.is_empty() {
            room.moves.clone_from(&room.free);
            room.kept.clone_from(&room.free);
        } else {
            now.mass_matrix();
            let mass = &mut now.scratch.matrix;
            for (i, link) in body.links().iter().enumerate() { mass[(first + i, first + i)] += (link.joint.damping + room.yielding[i]) * dt }
            if !split(mass, body.chain()) { return Err(Error::NotFinite) }
            rows.finish(mass, body.chain(), &room.before, &room.free, dt);
            self.contact.solve(&rows.problem, &mut rows.impulses, &mut rows.kept);
            rows.pushed(&rows.impulses, mass, body.chain(), &room.free, &mut room.moves);
            rows.pushed(&rows.kept, mass, body.chain(), &room.free, &mut room.kept);
        }
        body.carry(&mut motion.state, &room.moves, &room.kept, dt)?;

        // 5. What the next step has to know, from here on without an error.
        for i in 0..body.links().len() { motion.torques[i] = room.torques[i] - room.yielding[i] * (room.kept[first + i] - room.before[first + i]) }
        let mut force = room.rows.kept.iter().map(|&impulse| impulse / dt);
        for (contact, [n, a, b]) in room.contacts.iter_mut().zip(core::iter::from_fn(|| Some([force.next()?, force.next()?, force.next()?]))) {
            let [first, second] = along(&contact.normal);
            contact.force = contact.normal * n + first * a + second * b;
        }
        let held = &room.rows.kept[room.contacts.len() * 3..];
        core::mem::swap(&mut motion.contacts, &mut room.contacts);
        (motion.ends.fill(zero), motion.dry.fill(zero));
        for ((block, &(joint, way)), &impulse) in room.rows.problem.blocks[motion.contacts.len()..].iter().zip(&room.joints).zip(held) {
            (if let Block::End { .. } = block { &mut motion.ends } else { &mut motion.dry })[joint] = impulse * way / dt;
        }
        // An order waits here until the slowest motor has heard it.
        let slowest = self.motors.iter().map(|motor| motor.lag(step)).max().unwrap_or(0);
        let mut heard = if motion.orders.len() >= slowest { motion.orders.pop_front() } else { None };
        if slowest > 0 {
            match &mut heard { Some(old) => old.clone_from(order), None => heard = Some(order.clone()) }
            motion.orders.extend(heard);
        }
        Ok(())
    }

    /// Whether an order is one that this machine can carry out.
    pub fn check(&self, order: &JointCommand<T>) -> Result<()> {
        let wanted = self.body.links().len();
        let fits = |what, given: usize| if given == wanted { Ok(()) } else { Err(Error::WrongSize { what, given, wanted }) };
        fits("motors", self.motors.len())?;
        match order {
            JointCommand::Torques(torques) => fits("torques", torques.len())?,
            JointCommand::Targets { positions, feed_forward } => {
                fits("targets", positions.len())?;
                fits("torques", feed_forward.as_ref().map_or(wanted, Vec::len))?;
                if let Some(i) = self.motors.iter().position(|motor| motor.gains.is_none() && motor.peak > T::zero()) {
                    return Err(Error::NoGains(self.body.links()[i].joint.name.clone()));
                }
            }
        }
        // A motor would make the most of an order without end, so it is caught here.
        let (JointCommand::Torques(main) | JointCommand::Targets { positions: main, .. }) = order;
        let more = if let JointCommand::Targets { feed_forward: Some(more), .. } = order { &more[..] } else { &[] };
        if main.iter().chain(more).all(|v| v.is_finite()) { Ok(()) } else { Err(Error::NotFinite) }
    }

    /// What every motor gives in the coming step.
    fn drive(&self, motion: &Motion<T>, order: &JointCommand<T>, step: Duration, room: &mut Room<T>) -> Result<()> {
        self.check(order)?;
        let dt = step.as_secs::<T>();
        (room.torques.clear(), room.yielding.clear());
        for (i, motor) in self.motors.iter().enumerate() {
            let heard = match motor.lag(step) { 0 => Some(order), lag => motion.orders.len().checked_sub(lag).map(|at| &motion.orders[at]) };
            let (position, speed) = (motion.state.positions[i], motion.state.velocities[i]);
            let Drive { torque, yielding } = match (heard, &motor.gains) {
                (Some(JointCommand::Torques(torques)), _) => motor.give(torques[i], speed),
                (Some(JointCommand::Targets { positions, feed_forward }), Some(gains)) => {
                    motor.hold(gains, positions[i], feed_forward.as_ref().map_or(T::zero(), |more| more[i]), position, speed, dt)
                }
                _ => Drive::default(),
            };
            (room.torques.push(torque), room.yielding.push(yielding));
        }
        Ok(())
    }
}
