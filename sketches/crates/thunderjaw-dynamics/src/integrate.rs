use crate::{ArticulatedBody, Error, Push, Result, Scratch, State};
use thunderjaw_core::{Duration, Float, Rotation, Transform3, Twist3, Vector3};

impl<T: Float> ArticulatedBody<T> {
    /// One step with these torques held, in empty space: it meets nothing, and its joints turn
    /// past the ends of their range. A `Machine` has both. First the velocities, and then the
    /// places with the new ones: semi-implicit Euler. An error leaves the state as it was.
    pub fn step(&self, state: &mut State<T>, torques: &[T], pushes: &[Push<T>], dt: Duration, scratch: &mut Scratch<T>) -> Result<()> {
        let dt = dt.as_secs::<T>();
        self.look(state, scratch)?.accelerate(torques, &[], pushes, dt)?;
        let mut speed = core::mem::take(&mut scratch.room.free);
        self.speed_after(state, scratch, dt, &mut speed);
        let done = self.carry(state, &speed, &speed, dt);
        scratch.room.free = speed;
        done
    }

    /// The body's velocity at the end of a step, along the axes that the base has at its start. In
    /// those a body that spins as it falls keeps its momentum.
    pub(crate) fn speed_after(&self, state: &State<T>, scratch: &Scratch<T>, dt: T, into: &mut Vec<T>) {
        let a = &scratch.answer;
        into.clear();
        if self.is_floating() {
            let twist = &state.twist;
            into.extend((twist.linear + (a.base.linear + twist.angular.cross(&twist.linear)) * dt).iter());
            into.extend((twist.angular + a.base.angular * dt).iter());
        }
        into.extend(state.velocities.iter().zip(&a.joints).map(|(&speed, &a)| speed + a * dt));
    }

    /// Moves everything at one speed, and leaves it with another.
    pub(crate) fn carry(&self, state: &mut State<T>, moves: &[T], kept: &[T], dt: T) -> Result<()> {
        if !moves.iter().chain(kept).all(|v| v.is_finite()) { return Err(Error::NotFinite) }
        let (first, turn) = (self.first(), state.pose.rotation);
        if first > 0 {
            let part = |speed: &[T], from: usize| Vector3::new(speed[from], speed[from + 1], speed[from + 2]);
            let rotation = Rotation::new_normalize((turn * Rotation::from_scaled_axis(part(moves, 3) * dt)).into_inner());
            let place = state.pose.translation + turn * part(moves, 0) * dt;
            if !place.iter().all(|v| v.is_finite()) { return Err(Error::NotFinite) }
            state.pose = Transform3::new(rotation, place);
            state.twist = Twist3 { linear: rotation.inverse() * (turn * part(kept, 0)), angular: part(kept, 3) };
        }
        for (position, &speed) in state.positions.iter_mut().zip(&moves[first..]) { *position += speed * dt }
        state.velocities.copy_from_slice(&kept[first..]);
        Ok(())
    }
}
