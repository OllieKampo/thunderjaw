use crate::{BodyState, Error, Result, Robot, Touch, World};
use serde::{Deserialize, Serialize};
use thunderjaw_core::{Action, Angles, Duration, Float, GRAVITY, JointCommand, JointState, Transform3, Twist3, Vector};

/// A small machine that one push has to keep from falling over. Its state is a few numbers, its
/// joints' positions first and then their speeds, and the push is on the first joint.
pub trait Plant<const N: usize, T: Float = f64>: Clone + Send {
    const NAME: &'static str;
    /// Which numbers of the state are angles. Zero is upright.
    const ANGLES: Angles;

    /// How fast each number of the state changes.
    fn rates(&self, state: &Vector<T, N>, push: T) -> Vector<T, N>;
    /// The strongest push it can take, either way.
    fn strongest(&self) -> T;
    /// J, zero where the rod lies level and all is still. It stays the same without friction and push.
    fn energy(&self, state: &Vector<T, N>) -> T;
    /// How far its body has moved along its x axis, and how fast.
    fn moved(&self, _state: &Vector<T, N>) -> (T, T) { (T::zero(), T::zero()) }

    /// The state a step later, with the push held. The classical method of Runge and Kutta (1901).
    fn after(&self, state: &Vector<T, N>, push: T, dt: Duration) -> Vector<T, N> {
        let push = push.clamp(-self.strongest(), self.strongest());
        let (dt, half) = (dt.as_secs::<T>(), dt.as_secs::<T>() * T::lit(0.5));
        let a = self.rates(state, push);
        let b = self.rates(&(state + a * half), push);
        let c = self.rates(&(state + b * half), push);
        let d = self.rates(&(state + c * dt), push);
        state + (a + (b + c) * T::lit(2.0) + d) * (dt / T::lit(6.0))
    }
}

/// A rod on a motor. Its state is its angle from upright and how fast that changes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Pendulum<T: Float = f64> {
    pub mass: T,       // kg, the same all along the rod
    pub length: T,     // m
    pub friction: T,   // N·m per rad/s
    pub max_torque: T, // N·m
}

impl<T: Float> Default for Pendulum<T> {
    fn default() -> Self { Self { mass: T::one(), length: T::one(), friction: T::zero(), max_torque: T::lit(10.0) } }
}

impl<T: Float> Plant<2, T> for Pendulum<T> {
    const NAME: &'static str = "pendulum";
    const ANGLES: Angles = Angles::at(&[0]);

    fn rates(&self, state: &Vector<T, 2>, push: T) -> Vector<T, 2> {
        let [angle, speed] = (*state).into();
        let inertia = self.mass * self.length * self.length / T::lit(3.0); // about its end
        let falling = self.mass * T::lit(GRAVITY * 0.5) * self.length * angle.sin();
        Vector::from([speed, (falling + push - self.friction * speed) / inertia])
    }
    fn strongest(&self) -> T { self.max_torque }
    fn energy(&self, state: &Vector<T, 2>) -> T {
        let half = self.mass * self.length * T::lit(0.5);
        half * (self.length * state[1] * state[1] / T::lit(3.0) + T::lit(GRAVITY) * state[0].cos())
    }
}

/// A rod that stands on a cart. Its state is where the cart is, the rod's angle from upright,
/// positive where it leans forward, and how fast the two change. Barto, Sutton and Anderson (1983).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct CartPole<T: Float = f64> {
    pub cart: T,          // kg
    pub pole: T,          // kg, the same all along the rod
    pub length: T,        // m, of the rod
    pub cart_friction: T, // N per m/s
    pub pole_friction: T, // N·m per rad/s
    pub max_force: T,     // N, on the cart
}

impl<T: Float> Default for CartPole<T> {
    fn default() -> Self {
        let [cart, pole, length, max_force] = [1.0, 0.1, 1.0, 10.0].map(T::lit);
        Self { cart, pole, length, cart_friction: T::zero(), pole_friction: T::zero(), max_force }
    }
}

impl<T: Float> Plant<4, T> for CartPole<T> {
    const NAME: &'static str = "cart-pole";
    const ANGLES: Angles = Angles::at(&[1]);

    fn rates(&self, state: &Vector<T, 4>, push: T) -> Vector<T, 4> {
        let [_, angle, speed, turning] = (*state).into();
        let (sin, cos) = angle.sin_cos();
        // Lagrange's equations: two forces, and a 2 × 2 matrix of masses.
        let lever = self.pole * self.length * T::lit(0.5);
        let force = push - self.cart_friction * speed + lever * turning * turning * sin;
        let torque = lever * T::lit(GRAVITY) * sin - self.pole_friction * turning;
        let (all, both, inertia) = (self.cart + self.pole, lever * cos, lever * self.length * T::lit(2.0 / 3.0));
        let size = all * inertia - both * both;
        Vector::from([speed, turning, (inertia * force - both * torque) / size, (all * torque - both * force) / size])
    }
    fn strongest(&self) -> T { self.max_force }
    fn energy(&self, state: &Vector<T, 4>) -> T {
        let [_, angle, speed, turning] = (*state).into();
        let lever = self.pole * self.length * T::lit(0.5);
        let moving = (self.cart + self.pole) * speed * speed + lever * self.length * T::lit(2.0 / 3.0) * turning * turning;
        moving * T::lit(0.5) + lever * angle.cos() * (speed * turning + T::lit(GRAVITY))
    }
    fn moved(&self, state: &Vector<T, 4>) -> (T, T) { (state[0], state[2]) }
}

/// A plant that stands in a world, as a robot with joints. Encoders read it, orders push it and
/// a log keeps it, like any other robot.
#[derive(Clone, Debug)]
pub struct Standing<P: Plant<N, T>, const N: usize, T: Float = f64> {
    pub plant: P,
    pub state: Vector<T, N>,
    start: Transform3<T>,
    push: T,
    body: BodyState<T>,
    joints: JointState<T>,
}

impl<P: Plant<N, T>, const N: usize, T: Float> Standing<P, N, T> {
    pub fn new(plant: P, start: Transform3<T>, state: Vector<T, N>) -> Self {
        let mut new = Self { plant, state, start, push: T::zero(), body: BodyState::at_rest(start), joints: JointState::default() };
        new.show();
        new
    }

    /// What sensors see of the state.
    fn show(&mut self) {
        let (far, speed) = self.plant.moved(&self.state);
        self.body.pose = self.start * Transform3::from_translation(far, T::zero(), T::zero());
        self.body.twist = Twist3::planar(speed, T::zero(), T::zero());
        let (positions, velocities) = self.state.as_slice().split_at(N / 2);
        let mut efforts = vec![T::zero(); N / 2];
        efforts[0] = self.push;
        self.joints = JointState { positions: positions.to_vec(), velocities: velocities.to_vec(), efforts };
    }
}

impl<P: Plant<N, T>, const N: usize, T: Float> Robot<T> for Standing<P, N, T> {
    fn state(&self) -> &BodyState<T> { &self.body }
    fn joints(&self) -> Option<&JointState<T>> { Some(&self.joints) }

    fn check(&self, action: &Action<T>) -> Result<()> {
        match action {
            // One number per joint, and only the first joint has a motor.
            Action::Joints(JointCommand::Torques(torques)) if torques.len() == N / 2 => Ok(()),
            Action::Stop => Ok(()),
            Action::Joints(_) => Err(Error::CannotObey { robot: P::NAME, action: "joint target" }),
            _ => Err(Error::CannotObey { robot: P::NAME, action: "velocity" }),
        }
    }

    fn command(&mut self, action: &Action<T>) -> Result<()> {
        self.check(action)?;
        let push = if let Action::Joints(JointCommand::Torques(torques)) = action { torques[0] } else { T::zero() };
        self.push = push.clamp(-self.plant.strongest(), self.plant.strongest());
        Ok(())
    }

    fn advance(&mut self, _: &World, dt: Duration) -> Result<Option<Touch<T>>> {
        let before = self.body.velocity();
        self.state = self.plant.after(&self.state, self.push, dt);
        P::ANGLES.wrap(self.state.as_mut_slice());
        self.show();
        self.body.acceleration = (self.body.velocity() - before) / dt.as_secs::<T>();
        Ok(None)
    }
}
