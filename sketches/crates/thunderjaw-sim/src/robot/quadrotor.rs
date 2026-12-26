use serde::{Deserialize, Serialize};
use super::{BodyState, Robot};
use crate::{Error, Result, Shape, Solid, Touch, World};
use thunderjaw_core::{
    Action, Duration, Float, GRAVITY, Matrix, Rotation, Transform3, Twist3, Vector, Vector3, VelocityCommand,
    wrap_angle,
};

/// One rigid body with four rotors. Mahony, Kumar and Corke (2012). Arrives in 0.5.0.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Quadrotor<T: Float = f64> {
    pub mass: T,                // kg
    pub inertia: Vector3<T>,    // kg·m², about the body's own axes
    pub arm: T,                 // m, from the middle to each rotor
    pub torque_per_thrust: T,   // m, how hard a rotor twists the body for each newton it lifts
    pub max_thrust: T,          // N, one rotor
    pub drag: T,                // N per m/s
    pub gains: FlightGains<T>,
}

/// A quadrotor in the air: its settings, its order and where it is.
#[derive(Clone, Debug)]
pub struct Flying<T: Float = f64> {
    pub craft: Quadrotor<T>,
    order: Order<T>,
    facing: T, // rad, the heading that velocity mode holds
    state: BodyState<T>,
}

/// The inner loop of velocity mode. It sits in the model, as joint gains sit in the actuator.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct FlightGains<T: Float = f64> {
    pub velocity: T,  // 1/s
    pub attitude: T,  // 1/s²
    pub rate: T,      // 1/s
    pub max_tilt: T,  // rad
}

#[derive(Clone, Copy, Debug)]
enum Order<T: Float> {
    Velocity(VelocityCommand<T>),
    Thrusts([T; 4]),
}

impl<T: Float> Default for Quadrotor<T> {
    /// 1 kg and 40 cm across, and it can lift about twice its weight.
    fn default() -> Self {
        let l = T::lit;
        Self {
            mass: l(1.0),
            inertia: Vector3::new(l(0.01), l(0.01), l(0.018)),
            arm: l(0.17),
            torque_per_thrust: l(0.016),
            max_thrust: l(5.0),
            drag: l(0.1),
            gains: FlightGains { velocity: l(3.0), attitude: l(150.0), rate: l(25.0), max_tilt: l(0.6) },
        }
    }
}

impl<T: Float> Quadrotor<T> {
    /// The thrust and the three torques that the four rotors give together. Rotors sit at 45°
    /// to the body's axes, front left first and then anticlockwise.
    fn mixer(&self) -> Matrix<T, 4, 4> {
        let (a, k, one) = (self.arm * T::frac_pi_4().sin(), self.torque_per_thrust, T::one());
        Matrix::<T, 4, 4>::from_rows(&[
            [one, one, one, one].into(), // lift
            [a, a, -a, -a].into(),       // roll
            [-a, a, a, -a].into(),       // pitch
            [k, -k, k, -k].into(),       // yaw: neighbours spin opposite ways
        ])
    }

    /// A flat disc over arms and rotors.
    fn body(&self) -> Solid<T> {
        Solid::new(Shape::Cylinder { radius: self.arm + T::lit(0.03), height: T::lit(0.1) }, Transform3::identity())
    }
}

impl<T: Float> Flying<T> {
    pub fn new(craft: Quadrotor<T>, start: Transform3<T>) -> Self {
        let order = Order::Velocity(VelocityCommand::default());
        Self { craft, order, facing: start.to_planar().angle, state: BodyState::at_rest(start) }
    }

    /// Velocity in, rotor thrusts out. Mellinger and Kumar (2011).
    fn fly(&self, order: &VelocityCommand<T>) -> [T; 4] {
        let Quadrotor { mass, inertia, drag, gains, .. } = self.craft;
        let (pose, twist) = (&self.state.pose, &self.state.twist);
        let gravity = T::lit(GRAVITY);

        // 1. Which way should the body push to reach the velocity asked for? The order is level
        //    with the ground, whatever the tilt, and counts from the way the robot faces.
        let heading = Rotation::from_euler_angles(T::zero(), T::zero(), self.facing);
        let wanted = heading * Vector3::new(order.forward, order.sideways, order.up);
        let spin = Vector3::new(T::zero(), T::zero(), order.turn);
        let mut push = (wanted - self.state.velocity()) * gains.velocity
            + wanted * (drag / mass) // holds the speed against drag
            + spin.cross(&wanted); //              and leans into a turn
        push.z = (push.z + gravity).max(gravity * T::lit(0.2)); // never stops pushing up
        let level = push.xy().cap_magnitude(push.z * gains.max_tilt.tan());
        let push = Vector3::new(level.x, level.y, push.z);

        // 2. Tilt until the rotors point that way, still facing the same heading.
        let up = push.normalize();
        let left = up.cross(&(heading * Vector3::x())).normalize();
        let axes = Matrix::<T, 3, 3>::from_columns(&[left.cross(&up), left, up]);
        let target = Rotation::from_rotation_matrix(&nalgebra::Rotation3::from_matrix_unchecked(axes));
        let error = (pose.rotation.inverse() * target).scaled_axis();
        let turn = pose.rotation.inverse() * spin - twist.angular;
        let angular = error * gains.attitude + turn * gains.rate;

        // 3. Share it out between the rotors, within what each can lift.
        let lift = mass * push.dot(&pose.direction_to_parent(Vector3::z()));
        let torque = inertia.component_mul(&angular);
        let wanted = Vector::<T, 4>::new(lift, torque.x, torque.y, torque.z);
        let thrusts = self.craft.mixer().try_inverse().expect("four rotors, four directions") * wanted;
        thrusts.map(|t| t.clamp(T::zero(), self.craft.max_thrust)).into()
    }
}

impl<T: Float> Robot<T> for Flying<T> {
    fn state(&self) -> &BodyState<T> { &self.state }

    fn check(&self, action: &Action<T>) -> Result<()> {
        if let Action::Joints(_) = action { Err(Error::CannotObey { robot: "quadrotor", action: "joint" }) } else { Ok(()) }
    }

    fn command(&mut self, action: &Action<T>) -> Result<()> {
        self.check(action)?;
        self.order = match action {
            Action::Velocity(order) => Order::Velocity(*order),
            Action::Thrusts(thrusts) => Order::Thrusts(*thrusts),
            _ => Order::Velocity(VelocityCommand::default()), // hover
        };
        Ok(())
    }

    fn advance(&mut self, world: &World, dt: Duration) -> Result<Option<Touch<T>>> {
        let dt = dt.as_secs::<T>();
        let now = self.state;
        let thrusts = match self.order {
            Order::Velocity(order) => {
                self.facing = wrap_angle(self.facing + order.turn * dt);
                self.fly(&order)
            }
            Order::Thrusts(thrusts) => {
                self.facing = now.pose.to_planar().angle;
                thrusts.map(|t| t.clamp(T::zero(), self.craft.max_thrust))
            }
        };
        let Quadrotor { mass, inertia, drag, .. } = self.craft;
        let made = self.craft.mixer() * Vector::<T, 4>::from(thrusts);

        // Newton for the middle of the body, Euler for its turning. Velocities first and then
        // the pose, which is the semi-implicit Euler that dynamics uses as well.
        let lift = now.pose.direction_to_parent(Vector3::z() * made[0]);
        let velocity = now.velocity();
        let mut acceleration = (lift - velocity * drag) / mass;
        acceleration.z -= T::lit(GRAVITY);
        let velocity = velocity + acceleration * dt;

        let spin = now.twist.angular;
        let torque = Vector3::new(made[1], made[2], made[3]);
        let gyro = spin.cross(&inertia.component_mul(&spin));
        let spin = spin + (torque - gyro).component_div(&inertia) * dt;

        let step = Transform3::new(Rotation::from_scaled_axis(spin * dt), Vector3::zeros());
        let mut pose = now.pose * step;
        pose.translation += velocity * dt;

        let touch = world.touch(&self.craft.body(), &pose);
        self.state = match touch {
            None => {
                let twist = Twist3 { linear: pose.direction_to_child(velocity), angular: spin };
                BodyState { pose, twist, acceleration }
            }
            Some(_) => now.after(now.pose, Twist3::zero(), dt),
        };
        Ok(touch)
    }

    fn solids(&mut self, tell: &mut dyn FnMut(Solid<T>)) { tell(Solid { at: self.state.pose, ..self.craft.body() }) }
}
