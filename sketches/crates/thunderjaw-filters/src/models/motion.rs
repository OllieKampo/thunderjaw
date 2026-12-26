use crate::{Angles, MotionModel};
use nalgebra::Rotation2;
use thunderjaw_core::{Duration, Float, Matrix, Odometry, Vector, Vector2};

/// A thing in D dimensions that keeps going, near enough. The state is its position and then its
/// velocity.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", deny_unknown_fields))]
pub struct ConstantVelocity<const D: usize, T: Float = f64> {
    pub wander: T, // m/s, how far each speed strays in one second
}

impl<const D: usize, const N: usize, T: Float> MotionModel<N, T> for ConstantVelocity<D, T> {
    type Control = ();
    const LINEAR: bool = true;

    fn predict(&self, state: &Vector<T, N>, _: &(), dt: Duration) -> Vector<T, N> {
        const { assert!(N == 2 * D, "the state is a position and a velocity, so N is twice D") }
        let mut next = *state;
        for axis in 0..D {
            next[axis] += state[D + axis] * dt.as_secs();
        }
        next
    }

    fn jacobian(&self, _: &Vector<T, N>, _: &(), dt: Duration) -> Matrix<T, N, N> {
        let mut f = Matrix::identity();
        for axis in 0..D {
            f[(axis, D + axis)] = dt.as_secs();
        }
        f
    }

    fn process_noise(&self, _: &Vector<T, N>, _: &(), dt: Duration) -> Matrix<T, N, N> {
        let mut q = Matrix::zeros();
        for axis in 0..D {
            let block = wandering(self.wander, dt.as_secs());
            q[(axis, axis)] = block[0];
            q[(axis, D + axis)] = block[1];
            q[(D + axis, axis)] = block[1];
            q[(D + axis, D + axis)] = block[2];
        }
        q
    }
}

/// Position, position with speed, and speed: what a wandering speed does to a covariance. Two
/// steps of 10 ms give exactly what one of 20 ms does, so the filter's rate changes nothing.
fn wandering<T: Float>(wander: T, dt: T) -> [T; 3] {
    let q = wander * wander * dt;
    [q * dt * dt * T::lit(1.0 / 3.0), q * dt * T::lit(0.5), q]
}

/// A thing in D dimensions that keeps speeding up or braking as it does now, near enough. The
/// state is its position, its velocity and its acceleration.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", deny_unknown_fields))]
pub struct ConstantAcceleration<const D: usize, T: Float = f64> {
    pub wander: T, // m/s², how far each acceleration strays in one second
}

impl<const D: usize, const N: usize, T: Float> MotionModel<N, T> for ConstantAcceleration<D, T> {
    type Control = ();
    const LINEAR: bool = true;

    fn predict(&self, state: &Vector<T, N>, control: &(), dt: Duration) -> Vector<T, N> {
        self.jacobian(state, control, dt) * state
    }

    fn jacobian(&self, _: &Vector<T, N>, _: &(), dt: Duration) -> Matrix<T, N, N> {
        const { assert!(N == 3 * D, "the state is a position, a velocity and an acceleration, so N is three times D") }
        let dt = dt.as_secs::<T>();
        let mut f = Matrix::identity();
        for axis in 0..D {
            f[(axis, D + axis)] = dt;
            f[(D + axis, 2 * D + axis)] = dt;
            f[(axis, 2 * D + axis)] = dt * dt * T::lit(0.5);
        }
        f
    }

    fn process_noise(&self, _: &Vector<T, N>, _: &(), dt: Duration) -> Matrix<T, N, N> {
        let block = twice_removed(self.wander, dt.as_secs());
        // The same three numbers for each axis, and nothing between two axes.
        Matrix::from_fn(|r, c| if r % D == c % D { block[r / D][c / D] } else { T::zero() })
    }
}

/// What a wandering number does to a speed that follows it, and to the position that follows the
/// speed: the covariance of position, speed and the number itself.
fn twice_removed<T: Float>(wander: T, dt: T) -> [[T; 3]; 3] {
    let [p, ps, s] = wandering(wander, dt);
    let far = p * T::lit(0.5); // position with the number
    let place = p * dt * dt * T::lit(3.0 / 20.0);
    let middle = p * dt * T::lit(3.0 / 8.0);
    [[place, middle, far], [middle, p, ps], [far, ps, s]]
}

/// A thing in the plane that keeps its speed and its turn rate, near enough. The state is x, y,
/// their two speeds, and the turn rate. `Unicycle` moves the same way, but it needs to know
/// which way the thing faces, and one look at a stranger does not tell.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", deny_unknown_fields))]
pub struct CoordinatedTurn<T: Float = f64> {
    pub wander: T,      // m/s, how far each speed strays in one second
    pub turn_wander: T, // rad/s, in one second
}

impl<T: Float> MotionModel<5, T> for CoordinatedTurn<T> {
    type Control = ();

    fn predict(&self, state: &Vector<T, 5>, _: &(), dt: Duration) -> Vector<T, 5> {
        let dt = dt.as_secs::<T>();
        let [x, y, _, _, turn] = (*state).into();
        let velocity = state.fixed_rows::<2>(2).into_owned();
        let moved = Arc::new(turn * dt).moved(T::zero(), velocity * dt);
        let velocity = Rotation2::new(turn * dt) * velocity;
        [x + moved.x, y + moved.y, velocity.x, velocity.y, turn].into()
    }

    fn jacobian(&self, state: &Vector<T, 5>, _: &(), dt: Duration) -> Matrix<T, 5, 5> {
        let dt = dt.as_secs::<T>();
        let (turned, velocity) = (state[4] * dt, state.fixed_rows::<2>(2).into_owned());
        let arc = Arc::new(turned);
        let after = Rotation2::new(turned) * velocity;
        let mut f = Matrix::<T, 5, 5>::identity();
        f.fixed_view_mut::<2, 2>(0, 2).copy_from(&(arc.turned(T::zero()) * (arc.shorter * dt)));
        f.fixed_view_mut::<2, 1>(0, 4).copy_from(&(arc.by_turn(T::zero(), velocity * dt) * dt));
        f.fixed_view_mut::<2, 2>(2, 2).copy_from(&Rotation2::new(turned).into_inner());
        f.fixed_view_mut::<2, 1>(2, 4).copy_from(&(Vector2::new(-after.y, after.x) * dt));
        f
    }

    fn process_noise(&self, state: &Vector<T, 5>, _: &(), dt: Duration) -> Matrix<T, 5, 5> {
        let dt = dt.as_secs::<T>();
        let [p, ps, s] = wandering(self.wander, dt);
        // A turn rate that strays pushes the velocity sideways.
        let bend = twice_removed(self.turn_wander, dt);
        let side = [-state[3], state[2]];
        let mut q = Matrix::<T, 5, 5>::zeros();
        for a in 0..2 {
            (q[(a, a)], q[(a, 2 + a)], q[(2 + a, a)], q[(2 + a, 2 + a)]) = (p, ps, ps, s);
            for b in 0..2 {
                for (r, c) in [(0, 0), (0, 1), (1, 0), (1, 1)] {
                    q[(2 * r + a, 2 * c + b)] += side[a] * side[b] * bend[r][c];
                }
            }
            for r in 0..2 {
                (q[(2 * r + a, 4)], q[(4, 2 * r + a)]) = (side[a] * bend[r][2], side[a] * bend[2][r]);
            }
        }
        q[(4, 4)] = bend[2][2];
        q
    }
}

/// A robot in the plane that keeps its speed and its turn rate, near enough. The state is x, y,
/// heading, forward speed, turn rate. Every sensor on it is then a reading of the state.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Unicycle<T: Float = f64> {
    pub speed_wander: T, // m/s, in one second
    pub turn_wander: T,  // rad/s, in one second
}

impl<T: Float> Default for Unicycle<T> {
    /// A robot that gets to full speed in about half a second.
    fn default() -> Self { Self { speed_wander: T::lit(1.0), turn_wander: T::lit(2.0) } }
}

impl<T: Float> MotionModel<5, T> for Unicycle<T> {
    type Control = ();

    fn angles(&self) -> Angles { Angles::at(&[2]) }

    fn predict(&self, state: &Vector<T, 5>, _: &(), dt: Duration) -> Vector<T, 5> {
        let dt = dt.as_secs::<T>();
        let [x, y, heading, speed, turn] = (*state).into();
        let arc = Arc::new(turn * dt);
        let moved = arc.moved(heading, Vector2::new(speed * dt, T::zero()));
        [x + moved.x, y + moved.y, heading + turn * dt, speed, turn].into()
    }

    fn jacobian(&self, state: &Vector<T, 5>, _: &(), dt: Duration) -> Matrix<T, 5, 5> {
        let dt = dt.as_secs::<T>();
        let [_, _, heading, speed, turn] = (*state).into();
        let (arc, along) = (Arc::new(turn * dt), Vector2::new(speed * dt, T::zero()));
        let mut f = Matrix::<T, 5, 5>::identity();
        f.fixed_view_mut::<2, 1>(0, 2).copy_from(&arc.by_heading(heading, along));
        f.fixed_view_mut::<2, 1>(0, 3).copy_from(&arc.moved(heading, Vector2::new(dt, T::zero())));
        f.fixed_view_mut::<2, 1>(0, 4).copy_from(&(arc.by_turn(heading, along) * dt));
        f[(2, 4)] = dt;
        f
    }

    fn process_noise(&self, state: &Vector<T, 5>, _: &(), dt: Duration) -> Matrix<T, 5, 5> {
        let dt = dt.as_secs::<T>();
        let (along, across) = (state[2] + state[4] * dt * T::lit(0.5)).sin_cos();
        let way = Vector2::new(across, along);
        let [p, ps, s] = wandering(self.speed_wander, dt);
        let [h, ht, t] = wandering(self.turn_wander, dt);
        let mut q = Matrix::<T, 5, 5>::zeros();
        q.fixed_view_mut::<2, 2>(0, 0).copy_from(&(way * way.transpose() * p));
        for axis in 0..2 {
            q[(axis, 3)] = way[axis] * ps;
            q[(3, axis)] = way[axis] * ps;
        }
        (q[(3, 3)], q[(2, 2)], q[(4, 4)]) = (s, h, t);
        (q[(2, 4)], q[(4, 2)]) = (ht, ht);
        q
    }
}

/// A robot in the plane that moves as its wheels say. The state is x, y and heading, and what
/// drives it is a reading of the wheels, which brings its own noise.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct DeadReckoning<T: Float = f64> {
    /// Multiplies the covariance of the odometry: 1 takes it at its word, and more leaves room
    /// for slip and for wheels that are not quite the size on paper.
    pub doubt: T,
}

impl<T: Float> Default for DeadReckoning<T> {
    fn default() -> Self { Self { doubt: T::one() } }
}

impl<T: Float> DeadReckoning<T> {
    /// How the new state answers to each speed the wheels gave: forward, sideways and turn.
    pub fn by_speeds(&self, state: &Vector<T, 3>, wheels: &Odometry<T>, dt: Duration) -> Matrix<T, 3, 3> {
        let dt = dt.as_secs::<T>();
        let (heading, along) = (state[2], wheels.twist.linear.xy() * dt);
        let arc = Arc::new(wheels.twist.angular.z * dt);
        let mut slope = Matrix::<T, 3, 3>::zeros();
        slope.fixed_view_mut::<2, 2>(0, 0).copy_from(&(arc.turned(heading) * (arc.shorter * dt)));
        slope.fixed_view_mut::<2, 1>(0, 2).copy_from(&(arc.by_turn(heading, along) * dt));
        slope[(2, 2)] = dt;
        slope
    }
}

impl<T: Float> MotionModel<3, T> for DeadReckoning<T> {
    type Control = Odometry<T>;

    fn angles(&self) -> Angles { Angles::at(&[2]) }

    fn predict(&self, state: &Vector<T, 3>, wheels: &Odometry<T>, dt: Duration) -> Vector<T, 3> {
        let dt = dt.as_secs::<T>();
        let turned = wheels.twist.angular.z * dt;
        let moved = Arc::new(turned).moved(state[2], wheels.twist.linear.xy() * dt);
        [state[0] + moved.x, state[1] + moved.y, state[2] + turned].into()
    }

    fn jacobian(&self, state: &Vector<T, 3>, wheels: &Odometry<T>, dt: Duration) -> Matrix<T, 3, 3> {
        let dt = dt.as_secs::<T>();
        let arc = Arc::new(wheels.twist.angular.z * dt);
        let mut f = Matrix::<T, 3, 3>::identity();
        f.fixed_view_mut::<2, 1>(0, 2).copy_from(&arc.by_heading(state[2], wheels.twist.linear.xy() * dt));
        f
    }

    fn process_noise(&self, state: &Vector<T, 3>, wheels: &Odometry<T>, dt: Duration) -> Matrix<T, 3, 3> {
        let by_wheels = self.by_speeds(state, wheels, dt);
        let flat = [0, 1, 5]; // forward, sideways, turn
        let noise = Matrix::<T, 3, 3>::from_fn(|r, c| wheels.twist_covariance[(flat[r], flat[c])]);
        by_wheels * noise * by_wheels.transpose() * self.doubt
    }
}

/// Driving a distance while turning. The way made good is the straight line across the arc: it
/// points halfway between the old and the new heading, and is shorter by sin(h)/h.
struct Arc<T: Float> {
    half: T,
    shorter: T,
    slope: T, // of `shorter`, by the half turn
}

impl<T: Float> Arc<T> {
    fn new(turned: T) -> Self {
        let half = turned * T::lit(0.5);
        let square = half * half;
        let (shorter, slope) = if square < T::lit(1e-2) {
            // Series, because the exact forms lose their digits near zero.
            let l = T::lit;
            (
                T::one() - square * (l(1.0 / 6.0) - square * (l(1.0 / 120.0) - square * l(1.0 / 5040.0))),
                -half * (l(1.0 / 3.0) - square * (l(1.0 / 30.0) - square * l(1.0 / 840.0))),
            )
        } else {
            let (sin, cos) = half.sin_cos();
            (sin / half, (half * cos - sin) / square)
        };
        Self { half, shorter, slope }
    }

    fn turned(&self, heading: T) -> Matrix<T, 2, 2> { Rotation2::new(heading + self.half).into_inner() }

    fn moved(&self, heading: T, along: Vector2<T>) -> Vector2<T> {
        self.turned(heading) * along * self.shorter
    }

    /// How that answers to the heading: a quarter turn to the left of it.
    fn by_heading(&self, heading: T, along: Vector2<T>) -> Vector2<T> {
        let moved = self.moved(heading, along);
        Vector2::new(-moved.y, moved.x)
    }

    /// And to the angle turned.
    fn by_turn(&self, heading: T, along: Vector2<T>) -> Vector2<T> {
        (self.by_heading(heading, along) + self.turned(heading) * along * self.slope) * T::lit(0.5)
    }
}
