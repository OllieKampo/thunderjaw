use crate::travel::Moved;
use thunderjaw_core::{Float, Matrix, Transform2, Twist2, Vector};

/// How a robot goes along from scan to scan: a small Kalman filter in which the wheels and the
/// walls each have a say, by how sure they are. In an empty aisle where somebody walks along with
/// the robot, the wheels are the surer ones.
#[derive(Clone, Debug)]
pub(crate) struct Pace<T: Float> {
    /// For a robot without wheels, which goes on as it went.
    pub velocity: Twist2<T>,
    /// Of the pose, in its own frame, and then of the velocity.
    unsure: Matrix<T, 6, 6>,
}

/// How fast the velocity of a robot without wheels may change, as white noise: after one second
/// it is off by about 1 m/s and 3 rad/s.
const PUSH: [f64; 3] = [1.0, 1.0, 10.0];

impl<T: Float> Pace<T> {
    /// It stands on its first scan, and may be moving.
    pub fn new() -> Self {
        Self { velocity: Twist2::zero(), unsure: Matrix::from_fn(|i, j| if i == j && i >= 3 { T::one() } else { T::zero() }) }
    }

    /// How far the robot has come after some seconds, as the wheels say or, without them, as it
    /// went before and as the gyroscope says that it `turned`.
    pub fn go_on(&self, wheels: Option<&Moved<T>>, turned: Option<T>, secs: T) -> (Transform2<T>, Self) {
        let mut next = self.clone();
        let mut over = Matrix::<T, 6, 6>::identity();
        let mut noise = Matrix::<T, 6, 6>::zeros();
        let by = if let Some(moved) = wheels {
            noise.fixed_view_mut::<3, 3>(0, 0).copy_from(&moved.covariance);
            moved.by
        } else {
            for i in 0..3 {
                over[(i, i + 3)] = secs;
                let push = T::lit(PUSH[i]) * secs;
                noise[(i, i)] = push * secs * secs / T::lit(3.0);
                noise[(i, i + 3)] = push * secs / T::lit(2.0);
                noise[(i + 3, i)] = noise[(i, i + 3)];
                noise[(i + 3, i + 3)] = push;
            }
            if let Some(turned) = turned {
                next.velocity.angular = turned / secs;
                over[(2, 5)] = T::zero();
                for (i, j) in [(2, 5), (5, 2), (5, 5)] { noise[(i, j)] = T::zero() }
                noise[(2, 2)] = T::lit(1e-3) * secs;
            }
            Transform2::exp(&(next.velocity * secs))
        };
        over.fixed_view_mut::<3, 3>(0, 0).copy_from(&by.inverse().adjoint());
        next.unsure = over * self.unsure * over.transpose() + noise;
        (by, next)
    }

    /// Whether a pose is within reach. Nothing starts or stops as suddenly as a scan that was laid
    /// onto the wrong walls. `held` is how surely the walls hold each direction.
    pub fn allows(&self, off: &Twist2<T>, held: &Matrix<T, 3, 3>) -> bool {
        if off.linear.norm() < T::lit(0.1) { return true }
        let off = off.to_vector();
        let open = Matrix::identity() + self.pose() * held;
        open.try_inverse().is_none_or(|share| (held * share * off).dot(&off) < T::lit(25.0))
    }

    /// Takes in where the walls say that the robot is, seen from where it was thought to be, and
    /// gives back where it is.
    pub fn settle(&mut self, off: &Twist2<T>, held: &Matrix<T, 3, 3>) -> Twist2<T> {
        let Some(share) = (Matrix::identity() + self.pose() * held).try_inverse() else { return Twist2::zero() };
        let gain = self.unsure.fixed_view::<6, 3>(0, 0) * held * share;
        let by: Vector<T, 6> = gain * off.to_vector();
        let less = self.unsure - gain * self.unsure.fixed_view::<3, 6>(0, 0);
        self.unsure = (less + less.transpose()) * T::lit(0.5);
        self.velocity = Twist2::from_vector(&(self.velocity.to_vector() + by.fixed_rows::<3>(3)));
        Twist2::from_vector(&by.fixed_rows::<3>(0).into())
    }

    fn pose(&self) -> Matrix<T, 3, 3> { self.unsure.fixed_view::<3, 3>(0, 0).into() }
}
