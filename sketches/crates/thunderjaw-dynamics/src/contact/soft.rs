use super::rows::hold;
use super::{Block, ContactSolver, Problem};
use nalgebra::Matrix3;
use thunderjaw_core::{Float, Vector3};

/// Soft contact, as MuJoCo has it: the deeper a part has sunk in, the harder it is pushed back,
/// and friction creeps a little. The answer is the least of one convex sum, so there is only one.
/// Todorov (2014), and MuJoCo's documentation for the numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Soft<T: Float = f64> {
    /// How long a contact takes to push out what has sunk in, and how damped that is: `solref`.
    pub time: T, // s
    pub damping_ratio: T,
    /// How much of the push is asked for at the surface and from `width` on: `solimp`.
    pub least: T,
    pub most: T,
    pub width: T, // m
    /// How much harder friction holds than the surface: `impratio`.
    pub grip: T,
    pub rounds: u32,
    pub tolerance: T, // m/s, or rad/s
}

impl<T: Float> Default for Soft<T> {
    fn default() -> Self {
        let l = T::lit;
        Self { time: l(0.02), damping_ratio: l(1.0), least: l(0.9), most: l(0.95), width: l(0.001), grip: l(1.0), rounds: 50, tolerance: l(1e-6) }
    }
}

impl<T: Float> Soft<T> {
    pub fn cast<U: Float>(&self) -> Soft<U> {
        let cast = |v: T| U::lit(v.to_f64());
        let [time, damping_ratio, least, most] = [self.time, self.damping_ratio, self.least, self.most].map(cast);
        Soft { time, damping_ratio, least, most, width: cast(self.width), grip: cast(self.grip), rounds: self.rounds, tolerance: cast(self.tolerance) }
    }

    /// How much of the push is asked for this deep.
    fn share(&self, depth: T) -> T {
        let (x, one, two) = ((depth.abs() / self.width).min(T::one()), T::one(), T::lit(2.0));
        let bend = if x < T::lit(0.5) { two * x * x } else { one - two * (one - x) * (one - x) };
        self.least + bend * (self.most - self.least)
    }
}

impl<T: Float> ContactSolver<T> for Soft<T> {
    fn reach(&self) -> T { T::zero() }

    fn solve(&self, p: &Problem<T>, impulses: &mut [T], kept: &mut [T]) {
        let (zero, one, two) = (T::zero(), T::one(), T::lit(2.0));
        // No faster than two steps, or it would swing.
        let time = self.time.max(p.dt * two);
        let (damping, stiffness) = (two / (self.most * time), (self.most * time * self.damping_ratio).powi(-2));
        for _ in 0..self.rounds {
            let (mut row, mut worst) = (0, zero);
            for (block, &nominal) in p.blocks.iter().zip(&p.nominal) {
                let gap = match *block { Block::Contact { gap, .. } | Block::End { gap } => gap, Block::Dry { .. } => zero };
                let share = self.share(gap);
                let soft = (one - share) / share * nominal;
                // How far a row is from the speed at which a damped spring would take it back.
                let off = |row: usize, soft: T, gap: T, impulses: &[T]| {
                    p.speed(row, impulses) + impulses[row] * soft - p.before[row] * (one - p.dt * damping) + p.dt * stiffness * share * gap
                };
                let (last, size) = (impulses[row], p.coupling[(row, row)] + soft);
                match *block {
                    Block::Contact { friction, .. } => {
                        let slack = soft / self.grip;
                        let of = |i: usize, j: usize| p.coupling[(row + i, row + j)] + if i != j { zero } else if i == 0 { soft } else { slack };
                        let a = Matrix3::from_fn(of);
                        let old = Vector3::new(last, impulses[row + 1], impulses[row + 2]);
                        let off = Vector3::new(off(row, soft, gap, impulses), off(row + 1, slack, zero, impulses), off(row + 2, slack, zero, impulses));
                        let new = cone(&a, &off, &old, friction);
                        impulses[row..row + 3].copy_from_slice(new.as_slice());
                        worst = worst.max((a * (new - old)).amax());
                    }
                    Block::End { .. } => impulses[row] = (last - off(row, soft, gap, impulses) / size).max(zero),
                    Block::Dry { most } => impulses[row] = (last - off(row, soft, zero, impulses) / size).max(-most * p.dt).min(most * p.dt),
                }
                worst = worst.max((impulses[row] - last).abs() * size);
                row += block.rows();
            }
            if worst < self.tolerance { break }
        }
        kept.copy_from_slice(impulses);
    }
}

/// One contact by itself: its force stays within a cone, first along the ray it is on, and then
/// across. This is where it differs from hard contact, whose friction never lifts anything.
fn cone<T: Float>(a: &Matrix3<T>, off: &Vector3<T>, old: &Vector3<T>, friction: T) -> Vector3<T> {
    let slip = (off.y * off.y + off.z * off.z).sqrt();
    let ray = match old.x > T::zero() {
        true => *old,
        // From nothing, the way that gains the most.
        false if slip > T::zero() => Vector3::new(T::one(), -off.y / slip * friction, -off.z / slip * friction),
        false => Vector3::x(),
    };
    let start = if old.x > T::zero() { T::one() } else { T::zero() };
    let new = ray * (start - ray.dot(off) / ray.dot(&(a * ray))).max(T::zero());
    let off = off + a * (new - old);
    let size = [a.m22, a.m23, a.m33];
    let rest = [off.y - a.m22 * new.y - a.m23 * new.z, off.z - a.m23 * new.y - a.m33 * new.z];
    let [y, z] = hold(size, rest, friction * new.x);
    Vector3::new(new.x, y, z)
}
