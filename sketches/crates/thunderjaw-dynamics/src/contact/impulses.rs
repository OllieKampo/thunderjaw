use super::rows::hold;
use super::{Block, ContactSolver, Problem};
use thunderjaw_core::Float;

/// Hard contact: at the end of a step nothing moves into anything, and friction holds as long as it
/// can. It goes from contact to contact and mends one at a time, starting from the last step's
/// answer. Projected Gauss-Seidel: Catto (2005), on the law of Stewart and Trinkle (1996).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Impulses<T: Float = f64> {
    pub reach: T, // m
    /// It goes round at most this often, and stops once a round changes no speed by more than
    /// `tolerance`.
    pub rounds: u32,
    pub tolerance: T, // m/s, or rad/s
    /// The share of its depth by which a sunken part comes out in each step, and the fastest that
    /// it does. Only its place feels this and not its speed, so nothing jumps for having sunk in.
    pub recovery: T,
    pub push_out: T, // m/s
}

impl<T: Float> Default for Impulses<T> {
    fn default() -> Self {
        let l = T::lit;
        Self { reach: l(0.01), rounds: 20, tolerance: l(1e-5), recovery: l(0.2), push_out: l(1.0) }
    }
}

impl<T: Float> ContactSolver<T> for Impulses<T> {
    fn reach(&self) -> T { self.reach }

    fn solve(&self, p: &Problem<T>, impulses: &mut [T], kept: &mut [T]) {
        self.settle(p, impulses, true);
        kept.copy_from_slice(impulses);
        // Once more without the push outward, if there was any.
        if p.blocks.iter().any(|b| matches!(b, Block::Contact { gap, .. } | Block::End { gap } if *gap < T::zero())) { self.settle(p, kept, false) }
    }
}

impl<T: Float> Impulses<T> {
    pub fn cast<U: Float>(&self) -> Impulses<U> {
        let cast = |v: T| U::lit(v.to_f64());
        Impulses { reach: cast(self.reach), rounds: self.rounds, tolerance: cast(self.tolerance), recovery: cast(self.recovery), push_out: cast(self.push_out) }
    }

    fn settle(&self, p: &Problem<T>, impulses: &mut [T], outward: bool) {
        let zero = T::zero();
        // The least speed away from a surface: enough not to be past it when the step ends.
        let asked = |gap: T| match gap {
            gap if gap >= zero => -gap / p.dt,
            gap if outward => (-gap * self.recovery / p.dt).min(self.push_out),
            _ => zero,
        };
        for _ in 0..self.rounds {
            let (mut row, mut worst) = (0, zero);
            for block in &p.blocks {
                let size = p.coupling[(row, row)];
                let speed = p.speed(row, impulses);
                let last = impulses[row];
                match *block {
                    Block::Contact { gap, .. } | Block::End { gap } => impulses[row] = (last + (asked(gap) - speed) / size).max(zero),
                    Block::Dry { most } => impulses[row] = (last - speed / size).max(-most * p.dt).min(most * p.dt),
                }
                worst = worst.max((impulses[row] - last).abs() * size);
                if let Block::Contact { friction, .. } = *block {
                    let (a, last) = (&p.coupling, [impulses[row + 1], impulses[row + 2]]);
                    let a = [a[(row + 1, row + 1)], a[(row + 2, row + 1)], a[(row + 2, row + 2)]];
                    let speed = [p.speed(row + 1, impulses), p.speed(row + 2, impulses)];
                    let rest = [speed[0] - a[0] * last[0] - a[1] * last[1], speed[1] - a[1] * last[0] - a[2] * last[1]];
                    let next = hold(a, rest, friction * impulses[row]);
                    impulses[row + 1..row + 3].copy_from_slice(&next);
                    worst = worst.max((next[0] - last[0]).abs() * a[0]).max((next[1] - last[1]).abs() * a[2]);
                }
                row += block.rows();
            }
            if worst < self.tolerance { break }
        }
    }
}
