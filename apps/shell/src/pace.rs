//! Real time turned into steps.

use thunderjaw_core::Duration;

/// Says how many steps are due, so that simulated time keeps up with real
/// time however unevenly it is asked.
///
/// It reads no clock. Whoever asks says how much real time has gone, so a
/// test can say so too.
///
/// It stands in for the `Pacer` that `docs/sim.md` puts beside the simulator's
/// clock, and goes when that is built.
#[derive(Clone, Copy, Debug)]
pub struct Pace {
    step: Duration,
    /// Real time that has gone and was not yet turned into a step.
    owed: Duration,
}

impl Pace {
    /// The most real time that is made up for at once. A computer that is
    /// slower than this falls behind: simulated time then passes more slowly
    /// and no work piles up.
    pub const MOST: Duration = Duration::from_millis(100);

    /// A pace for steps of this length.
    ///
    /// # Panics
    ///
    /// If `step` is not longer than zero.
    pub fn new(step: Duration) -> Self {
        assert!(step > Duration::ZERO, "a step must be longer than zero");
        let owed = Duration::ZERO;
        Self { step, owed }
    }

    /// The length of a step.
    pub fn step(&self) -> Duration {
        self.step
    }

    /// How many steps are due, now that this much more real time has gone.
    /// What is left of a step counts the next time.
    pub fn due(&mut self, gone: Duration) -> u64 {
        self.owed = (self.owed + gone.max(Duration::ZERO)).min(Self::MOST.max(self.step));
        let steps = self.owed.div_steps(self.step);
        self.owed -= self.step * steps;
        steps.unsigned_abs()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use thunderjaw_core::Rng;

    const STEP: Duration = Duration::from_millis(2);

    #[test]
    fn uneven_slices_of_real_time_give_every_step() {
        let mut random = Rng::new(7);
        let whole = Duration::from_secs(10.0);
        for _ in 0..100 {
            let mut pace = Pace::new(STEP);
            let (mut gone, mut steps) = (Duration::ZERO, 0);
            while gone < whole {
                let slice = 0.001 + 0.049 * random.uniform::<f64>();
                let slice = Duration::from_secs(slice).min(whole - gone);
                gone += slice;
                steps += pace.due(slice);
            }
            assert_eq!(steps, 5_000);
        }
    }

    #[test]
    fn slices_shorter_than_a_step_add_up() {
        let mut pace = Pace::new(STEP);
        let slice = Duration::from_nanos(1_500_000);
        let steps: Vec<_> = (0..5).map(|_| pace.due(slice)).collect();
        assert_eq!(steps, [0, 1, 1, 1, 0]);
    }

    #[test]
    fn what_is_too_much_to_make_up_for_is_dropped() {
        let mut pace = Pace::new(STEP);
        assert_eq!(pace.due(Duration::from_secs(3_600.0)), 50);
        assert_eq!(pace.due(Duration::ZERO), 0);
        // A clock that was set back takes no step away.
        assert_eq!(pace.due(Duration::from_secs(-1.0)), 0);
        assert_eq!(pace.due(STEP), 1);
    }

    #[test]
    fn a_step_longer_than_the_most_still_comes() {
        let mut pace = Pace::new(Duration::from_millis(250));
        let steps: Vec<_> = (0..6)
            .map(|_| pace.due(Duration::from_millis(50)))
            .collect();
        assert_eq!(steps, [0, 0, 0, 0, 1, 0]);
    }
}
