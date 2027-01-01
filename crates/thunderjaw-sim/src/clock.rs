//! Time in a simulation, and how fast it passes for who is watching.

use crate::{Error, Result};
use thunderjaw_core::checks::above_zero;
use thunderjaw_core::{ClockCommand, Duration, Time};

/// The time in a simulation, counted in whole steps, so that it never
/// drifts.
///
/// ```
/// use thunderjaw_core::Duration;
/// use thunderjaw_sim::Clock;
///
/// let mut clock = Clock::new(Duration::from_millis(2))?;
/// clock.tick();
/// assert_eq!(clock.now().as_nanos(), 2_000_000);
/// assert!(Clock::new(Duration::ZERO).is_err());
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clock {
    step: Duration,
    steps: i64,
}

/// The share by which the rate of a sensor may move so that it fits.
const MOVES_BY: f64 = 0.05;

impl Clock {
    /// A clock that stands at zero. A step that does not go forward is
    /// refused.
    pub fn new(step: Duration) -> Result<Self> {
        if step <= Duration::ZERO {
            return Err(Error::NotAStep { step });
        }
        Ok(Self { step, steps: 0 })
    }

    /// How long a step is.
    pub fn step(&self) -> Duration {
        self.step
    }

    /// How many steps were made so far.
    pub fn steps(&self) -> i64 {
        self.steps
    }

    /// The time after those steps.
    pub fn now(&self) -> Time {
        Time::ZERO + self.step * self.steps
    }

    /// How many steps it is from one reading of a sensor to the next, for one
    /// that reads this many times a second.
    ///
    /// It is a whole number, so the rate moves to the nearest that fits. One
    /// that would move by more than 5% is refused.
    ///
    /// ```
    /// use thunderjaw_core::Duration;
    /// use thunderjaw_sim::Clock;
    ///
    /// let clock = Clock::new(Duration::from_millis(5))?;
    /// assert_eq!(clock.steps_between(10.0)?, 20);
    /// // 30 Hz becomes 28.6 Hz.
    /// assert_eq!(clock.steps_between(30.0)?, 7);
    /// assert_eq!(
    ///     clock.steps_between(150.0).unwrap_err().to_string(),
    ///     "a sensor reads every so many whole steps, so at 100 Hz or 200 Hz, \
    ///      and 150 Hz is not near to either"
    /// );
    /// # Ok::<(), thunderjaw_sim::Error>(())
    /// ```
    pub fn steps_between(&self, hz: f64) -> Result<i64> {
        above_zero("hz", &[hz])?;
        let fastest = 1e9 / self.step.as_nanos() as f64;
        let steps = fastest / hz;
        let (fewer, more) = (steps.floor(), steps.floor() + 1.0);
        // How much too fast it is with fewer steps, and too slow with more.
        let (fast, slow) = (steps / fewer - 1.0, 1.0 - steps / more);
        let (nearest, off) = match fast <= slow {
            true => (fewer, fast),
            false => (more, slow),
        };
        if off > MOVES_BY {
            return Err(Error::NotARate {
                hz,
                below: fastest / more,
                above: (fewer > 0.0).then_some(fastest / fewer),
            });
        }
        Ok(nearest as i64)
    }

    /// Counts one more step. A simulation does so by itself.
    pub fn tick(&mut self) {
        self.steps += 1;
    }
}

/// How much real time one call of [`Pacer::steps`] makes up for at the most.
const CATCH_UP: Duration = Duration::from_millis(250);

/// Says how many steps are due, so that time in a simulation passes as fast
/// as somebody wants to watch it.
///
/// A simulation knows nothing of this, and a run without a window needs
/// none. Whoever shows one holds a pacer beside it, and tells it how much
/// real time went by, for no crate reads the computer's clock.
///
/// ```
/// use thunderjaw_core::{ClockCommand, Duration};
/// use thunderjaw_sim::{Clock, Pacer};
///
/// let clock = Clock::new(Duration::from_millis(5))?;
/// let mut pacer = Pacer::new();
///
/// // Three pictures, 8 ms apart. What is left of a step waits.
/// let picture = Duration::from_millis(8);
/// let due = [(); 3].map(|()| pacer.steps(picture, &clock));
/// assert_eq!(due, [1, 2, 1]);
///
/// pacer.command(ClockCommand::Speed(10.0))?;
/// assert_eq!(pacer.steps(Duration::from_millis(10), &clock), 20);
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pacer {
    speed: f64,
    is_paused: bool,
    /// The time in the simulation that is due, and not yet handed out.
    due: Duration,
}

impl Pacer {
    /// Time passes as it does in reality.
    pub fn new() -> Self {
        Self {
            speed: 1.0,
            is_paused: false,
            due: Duration::ZERO,
        }
    }

    /// How many seconds pass in one real second, also while time stands
    /// still.
    pub fn speed(&self) -> f64 {
        self.speed
    }

    /// Whether time stands still.
    pub fn is_paused(&self) -> bool {
        self.is_paused
    }

    /// Does what the clock is told. A command that makes no sense is refused,
    /// and so is a kind that this version does not know.
    pub fn command(&mut self, command: ClockCommand) -> Result<()> {
        command.validate()?;
        match command {
            ClockCommand::Pause => self.is_paused = true,
            ClockCommand::Resume => self.is_paused = false,
            ClockCommand::Speed(speed) => self.speed = speed,
            ClockCommand::Advance(by) => self.due += by,
            _ => {
                return Err(Error::CannotObey {
                    who: "this version's pacer",
                    what: "obey a command of this kind",
                });
            }
        }
        Ok(())
    }

    /// How many steps to make now that this much real time went by since the
    /// last call. What is less than a step waits for the next one.
    ///
    /// It makes up for a quarter of a second at the most. After a longer gap,
    /// such as a computer that was asleep, the simulation goes on from where
    /// it was, and does not rush to where it would be.
    pub fn steps(&mut self, elapsed: Duration, clock: &Clock) -> i64 {
        if !self.is_paused {
            let real = elapsed.clamp(Duration::ZERO, CATCH_UP);
            let passed = real.as_nanos() as f64 * self.speed;
            self.due += Duration::from_nanos(passed.round() as i64);
        }
        let steps = self.due.div_steps(clock.step);
        self.due -= clock.step * steps;
        steps
    }
}

impl Default for Pacer {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{Clock, Pacer};
    use crate::Error;
    use thunderjaw_core::{ClockCommand, Duration, Rng, Time};

    fn clock(millis: i64) -> Clock {
        Clock::new(Duration::from_millis(millis)).expect("it is a step")
    }

    #[test]
    fn time_is_the_steps_that_were_made() {
        let mut clock = Clock::new(Duration::from_hz(3)).expect("it is a step");
        for _ in 0..1_000_000 {
            clock.tick();
        }
        assert_eq!(clock.steps(), 1_000_000);
        assert_eq!(clock.now(), Time::from_nanos(333_333_333 * 1_000_000));
    }

    #[test]
    fn a_step_goes_forward() {
        for nanos in [0, -1, i64::MIN] {
            let refused = Clock::new(Duration::from_nanos(nanos));
            let text = refused.expect_err("it is no step").to_string();
            let found = Duration::from_nanos(nanos).as_secs::<f64>();
            let expected =
                format!("a step takes some time, one nanosecond or more, and not {found} s");
            assert_eq!(text, expected);
        }
        assert!(Clock::new(Duration::from_nanos(1)).is_ok());
    }

    #[test]
    fn a_sensor_reads_at_the_nearest_rate_that_fits() {
        let mut rng = Rng::new(1);
        let (mut fitted, mut refused) = (0, 0);
        for _ in 0..10_000 {
            let nanos = 1 + rng.below(50_000_000) as i64;
            let clock = Clock::new(Duration::from_nanos(nanos)).expect("it is a step");
            let rate = |steps: i64| 1e9 / (nanos * steps) as f64;
            // From a little above one reading a step down to one in 50.
            let some: f64 = rng.uniform();
            let hz = rate(50) + 1.2 * rate(1) * some * some * some;
            let off = |steps: i64| (rate(steps) / hz - 1.0).abs();
            let nearest = (1..100).min_by(|a, b| off(*a).total_cmp(&off(*b)));
            let nearest = nearest.expect("there are some");
            match clock.steps_between(hz) {
                Ok(steps) => {
                    assert_eq!(steps, nearest, "{hz} Hz in steps of {nanos} ns");
                    assert!(off(steps) <= 0.05 + 1e-12);
                    fitted += 1;
                }
                Err(Error::NotARate {
                    hz: found,
                    below,
                    above,
                }) => {
                    assert!(
                        off(nearest) > 0.05 - 1e-12,
                        "{hz} Hz in steps of {nanos} ns"
                    );
                    // The two that it names lie on both sides, with none that
                    // fits between them.
                    let steps = (1..100).find(|steps| rate(*steps) <= hz);
                    let steps = steps.expect("there is one below");
                    assert_eq!(found, hz);
                    assert!((below / rate(steps) - 1.0).abs() < 1e-12);
                    match above {
                        Some(above) => assert!((above / rate(steps - 1) - 1.0).abs() < 1e-12),
                        None => assert_eq!(steps, 1),
                    }
                    refused += 1;
                }
                other => panic!("{other:?}"),
            }
        }
        assert!(fitted > 3000 && refused > 1000, "{fitted} and {refused}");
    }

    #[test]
    fn a_rate_is_above_zero_and_no_faster_than_the_steps() {
        let clock = clock(2);
        for hz in [0.0, -0.0, -10.0, f64::NAN, f64::INFINITY] {
            let refused = clock.steps_between(hz);
            assert!(matches!(refused, Err(Error::Core(_))), "{hz}: {refused:?}");
        }
        assert_eq!(clock.steps_between(500.0), Ok(1));
        assert_eq!(clock.steps_between(510.0), Ok(1));
        let refused = clock.steps_between(1000.0).expect_err("it is too fast");
        assert_eq!(
            refused.to_string(),
            "a sensor reads every so many whole steps, so at 500 Hz at the most, and 1000 Hz is \
             more"
        );
        // So slow that it never reads.
        for hz in [1e-12, 1e-300, 5e-324] {
            let steps = clock.steps_between(hz).expect("it is a rate");
            assert!(steps > 1_000_000_000, "{steps}");
        }
    }

    #[test]
    fn no_step_is_lost_in_ten_minutes_of_pictures() {
        // 60 a second, each at the nanosecond nearest to its time.
        let at = |picture: i64| Duration::from_nanos((picture * 1_000_000_000 + 30) / 60);
        for millis in [1, 2, 7, 50] {
            let (clock, mut pacer) = (clock(millis), Pacer::new());
            let pictures = 1..=36_000;
            let due = pictures.map(|i| pacer.steps(at(i) - at(i - 1), &clock));
            assert_eq!(due.sum::<i64>(), 600_000 / millis, "{millis} ms");
        }
    }

    #[test]
    fn it_pauses_goes_ahead_and_changes_speed() {
        let (clock, mut pacer) = (clock(2), Pacer::new());
        let mut tell = |command| {
            pacer.command(command).expect("it makes sense");
            (pacer.steps(Duration::from_millis(100), &clock), pacer)
        };
        assert_eq!(tell(ClockCommand::Pause).0, 0);
        // One step at a time, and the speed is kept for later.
        assert_eq!(tell(ClockCommand::Advance(clock.step())).0, 1);
        let (due, pacer_then) = tell(ClockCommand::Speed(0.5));
        assert_eq!(due, 0);
        assert!(pacer_then.is_paused() && pacer_then.speed() == 0.5);
        assert_eq!(tell(ClockCommand::Resume).0, 25);
        // What was paused is not made up for, and what is less than a step
        // waits.
        assert_eq!(tell(ClockCommand::Advance(Duration::from_millis(3))).0, 26);
        assert_eq!(tell(ClockCommand::Advance(Duration::from_millis(1))).0, 26);
        assert_eq!(tell(ClockCommand::Speed(20.0)).0, 1000);
    }

    #[test]
    fn a_long_gap_is_not_made_up_for() {
        let (clock, mut pacer) = (clock(10), Pacer::new());
        assert_eq!(pacer.steps(Duration::from_secs(3600.0), &clock), 25);
        assert_eq!(pacer.steps(Duration::from_millis(10), &clock), 1);
        // Nor does a clock that was set back take time away.
        assert_eq!(pacer.steps(Duration::from_secs(-3600.0), &clock), 0);
        assert_eq!(pacer.steps(Duration::from_millis(10), &clock), 1);
        // To go ahead is a wish and no gap.
        let hour = ClockCommand::Advance(Duration::from_secs(3600.0));
        pacer.command(hour).expect("it makes sense");
        assert_eq!(pacer.steps(Duration::ZERO, &clock), 360_000);
    }

    #[test]
    fn a_command_that_makes_no_sense_changes_nothing() {
        let mut pacer = Pacer::new();
        for command in [
            ClockCommand::Speed(0.0),
            ClockCommand::Speed(f64::NAN),
            ClockCommand::Advance(Duration::from_millis(-1)),
        ] {
            assert!(pacer.command(command).is_err(), "{command:?}");
            assert_eq!(pacer, Pacer::new(), "{command:?}");
        }
    }
}
