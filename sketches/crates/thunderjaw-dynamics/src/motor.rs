use thunderjaw_core::{Duration, Float};

/// The motor on a joint, with its driver: what it is told, and what it can give.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Motor<T: Float = f64> {
    /// How the driver holds a joint at its target. `None` for one that only takes torques.
    pub gains: Option<Gains<T>>,
    /// The most that it ever gives, N·m or N.
    pub peak: T,
    /// What it would give standing still, if the driver let it, and the speed at which nothing is
    /// left. In between it falls in a straight line.
    pub stall: T,
    pub no_load: T, // rad/s, or m/s
    /// How long an order takes to reach it. Whole steps, so at least one if it is not zero.
    pub delay: Duration,
}

/// Newton metres for every radian off, and for every radian a second.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", deny_unknown_fields))]
pub struct Gains<T: Float = f64> {
    pub stiffness: T,
    pub damping: T,
}

impl<T: Float> Gains<T> {
    pub fn cast<U: Float>(&self) -> Gains<U> { Gains { stiffness: U::lit(self.stiffness.to_f64()), damping: U::lit(self.damping.to_f64()) } }
}

impl<T: Float> Default for Motor<T> {
    /// It gives whatever is asked, at once.
    fn default() -> Self {
        let all = T::max_value().expect("a float has one");
        Self { gains: None, peak: all, stall: all, no_load: all, delay: Duration::ZERO }
    }
}

/// What a motor gives over one step: a torque, and how much of it goes for every rad/s that the
/// joint gains.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Drive<T: Float> { pub torque: T, pub yielding: T }

impl<T: Float> Motor<T> {
    /// For a joint that nothing drives.
    pub fn none() -> Self { Self { peak: T::zero(), ..Self::default() } }

    /// One that holds a joint at its target with these gains, and gives this much at most.
    pub fn servo(stiffness: T, damping: T, peak: T) -> Self {
        Self { gains: Some(Gains { stiffness, damping }), peak, ..Self::default() }
    }

    pub fn cast<U: Float>(&self) -> Motor<U> {
        // The largest f64 would be endless in f32, and no slope can be drawn through that.
        let cast = |v: T| U::lit(v.to_f64()).min(U::max_value().expect("a float has one"));
        Motor { gains: self.gains.map(|gains| gains.cast()), peak: cast(self.peak), stall: cast(self.stall), no_load: cast(self.no_load), delay: self.delay }
    }

    /// The most that it can give along the way the joint turns, at this speed.
    pub fn limit(&self, speed: T) -> T {
        if speed >= self.no_load { return T::zero() }
        self.peak.min(self.stall - self.stall / self.no_load * speed)
    }

    /// How many steps an order takes to reach it.
    pub(crate) fn lag(&self, step: Duration) -> usize {
        if self.delay == Duration::ZERO { 0 } else { self.delay.div_steps(step).max(1) as usize }
    }

    /// Holds a joint at a target. The torque counts with where the joint will be at the end of the
    /// step, so stiff gains cannot make it swing. Tan, Liu and Turk (2011).
    pub(crate) fn hold(&self, gains: &Gains<T>, target: T, more: T, position: T, speed: T, dt: T) -> Drive<T> {
        let wanted = gains.stiffness * (target - position - speed * dt) - gains.damping * speed + more;
        let given = self.give(wanted, speed);
        if given.torque == wanted { Drive { yielding: gains.damping + gains.stiffness * dt, ..given } } else { given }
    }

    /// As much of a torque as it can give.
    pub(crate) fn give(&self, wanted: T, speed: T) -> Drive<T> {
        let along = if wanted < T::zero() { -T::one() } else { T::one() };
        let most = self.limit(speed * along);
        if wanted * along <= most { return Drive { torque: wanted, yielding: T::zero() } }
        // On the slope it gives less with every rad/s, which holds the joint back.
        let sloping = most > T::zero() && most < self.peak;
        Drive { torque: most * along, yielding: if sloping { self.stall / self.no_load } else { T::zero() } }
    }
}
