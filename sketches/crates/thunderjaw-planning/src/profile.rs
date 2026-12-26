use thunderjaw_core::{Float, Path, Transform3, Vector, Vector3};

/// How fast a robot may go, speed up, slow down and turn.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default, bound = ""))]
pub struct SpeedLimits<T: Float = f64> {
    pub top: T,      // m/s
    pub speed_up: T, // m/s²
    pub slow_down: T,
    pub sideways: T, // m/s², in a curve
    pub turn: T,     // rad/s
    /// How far a robot may be off a sharp turn. It decides how fast the turn is taken.
    pub off: T, // m
    pub spacing: T, // m, between speeds
}

impl<T: Float> Default for SpeedLimits<T> {
    fn default() -> Self {
        let lit = T::lit;
        Self { top: lit(1.0), speed_up: lit(0.5), slow_down: lit(0.5), sideways: lit(0.5), turn: lit(1.5), off: lit(0.02), spacing: lit(0.05) }
    }
}

impl<T: Float> SpeedLimits<T> {
    /// The fastest way along a path within these limits, for a robot that has the speed `now` and
    /// is to have `end` at the end. Where it is too fast already to slow down for what comes, the
    /// first speed is lower than `now`.
    pub fn along(&self, path: &Path<T>, now: T, end: T) -> Path<T> {
        let places: Vec<Vector3<T>> = path.poses.iter().map(|pose| pose.translation).collect();
        // The limits belong to the turns of the path as it came, before poses are put in between:
        // for each turn a speed, and how far around it that counts.
        let turns: Vec<(T, T)> = (0..places.len()).map(|i| {
            // Two poses in one place say nothing about where the way goes.
            let long = |leg: &Vector3<T>| leg.norm() > self.spacing * T::lit(1e-3);
            let before = places[..i].iter().rev().map(|p| places[i] - p).find(long);
            let after = places[i + 1..].iter().map(|p| p - places[i]).find(long);
            before.zip(after).map_or((self.top, T::zero()), |(before, after)| {
                let ((radius, reach), slack) = (self.sharp(&before, &after), T::lit(1.001));
                (self.on_circle(radius), reach * slack)
            })
        }).collect();
        let mut path = path.filled(self.spacing);
        let Some(last) = path.poses.len().checked_sub(1) else { return path };
        let mut next = 0;
        let limit = |pose: &Transform3<T>| {
            if next < places.len() && pose.translation == places[next] { next += 1 }
            let near = (next - 1..places.len().min(next + 1)).filter(|i| (pose.translation - places[*i]).norm() <= turns[*i].1);
            near.fold(self.top, |least, i| least.min(turns[i].0))
        };
        let mut speeds: Vec<T> = path.poses.iter().map(limit).collect();
        // Backward first, so that it can always slow down in time, and then forward.
        let leg = |i: usize| (path.poses[i + 1].translation - path.poses[i].translation).norm();
        speeds[last] = speeds[last].min(end);
        for i in (0..last).rev() { speeds[i] = speeds[i].min(after(speeds[i + 1], self.slow_down, leg(i))) }
        speeds[0] = speeds[0].min(now);
        for i in 0..last { speeds[i + 1] = speeds[i + 1].min(after(speeds[i], self.speed_up, leg(i))) }
        path.speeds = Some(speeds);
        path
    }

    /// How much time a turn between two legs costs, where a curve begins and ends `size` from it:
    /// the slowing down, the speeding up, and going slowly in between. Without a curve it is
    /// taken sharply, which is better for a slight turn with little room.
    pub(crate) fn delay<const D: usize>(&self, before: &Vector<T, D>, after: &Vector<T, D>, size: T) -> T {
        if halves(before, after).1 <= T::default_epsilon() { return T::zero() }
        let speed = self.on_circle(self.radius(before, after, size)).max(self.top * T::lit(1e-3));
        let lost = self.top - speed;
        let changing = lost * lost / (self.top * T::lit(2.0)) * (T::one() / self.speed_up + T::one() / self.slow_down);
        changing + size * T::lit(2.0) * lost / (speed * self.top)
    }

    fn radius<const D: usize>(&self, before: &Vector<T, D>, after: &Vector<T, D>, size: T) -> T {
        let (half, rest) = halves(before, after);
        if size > T::zero() { size * half / rest * T::lit(1.0 / CURVE) } else { self.sharp(before, after).0 }
    }

    /// By how much a robot that has the speed `now` is still too fast for a turn that comes `far`
    /// ahead, however much it slows down.
    pub(crate) fn too_fast<const D: usize>(&self, now: T, far: T, before: &Vector<T, D>, after: &Vector<T, D>, size: T) -> T {
        if halves(before, after).1 <= T::default_epsilon() { return T::zero() }
        let slowed = (now * now - self.slow_down * (far - size) * T::lit(2.0)).max(T::zero()).sqrt();
        (slowed - self.on_circle(self.radius(before, after, size))).max(T::zero())
    }

    /// The largest circle that a turn without a curve is taken on, and how far from the turn it
    /// touches the legs. It neither reaches past the middle of a leg nor leaves the turn by more
    /// than `off`.
    fn sharp<const D: usize>(&self, before: &Vector<T, D>, after: &Vector<T, D>) -> (T, T) {
        let (half, rest) = halves(before, after);
        if rest <= T::default_epsilon() { return (T::INFINITY, T::zero()) }
        let radius = (before.norm().min(after.norm()) * T::lit(0.5) * half / rest).min(self.off * half / (T::one() - half));
        (radius, if half > T::zero() { radius * rest / half } else { T::zero() })
    }

    fn on_circle(&self, radius: T) -> T {
        if radius == T::INFINITY { return self.top }
        self.top.min((self.sideways * radius).sqrt()).min(self.turn * radius)
    }
}

/// How much sharper than a circle the curves of `Smooth` bend at most.
const CURVE: f64 = 1.2;

/// The cosine of half the angle between two legs, and its sine.
fn halves<const D: usize, T: Float>(before: &Vector<T, D>, after: &Vector<T, D>) -> (T, T) {
    let half = ((before.normalize() + after.normalize()) * T::lit(0.5)).norm().min(T::one());
    (half, ((T::one() - half) * (T::one() + half)).sqrt())
}

/// How fast something is that kept speeding up over some distance.
fn after<T: Float>(speed: T, by: T, far: T) -> T { (speed * speed + by * far * T::lit(2.0)).sqrt() }
