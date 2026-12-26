use crate::{Error, Result};
use alloc::vec::Vec;
use thunderjaw_core::{Float, Path, Vector3, angle_between};

/// A path that is being driven, and how far along it the robot is.
#[derive(Clone, Debug, PartialEq)]
pub struct Following<T: Float = f64> {
    path: Path<T>,
    speeds: Vec<T>,
    far: Vec<T>, // m, from the start to each pose
    done: T,     // m, from the start to the place nearest to the robot
    off: T,      // m, from the robot to that place
}

/// What a path is like somewhere along it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place<T: Float = f64> {
    pub point: Vector3<T>,
    pub heading: T, // rad
    pub bend: T,    // 1/m, positive where it turns left
    pub speed: T,   // m/s
}

impl<T: Float> Following<T> {
    /// From the start. The one place where following a path allocates.
    pub fn new(path: Path<T>) -> Result<Self> {
        let speeds = path.speeds.clone().filter(|speeds| speeds.len() == path.poses.len() && speeds.len() > 1);
        let speeds = speeds.ok_or(Error::NotDrivable)?;
        let mut far = Vec::with_capacity(speeds.len());
        far.push(T::zero());
        for two in path.poses.windows(2) { far.push(far[far.len() - 1] + (two[1].translation - two[0].translation).norm()) }
        if !(far[far.len() - 1] + speeds.iter().fold(T::zero(), |sum, speed| sum + speed.abs())).is_finite() { return Err(Error::NotFinite) }
        Ok(Self { path, speeds, far, done: T::zero(), off: T::zero() })
    }

    pub fn path(&self) -> &Path<T> { &self.path }
    pub fn done(&self) -> T { self.done }
    pub fn left(&self) -> T { self.length() - self.done }
    pub fn length(&self) -> T { self.far[self.far.len() - 1] }
    /// How far the robot is from its path.
    pub fn off(&self) -> T { self.off }

    /// Finds the robot again, near where it was last. A path that crosses itself, or comes back
    /// on the other side of a wall, cannot confuse it.
    pub fn locate(&mut self, robot: &Vector3<T>) -> Result<Place<T>> {
        if !robot.iter().all(|v| v.is_finite()) { return Err(Error::NotFinite) }
        let reach = T::one(); // m, to either side
        loop {
            let (low, high) = (self.done - reach, self.done + reach);
            let mut best = ((self.point(self.done) - robot).norm(), self.done);
            for i in self.leg(low)..self.far.len() - 1 {
                if self.far[i] > high { break }
                let (a, b) = (self.path.poses[i].translation, self.path.poses[i + 1].translation);
                let (leg, long) = (b - a, self.far[i + 1] - self.far[i]);
                if long == T::zero() { continue }
                let along = ((robot - a).dot(&leg) / long).clamp((low - self.far[i]).max(T::zero()), (high - self.far[i]).min(long));
                let off = (a + leg * (along / long) - robot).norm();
                if off < best.0 { best = (off, self.far[i] + along) }
            }
            let moved = (best.1 - self.done).abs();
            (self.off, self.done) = best;
            // At the edge of what was searched, the nearest place may be further on.
            if moved < reach * T::lit(0.999) { return Ok(self.at(self.done)) }
        }
    }

    /// The path so many metres from its start. Past its end it goes straight on, so there is
    /// always something to steer for.
    pub fn at(&self, far: T) -> Place<T> {
        let near = T::lit(0.05); // m, over which a bend is measured
        let (before, point, after) = (self.point(far - near), self.point(far), self.point(far + near));
        let heading = |from: Vector3<T>, to: Vector3<T>| (to.y - from.y).atan2(to.x - from.x);
        Place {
            point,
            heading: heading(before, after),
            bend: angle_between(heading(before, point), heading(point, after)) / near,
            speed: self.speed(far, T::zero()),
        }
    }

    /// The speed that the path asks for so many seconds later. At the start it is at rest, and so
    /// is the speed there, but not a moment later.
    pub fn speed_after(&self, seconds: T) -> T {
        let speed = self.speed(self.done, seconds);
        // A robot that sets out beside its path is as fast as if it had come that far along it.
        // Otherwise it would creep, and never get there.
        if self.done < self.off { speed.max(self.speed(self.done + self.off, T::zero())) } else { speed }
    }

    /// The leg that a place so many metres from the start is on.
    fn leg(&self, far: T) -> usize {
        self.far.partition_point(|start| *start <= far).clamp(1, self.far.len() - 1) - 1
    }

    fn point(&self, far: T) -> Vector3<T> {
        // Before the start and past the end, the first and the last leg go on.
        let i = self.leg(far);
        let (a, b) = (self.path.poses[i].translation, self.path.poses[i + 1].translation);
        let long = self.far[i + 1] - self.far[i];
        if long > T::zero() { a + (b - a) * ((far - self.far[i]) / long) } else { a }
    }

    fn speed(&self, far: T, mut time: T) -> T {
        let last = self.far.len() - 1;
        if far >= self.far[last] { return self.speeds[last] }
        let mut i = self.leg(far);
        let mut done = (far - self.far[i]).max(T::zero());
        loop {
            // Between two poses the speed changes evenly with time, so its square does with the way.
            let (from, to, long) = (self.speeds[i], self.speeds[i + 1], self.far[i + 1] - self.far[i]);
            let gain = if long > T::zero() { (to * to - from * from) / (long * T::lit(2.0)) } else { T::zero() };
            let now = (from * from + gain * done * T::lit(2.0)).max(T::zero()).sqrt();
            let took = if long > done { (long - done) * T::lit(2.0) / (now + to) } else { T::zero() };
            if time <= took { return now + gain * time }
            if i + 1 == last { return to }
            time -= took;
            (i, done) = (i + 1, T::zero());
        }
    }
}
