//! What the window shows until it has a simulator.

use thunderjaw_core::nalgebra::ComplexField;
use thunderjaw_core::{Point3, Time, Transform2, Transform3};

/// A marker that drives in a circle on the floor, anticlockwise seen from
/// above, as a robot would.
///
/// At time t it is at `middle + r (cos wt, sin wt)` and faces along its way,
/// which is a quarter turn ahead of where it is on the circle.
#[derive(Clone, Debug)]
pub struct StandIn {
    middle: Point3<f64>,
    points: Vec<Point3<f64>>,
}

impl StandIn {
    /// The circle's radius, in metres.
    pub const RADIUS: f64 = 3.0;
    /// How fast it goes, in metres a second.
    pub const SPEED: f64 = 0.6;

    /// A circle around this place.
    pub fn new(middle: Point3<f64>) -> Self {
        let points = Vec::new();
        Self { middle, points }
    }

    /// The same with this many loose points in a spiral, to measure how large
    /// frames may be.
    pub fn with_points(mut self, count: usize) -> Self {
        let along = |index: usize| index as f64 * 1e-4;
        let place = |index: usize| {
            let (sin, cos) = ComplexField::sin_cos(along(index));
            self.middle.coords + Point3::new(cos, sin, 0.1).coords * along(index)
        };
        self.points = (0..count).map(place).map(Point3::from).collect();
        self
    }

    /// The middle of the circle.
    pub fn middle(&self) -> Point3<f64> {
        self.middle
    }

    /// The loose points.
    pub fn points(&self) -> &[Point3<f64>] {
        &self.points
    }

    /// The pose of the marker in the world.
    pub fn world_to_marker(&self, time: Time) -> Transform3 {
        let turned = (time - Time::ZERO).as_secs::<f64>() * Self::SPEED / Self::RADIUS;
        let (sin, cos) = ComplexField::sin_cos(turned);
        let x = self.middle.x + Self::RADIUS * cos;
        let y = self.middle.y + Self::RADIUS * sin;
        let heading = turned + core::f64::consts::FRAC_PI_2;
        Transform2::new(heading, x, y).to_spatial(self.middle.z)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use thunderjaw_core::{Duration, Vector3};

    #[test]
    fn it_faces_the_way_that_it_goes() {
        let scene = StandIn::new(Point3::new(10.0, -4.0, 0.0));
        let step = Duration::from_millis(2);
        for seconds in 0..40 {
            let now = Time::ZERO + Duration::from_secs(f64::from(seconds));
            let here = scene.world_to_marker(now);
            let there = scene.world_to_marker(now + step);
            let way = (there.translation - here.translation) / step.as_secs::<f64>();
            let ahead = here.direction_to_parent(Vector3::x()) * StandIn::SPEED;
            // The chord of one step leaves the tangent by half its angle.
            assert!((way - ahead).norm() < 2e-4, "{way} is not {ahead}");
            let from_middle = here.translation - scene.middle().coords;
            assert!((from_middle.norm() - StandIn::RADIUS).abs() < 1e-12);
            // Anticlockwise from above: the middle is on its left.
            assert!(here.direction_to_parent(Vector3::y()).dot(&from_middle) < 0.0);
        }
    }
}
