use crate::{Result, error::check, spread::Spread};
use thunderjaw_core::{Float, Point3, PointCloud, Rng, Vector3};

/// All places whose height above it is zero.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane<T: Float = f64> {
    pub normal: Vector3<T>, // one metre long
    pub offset: T,          // m from the origin along the normal
}

impl<T: Float> Plane<T> {
    /// How far a point lies off it, on the side of the normal.
    pub fn height(&self, point: &Point3<T>) -> T { self.normal.dot(&point.coords) - self.offset }

    fn through(point: &Point3<T>, normal: Vector3<T>) -> Self { Self { normal, offset: normal.dot(&point.coords) } }
}

/// A plane, and which points of the cloud lie on it.
#[derive(Clone, Debug, PartialEq)]
pub struct OnPlane<T: Float = f64> {
    pub plane: Plane<T>, // its normal is on the sensor's side
    pub points: Vec<u32>,
}

/// Which planes count, such as only those that are nearly level.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", deny_unknown_fields))]
pub struct Facing<T: Float = f64> {
    pub direction: Vector3<T>, // either way
    pub within: T,             // rad
}

/// Finds the plane with the most points on it, even when most points are elsewhere. Fischler and
/// Bolles (1981): three random points make a plane, and the best of many tries wins.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct PlaneFit<T: Float = f64> {
    pub distance: T, // m, how far off a point may lie and still be on it
    pub tries: u32,  // at most: it stops once a better plane would have turned up
    pub facing: Option<Facing<T>>,
}

impl<T: Float> Default for PlaneFit<T> {
    fn default() -> Self { Self { distance: T::lit(0.05), tries: 1000, facing: None } }
}

impl<T: Float> PlaneFit<T> {
    /// Only what a robot can stand on, for a cloud whose z axis points up. In a room the largest
    /// plane is often a wall.
    pub fn ground() -> Self {
        Self { facing: Some(Facing { direction: Vector3::z(), within: T::lit(0.2) }), ..Self::default() }
    }

    /// Nothing if no plane of that kind has three points on it.
    pub fn find(&self, cloud: &PointCloud<T>, rng: &mut Rng) -> Result<Option<OnPlane<T>>> {
        check(self.distance > T::zero(), "the distance is longer than zero")?;
        check(self.tries > 0, "at least one try")?;
        check(self.facing.is_none_or(|facing| facing.direction.norm() > T::zero()), "a direction is longer than zero")?;
        let points = &cloud.points;
        let count = |plane: &Plane<T>| points.iter().filter(|point| plane.height(point).abs() <= self.distance).count();
        let on = |plane: &Plane<T>| (0..cloud.len() as u32).filter(|&i| plane.height(&points[i as usize]).abs() <= self.distance).collect();
        let steepest = self.facing.map(|facing| (facing.direction.normalize(), facing.within.cos()));
        let faces = |plane: &Plane<T>| steepest.is_none_or(|(direction, least)| plane.normal.dot(&direction).abs() >= least);
        let mut best: Option<(usize, Plane<T>)> = None;
        let (mut missed, mut tried) = (1.0, 0);
        while points.len() >= 3 && tried < self.tries && missed > 1e-3 {
            tried += 1;
            let [a, b, c] = [(); 3].map(|()| points[rng.below(points.len() as u64) as usize]);
            let Some(normal) = (b - a).cross(&(c - a)).try_normalize(T::lit(1e-9)) else { continue };
            let plane = Plane::through(&a, normal);
            if !faces(&plane) { continue }
            let found = count(&plane);
            if best.is_none_or(|(most, _)| found > most) { best = Some((found, plane)) }
            // How likely it is that no try so far had all three points on a plane as good as the best.
            if let Some((most, _)) = best { missed = (1.0 - (most as f64 / points.len() as f64).powi(3)).powi(tried as i32) }
        }
        let Some((_, mut plane)) = best else { return Ok(None) };
        let mut found: Vec<u32> = on(&plane);
        // Three points fix a plane only roughly, so all points on it settle where it is.
        for _ in 0..3 {
            let Some(spread) = Spread::of(found.iter().map(|&i| points[i as usize])) else { break };
            let better = Plane::through(&spread.middle, spread.along[0]);
            let more: Vec<u32> = on(&better);
            if !faces(&better) || more.len() < found.len() { break }
            (plane, found) = (better, more);
        }
        if found.len() < 3 { return Ok(None) }
        if plane.height(&cloud.seen_from) < T::zero() { plane = Plane { normal: -plane.normal, offset: -plane.offset } }
        Ok(Some(OnPlane { plane, points: found }))
    }
}
