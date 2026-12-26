use serde::{Deserialize, Serialize};
use super::{Scene, Sensor};
use crate::{RayHit, Result};
use thunderjaw_core::{Duration, Float, LaserScan, Point3, PointCloud, Rng, Transform3, Vector3};

/// What one beam can measure. Both lidars share it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct Beam<T: Float = f64> {
    pub min_range: T,
    pub max_range: T,
    pub noise: T, // m
}

impl<T: Float> Beam<T> {
    pub(super) fn cast(&self, scene: &Scene<'_, T>, from: &Transform3<T>, along: Vector3<T>) -> Option<RayHit<T>> {
        let direction = from.direction_to_parent(along);
        scene.world.cast_ray(&from.translation.into(), &direction, self.max_range)
    }

    /// Infinity for nothing hit, and minus infinity for something too near to measure.
    pub(super) fn read(&self, range: Option<T>, error: T) -> T {
        match range {
            None => T::INFINITY,
            Some(range) if range < self.min_range => -T::INFINITY,
            Some(range) if range + error > self.max_range => T::INFINITY,
            Some(range) => (range + error).max(self.min_range),
        }
    }
}

/// Which way each beam points. A full circle does not measure its first direction twice.
fn fan<T: Float>(beams: u32, width: T) -> (T, T) {
    let full = width >= T::two_pi() - T::lit(1e-4);
    let gaps = if full { beams } else { beams.max(2) - 1 };
    (-width * T::lit(0.5), width / T::lit(f64::from(gaps)))
}

/// How long before the end of the sweep a beam was fired, in seconds.
fn age<T: Float>(beam: u32, beams: u32, sweep: Duration) -> T {
    sweep.as_secs::<T>() * T::lit(f64::from(beams - 1 - beam) / f64::from((beams - 1).max(1)))
}

/// Sweeps one plane.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Lidar2<T: Float = f64> {
    pub beams: u32,
    pub width: T, // rad, centred on the sensor's x axis
    pub beam: Beam<T>,
    /// A fault: how long one turn takes. The robot moves meanwhile, which bends the scan.
    pub sweep: Duration,
}

impl<T: Float> Default for Lidar2<T> {
    fn default() -> Self {
        let beam = Beam { min_range: T::lit(0.1), max_range: T::lit(12.0), noise: T::lit(0.01) };
        Self { beams: 360, width: T::two_pi(), beam, sweep: Duration::ZERO }
    }
}

impl<T: Float> Sensor<T> for Lidar2<T> {
    type Output = LaserScan<T>;
    type State = ();

    fn sense(
        &self,
        _: &mut (),
        scene: &Scene<'_, T>,
        noise: &mut Rng,
        faults: Option<&mut Rng>,
    ) -> Result<Option<LaserScan<T>>> {
        let (start_angle, angle_step) = fan(self.beams, self.width);
        let sweep = if faults.is_some() { self.sweep } else { Duration::ZERO };
        let still = scene.pose();
        let ranges = (0..self.beams).map(|i| {
            let from = match sweep {
                Duration::ZERO => still,
                _ => scene.pose_before(age(i, self.beams, sweep)),
            };
            let (sin, cos) = (start_angle + angle_step * T::lit(f64::from(i))).sin_cos();
            let hit = self.beam.cast(scene, &from, Vector3::new(cos, sin, T::zero()));
            // Drawn for every beam, hit or not, so one changed beam does not change the others.
            let error = noise.gaussian(T::zero(), self.beam.noise);
            self.beam.read(hit.map(|hit| hit.range), error)
        });
        let ranges = ranges.collect();
        let Beam { min_range, max_range, .. } = self.beam;
        Ok(Some(LaserScan { start_angle, angle_step, min_range, max_range, ranges, sweep }))
    }
}

/// Several rings, one above the other. It gives the points it hit and nothing else.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Lidar3<T: Float = f64> {
    pub rings: Vec<T>, // rad above the level, one for each ring
    pub beams: u32,    // in each ring
    pub width: T,
    pub beam: Beam<T>,
    pub sweep: Duration, // a fault, as in `Lidar2`
}

impl<T: Float> Default for Lidar3<T> {
    /// Sixteen rings from 15° below the level to 15° above it.
    fn default() -> Self {
        let rings = (0..16).map(|i| T::lit((f64::from(i) * 2.0 - 15.0).to_radians())).collect();
        let beam = Beam { min_range: T::lit(0.3), max_range: T::lit(40.0), noise: T::lit(0.02) };
        Self { rings, beams: 360, width: T::two_pi(), beam, sweep: Duration::ZERO }
    }
}

impl<T: Float> Sensor<T> for Lidar3<T> {
    type Output = PointCloud<T>;
    type State = ();

    fn sense(
        &self,
        _: &mut (),
        scene: &Scene<'_, T>,
        noise: &mut Rng,
        faults: Option<&mut Rng>,
    ) -> Result<Option<PointCloud<T>>> {
        let (start_angle, angle_step) = fan(self.beams, self.width);
        let sweep = if faults.is_some() { self.sweep } else { Duration::ZERO };
        let (mut points, mut ages) = (Vec::new(), Vec::new());
        for i in 0..self.beams {
            let age = age(i, self.beams, sweep);
            let from = scene.pose_before(age);
            let (sin, cos) = (start_angle + angle_step * T::lit(f64::from(i))).sin_cos();
            for &above in &self.rings {
                let (up, level) = above.sin_cos();
                let along = Vector3::new(cos * level, sin * level, up);
                let hit = self.beam.cast(scene, &from, along);
                let error = noise.gaussian(T::zero(), self.beam.noise);
                let range = self.beam.read(hit.map(|hit| hit.range), error);
                if range.is_finite() {
                    points.push(Point3::from(along * range));
                    ages.push(age);
                }
            }
        }
        let ages = (sweep > Duration::ZERO).then_some(ages);
        Ok(Some(PointCloud { ages, ..PointCloud::new(points) }))
    }
}
