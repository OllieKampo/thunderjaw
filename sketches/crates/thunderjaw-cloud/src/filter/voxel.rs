use crate::{Result, error::check};
use std::collections::HashMap;
use thunderjaw_core::{Float, PointCloud, Vector3};

/// Cuts space into cubes and puts one point in the place of all points in a cube: their average.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Voxels<T: Float = f64> {
    /// m, the side of a cube, and so the finest detail that is left.
    pub size: T,
}

impl<T: Float> Default for Voxels<T> {
    fn default() -> Self { Self { size: T::lit(0.1) } }
}

impl<T: Float> Voxels<T> {
    /// The cubes come in the order in which the cloud first enters them.
    pub fn thin(&self, cloud: &PointCloud<T>) -> Result<PointCloud<T>> {
        check(self.size > T::zero() && self.size.is_finite(), "a cube has a side longer than zero")?;
        cloud.validate()?;
        let mut cubes = HashMap::new();
        let mut firsts: Vec<u32> = vec![]; // of each cube
        let mut cube_of = Vec::with_capacity(cloud.len());
        for (index, point) in cloud.points.iter().enumerate() {
            let corner = [0, 1, 2].map(|axis| (point[axis] / self.size).floor().to_f64());
            // Further off, a number no longer tells one cube from the next.
            if corner.iter().any(|at| !(at.abs() < 2e9)) { return Err(crate::Error::Point(index)) }
            let cube = *cubes.entry(corner.map(|at| at as i32)).or_insert_with(|| {
                firsts.push(index as u32);
                firsts.len() - 1
            });
            cube_of.push(cube);
        }
        // From the first point of each cube, so that nothing is lost far from the origin.
        let mut thin = cloud.select(&firsts);
        let mut counts = vec![T::zero(); firsts.len()];
        for &cube in &cube_of { counts[cube] += T::one() }
        let mut shifts = vec![Vector3::zeros(); firsts.len()];
        for (point, &cube) in cloud.points.iter().zip(&cube_of) { shifts[cube] += point - thin.points[cube] }
        for ((point, shift), &count) in thin.points.iter_mut().zip(&shifts).zip(&counts) { *point += shift / count }
        for (all, thin) in [(&cloud.intensity, &mut thin.intensity), (&cloud.ages, &mut thin.ages)] {
            let (Some(all), Some(thin)) = (all, thin) else { continue };
            thin.fill(T::zero());
            for (&value, &cube) in all.iter().zip(&cube_of) { thin[cube] += value / counts[cube] }
        }
        if let (Some(all), Some(thin)) = (&cloud.normals, &mut thin.normals) {
            thin.fill(Vector3::zeros());
            for (normal, &cube) in all.iter().zip(&cube_of) { thin[cube] += normal }
            // The two sides of a thin wall cancel out, and no direction is left.
            for normal in thin { *normal = normal.try_normalize(T::lit(1e-3)).unwrap_or_default() }
        }
        Ok(thin)
    }
}
