use crate::{CloudIndex, Result, error::check, spread::Spread};
use thunderjaw_core::{Float, Vector3};

/// Finds which way the surface faces at each point: the direction in which the points around it
/// are spread least. Hoppe and others (1992).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Normals<T: Float = f64> {
    /// How many points to look at, the point itself among them. Few are noisy, and many round
    /// off the corners.
    pub neighbours: usize,
    /// m. Nothing further off belongs to the same piece of surface.
    pub reach: T,
    /// rad. Points along one ring of a lidar lie on a line, and every surface through a line fits.
    /// A normal that is less sure than this is left out, as zero.
    pub sure: T,
    /// For the points of a flat scan: a wall's normal then lies in the scan's own x-y plane.
    pub flat: bool,
}

impl<T: Float> Default for Normals<T> {
    fn default() -> Self { Self { neighbours: 20, reach: T::one(), sure: T::lit(0.05), flat: false } }
}

impl<T: Float> Normals<T> {
    /// One for each point, one metre long and facing the sensor, or zero.
    pub fn estimate(&self, index: &CloudIndex<T>) -> Result<Vec<Vector3<T>>> {
        check(self.neighbours >= 3, "a surface takes at least 3 points")?;
        check(self.reach > T::zero(), "the reach is longer than zero")?;
        check(self.sure > T::zero(), "the angle allowed is more than zero")?;
        let cloud = index.cloud();
        let mut found = vec![];
        Ok(cloud.points.iter().map(|point| {
            index.look_few(point, self.neighbours, self.reach, &mut found);
            let normal = self.of(found.iter().map(|&(_, i)| cloud.points[i as usize])).unwrap_or_default();
            if normal.dot(&(cloud.seen_from - point)) < T::zero() { -normal } else { normal }
        }).collect())
    }

    /// The same, straight into the cloud.
    pub fn add_to(&self, index: &mut CloudIndex<T>) -> Result<()> {
        let normals = self.estimate(index)?;
        index.set_normals(normals)
    }

    fn of(&self, points: impl ExactSizeIterator<Item = thunderjaw_core::Point3<T>> + Clone) -> Option<Vector3<T>> {
        let count = points.len();
        if count < if self.flat { 2 } else { 3 } { return None }
        let Spread { along, variance, .. } = Spread::of(points)?;
        // In a flat scan nothing is spread upwards, and what is left is the line along the wall.
        let (least, normal) = match self.flat {
            true => (1, Vector3::new(-along[2].y, along[2].x, T::zero()).try_normalize(T::lit(1e-3))?),
            false => (0, along[0]),
        };
        // How far a fitted surface may be tilted, when its points are off it by what they are.
        let unsure = variance[least] / (variance[least + 1] * T::lit(count as f64));
        (unsure < self.sure * self.sure).then_some(normal)
    }
}
