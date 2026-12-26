use crate::{Error, Result, tree::Tree};
use thunderjaw_core::{Float, Point3, PointCloud, Vector3};

/// A point of a cloud, and how far off it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Near<T: Float = f64> {
    pub point: u32,
    pub distance: T,
}

/// A cloud whose points can be asked for by place. Whatever looks at neighbours takes one of
/// these, so a cloud is arranged once and can never be mixed up with the index of another.
#[derive(Clone, Debug)]
pub struct CloudIndex<T: Float = f64> {
    cloud: PointCloud<T>,
    tree: Tree<3, T>, // from aloy, and never seen from outside
}

impl<T: Float> CloudIndex<T> {
    pub fn new(cloud: PointCloud<T>) -> Result<Self> {
        cloud.validate()?;
        let lost = |point: &Point3<T>| !point.iter().all(|value| value.is_finite());
        if let Some(index) = cloud.points.iter().position(lost) { return Err(Error::Point(index)) }
        let tree = Tree::new(cloud.points.iter().map(|point| (*point).into()));
        Ok(Self { cloud, tree })
    }

    pub fn cloud(&self) -> &PointCloud<T> { &self.cloud }
    pub fn into_cloud(self) -> PointCloud<T> { self.cloud }

    /// The points stay where they are, so the index does too.
    pub fn set_normals(&mut self, normals: Vec<Vector3<T>>) -> Result<()> {
        let (expected, found) = (self.cloud.len(), normals.len());
        if expected != found { return Err(thunderjaw_core::Error::LengthMismatch { expected, found }.into()) }
        self.cloud.normals = Some(normals);
        Ok(())
    }

    /// The nearest point within a distance, which may be infinite.
    pub fn nearest(&self, to: &Point3<T>, within: T) -> Option<Near<T>> {
        let (far, point) = self.tree.nearest(&(*to).into(), within * within)?;
        Some(Near { point, distance: far.sqrt() })
    }

    /// The `count` nearest points within a distance, the nearest first. Of two that are equally
    /// far, the one that comes first in the cloud is nearer.
    pub fn nearest_few(&self, to: &Point3<T>, count: usize, within: T) -> Vec<Near<T>> {
        let mut found = vec![];
        self.look_few(to, count, within, &mut found);
        found.into_iter().map(|(far, point)| Near { point, distance: far.sqrt() }).collect()
    }

    /// Every point within a distance, the nearest first.
    pub fn within(&self, to: &Point3<T>, distance: T) -> Vec<Near<T>> {
        let mut found = vec![];
        self.look_within(to, distance, &mut found);
        found.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
        found.into_iter().map(|(far, point)| Near { point, distance: far.sqrt() }).collect()
    }

    // The same two for a loop over a whole cloud: into a list that is used again, with the square
    // of each distance.
    pub(crate) fn look_few(&self, to: &Point3<T>, count: usize, within: T, found: &mut Vec<(T, u32)>) {
        self.tree.nearest_few(&(*to).into(), count, within * within, found);
    }
    pub(crate) fn look_within(&self, to: &Point3<T>, distance: T, found: &mut Vec<(T, u32)>) {
        self.tree.within(&(*to).into(), distance * distance, found);
    }

    /// How far each point is from the sensor.
    pub(crate) fn range(&self, point: &Point3<T>) -> T { (point - self.cloud.seen_from).norm() }
}
