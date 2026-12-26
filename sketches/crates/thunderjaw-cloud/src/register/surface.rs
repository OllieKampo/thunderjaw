use crate::CloudIndex;
use thunderjaw_core::{Float, Point3, Vector3};

/// What a cloud can be laid onto: another cloud, or anything else that knows its nearest place.
pub trait Surface<T: Float = f64> {
    /// The place on it that is nearest to a point, unless that is further off than this.
    fn near(&self, to: &Point3<T>, within: T) -> Option<OnSurface<T>>;
    /// Whether it knows which way it faces, as point-to-plane needs.
    fn has_normals(&self) -> bool;
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OnSurface<T: Float = f64> {
    pub place: Point3<T>,
    /// One metre long, or zero where it is not known.
    pub normal: Vector3<T>,
    pub distance: T, // m
}

impl<T: Float> Surface<T> for CloudIndex<T> {
    fn near(&self, to: &Point3<T>, within: T) -> Option<OnSurface<T>> {
        let near = self.nearest(to, within)?;
        let (cloud, index) = (self.cloud(), near.point as usize);
        let normal = cloud.normals.as_ref().map_or(Vector3::zeros(), |all| all[index]);
        Some(OnSurface { place: cloud.points[index], normal, distance: near.distance })
    }
    fn has_normals(&self) -> bool { self.cloud().normals.is_some() }
}
