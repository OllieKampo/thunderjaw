use crate::eigen::eigen;
use nalgebra::Matrix3;
use thunderjaw_core::{Float, Point3, Vector3};

/// How a set of points lies in space: its middle, and three directions with how far the points
/// are spread along each, the least first.
pub(crate) struct Spread<T: Float> {
    pub middle: Point3<T>,
    pub along: [Vector3<T>; 3],
    pub variance: [T; 3],
}

impl<T: Float> Spread<T> {
    /// Nothing without a point.
    pub fn of(points: impl Iterator<Item = Point3<T>> + Clone) -> Option<Self> {
        // Everything is measured from the first point. Far from the origin, f32 has few digits left.
        let first = points.clone().next()?;
        let (mut count, mut sum) = (T::zero(), Vector3::zeros());
        for point in points.clone() {
            count += T::one();
            sum += point - first;
        }
        let mean = sum / count;
        let mut square = Matrix3::zeros();
        for point in points {
            let off = point - first - mean;
            square += off * off.transpose();
        }
        let (axes, variance) = eigen(square / count);
        let mut order = [0, 1, 2];
        order.sort_unstable_by(|&a, &b| variance[a].partial_cmp(&variance[b]).unwrap());
        Some(Self {
            middle: first + mean,
            along: order.map(|i| axes.column(i).into()),
            variance: order.map(|i| variance[i].max(T::zero())),
        })
    }
}
