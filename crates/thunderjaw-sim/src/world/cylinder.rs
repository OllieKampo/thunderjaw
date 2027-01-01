//! Where a ray meets a cylinder, in closed form.
//!
//! Parry3d has closed forms for the other shapes. For a cylinder it goes
//! nearer step by step, and now and then it gives up halfway and says that
//! there is nothing (version 0.31.1, one ray in about a million).

use super::shadow::cross_disc;
use thunderjaw_core::{Float, Point3, Shape, Solid, Vector3};

/// How far along a ray of length 1 a cylinder is, and which way it faces
/// there. That means nothing if the ray starts inside, at a range of zero.
/// None for a ray that misses it, and for every other shape.
pub(super) fn meet_cylinder(
    solid: &Solid<f64>,
    from: &Point3<f64>,
    along: &Vector3<f64>,
) -> Option<(f64, Vector3<f64>)> {
    let Shape::Cylinder { radius, height } = solid.shape else {
        return None;
    };
    let from = solid.at.to_child(*from).coords;
    let along = solid.at.rotation.inverse_transform_vector(along);

    // Between its two ends, and within the round wall. It is in the solid
    // where it is in both.
    let half = height * 0.5;
    let between_ends = if along.z != 0.0 {
        let far = half.copysign(along.z);
        ((-far - from.z) / along.z, (far - from.z) / along.z)
    } else if from.z.abs() <= half {
        (f64::NEG_INFINITY, f64::INFINITY)
    } else {
        return None;
    };
    let in_wall = cross_disc(from.xy(), along.xy(), radius)?;
    let enters = between_ends.0.larger(in_wall.0);
    let leaves = between_ends.1.smaller(in_wall.1);
    if enters > leaves || leaves < 0.0 {
        return None;
    }

    let normal = match between_ends.0 > in_wall.0 {
        true => Vector3::z() * -along.z.signum(),
        false => (from + along * enters).xy().normalize().push(0.0),
    };
    Some((enters.larger(0.0), solid.at.rotation * normal))
}

#[cfg(test)]
mod tests {
    use super::*;
    use thunderjaw_core::Transform3;

    /// Casts a ray at a post of radius 1 m and height 2 m about the origin.
    fn meet(from: [f64; 3], along: Vector3<f64>) -> Option<(f64, Vector3<f64>)> {
        let shape = Shape::Cylinder {
            radius: 1.0,
            height: 2.0,
        };
        let at = Transform3::identity();
        meet_cylinder(&Solid { shape, at }, &from.into(), &along)
    }

    #[test]
    fn level_and_upright_rays_are_told_right() {
        let (x, y, z) = (Vector3::x(), Vector3::y(), Vector3::z());
        // Level, at the wall, along the very edge of the top, and over it.
        assert_eq!(meet([-3.0, 0.0, 0.5], x), Some((2.0, -x)));
        assert_eq!(meet([-3.0, 0.0, 1.0], x), Some((2.0, -x)));
        assert_eq!(meet([-3.0, 0.0, 1.1], x), None);
        // Upright, at either end, down the wall, and beside it.
        assert_eq!(meet([0.5, 0.0, 3.0], -z), Some((2.0, z)));
        assert_eq!(meet([0.5, 0.0, -3.0], z), Some((2.0, -z)));
        assert_eq!(meet([1.0, 0.0, 3.0], -z), Some((2.0, z)));
        assert_eq!(meet([1.1, 0.0, 3.0], -z), None);
        // It touches the wall, and starts on it.
        assert_eq!(meet([1.0, -3.0, 0.0], y), Some((3.0, x)));
        assert_eq!(meet([1.0, 0.0, 0.0], y).map(|hit| hit.0), Some(0.0));
        // It starts inside, or behind.
        assert_eq!(meet([0.0, 0.0, 0.0], z).map(|hit| hit.0), Some(0.0));
        assert_eq!(meet([3.0, 0.0, 0.0], x), None);
        assert_eq!(meet([0.0, 0.0, 3.0], z), None);
    }
}
