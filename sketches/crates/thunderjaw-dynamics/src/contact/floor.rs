use super::{Meeting, Surroundings};
use thunderjaw_core::{Float, Shape, Solid, SolidId, Vector3};

/// A flat floor without end, at z = 0.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Floor<T: Float = f64> { pub friction: Option<T> }

impl<T: Float> Surroundings<T> for Floor<T> {
    fn meet(&self, part: &Solid<T>, reach: T, tell: &mut dyn FnMut(Meeting<T>)) {
        let (up, half) = (Vector3::z(), T::lit(0.5));
        // Every shape stands on a few round points. That of a box or a cylinder has no size.
        let mut ball = |center: Vector3<T>, radius: T| {
            let gap = center.z - radius;
            if gap < reach {
                let point = (center - up * (radius + gap * half)).into();
                tell(Meeting { solid: SolidId::GROUND, point, normal: up, gap, friction: self.friction });
            }
        };
        let (at, turn) = (part.at.translation, part.at.rotation);
        match part.shape {
            Shape::Sphere { radius } => ball(at, radius),
            Shape::Capsule { radius, height } => {
                let end = turn * up * (height * half - radius).max(T::zero());
                ball(at - end, radius);
                ball(at + end, radius);
            }
            Shape::Box { size } => for corner in 0..8 {
                let side = |axis: usize| if corner >> axis & 1 == 0 { -size[axis] * half } else { size[axis] * half };
                ball(at + turn * Vector3::new(side(0), side(1), side(2)), T::zero());
            },
            Shape::Cylinder { radius, height } => {
                // The lowest point of each rim, the one across from it, and the two between.
                let axis = turn * up;
                let down = axis * axis.z - up;
                let first = down.try_normalize(T::lit(1e-3)).unwrap_or_else(|| turn * Vector3::x()) * radius;
                let second = axis.cross(&first);
                for end in [axis * -height * half, axis * height * half] {
                    for rim in [first, second, -second, -first] { ball(at + end + rim, T::zero()) }
                }
            }
        }
    }
}
