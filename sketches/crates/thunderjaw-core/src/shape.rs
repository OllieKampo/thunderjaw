use crate::{Float, RobotId, Rotation, Transform3, Vector3};

/// A simple shape, centred on its own origin and standing up along z.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", rename_all = "snake_case", deny_unknown_fields))]
pub enum Shape<T: Float = f64> {
    Box { size: Vector3<T> },
    Sphere { radius: T },
    Cylinder { radius: T, height: T },
    /// The height includes both round ends.
    Capsule { radius: T, height: T },
}

/// A shape and where it sits: in the world for a wall, on the body for a part of a robot.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Solid<T: Float = f64> {
    pub shape: Shape<T>,
    pub at: Transform3<T>,
}

/// Which solid of a world. A number, so that a contact or a log can name it cheaply.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SolidId(pub u32);

impl SolidId {
    /// The floor or the terrain that everything stands on.
    pub const GROUND: Self = Self(u32::MAX);

    /// A robot, as others see it and run into it. Robots have the numbers right below the ground's.
    pub const fn robot(robot: RobotId) -> Self { Self(u32::MAX - 1 - robot.0 as u32) }

    pub fn as_robot(self) -> Option<RobotId> {
        u16::try_from((u32::MAX - 1).checked_sub(self.0)?).ok().map(RobotId)
    }
}

impl<T: Float> Solid<T> {
    pub fn new(shape: Shape<T>, at: Transform3<T>) -> Self { Self { shape, at } }

    /// A wall or a crate, standing on the floor.
    pub fn block(size: [T; 3], x: T, y: T, yaw: T) -> Self {
        let mut at = Transform3::from_translation(x, y, size[2] * T::lit(0.5));
        at.rotation = Rotation::from_euler_angles(T::zero(), T::zero(), yaw);
        Self::new(Shape::Box { size: Vector3::from(size) }, at)
    }

    /// How far it reaches from its middle, along a direction of length 1.
    pub fn extent(&self, along: &Vector3<T>) -> T {
        let (own, half) = (self.at.rotation.inverse_transform_vector(along), T::lit(0.5));
        match self.shape {
            Shape::Box { size } => own.abs().dot(&size) * half,
            Shape::Sphere { radius } => radius,
            Shape::Cylinder { radius, height } => own.z.abs() * height * half + own.xy().norm() * radius,
            Shape::Capsule { radius, height } => own.z.abs() * (height * half - radius).max(T::zero()) + radius,
        }
    }

    pub fn cast<U: Float>(&self) -> Solid<U> {
        let c = |v: T| U::lit(v.to_f64());
        let shape = match self.shape {
            Shape::Box { size } => Shape::Box { size: size.map(c) },
            Shape::Sphere { radius } => Shape::Sphere { radius: c(radius) },
            Shape::Cylinder { radius, height } => Shape::Cylinder { radius: c(radius), height: c(height) },
            Shape::Capsule { radius, height } => Shape::Capsule { radius: c(radius), height: c(height) },
        };
        Solid { shape, at: self.at.cast() }
    }
}
