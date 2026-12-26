use crate::spatial::{Step, Wrench3};
use nalgebra::Matrix3;
use thunderjaw_core::{Float, Transform3, Twist3, Vector3};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum JointKind {
    /// Turns about its axis: radians, and newton metres.
    Revolute,
    /// Slides along its axis: metres, and newtons.
    Prismatic,
}

/// What lets a link move on its parent, in one way only.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Joint<T: Float = f64> {
    pub name: String,
    pub kind: JointKind,
    /// In the link's own frame, and in the parent's when the joint is at zero.
    pub axis: Vector3<T>,
    /// How much it resists being moved, N·m per rad/s or N per m/s.
    pub damping: T,
    /// What the motor's own rotor adds to the inertia about the axis, already multiplied by the
    /// square of the gear ratio. kg·m², or kg for one that slides.
    pub rotor_inertia: T,
    /// Dry friction: what it takes to get it moving at all, N·m or N.
    pub friction: T,
    /// How far it can go: rad or m.
    pub range: Option<[T; 2]>,
}

impl<T: Float> Joint<T> {
    pub fn revolute(name: &str, axis: Vector3<T>) -> Self {
        Self { name: name.to_owned(), kind: JointKind::Revolute, axis: axis.normalize(), damping: T::zero(), rotor_inertia: T::zero(), friction: T::zero(), range: None }
    }
    pub fn prismatic(name: &str, axis: Vector3<T>) -> Self { Self { kind: JointKind::Prismatic, ..Self::revolute(name, axis) } }
    pub fn damping(self, damping: T) -> Self { Self { damping, ..self } }
    pub fn rotor_inertia(self, rotor_inertia: T) -> Self { Self { rotor_inertia, ..self } }
    pub fn friction(self, friction: T) -> Self { Self { friction, ..self } }
    pub fn range(self, low: T, high: T) -> Self { Self { range: Some([low, high]), ..self } }
}

/// The same joint, worked out once so that a step costs little.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Hinge<T: Float> {
    pub kind: JointKind,
    pub axis: Vector3<T>,
    pub damping: T,
    pub rotor_inertia: T,
    /// Turning by an angle is `still + cos · level + sin · across`. Rodrigues (1840).
    still: Matrix3<T>,
    level: Matrix3<T>,
    across: Matrix3<T>,
    shift: Vector3<T>,
    along: Vector3<T>,
}

impl<T: Float> Hinge<T> {
    pub fn new(joint: &Joint<T>, place: &Transform3<T>) -> Self {
        let (at, axis) = (Step::from(place), joint.axis);
        let still = at.turn * axis * axis.transpose();
        Self {
            kind: joint.kind, axis, damping: joint.damping, rotor_inertia: joint.rotor_inertia,
            still, level: at.turn - still, across: at.turn * axis.cross_matrix(),
            shift: at.shift, along: at.turn * axis,
        }
    }

    /// From the parent to the link, with the joint moved this far.
    pub fn step(&self, position: T) -> Step<T> {
        match self.kind {
            JointKind::Revolute => {
                let (sin, cos) = position.sin_cos();
                Step { turn: self.still + self.level * cos + self.across * sin, shift: self.shift }
            }
            JointKind::Prismatic => Step { turn: self.still + self.level, shift: self.shift + self.along * position },
        }
    }

    pub fn motion(&self, speed: T) -> Twist3<T> {
        let (moved, zero) = (self.axis * speed, Vector3::zeros());
        match self.kind {
            JointKind::Revolute => Twist3 { linear: zero, angular: moved },
            JointKind::Prismatic => Twist3 { linear: moved, angular: zero },
        }
    }

    /// How much of a wrench on the link acts along the joint.
    pub fn along(&self, w: &Wrench3<T>) -> T {
        self.axis.dot(match self.kind { JointKind::Revolute => &w.torque, JointKind::Prismatic => &w.force })
    }
}
