//! Where a body meets the world, and what holds it up there.
mod floor;
mod impulses;
mod rows;
mod soft;

pub use floor::Floor;
pub use impulses::Impulses;
pub use rows::{Block, ContactSolver, Problem};
pub use soft::Soft;
pub(crate) use rows::{Rows, along, nominal};

use thunderjaw_core::{Float, Point3, Solid, SolidId, Vector3};

/// What a body can meet. The simulator's world is one, and so is a flat `Floor`.
pub trait Surroundings<T: Float>: Sync {
    /// Tells every point where this solid comes within `reach` of something: one for a ball, and
    /// as many as it takes to stand on for anything else.
    fn meet(&self, part: &Solid<T>, reach: T, tell: &mut dyn FnMut(Meeting<T>));
}

/// One point where two solids meet, or nearly do.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Meeting<T: Float = f64> {
    pub solid: SolidId,
    pub point: Point3<T>,   // halfway between the two surfaces
    pub normal: Vector3<T>, // out of the solid, toward the body
    pub gap: T,             // m. Below zero is how deep the body has sunk in
    /// How well this surface grips. `None` leaves that to the part of the body.
    pub friction: Option<T>,
}

/// A point where a part of a body touches the world. A step starts from the forces of the one
/// before, which is why these are kept beside the state.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Contact<T: Float = f64> {
    /// Which of the body's parts.
    pub part: usize,
    pub solid: SolidId,
    pub point: Point3<T>,
    pub normal: Vector3<T>,
    pub gap: T,
    pub friction: T,
    /// On the body, along the world's axes, and the mean over the step. N.
    pub force: Vector3<T>,
}
