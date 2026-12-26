pub use nalgebra::{
    Point, Point2, Point3, SMatrix as Matrix, SVector as Vector, UnitQuaternion as Rotation,
    Vector2, Vector3,
};
use nalgebra::RealField;

/// The number every Thunderjaw type is generic over: `f32` or `f64`, and nothing else.
pub trait Float: RealField + Copy + Default + private::Sealed + private::Stored {
    /// A constant written in the source, such as `T::lit(0.5)`.
    fn lit(value: f64) -> Self;
    fn to_f64(self) -> f64;
    /// What a sensor reports when nothing was hit.
    const INFINITY: Self;
    /// How many binary digits it holds: 24 or 53.
    const BITS: u32;
}

impl Float for f64 {
    fn lit(value: f64) -> f64 { value }
    fn to_f64(self) -> f64 { self }
    const INFINITY: f64 = f64::INFINITY;
    const BITS: u32 = f64::MANTISSA_DIGITS;
}

impl Float for f32 {
    fn lit(value: f64) -> f32 { value as f32 }
    fn to_f64(self) -> f64 { f64::from(self) }
    const INFINITY: f32 = f32::INFINITY;
    const BITS: u32 = f32::MANTISSA_DIGITS;
}

mod private {
    pub trait Sealed {}
    impl Sealed for f32 {}
    impl Sealed for f64 {}

    /// With `serde` on, every number can be read and written, so no signature has to ask for it.
    #[cfg(feature = "serde")]
    pub trait Stored: serde::Serialize + serde::de::DeserializeOwned {}
    #[cfg(not(feature = "serde"))]
    pub trait Stored {}
    impl Stored for f32 {}
    impl Stored for f64 {}
}

/// Standard gravity as everything in Thunderjaw uses it, m/s². One constant, so that the
/// simulator, the filters and the dynamics can never disagree about it.
pub const GRAVITY: f64 = 9.81;

/// Wraps an angle into (-π, π].
pub fn wrap_angle<T: Float>(angle: T) -> T {
    let turn = T::two_pi();
    let wrapped = angle - turn * (angle / turn).round();
    if wrapped <= -T::pi() { wrapped + turn } else { wrapped }
}

/// The shortest turn that takes `from` to `to`.
pub fn angle_between<T: Float>(from: T, to: T) -> T {
    wrap_angle(to - from)
}
