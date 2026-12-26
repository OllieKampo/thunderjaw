use thunderjaw_core::{Float, Transform3, Twist3, Vector3};

/// Where a body is and how it moves. A few numbers beside the model, so that one model serves
/// thousands of robots.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct State<T: Float = f64> {
    /// Of the base in the world. A base that is bolted down stays there.
    pub pose: Transform3<T>,
    /// Of the base, in its own frame.
    pub twist: Twist3<T>,
    /// One for each joint, in the order of the links.
    pub positions: Vec<T>,  // rad or m
    pub velocities: Vec<T>, // rad/s or m/s
}

impl<T: Float> State<T> {
    pub fn cast<U: Float>(&self) -> State<U> {
        let all = |v: &[T]| v.iter().map(|v| U::lit(v.to_f64())).collect();
        let v = |v: &Vector3<T>| v.map(|v| U::lit(v.to_f64()));
        State { pose: self.pose.cast(), twist: Twist3 { linear: v(&self.twist.linear), angular: v(&self.twist.angular) }, positions: all(&self.positions), velocities: all(&self.velocities) }
    }
}

/// How fast the numbers of a state's twist and velocities change.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Acceleration<T: Float = f64> {
    pub base: Twist3<T>,
    pub joints: Vec<T>,
}
