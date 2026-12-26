use crate::*;
use alloc::vec::Vec;

/// What a sensor gives. `Reading` can hold it, and hand it back as the type it was.
pub trait Measurement<T: Float = f64>: Into<Reading<T>> + 'static {
    fn from_reading(reading: &Reading<T>) -> Option<&Self>;
}

impl<T: Float> Measurement<T> for Reading<T> {
    fn from_reading(reading: &Reading<T>) -> Option<&Self> { Some(reading) }
}

macro_rules! readings {
    ($($name:ident($kind:ty)),* $(,)?) => {
        /// A reading from any sensor, for the recorder, `link` and Python. Arrives in 0.2.0.
        #[derive(Clone, Debug, PartialEq)]
        #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
        #[non_exhaustive]
        pub enum Reading<T: Float = f64> { $($name($kind)),* }

        $(impl<T: Float> From<$kind> for Reading<T> {
            fn from(value: $kind) -> Self { Self::$name(value) }
        }
        impl<T: Float> Measurement<T> for $kind {
            fn from_reading(reading: &Reading<T>) -> Option<&Self> {
                if let Reading::$name(value) = reading { Some(value) } else { None }
            }
        })*
    };
}

readings! {
    Odometry(Odometry<T>),
    Imu(ImuSample<T>),
    Position(PositionFix<T>),
    Scan(LaserScan<T>),
    Detections(Vec<Detection<T>>),   // 0.3.0
    Beacons(Vec<RangeBearing<T>>),   // 0.3.0
    Joints(JointState<T>),           // 0.6.0
    Feet(FootContacts<T>),           // 0.6.0
    Cloud(PointCloud<T>),            // 0.9.0
    Depth(DepthImage<T>),            // 0.9.0
    Numbers(Vec<T>), // from a sensor that Thunderjaw does not know, such as one in Python
}
