//! Sensors that measure how far away things are, many at once.

#[cfg(feature = "alloc")]
use crate::Duration;
use crate::data::cast;
#[cfg(feature = "alloc")]
use crate::data::cast_all;
#[cfg(feature = "serde")]
use crate::data::stored;
use crate::error::{finite, possible};
#[cfg(feature = "alloc")]
use crate::error::{one_for_each, zero_or_more};
use crate::{Float, Result, Vector3};
#[cfg(feature = "alloc")]
use alloc::vec::Vec;

/// One sweep of a flat lidar: how far each beam went before it hit
/// something.
///
/// Three values of a range are no distance. They hold in a [`DepthImage`]
/// too:
///
/// - infinity where the beam hit nothing,
/// - minus infinity where it hit something nearer than `min_range`,
/// - NaN where the reading was lost.
///
/// ```
/// use thunderjaw_core::{Duration, LaserScan};
///
/// // Three beams, to the right, ahead and to the left. The one to the left
/// // hit nothing.
/// let scan = LaserScan {
///     start_angle: -0.5,
///     angle_step: 0.5,
///     min_range: 0.1,
///     max_range: 12.0,
///     ranges: vec![2.0, 3.5, f64::INFINITY],
///     sweep: Duration::from_millis(50),
/// };
/// assert_eq!(scan.validate(), Ok(()));
/// assert_eq!([0, 1, 2].map(|beam| scan.angle(beam)), [-0.5, 0.0, 0.5]);
/// assert_eq!([0, 1, 2].map(|beam| scan.age(beam)), [0.05, 0.025, 0.0]);
/// ```
///
/// JSON has no such numbers, so formats that people can read hold them as
/// the texts `"Infinity"`, `"-Infinity"` and `"NaN"`.
#[cfg(feature = "alloc")]
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::LaserScan<T>")
)]
pub struct LaserScan<T: Float = f64> {
    /// Which way the first beam goes, from the sensor's x axis, in radians.
    pub start_angle: T,
    /// How far each beam is turned from the one before, in radians. Below
    /// zero for a lidar that turns clockwise.
    pub angle_step: T,
    /// The shortest distance that it can measure, in metres.
    pub min_range: T,
    /// The longest distance that it can measure, in metres.
    pub max_range: T,
    /// How far each beam went, in metres, or one of the three values above.
    #[cfg_attr(feature = "serde", serde(serialize_with = "stored::write_ranges"))]
    pub ranges: Vec<T>,
    /// How long the scan took, from the first beam to the last. The last one
    /// is taken at the scan's own time. Zero if all were taken at once.
    pub sweep: Duration,
}

#[cfg(feature = "alloc")]
impl<T: Float> LaserScan<T> {
    /// Which way a beam goes, from the sensor's x axis, in radians. The first
    /// beam is number 0. The angle is not wrapped.
    pub fn angle(&self, beam: usize) -> T {
        self.start_angle + self.angle_step * T::lit(beam as f64)
    }

    /// How long before the scan's own time a beam was taken, in seconds. The
    /// first beam is number 0.
    pub fn age(&self, beam: usize) -> T {
        let last = self.ranges.len().saturating_sub(1);
        if beam >= last {
            return T::zero();
        }
        self.sweep.as_secs::<T>() * T::lit((last - beam) as f64 / last as f64)
    }

    /// The same scan in another number type.
    pub fn cast<U: Float>(&self) -> LaserScan<U> {
        LaserScan {
            start_angle: cast(self.start_angle),
            angle_step: cast(self.angle_step),
            min_range: cast(self.min_range),
            max_range: cast(self.max_range),
            ranges: cast_all(&self.ranges),
            sweep: self.sweep,
        }
    }

    /// Refuses limits that make no sense, a sweep below zero, and a distance
    /// outside the limits. Many drivers give 0 for a beam that was lost, and
    /// that would be a wall right at the sensor.
    pub fn validate(&self) -> Result<()> {
        finite("start_angle", &[self.start_angle])?;
        finite("angle_step", &[self.angle_step])?;
        zero_or_more("min_range", &[self.min_range])?;
        finite("max_range", &[self.max_range])?;
        let above = |range| range >= self.min_range;
        possible(
            "max_range",
            &[self.max_range],
            above,
            "at least `min_range`",
        )?;
        zero_or_more("sweep", &[self.sweep.as_secs::<f64>()])?;
        possible(
            "ranges",
            &self.ranges,
            |range| range >= self.min_range && range <= self.max_range,
            "from `min_range` to `max_range`, or infinity, minus infinity or NaN",
        )
    }
}

/// How a camera's pixels lie: a pinhole camera without distortion.
///
/// A camera looks along its x axis, with y to the left and z up, like every
/// other frame in Thunderjaw. Row 0 is the top row of the picture, column 0
/// is on its left, and a whole number is the middle of a pixel.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::CameraIntrinsics<T>")
)]
pub struct CameraIntrinsics<T: Float = f64> {
    /// How many columns the picture has.
    pub width: u32,
    /// How many rows the picture has.
    pub height: u32,
    /// How many pixels something a metre wide, and a metre high, takes up at
    /// a depth of one metre.
    pub focal: [T; 2],
    /// The column and the row that lie straight ahead.
    pub centre: [T; 2],
}

impl<T: Float> CameraIntrinsics<T> {
    /// Where something is that this pixel shows at a depth of one metre, in
    /// the camera's frame. Times the depth it is where the thing itself is.
    ///
    /// ```
    /// use thunderjaw_core::{CameraIntrinsics, Vector3};
    ///
    /// let camera = CameraIntrinsics {
    ///     width: 80,
    ///     height: 60,
    ///     focal: [50.0, 50.0],
    ///     centre: [39.5, 29.5],
    /// };
    /// // The top left pixel looks to the left and up.
    /// assert_eq!(camera.ray(0.0, 0.0), Vector3::new(1.0, 0.79, 0.59));
    /// ```
    pub fn ray(&self, column: T, row: T) -> Vector3<T> {
        let left = (self.centre[0] - column) / self.focal[0];
        let up = (self.centre[1] - row) / self.focal[1];
        Vector3::new(T::one(), left, up)
    }

    /// The same camera in another number type.
    pub fn cast<U: Float>(&self) -> CameraIntrinsics<U> {
        CameraIntrinsics {
            width: self.width,
            height: self.height,
            focal: self.focal.map(cast),
            centre: self.centre.map(cast),
        }
    }

    /// Refuses a number that is not finite, and a focal length that is not
    /// above zero. The centre may lie outside the picture, as in one that was
    /// cut out of another.
    pub fn validate(&self) -> Result<()> {
        finite("focal", &self.focal)?;
        finite("centre", &self.centre)?;
        possible(
            "focal",
            &self.focal,
            |focal| focal > T::zero(),
            "above zero",
        )
    }
}

/// How far away each pixel of a camera's picture is.
///
/// A depth is measured along the way the camera looks, which is its x axis,
/// and not along the pixel's own ray. The depth of a flat wall straight
/// ahead is then the same in every pixel. The three values of a
/// [`LaserScan`] that are no distance mean the same here.
#[cfg(feature = "alloc")]
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::DepthImage<T>")
)]
pub struct DepthImage<T: Float = f64> {
    /// The camera that it was taken with.
    pub camera: CameraIntrinsics<T>,
    /// The depth of each pixel, in metres, row by row from the top and each
    /// row from the left. The pixel at a row and a column is number
    /// `row * width + column`.
    #[cfg_attr(feature = "serde", serde(serialize_with = "stored::write_ranges"))]
    pub depths: Vec<T>,
}

#[cfg(feature = "alloc")]
impl<T: Float> DepthImage<T> {
    /// The same picture in another number type.
    pub fn cast<U: Float>(&self) -> DepthImage<U> {
        DepthImage {
            camera: self.camera.cast(),
            depths: cast_all(&self.depths),
        }
    }

    /// Refuses a camera that makes no sense, depths that are not one for
    /// each pixel, and a depth that is not above zero.
    pub fn validate(&self) -> Result<()> {
        self.camera.validate()?;
        let pixels = u64::from(self.camera.width) * u64::from(self.camera.height);
        // No list is as long as the largest `usize`, so it matches none.
        let pixels = usize::try_from(pixels).unwrap_or(usize::MAX);
        one_for_each("pixel", pixels, "depths", self.depths.len())?;
        possible(
            "depths",
            &self.depths,
            |depth| depth > T::zero(),
            "above zero, or infinity, minus infinity or NaN",
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Error;

    fn camera<T: Float>(width: u32, height: u32) -> CameraIntrinsics<T> {
        CameraIntrinsics {
            width,
            height,
            focal: [T::lit(50.0), T::lit(40.0)],
            centre: [T::lit(39.5), T::lit(29.5)],
        }
    }

    #[test]
    fn a_pixel_looks_left_of_the_middle_and_above_it() {
        fn check<T: Float>() {
            let l = T::lit;
            let camera = camera::<T>(80, 60);
            for (column, row, y, z) in [
                // Straight ahead, between the two middle rows and columns.
                (39.5, 29.5, 0.0, 0.0),
                // The four corner pixels, from the top left on.
                (0.0, 0.0, 0.79, 0.7375),
                (79.0, 0.0, -0.79, 0.7375),
                (0.0, 59.0, 0.79, -0.7375),
                (79.0, 59.0, -0.79, -0.7375),
                // The very edge is half a pixel further out: 40 pixels.
                (-0.5, 29.5, 0.8, 0.0),
            ] {
                let ray = camera.ray(l(column), l(row));
                let wanted = Vector3::new(T::one(), l(y), l(z));
                assert!((ray - wanted).norm() <= l(4.0) * T::default_epsilon());
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_camera_has_finite_numbers_and_can_see() {
        fn check<T: Float>() {
            let l = T::lit;
            let good = camera::<T>(80, 60);
            assert_eq!(good.validate(), Ok(()));
            // Cut out of a larger picture, so that the middle is outside.
            let mut cut = good;
            cut.centre = [l(-20.0), l(200.0)];
            assert_eq!(cut.validate(), Ok(()));
            for value in [0.0, -50.0] {
                let mut bad = good;
                bad.focal[1] = l(value);
                let wanted = Error::OutOfRange {
                    part: "focal",
                    place: 2,
                    value,
                    valid: "above zero",
                };
                assert_eq!(bad.validate(), Err(wanted));
            }
            let (mut a, mut b) = (good, good);
            a.focal[0] = T::INFINITY;
            b.centre[1] = l(f64::NAN);
            for (bad, name, at) in [(a, "focal", 1), (b, "centre", 2)] {
                match bad.validate() {
                    Err(Error::NotFinite { part, place, .. }) => {
                        assert_eq!((part, place), (name, at))
                    }
                    other => panic!("{other:?}"),
                }
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[cfg(feature = "alloc")]
    fn scan<T: Float>(ranges: &[f64]) -> LaserScan<T> {
        LaserScan {
            start_angle: T::lit(-0.75),
            angle_step: T::lit(0.5),
            min_range: T::lit(0.1),
            max_range: T::lit(12.0),
            ranges: ranges.iter().map(|&range| T::lit(range)).collect(),
            sweep: Duration::from_millis(60),
        }
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn a_beam_has_an_angle_and_an_age() {
        fn check<T: Float>() {
            let near = |found: T, wanted: f64| {
                let off = (found - T::lit(wanted)).abs();
                assert!(off <= T::default_epsilon(), "{found}, not {wanted}");
            };
            let four = scan::<T>(&[1.0; 4]);
            for (beam, angle, age) in [
                (0, -0.75, 0.06),
                (1, -0.25, 0.04),
                (2, 0.25, 0.02),
                (3, 0.75, 0.0),
            ] {
                near(four.angle(beam), angle);
                near(four.age(beam), age);
            }
            // A lidar that turns the other way.
            let mut other = four.clone();
            other.angle_step = T::lit(-0.5);
            near(other.angle(3), -2.25);
            // One beam is the last one, and an empty scan has none.
            assert_eq!(scan::<T>(&[1.0]).age(0), T::zero());
            assert_eq!(scan::<T>(&[]).age(0), T::zero());
            assert_eq!(four.age(9), T::zero());
            let mut at_once = four;
            at_once.sweep = Duration::ZERO;
            assert_eq!(at_once.age(0), T::zero());
        }
        check::<f32>();
        check::<f64>();
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn a_range_is_within_the_limits_or_no_distance() {
        fn check<T: Float>() {
            let l = T::lit;
            let (hole, near, lost) = (f64::INFINITY, -f64::INFINITY, f64::NAN);
            // The limits themselves can be measured.
            let good = scan::<T>(&[0.1, hole, near, lost, 12.0]);
            assert_eq!(good.validate(), Ok(()));
            assert_eq!(scan::<T>(&[]).validate(), Ok(()));
            // Most often a lost beam, then one that is just too short, one
            // just too long, and one below zero.
            for range in [0.0, 0.0999, 12.001, -1.0] {
                let wanted = Error::OutOfRange {
                    part: "ranges",
                    place: 2,
                    value: l(range).to_f64(),
                    valid: "from `min_range` to `max_range`, or infinity, minus infinity or NaN",
                };
                assert_eq!(scan::<T>(&[1.0, range, lost]).validate(), Err(wanted));
            }

            let refused = |change: &dyn Fn(&mut LaserScan<T>)| {
                let mut bad = good.clone();
                change(&mut bad);
                bad.validate().expect_err("it is not valid")
            };
            let below = |part, value, valid| Error::OutOfRange {
                part,
                place: 1,
                value,
                valid,
            };
            let found = refused(&|bad| bad.min_range = l(-0.5));
            assert_eq!(found, below("min_range", -0.5, "zero or more"));
            let found = refused(&|bad| bad.max_range = l(0.0625));
            assert_eq!(found, below("max_range", 0.0625, "at least `min_range`"));
            let found = refused(&|bad| bad.sweep = Duration::from_millis(-500));
            assert_eq!(found, below("sweep", -0.5, "zero or more"));

            let place = |error| match error {
                Error::NotFinite { part, place: 1, .. } => part,
                other => panic!("{other:?}"),
            };
            let found = refused(&|bad| bad.start_angle = l(lost));
            assert_eq!(place(found), "start_angle");
            let found = refused(&|bad| bad.angle_step = l(hole));
            assert_eq!(place(found), "angle_step");
            let found = refused(&|bad| bad.min_range = l(near));
            assert_eq!(place(found), "min_range");
            let found = refused(&|bad| bad.max_range = l(hole));
            assert_eq!(place(found), "max_range");
        }
        check::<f32>();
        check::<f64>();
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn a_depth_image_has_a_depth_for_each_pixel() {
        fn check<T: Float>() {
            let image = |width, height, depths: &[f64]| DepthImage {
                camera: camera::<T>(width, height),
                depths: depths.iter().map(|&depth| T::lit(depth)).collect(),
            };
            let good = [1.0, f64::INFINITY, -f64::INFINITY, f64::NAN, 0.3, 5.0];
            assert_eq!(image(3, 2, &good).validate(), Ok(()));
            assert_eq!(image(2, 3, &good).validate(), Ok(()));
            assert_eq!(image(0, 7, &[]).validate(), Ok(()));
            for (width, height, expected) in [(3, 3, 9), (6, 0, 0), (5, 1, 5)] {
                let wanted = Error::LengthMismatch {
                    part: "depths",
                    found: 6,
                    expected,
                    each: "pixel",
                };
                assert_eq!(image(width, height, &good).validate(), Err(wanted));
            }
            // More pixels than any list has, whose number must not wrap.
            assert!(image(1 << 31, 1 << 31, &[]).validate().is_err());
            for value in [0.0, -1.0] {
                let wanted = Error::OutOfRange {
                    part: "depths",
                    place: 2,
                    value,
                    valid: "above zero, or infinity, minus infinity or NaN",
                };
                assert_eq!(image(2, 1, &[1.0, value]).validate(), Err(wanted));
            }
            let mut bad = image(2, 1, &[1.0, 1.0]);
            bad.camera.focal[0] = T::zero();
            assert!(bad.validate().is_err());
        }
        check::<f32>();
        check::<f64>();
    }
}
