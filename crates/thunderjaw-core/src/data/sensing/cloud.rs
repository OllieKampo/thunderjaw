//! Points in space, as a lidar or a depth camera finds them.

#[cfg(feature = "serde")]
use crate::data::stored;
use crate::data::{cast, cast_all};
use crate::error::{all_finite, finite, one_for_each};
use crate::transform::OFF_LENGTH;
use crate::{Error, Float, Point3, Result, Transform3, Vector3};
use alloc::vec::Vec;

/// Points on the surfaces around a sensor, and what is known about each.
///
/// Every list that is there has one entry for each point, in the same order.
/// A beam that hit nothing gives no point.
///
/// ```
/// use thunderjaw_core::{Point3, PointCloud, Transform3};
///
/// // A lidar half a metre above a rover's middle sees two points.
/// let seen = PointCloud::new(vec![Point3::new(4.0, 0.0, -0.5), Point3::new(0.0, 3.0, 0.2)]);
/// let rover_to_lidar = Transform3::from_translation(0.0, 0.0, 0.5);
/// let around_the_rover = seen.to_parent(&rover_to_lidar);
/// assert_eq!(around_the_rover.points[0], Point3::new(4.0, 0.0, 0.0));
/// // It still knows where the lidar was.
/// assert_eq!(around_the_rover.seen_from, Point3::new(0.0, 0.0, 0.5));
/// ```
#[derive(Clone, Debug, Default, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::PointCloud<T>")
)]
pub struct PointCloud<T: Float = f64> {
    /// Where each point is, in metres.
    pub points: Vec<Point3<T>>,
    /// Which way the surface faces at each point: a direction of length 1,
    /// to the side that it was seen from. It is zero where the points around
    /// do not tell.
    pub normals: Option<Vec<Vector3<T>>>,
    /// How strongly each point threw the light back. Every sensor has a scale
    /// of its own, so it has no unit.
    pub intensity: Option<Vec<T>>,
    /// How long before the cloud's own time each point was measured, in
    /// seconds, for a sensor that sweeps. Below zero for one measured after.
    pub ages: Option<Vec<T>>,
    /// Where the sensor was, in the frame that the points are in. That is the
    /// origin, until the cloud goes to another frame.
    pub seen_from: Point3<T>,
}

impl<T: Float> PointCloud<T> {
    /// These points and nothing else, seen from the origin.
    pub fn new(points: Vec<Point3<T>>) -> Self {
        Self {
            points,
            ..Self::default()
        }
    }

    /// A cloud given in the child frame, as the parent frame has it.
    pub fn to_parent(&self, parent_to_child: &Transform3<T>) -> Self {
        // For many points a matrix is at least twice as fast as the quaternion
        // that it is made from.
        let turn = parent_to_child.rotation.to_rotation_matrix();
        let place = |point: &Point3<T>| turn * point + parent_to_child.translation;
        let turned = |all: &Vec<Vector3<T>>| all.iter().map(|normal| turn * normal).collect();
        Self {
            points: self.points.iter().map(place).collect(),
            normals: self.normals.as_ref().map(turned),
            intensity: self.intensity.clone(),
            ages: self.ages.clone(),
            seen_from: place(&self.seen_from),
        }
    }

    /// The same cloud in another number type.
    pub fn cast<U: Float>(&self) -> PointCloud<U> {
        let points = self.points.iter().map(|point| point.map(cast));
        let normals = |all: &Vec<Vector3<T>>| all.iter().map(|normal| normal.map(cast)).collect();
        PointCloud {
            points: points.collect(),
            normals: self.normals.as_ref().map(normals),
            intensity: self.intensity.as_deref().map(cast_all),
            ages: self.ages.as_deref().map(cast_all),
            seen_from: self.seen_from.map(cast),
        }
    }

    /// Refuses a number that is not finite, a list that does not have one
    /// entry for each point, and a normal whose length is more than 0.02 off
    /// 1 and is not zero either.
    pub fn validate(&self) -> Result<()> {
        let expected = self.points.len();
        let numbers = self.points.iter().map(|point| point.coords.as_slice());
        all_finite("points", numbers)?;
        finite("seen_from", self.seen_from.coords.as_slice())?;
        if let Some(normals) = &self.normals {
            one_for_each("point", expected, "normals", normals.len())?;
            all_finite("normals", normals.iter().map(|normal| normal.as_slice()))?;
            for (place, normal) in normals.iter().enumerate() {
                let length = normal.norm();
                let off = (length - T::one()).abs();
                if off > T::lit(OFF_LENGTH) && *normal != Vector3::zeros() {
                    return Err(Error::OutOfRange {
                        part: "normals",
                        place: place + 1,
                        value: length.to_f64(),
                        valid: "1 or 0 long",
                    });
                }
            }
        }
        for (part, numbers) in [("intensity", &self.intensity), ("ages", &self.ages)] {
            if let Some(numbers) = numbers {
                one_for_each("point", expected, part, numbers.len())?;
                finite(part, numbers)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Rotation;
    use alloc::vec;

    /// Three points, and all there is to know about them.
    fn cloud<T: Float>() -> PointCloud<T> {
        let l = T::lit;
        PointCloud {
            points: vec![
                Point3::new(l(4.0), l(0.5), l(-0.5)),
                Point3::new(l(-1.0), l(3.0), l(0.25)),
                Point3::origin(),
            ],
            normals: Some(vec![
                Vector3::new(l(-1.0), l(0.0), l(0.0)),
                Vector3::new(l(0.0), l(-0.6), l(0.8)),
                Vector3::zeros(),
            ]),
            intensity: Some(vec![l(0.5), l(200.0), l(-3.0)]),
            ages: Some(vec![l(0.1), l(0.0), l(-0.1)]),
            seen_from: Point3::new(l(0.1), l(0.2), l(0.3)),
        }
    }

    #[test]
    fn a_cloud_goes_where_its_frame_goes() {
        fn check<T: Float>() {
            let l = T::lit;
            let cloud = cloud::<T>();
            let near = |found: Vector3<T>, wanted: Vector3<T>| {
                let off = (found - wanted).norm();
                assert!(
                    off <= l(16.0) * T::default_epsilon(),
                    "{found}, not {wanted}"
                );
            };
            // A quarter turn to the left, a metre ahead: worked out by hand.
            let left = Rotation::from_euler_angles(l(0.0), l(0.0), T::frac_pi_2());
            let ahead = Transform3::new(left, Vector3::new(l(1.0), l(0.0), l(0.0)));
            let there = cloud.to_parent(&ahead);
            near(
                there.points[0].coords,
                Vector3::new(l(0.5), l(4.0), l(-0.5)),
            );
            near(there.seen_from.coords, Vector3::new(l(0.8), l(0.1), l(0.3)));
            let normals = there.normals.expect("it had them");
            near(normals[0], Vector3::new(l(0.0), l(-1.0), l(0.0)));
            near(normals[1], Vector3::new(l(0.6), l(0.0), l(0.8)));

            let turn = Rotation::from_euler_angles(l(0.3), l(-0.4), l(2.0));
            let pose = Transform3::new(turn, Vector3::new(l(0.5), l(-1.0), l(0.3)));
            let there = cloud.to_parent(&pose);
            assert_eq!(there.validate(), Ok(()));
            for (found, &point) in there.points.iter().zip(&cloud.points) {
                near(found.coords, pose.to_parent(point).coords);
            }
            let normals = there.normals.as_ref().expect("it had them");
            for (&found, &normal) in normals.iter().zip(cloud.normals.iter().flatten()) {
                near(found, pose.direction_to_parent(normal));
            }
            near(
                there.seen_from.coords,
                pose.to_parent(cloud.seen_from).coords,
            );
            assert_eq!((there.intensity, there.ages), (cloud.intensity, cloud.ages));
            // What is not known stays unknown.
            let bare = PointCloud::new(cloud.points.clone()).to_parent(&pose);
            assert_eq!(
                (bare.normals, bare.intensity, bare.ages),
                (None, None, None)
            );
            assert_eq!(bare.points, there.points);
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_cloud_has_one_of_each_for_every_point() {
        fn check<T: Float>() {
            let l = T::lit;
            let good = cloud::<T>();
            assert_eq!(good.validate(), Ok(()));
            assert_eq!(PointCloud::<T>::default().validate(), Ok(()));
            assert_eq!(PointCloud::new(good.points.clone()).validate(), Ok(()));
            let refused = |change: &dyn Fn(&mut PointCloud<T>)| {
                let mut bad = good.clone();
                change(&mut bad);
                bad.validate().expect_err("it is not valid")
            };
            let mismatch = |part, found| Error::LengthMismatch {
                part,
                found,
                expected: 3,
                each: "point",
            };
            let found = refused(&|bad| bad.normals = Some(vec![Vector3::zeros(); 2]));
            assert_eq!(found, mismatch("normals", 2));
            let found = refused(&|bad| bad.intensity = Some(vec![]));
            assert_eq!(found, mismatch("intensity", 0));
            let found = refused(&|bad| bad.ages = Some(vec![l(0.0); 4]));
            assert_eq!(found, mismatch("ages", 4));

            let place = |error| match error {
                Error::NotFinite { part, place, .. } => (part, place),
                other => panic!("{other:?}"),
            };
            let nan = l(f64::NAN);
            let found = refused(&|bad| bad.points[1].z = nan);
            assert_eq!(place(found), ("points", 2));
            let found = refused(&|bad| bad.seen_from.z = T::INFINITY);
            assert_eq!(place(found), ("seen_from", 3));
            let found = refused(&|bad| bad.normals.as_mut().unwrap()[2].x = nan);
            assert_eq!(place(found), ("normals", 3));
            let found = refused(&|bad| bad.intensity.as_mut().unwrap()[0] = nan);
            assert_eq!(place(found), ("intensity", 1));
            let found = refused(&|bad| bad.ages.as_mut().unwrap()[1] = T::INFINITY);
            assert_eq!(place(found), ("ages", 2));
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_normal_is_one_long_or_zero() {
        fn check<T: Float>() {
            let l = T::lit;
            let with = |length: f64| {
                let mut cloud = cloud::<T>();
                cloud.normals.as_mut().unwrap()[1] = Vector3::new(l(0.0), l(length), l(0.0));
                cloud.validate()
            };
            for length in [0.0, 1.0, -1.0, 0.985, 1.015] {
                assert_eq!(with(length), Ok(()), "{length} long");
            }
            for length in [0.001, 0.5, 0.97, 1.03, -2.0] {
                let wanted = Error::OutOfRange {
                    part: "normals",
                    place: 2,
                    value: l(length).abs().to_f64(),
                    valid: "1 or 0 long",
                };
                assert_eq!(with(length), Err(wanted));
            }
        }
        check::<f32>();
        check::<f64>();
    }
}
