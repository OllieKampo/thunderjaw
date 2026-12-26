use crate::{ArticulatedBody, Error, Result, Scratch, Site};
use core::ops::AddAssign;
use nalgebra::{DMatrix, Matrix3, Matrix6, Vector6};
use thunderjaw_core::{Duration, Float, FootContacts, JointState, Odometry, Rotation, Shape, Transform3, Twist3, Vector3};

/// How a robot moves by its own legs: a foot that stands stays where it is, so the body must have
/// moved the other way. After Bloesch et al. (2012), but the drift is left to whoever fuses it.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct LegOdometry<T: Float = f64> {
    /// How hard a foot has to press to count as standing, if the reading says how hard. N.
    pub threshold: T,
    /// One standard deviation each: how fast a standing foot slides, how far off an encoder is,
    /// and how far off the gyro.
    pub slip: T,    // m/s
    pub encoder: T, // rad
    pub gyro: T,    // rad/s
    /// How fast the body can change how it moves, forward and turning, as one standard deviation.
    /// Between two strides no foot may stand, and then it goes on as it went.
    pub push: [T; 2], // m/s², rad/s²
}

impl<T: Float> Default for LegOdometry<T> {
    fn default() -> Self { Self { threshold: T::lit(3.0), slip: T::lit(0.03), encoder: T::lit(1e-3), gyro: T::lit(0.01), push: [T::lit(5.0), T::lit(50.0)] } }
}

/// How far one robot has walked, and what the next reading is compared with.
#[derive(Clone, Debug, PartialEq)]
pub struct Walked<T: Float = f64> {
    pub pose: Transform3<T>,
    /// Where each foot was on the body, and `None` for one that was in the air.
    feet: Vec<Option<Transform3<T>>>,
    /// How it moved last, and how sure that is.
    pace: Vector6<T>,
    unsure: Matrix6<T>,
}

impl<T: Float> Walked<T> {
    pub fn new(pose: Transform3<T>) -> Self { Self { pose, feet: vec![], pace: Vector6::zeros(), unsure: Matrix6::identity() * T::lit(0.1) } }
}

impl<T: Float> LegOdometry<T> {
    /// Takes the next reading of the joints and the feet, and of the gyro if there is one. The feet
    /// are in the order of `body.feet()`. With fewer than three of them down some of the turning
    /// cannot be seen without a gyro, and the covariance says so.
    #[allow(clippy::too_many_arguments)]
    pub fn step(&self, body: &ArticulatedBody<T>, walked: &mut Walked<T>, joints: &JointState<T>, feet: &FootContacts<T>, gyro: Option<Vector3<T>>, dt: Duration, scratch: &mut Scratch<T>) -> Result<Odometry<T>> {
        let (parts, first, secs) = (body.feet(), body.first(), dt.as_secs::<T>());
        if feet.touching.len() != parts.len() { return Err(Error::WrongSize { what: "feet", given: feet.touching.len(), wanted: parts.len() }) }
        // The body seen from its own base, so nothing but the joints counts.
        let mut state = body.at_rest(Transform3::identity());
        state.positions.clone_from(&joints.positions);
        let now = body.look(&state, scratch)?;
        let up = walked.pose.rotation.inverse() * Vector3::z();

        // As it went before, until a foot or the gyro says more.
        let mut likely = walked.unsure;
        for i in 0..6 { likely[(i, i)] += (self.push[i / 3] * secs).powi(2) }
        let mut sure = (likely * (secs * secs)).cholesky().ok_or(Error::NotFinite)?.inverse();
        let mut pull = sure * (walked.pace * secs);
        if let Some(turn) = gyro {
            let weight = (self.gyro * secs).powi(-2);
            for i in 0..3 {
                sure[(3 + i, 3 + i)] += weight;
                pull[3 + i] += weight * turn[i] * secs;
            }
        }
        let mut jacobian = DMatrix::zeros(0, 0);
        let before = core::mem::take(&mut walked.feet);
        for (i, &part) in parts.iter().enumerate() {
            let of = &body.parts()[part];
            let site = Site { link: of.link, place: of.solid.at };
            let stands = feet.forces.get(i).map_or(feet.touching[i], |force| force.norm() > self.threshold);
            let at = stands.then(|| now.pose(&site));
            walked.feet.push(at);
            let (Some(at), Some(Some(was))) = (at, before.get(i)) else { continue };
            // A round foot rolls as the leg tips over it, so its middle is not what stands still.
            let radius = if let Shape::Sphere { radius } = of.solid.shape { radius } else { T::zero() };
            let tipped: Rotation<T> = at.rotation * was.rotation.inverse();
            let moved = was.translation - at.translation + tipped.scaled_axis().cross(&(up * radius));
            let point = (was.translation + at.translation) * T::lit(0.5) - up * radius;
            now.jacobian(&site, &mut jacobian);
            let joints = jacobian.view((0, first), (3, body.links().len()));
            let noise: Matrix3<T> = Matrix3::from_diagonal_element((self.slip * secs).powi(2)) + joints * joints.transpose() * (self.encoder * self.encoder * T::lit(2.0));
            let weight = noise.try_inverse().ok_or(Error::NotFinite)?;
            // shift + turn × point = moved
            let lever = -point.cross_matrix();
            let turned = lever.tr_mul(&weight);
            sure.fixed_view_mut::<3, 3>(0, 0).add_assign(&weight);
            sure.fixed_view_mut::<3, 3>(3, 0).add_assign(&turned);
            sure.fixed_view_mut::<3, 3>(0, 3).add_assign(&turned.transpose());
            sure.fixed_view_mut::<3, 3>(3, 3).add_assign(&(turned * lever));
            pull.fixed_rows_mut::<3>(0).add_assign(&(weight * moved));
            pull.fixed_rows_mut::<3>(3).add_assign(&(turned * moved));
        }
        let spread = sure.cholesky().ok_or(Error::NotFinite)?.inverse();
        let step = spread * pull;
        (walked.pace, walked.unsure) = (step / secs, spread / (secs * secs));
        let (shift, turn) = (Vector3::new(step[0], step[1], step[2]), Vector3::new(step[3], step[4], step[5]));
        let pose = &mut walked.pose;
        *pose = Transform3::new(Rotation::new_normalize((pose.rotation * Rotation::from_scaled_axis(turn)).into_inner()), pose.translation + pose.rotation * shift);
        Ok(Odometry { pose: *pose, twist: Twist3 { linear: shift / secs, angular: turn / secs }, twist_covariance: spread / (secs * secs) })
    }
}
