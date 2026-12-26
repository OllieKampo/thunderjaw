use super::Registration;
use crate::{Error, OnSurface, Surface, Result, eigen::eigen, error::check};
use nalgebra::Matrix3;
use thunderjaw_core::{Float, Matrix, Point3, PointCloud, Rotation, Transform3, Twist3, Vector, Vector3};

/// What a step makes small.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum Pairing {
    /// The distance from each point to its partner. Besl and McKay (1992).
    PointToPoint,
    /// The distance from each point to the surface at its partner, so that walls may slide along
    /// each other. Chen and Medioni (1992).
    #[default]
    PointToPlane,
}

/// Iterative closest point: slides one cloud onto another from a first guess, which it makes
/// better and does not find.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Icp<T: Float = f64> {
    pub pairing: Pairing,
    /// m. Points that are further apart are no partners, and near this they count for little. It
    /// has to be about as wide as the first guess may be off.
    pub reach: T,
    /// m. The same for the last steps, once the clouds lie well. What has moved from one cloud to
    /// the other then finds no partner, and pulls no more.
    pub close: T,
    pub steps: u32, // at most
    /// m. It has settled when a step moves the points by less.
    pub tolerance: T,
    /// The share of the surfaces that has to face a direction to hold the cloud in it.
    pub hold: T,
}

impl<T: Float> Default for Icp<T> {
    fn default() -> Self {
        Self { pairing: Pairing::PointToPlane, reach: T::one(), close: T::lit(0.2), steps: 50, tolerance: T::lit(1e-4), hold: T::lit(0.01) }
    }
}

/// A moving point and its partner, both seen from the moving cloud.
struct Pair<T: Float> {
    point: Vector3<T>,
    partner: Vector3<T>,
    normal: Vector3<T>, // of the partner
    weight: T,
}

impl<T: Float> Icp<T> {
    /// Steps until it has settled, or until it has used up its steps.
    pub fn align(&self, moving: &PointCloud<T>, fixed: &impl Surface<T>, guess: Transform3<T>) -> Result<Registration<T>> {
        let mut now = Registration::new(guess);
        while !now.settled && now.steps < self.steps { self.step(moving, fixed, &mut now)? }
        Ok(now)
    }

    /// One step, for whoever wants to watch.
    pub fn step(&self, moving: &PointCloud<T>, fixed: &impl Surface<T>, now: &mut Registration<T>) -> Result<()> {
        check(self.close > T::zero() && self.close <= self.reach, "the close reach is longer than zero and not longer than the first")?;
        check(self.tolerance > T::zero(), "the tolerance is longer than zero")?;
        check(self.hold > T::zero() && self.hold < T::one(), "the share that holds is between 0 and 1")?;
        let reach = if now.close { self.close } else { self.reach };
        let (pairs, partners) = self.pairs(moving, fixed, &now.fixed_to_moving, reach)?;
        let to_plane = self.pairing == Pairing::PointToPlane;

        // The middle of the points is the best place to turn them about: a turn then moves none of
        // them far, and tells itself from a shift.
        let total = pairs.iter().fold(T::zero(), |sum, pair| sum + pair.weight);
        let middle = pairs.iter().fold(Vector3::zeros(), |sum, pair| sum + pair.point * pair.weight) / total;
        let size = pairs.iter().fold(T::zero(), |sum, pair| sum + (pair.point - middle).norm_squared() * pair.weight);
        let size = (size / total).sqrt().max(T::default_epsilon());

        // Turns are counted in metres at this size, so that they compare with shifts.
        let (mut grip, mut pull, mut error) = (Matrix::<T, 6, 6>::zeros(), Vector::<T, 6>::zeros(), T::zero());
        let mut add = |arm: &Vector3<T>, along: &Vector3<T>, off: T, weight: T| {
            let turn = arm.cross(along) / size;
            let row = Vector::<T, 6>::from([along.x, along.y, along.z, turn.x, turn.y, turn.z]);
            grip.syger(weight / total, &row, &row, T::one()); // its lower half
            pull += row * (off * weight / total);
            error += off * off * weight / total;
        };
        for pair in &pairs {
            let (arm, off) = (pair.point - middle, pair.point - pair.partner);
            match to_plane {
                true => add(&arm, &pair.normal, off.dot(&pair.normal), pair.weight),
                false => for axis in 0..3 { add(&arm, &Vector3::ith(axis, T::one()), off[axis], pair.weight) },
            }
        }
        grip.fill_upper_triangle_with_lower_triangle();

        // A direction that no surface faces is left alone. Zhang, Kaess and Singh (2016).
        let (directions, shares) = eigen(grip);
        let (mut held, mut push) = (Matrix::<T, 6, 6>::zeros(), Vector::<T, 6>::zeros());
        let mut loose = 0;
        for (direction, share) in directions.column_iter().zip(shares) {
            if share < self.hold { loose += 1; continue }
            held += direction * direction.transpose() * share;
            push -= direction * (direction.dot(&pull) / share);
        }

        let motion = match to_plane {
            true => {
                let turn = Vector3::new(push[3], push[4], push[5]) / size;
                let shift = Vector3::new(push[0], push[1], push[2]);
                Transform3::exp(&Twist3 { linear: shift - turn.cross(&middle), angular: turn })
            }
            false => closest(&pairs, middle, total),
        };
        let moved = (motion.to_parent(middle.into()).coords - middle).norm() + motion.rotation.angle() * size;

        // From the middle and from metres back to the moving cloud's own origin and to radians.
        let mut from_middle = Matrix::<T, 6, 6>::identity();
        from_middle.fixed_view_mut::<3, 3>(0, 3).copy_from(&-middle.cross_matrix());
        from_middle.fixed_view_mut::<3, 3>(3, 3).copy_from(&(Matrix3::identity() * size));
        *now = Registration {
            fixed_to_moving: now.fixed_to_moving * motion,
            overlap: T::lit(partners as f64 / moving.len() as f64),
            error: error.sqrt(),
            grip: from_middle.transpose() * held * from_middle * total,
            loose,
            steps: now.steps + 1,
            close: now.close || moved < self.close * T::lit(0.1),
            settled: now.close && moved < self.tolerance,
        };
        Ok(())
    }

    /// The pairs that count, and how many points have a partner at all.
    fn pairs(&self, moving: &PointCloud<T>, fixed: &impl Surface<T>, pose: &Transform3<T>, reach: T) -> Result<(Vec<Pair<T>>, usize)> {
        let to_plane = self.pairing == Pairing::PointToPlane;
        if to_plane && !fixed.has_normals() { return Err(Error::NoNormals) }
        let turn = pose.rotation.to_rotation_matrix().into_inner();
        let (mut pairs, mut partners) = (Vec::with_capacity(moving.len()), 0);
        for (index, point) in moving.points.iter().enumerate() {
            let place = Point3::from(turn * point.coords + pose.translation);
            if !place.iter().all(|value| value.is_finite()) { return Err(Error::Point(index)) }
            let Some(OnSurface { place: partner, normal, distance }) = fixed.near(&place, reach) else { continue };
            partners += 1;
            if to_plane && normal == Vector3::zeros() { continue }
            // Tukey's weight: pairs come and go at the reach without a jump. Zero there.
            let share = distance / reach;
            let left = T::one() - share * share;
            pairs.push(Pair {
                point: point.coords,
                partner: turn.tr_mul(&(partner.coords - pose.translation)),
                normal: turn.tr_mul(&normal),
                weight: left * left,
            });
        }
        let least = if to_plane { 6 } else { 3 };
        if pairs.iter().filter(|pair| pair.weight > T::zero()).count() < least { Err(Error::Apart) } else { Ok((pairs, partners)) }
    }
}

/// The motion that brings the points nearest to their partners, in one go. Arun and others (1987),
/// with the guard of Umeyama (1991) against a mirror image.
fn closest<T: Float>(pairs: &[Pair<T>], middle: Vector3<T>, total: T) -> Transform3<T> {
    let to = pairs.iter().fold(Vector3::zeros(), |sum, pair| sum + pair.partner * pair.weight) / total;
    let mut mixed = Matrix3::zeros();
    for pair in pairs { mixed += (pair.partner - to) * (pair.point - middle).transpose() * pair.weight }
    let svd = mixed.svd(true, true);
    let (u, vt) = (svd.u.expect("asked for"), svd.v_t.expect("asked for"));
    let mut flip = Matrix3::identity();
    if (u * vt).determinant() < T::zero() { flip[(svd.singular_values.imin(), svd.singular_values.imin())] = -T::one() }
    let rotation = Rotation::from_matrix(&(u * flip * vt));
    Transform3::new(rotation, to - rotation * middle)
}
