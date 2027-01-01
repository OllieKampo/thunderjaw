//! A lidar that turns in one plane and measures how far away things are.

use super::{Scene, Sensor};
use crate::Result;
use thunderjaw_core::checks::{above_zero, finite, possible, zero_or_more};
use thunderjaw_core::{Duration, Float, LaserScan, Rng, Vector3, nalgebra};

/// A flat lidar, whose beams lie in the plane of its x and y axes.
///
/// The beams are spread evenly over the field of view, from the right to the
/// left, with its x axis in the middle. The first and the last lie at its
/// edges. If it looks all the way round, these two would be one, so the last
/// one then stops a beam short, and the first looks back. A single beam looks
/// ahead.
///
/// It sees all solids and the floor, and neither the robot that it is on nor
/// any other. All beams are measured at one instant. In a range, infinity is a
/// beam that met nothing and minus infinity one that met something too near,
/// as [`LaserScan`] has it.
///
/// ```
/// use thunderjaw_core::{Duration, Solid, Transform2, Transform3};
/// use thunderjaw_sim::{DiffDrive, Kinematic, Lidar2, Simulation, World};
///
/// // A wall at 2 m, and a robot with a lidar 20 cm in front of its middle.
/// let mut world = World::new();
/// world.add(Solid::block([0.2, 50.0, 1.0], 2.1, 0.0, 0.0))?;
/// let mut simulation = Simulation::new(world, Duration::from_millis(5), 1)?;
/// let body = Solid::block([0.5, 0.3, 0.2], 0.0, 0.0, 0.0);
/// let rover = Kinematic::new(DiffDrive::default(), body, Transform2::identity())?;
/// let rover = simulation.add_robot("rover", rover)?;
/// let lidar = Lidar2 { beams: 4, range_noise: 0.0, ..Lidar2::default() };
/// let front = Transform3::from_translation(0.2, 0.0, 0.3);
/// let lidar = simulation.mount(rover, "lidar", front, 200.0, lidar)?;
///
/// // Back, to the right, ahead and to the left.
/// let scan = simulation.step()?.readings_of(lidar).next().expect("it is due");
/// let [back, right, ahead, left] = scan.value.ranges[..] else {
///     panic!("it has four beams");
/// };
/// assert!(f64::abs(ahead - 1.8) < 1e-9);
/// assert_eq!([back, right, left], [f64::INFINITY; 3]);
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", deny_unknown_fields)
)]
pub struct Lidar2<T: Float = f64> {
    /// How many beams there are in a scan.
    pub beams: u32,
    /// The angle from its right edge to its left one, in radians. A whole turn
    /// is all the way round.
    pub field_of_view: T,
    /// The shortest distance that it can measure, in metres.
    pub min_range: T,
    /// The longest distance that it can measure, in metres.
    pub max_range: T,
    /// The deviation of a range, in metres. It is the same near and far.
    pub range_noise: T,
}

/// How far the field of view may be off a whole turn and count as one, in
/// radians. So 6.283 does.
const ALL_ROUND: f64 = 1e-3;

impl<T: Float> Default for Lidar2<T> {
    /// A small one for a robot indoors: 360 beams all the way round, from
    /// 10 cm to 12 m, to 1 cm.
    fn default() -> Self {
        Self {
            beams: 360,
            field_of_view: T::two_pi(),
            min_range: T::lit(0.1),
            max_range: T::lit(12.0),
            range_noise: T::lit(0.01),
        }
    }
}

impl<T: Float> Lidar2<T> {
    /// The default one without noise.
    pub fn perfect() -> Self {
        Self {
            range_noise: T::zero(),
            ..Self::default()
        }
    }

    /// Which way the first beam goes, and how far each is turned from the one
    /// before.
    fn fan(&self) -> (T, T) {
        if self.beams == 1 {
            return (T::zero(), T::zero());
        }
        let is_all_round = self.field_of_view > T::two_pi() - T::lit(ALL_ROUND);
        let gaps = if is_all_round {
            self.beams
        } else {
            self.beams - 1
        };
        let start = -self.field_of_view * T::lit(0.5);
        (start, self.field_of_view / T::lit(f64::from(gaps)))
    }

    /// What it says to something at this distance, which it measures with this
    /// error.
    fn range(&self, distance: Option<T>, error: T) -> T {
        let Some(distance) = distance else {
            return T::INFINITY;
        };
        let measured = distance + error;
        if measured < self.min_range {
            -T::INFINITY
        } else if measured > self.max_range {
            T::INFINITY
        } else {
            measured
        }
    }
}

impl<T: Float> Sensor<T> for Lidar2<T> {
    type Output = LaserScan<T>;
    type State = ();

    fn validate(&self) -> Result<()> {
        above_zero("beams", &[f64::from(self.beams)])?;
        above_zero("field_of_view", &[self.field_of_view])?;
        let widest = T::two_pi() + T::lit(ALL_ROUND);
        let some = |angle| angle <= widest;
        possible(
            "field_of_view",
            &[self.field_of_view],
            some,
            "at most a whole turn",
        )?;
        zero_or_more("min_range", &[self.min_range])?;
        finite("max_range", &[self.max_range])?;
        let further = |range| range > self.min_range;
        possible(
            "max_range",
            &[self.max_range],
            further,
            "more than `min_range`",
        )?;
        Ok(zero_or_more("range_noise", &[self.range_noise])?)
    }

    fn sense(
        &self,
        _: &mut (),
        scene: &Scene<'_, T>,
        noise: &mut Rng,
    ) -> Result<Option<LaserScan<T>>> {
        let (start_angle, angle_step) = self.fan();
        let mut scan = LaserScan {
            start_angle,
            angle_step,
            min_range: self.min_range,
            max_range: self.max_range,
            ranges: Vec::with_capacity(self.beams as usize),
            sweep: Duration::ZERO,
        };
        let pose = scene.pose();
        let from = pose.translation.into();
        for beam in 0..self.beams as usize {
            // By the scan's own angle, so that whoever reads it finds the way
            // that the beam went to the last bit.
            let (sin, cos) = nalgebra::ComplexField::sin_cos(scan.angle(beam));
            let along = pose.direction_to_parent(Vector3::new(cos, sin, T::zero()));
            let hit = scene.world.cast_ray(&from, &along, self.max_range)?;
            // Drawn without a hit too, so that what one beam meets changes the
            // range of no other.
            let error = noise.gaussian(T::zero(), self.range_noise);
            scan.ranges
                .push(self.range(hit.map(|hit| hit.range), error));
        }
        Ok(Some(scan))
    }
}
