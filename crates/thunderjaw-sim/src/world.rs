//! The world: everything solid, and what rays meet in it.

mod cylinder;
mod plane;
mod shadow;
mod space;
mod travel;

use crate::geom::{self, Form};
use crate::{Error, Result};
use cylinder::meet_cylinder;
use parry3d_f64::math::Pose;
use parry3d_f64::partitioning::Bvh;
use parry3d_f64::query::RayIntersection;
use parry3d_f64::shape::{FeatureId, SharedShape};
use serde::{Deserialize, Serialize};
use shadow::Shadow;
use std::fmt;
use thunderjaw_core::checks::finite;
use thunderjaw_core::{Float, Point, Point3, Shape, Solid, Vector3};

pub use travel::Touch;

/// Which solid of a world something is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct SolidId(u32);

impl SolidId {
    /// The flat floor at z = 0, which every world has.
    pub const GROUND: Self = Self(u32::MAX);

    /// Its number: the first solid that was added is 0, and the next is 1.
    /// The floor has the largest there is.
    pub const fn as_u32(self) -> u32 {
        self.0
    }
}

/// Where a ray met something.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct RayHit<T: Float = f64> {
    /// How far along the ray, in metres. Zero if it starts in the solid or on
    /// its surface, also if it leads away from there.
    pub range: T,
    /// Which way the surface faces there, in the world's frame. It has
    /// length 1, or is zero if the range is.
    pub normal: Vector3<T>,
    /// What it met.
    pub solid: SolidId,
}

/// Everything solid: simple shapes that do not move, on a flat floor.
///
/// Everything is worked out in `f64`. One world answers in `f32` and in
/// `f64`, so it has no number type of its own.
///
/// It answers a planner's questions, those of
/// [`Occupancy`](thunderjaw_core::Occupancy), in space and in the plane. In
/// the plane a solid is in the way if any part of it stands in a
/// [band](World::band) of heights, with its whole shadow on the floor.
///
/// ```
/// use thunderjaw_core::{Point3, Solid, Vector3};
/// use thunderjaw_sim::{SolidId, World};
///
/// // A wall 4 m long, 20 cm thick and 1 m high, which stands across x at 3 m.
/// let mut world = World::new();
/// let wall = world.add(Solid::block([0.2, 4.0, 1.0], 3.0, 0.0, 0.0))?;
///
/// // What is ahead of a lidar 30 cm up, at most 10 m away?
/// let lidar = Point3::new(0.0, 0.0, 0.3);
/// let hit = world.cast_ray(&lidar, &Vector3::x(), 10.0)?.expect("a wall");
/// assert_eq!(hit.solid, wall);
/// assert!((hit.range - 2.9_f64).abs() < 1e-12);
/// assert_eq!(hit.normal, -Vector3::x());
///
/// // Below it is the floor, and above it nothing.
/// let down = world.cast_ray(&lidar, &-Vector3::z(), 10.0)?.expect("the floor");
/// assert_eq!(down.solid, SolidId::GROUND);
/// assert_eq!(world.cast_ray(&lidar, &Vector3::z(), 10.0)?, None);
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
#[derive(Clone)]
pub struct World {
    placed: Vec<Placed>,
    /// The boxes round them, so that a question looks at few.
    tree: Bvh,
    /// The same for their shadows.
    shadows: Bvh,
    band: (f64, f64),
}

/// A solid, and the same as parry has it.
#[derive(Clone)]
struct Placed {
    solid: Solid<f64>,
    shape: SharedShape,
    at: Pose,
    shadow: Shadow,
    /// From where to where it reaches up.
    heights: (f64, f64),
}

impl World {
    /// An empty floor.
    pub fn new() -> Self {
        Self {
            placed: Vec::new(),
            tree: Bvh::new(),
            shadows: Bvh::new(),
            band: (0.05, 1.0),
        }
    }

    /// Adds a solid, which may overlap others and the floor. One that makes
    /// no sense is refused.
    pub fn add<T: Float>(&mut self, solid: Solid<T>) -> Result<SolidId> {
        solid.validate()?;
        Ok(self.keep(solid.cast()))
    }

    /// Adds a solid that another world had, to the last bit. `cast` brings
    /// its rotation to a length of 1 once more, which can change that bit.
    pub(crate) fn keep(&mut self, solid: Solid<f64>) -> SolidId {
        let form = Form::of(&solid.shape);
        let (at, shape) = (form.place(&solid.at), form.shared());
        // Memory is full long before this is.
        let id = self.placed.len() as u32;
        let shadow = Shadow::of(&solid);
        let (middle, up) = (solid.at.translation.z, solid.extent(&Vector3::z()));
        self.tree.insert(shape.compute_aabb(&at), id);
        self.shadows.insert(shadow.bounds(), id);
        self.placed.push(Placed {
            solid,
            shape,
            at,
            shadow,
            heights: (middle - up, middle + up),
        });
        SolidId(id)
    }

    /// The solid with this number. None for the floor, and for a number that
    /// this world has not given yet.
    pub fn solid(&self, id: SolidId) -> Option<&Solid<f64>> {
        self.placed.get(id.0 as usize).map(|placed| &placed.solid)
    }

    /// Every solid, in the order in which they were added.
    pub fn solids(&self) -> impl ExactSizeIterator<Item = (SolidId, &Solid<f64>)> {
        let numbered = self.placed.iter().enumerate();
        numbered.map(|(i, placed)| (SolidId(i as u32), &placed.solid))
    }

    /// The heights between which a solid is in the way of a robot on the
    /// floor, in metres. They are 5 cm and 1 m unless they were set.
    pub fn band(&self) -> (f64, f64) {
        self.band
    }

    /// Sets the heights between which a solid is in the way in the plane,
    /// for instance from what a robot rolls over to how tall it is. One that
    /// only touches the band from above or below is not.
    ///
    /// ```
    /// use thunderjaw_core::{Occupancy, Point2, Solid};
    /// use thunderjaw_sim::World;
    ///
    /// // A table top 1.5 m square and 4 cm thick, 70 cm up.
    /// let mut top = Solid::block([1.5, 1.5, 0.04], 2.0, 0.0, 0.0);
    /// top.at.translation.z = 0.72;
    /// let mut world = World::new();
    /// world.add(top)?;
    ///
    /// // Only a robot that is less than 70 cm tall gets through below it.
    /// let (start, goal) = (Point2::new(0.0, 0.0), Point2::new(4.0, 0.0));
    /// assert!(!world.is_segment_free(&start, &goal));
    /// world.set_band(0.02, 0.5)?;
    /// assert!(world.is_sweep_free(&start, &goal, 0.3));
    /// # Ok::<(), thunderjaw_sim::Error>(())
    /// ```
    pub fn set_band(&mut self, low: f64, high: f64) -> Result<()> {
        let is_band = low.is_finite() && high.is_finite() && low < high;
        if !is_band {
            return Err(Error::NotABand { low, high });
        }
        self.band = (low, high);
        Ok(())
    }

    fn stands_in_band(&self, placed: &Placed) -> bool {
        placed.heights.1 > self.band.0 && placed.heights.0 < self.band.1
    }

    /// The first thing along a ray, if it is nearer than the range. The
    /// direction may have any length but zero. The range may be infinite.
    ///
    /// The range is right to within a nanometre up to 30 m away, but for the
    /// rounding of an `f32`. A ray that starts on a solid's surface does not
    /// get away from it, so a sensor belongs a little in front. The floor
    /// alone lets a ray go that leads up or along it.
    pub fn cast_ray<T: Float>(
        &self,
        from: &Point3<T>,
        direction: &Vector3<T>,
        max_range: T,
    ) -> Result<Option<RayHit<T>>> {
        finite("from", from.coords.as_slice())?;
        finite("direction", direction.as_slice())?;
        let range = max_range.to_f64();
        // False for NaN as well.
        let is_range = range >= 0.0;
        if !is_range {
            return Err(Error::NotARange { range });
        }
        let (_, along) = measure(&direction.map(T::to_f64)).ok_or(Error::NoDirection)?;
        let hit = self.cast(&from.map(T::to_f64), &along, range);
        Ok(hit.map(|hit| RayHit {
            range: T::lit(hit.range),
            normal: hit.normal.map(T::lit),
            solid: hit.solid,
        }))
    }

    /// The same for a direction of length 1.
    fn cast(&self, from: &Point3<f64>, along: &Vector3<f64>, range: f64) -> Option<RayHit> {
        let floor = floor(from, along).filter(|far| *far < range);
        let ray = geom::ray(from, along);
        let boxes = geom::ManyBoxes::new(&ray);
        let hit = self.tree.find_best(
            floor.unwrap_or(range),
            |node, nearest| boxes.until(&node.aabb(), nearest),
            |i, nearest| {
                let placed = &self.placed[i as usize];
                match placed.solid.shape {
                    Shape::Cylinder { .. } => {
                        let (far, normal) = meet_cylinder(&placed.solid, from, along)?;
                        let normal = geom::to_parry(&normal);
                        Some(RayIntersection::new(far, normal, FeatureId::Unknown))
                    }
                    _ => (placed.shape).cast_ray_and_get_normal(&placed.at, &ray, nearest, true),
                }
            },
        );
        let mut hit = match hit {
            Some((i, hit)) => RayHit {
                range: hit.time_of_impact,
                normal: geom::from_parry(hit.normal),
                solid: SolidId(i),
            },
            None => RayHit {
                range: floor?,
                normal: Vector3::z(),
                solid: SolidId::GROUND,
            },
        };
        // From inside, parry gives some shapes a normal and others none.
        if hit.range == 0.0 {
            hit.normal = Vector3::zeros();
        }
        Some(hit)
    }

    /// The least of how far the solids are from a way, if it is less than the
    /// limit. Only those are asked whose box in the tree is near enough.
    fn nearest(
        &self,
        tree: &Bvh,
        [from, to]: [Point3<f64>; 2],
        limit: f64,
        far: impl Fn(&Placed) -> Option<f64>,
    ) -> Option<f64> {
        let way = geom::around(&from, &to);
        let nearest = tree.find_best(
            limit,
            |node, _| geom::apart(&node.aabb(), &way),
            |i, _| far(&self.placed[i as usize]),
        );
        nearest.map(|(_, far)| far)
    }
}

impl Default for World {
    fn default() -> Self {
        Self::new()
    }
}

/// How long a vector is, and the same one with a length of 1. None for zero.
fn measure(vector: &Vector3<f64>) -> Option<(f64, Vector3<f64>)> {
    // By its largest number first, for the square of a number can be too
    // large or too small for an f64.
    let largest = vector.amax();
    if largest == 0.0 {
        return None;
    }
    let scaled = vector / largest;
    let length = scaled.norm();
    Some((length * largest, scaled / length))
}

fn is_finite<const D: usize, T: Float>(place: &Point<T, D>) -> bool {
    place.iter().all(|number| number.is_finite())
}

/// How far along a ray of length 1 the floor is.
fn floor(from: &Point3<f64>, along: &Vector3<f64>) -> Option<f64> {
    if from.z < 0.0 {
        return Some(0.0);
    }
    (along.z < 0.0).then_some(from.z / -along.z)
}

/// Parry's shapes say nothing of themselves, so these are the solids as they
/// were added.
impl fmt::Debug for World {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let solids = self.solids().map(|(_, solid)| solid);
        f.debug_struct("World")
            .field("band", &self.band)
            .field("solids", &solids.collect::<Vec<_>>())
            .finish()
    }
}
