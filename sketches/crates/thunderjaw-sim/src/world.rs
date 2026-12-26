use serde::{Deserialize, Serialize};
use crate::terrain::{Ground, Terrain};
use crate::{Result, geom};
use parry3d_f64::bounding_volume::{Aabb, BoundingVolume as _};
use parry3d_f64::math::{Pose, Vector as Vec3};
use parry3d_f64::partitioning::Bvh;
use parry3d_f64::query::{self, Ray, RayCast as _, ShapeCastOptions};
use parry3d_f64::shape::{Ball, HalfSpace, Segment, Shape as ParryShape, SharedShape, Triangle};
use std::sync::Arc;
use thunderjaw_core::{Float, Occupancy, Point2, Point3, RobotId, Solid, SolidId, Transform3, Vector3};

/// Where a ray stopped.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RayHit<T: Float = f64> {
    pub range: T,
    pub normal: Vector3<T>, // of the surface, in the world frame
    pub solid: SolidId,
}

/// Where a body ran into something.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "")]
pub struct Touch<T: Float = f64> {
    pub solid: SolidId,
    pub point: Point3<T>,
    pub normal: Vector3<T>, // out of the solid, toward the body
}

/// Everything solid. It answers in either number type and in 2D or 3D, so it has no parameters.
/// Copies share their solids until one of them changes, so a copy costs nothing.
#[derive(Clone)]
pub struct World {
    pub(crate) solid: Arc<Geometry>,
    /// The heights that count when a 2D planner asks: from just above the floor to 1 m.
    pub band: (f64, f64),
    /// How well everything here grips. `None` leaves it to the parts of each robot.
    pub friction: Option<f64>,
    /// Where the ground grips otherwise. The last one counts where they overlap.
    pub patches: Vec<Patch>,
    /// The robots, for one another's sensors and bumpers. Who asks from outside does not find them,
    /// and neither does a planner: they are not part of the place.
    robots: Vec<Outline>,
    turn: Option<usize>, // which robot is asking
}

/// A robot as the others meet it.
#[derive(Clone)]
struct Outline {
    parts: Vec<Placed>,
    bounds: Aabb, // of all of them
}

/// A piece of ground that grips better or worse than the rest: ice, a wet place, a mat.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Patch {
    pub center: [f64; 2],
    pub size: [f64; 2],
    #[serde(default)]
    pub yaw: f64,
    pub friction: f64,
}

impl Patch {
    fn covers(&self, x: f64, y: f64) -> bool {
        let (sin, cos) = nalgebra::ComplexField::sin_cos(self.yaw);
        let (x, y) = (x - self.center[0], y - self.center[1]);
        (cos * x + sin * y).abs() * 2.0 <= self.size[0] && (cos * y - sin * x).abs() * 2.0 <= self.size[1]
    }
}

#[derive(Clone)]
pub(crate) struct Geometry {
    pub placed: Vec<Placed>,
    pub tree: Bvh, // parry's tree of bounding boxes, so a query looks at few solids
    ground: Option<Arc<Ground>>, // where it is not flat
}

#[derive(Clone)]
pub(crate) struct Placed {
    solid: Solid<f64>, // kept for drawing and saving
    pub shape: SharedShape,
    pub pose: Pose,
}

impl Placed {
    fn new<T: Float>(solid: &Solid<T>) -> Self {
        let (shape, upright) = geom::shape(&solid.shape);
        Self { solid: solid.cast(), shape, pose: geom::pose(&solid.at) * upright }
    }

    fn stand<T: Float>(&mut self, at: &Transform3<T>) {
        let upright = geom::with(&self.solid.shape, |_, upright| upright);
        self.solid.at = at.cast();
        self.pose = geom::pose(at) * upright;
    }
}

impl Default for World {
    fn default() -> Self {
        Self { solid: Arc::new(Geometry { placed: Vec::new(), tree: Bvh::new(), ground: None }), band: (0.05, 1.0), friction: None, patches: vec![], robots: vec![], turn: None }
    }
}

impl World {
    /// An empty floor.
    pub fn new() -> Self { Self::default() }

    pub fn add<T: Float>(&mut self, solid: Solid<T>) -> SolidId {
        let own = Arc::make_mut(&mut self.solid);
        let id = own.placed.len() as u32;
        let placed = Placed::new(&solid);
        own.tree.insert(placed.shape.compute_aabb(&placed.pose), id);
        own.placed.push(placed);
        SolidId(id)
    }

    /// Shows a robot to the others as it stands now.
    pub(crate) fn show<T: Float>(&mut self, robot: usize, solids: impl FnOnce(&mut dyn FnMut(Solid<T>))) {
        while self.robots.len() <= robot { self.robots.push(Outline { parts: vec![], bounds: Aabb::new_invalid() }) }
        let Outline { parts, bounds } = &mut self.robots[robot];
        *bounds = Aabb::new_invalid();
        let mut next = 0;
        solids(&mut |solid| {
            match parts.get_mut(next) {
                Some(part) if part.solid.shape == solid.cast::<f64>().shape => part.stand(&solid.at),
                _ => { parts.truncate(next); parts.push(Placed::new(&solid)) }
            }
            bounds.merge(&parts[next].shape.compute_aabb(&parts[next].pose));
            next += 1;
        });
        parts.truncate(next);
    }

    /// From now on this robot asks, and meets all the others. `None` is a question from outside.
    pub(crate) fn turn(&mut self, robot: Option<usize>) { self.turn = robot }

    /// The robots that whoever asks can meet.
    pub(crate) fn others(&self) -> impl Iterator<Item = (SolidId, &Aabb, &[Placed])> {
        let own = self.turn.unwrap_or(usize::MAX);
        let met = if self.turn.is_some() { &self.robots[..] } else { &[] };
        met.iter().enumerate().filter(move |(i, _)| *i != own).map(|(i, figure)| (SolidId::robot(RobotId(i as u16)), &figure.bounds, &figure.parts[..]))
    }

    /// Makes the ground uneven. A world has one terrain, and a flat floor around it.
    pub fn set_terrain(&mut self, terrain: Terrain) -> Result<()> {
        Arc::make_mut(&mut self.solid).ground = Some(Arc::new(Ground::new(terrain)?));
        Ok(())
    }

    pub fn terrain(&self) -> Option<&Terrain> { self.ground().map(|ground| &ground.terrain) }
    pub(crate) fn ground(&self) -> Option<&Ground> { self.solid.ground.as_deref() }

    /// How high the ground is somewhere, and which way it faces. Solids on it do not count.
    pub fn ground_at<T: Float>(&self, p: &Point2<T>) -> (T, Vector3<T>) {
        let (height, normal) = self.rise(p.x.to_f64(), p.y.to_f64()).unwrap_or((0.0, Vec3::Z));
        (T::lit(height), geom::vector(normal))
    }
    /// How well the ground grips somewhere. `None` where that is up to what stands on it.
    pub fn grip_at(&self, x: f64, y: f64) -> Option<f64> {
        self.patches.iter().rev().find(|patch| patch.covers(x, y)).map(|patch| patch.friction).or(self.friction)
    }

    pub(crate) fn rise(&self, x: f64, y: f64) -> Option<(f64, Vec3)> { self.ground()?.at(x, y) }

    /// Moves a solid, as the movers do each step.
    pub fn place<T: Float>(&mut self, id: SolidId, at: Transform3<T>) {
        let Geometry { placed, tree, .. } = Arc::make_mut(&mut self.solid);
        let placed = &mut placed[id.0 as usize];
        placed.stand(&at);
        tree.insert(placed.shape.compute_aabb(&placed.pose), id.0);
    }

    pub fn solids(&self) -> impl Iterator<Item = (SolidId, &Solid<f64>)> {
        self.solid.placed.iter().enumerate().map(|(i, p)| (SolidId(i as u32), &p.solid))
    }

    pub fn solid(&self, id: SolidId) -> &Solid<f64> { &self.solid.placed[id.0 as usize].solid }

    /// The nearest thing along a ray. `direction` has length 1.
    pub fn cast_ray<T: Float>(
        &self,
        from: &Point3<T>,
        direction: &Vector3<T>,
        max_range: T,
    ) -> Option<RayHit<T>> {
        let ray = Ray::new(geom::vec(&from.coords), geom::vec(direction));
        let ground = FLOOR.cast_local_ray_and_get_normal(&ray, max_range.to_f64(), true);
        // An eye right on the ground sees whatever is above it.
        let ground = ground.filter(|_| from.z < T::zero() || direction.z < T::zero());
        // Where the terrain is, there is no floor.
        let ground = ground.filter(|hit| { let p = ray.point_at(hit.time_of_impact); self.rise(p.x, p.y).is_none() });
        let reach = ground.map_or(max_range.to_f64(), |hit| hit.time_of_impact);
        let ground = self.ground().and_then(|uneven| uneven.cast_ray(&ray, reach)).or(ground);
        let ground = ground.map(|hit| (SolidId::GROUND, hit));
        let reach = ground.map_or(max_range.to_f64(), |(_, hit)| hit.time_of_impact);
        let solid = self.solid.tree.find_best(
            reach,
            |node, best| node.cast_ray(&ray, best),
            |i, best| {
                let p = &self.solid.placed[i as usize];
                p.shape.cast_ray_and_get_normal(&p.pose, &ray, best, true)
            },
        );
        let mut nearest = solid.map(|(i, hit)| (SolidId(i), hit)).or(ground);
        for (robot, bounds, parts) in self.others() {
            let mut reach = nearest.map_or(max_range.to_f64(), |(_, hit)| hit.time_of_impact);
            if bounds.cast_local_ray(&ray, reach, true).is_none() { continue }
            for part in parts {
                let Some(hit) = part.shape.cast_ray_and_get_normal(&part.pose, &ray, reach, true) else { continue };
                (reach, nearest) = (hit.time_of_impact, Some((robot, hit)));
            }
        }
        let (solid, hit) = nearest?;
        Some(RayHit { range: T::lit(hit.time_of_impact), normal: geom::vector(hit.normal), solid })
    }

    /// What a body at `pose` runs into, if anything. The deepest touch wins.
    pub fn touch<T: Float>(&self, body: &Solid<T>, pose: &Transform3<T>) -> Option<Touch<T>> {
        self.contact(body, pose).map(|(touch, _)| touch)
    }

    /// The same, and how deep it is.
    pub(crate) fn contact<T: Float>(&self, body: &Solid<T>, pose: &Transform3<T>) -> Option<(Touch<T>, f64)> {
        let (shape, upright) = geom::shape(&body.shape);
        let at = geom::pose(pose) * geom::pose(&body.at) * upright;
        let bounds = shape.compute_aabb(&at);
        let hits = |pose: &Pose, solid: &dyn ParryShape| query::contact(pose, solid, &at, &*shape, 0.0).ok()?;
        let solids = self.solid.tree.intersect_aabb(&bounds).filter_map(|i| {
            let p = &self.solid.placed[i as usize];
            Some((SolidId(i), hits(&p.pose, &*p.shape)?))
        });
        let mut ground = hits(&Pose::IDENTITY, &FLOOR).filter(|c| self.rise(c.point1.x, c.point1.y).is_none());
        if let Some(uneven) = self.ground() {
            uneven.triangles(&bounds, |_, triangle| {
                let hit = hits(&Pose::IDENTITY, &triangle);
                if hit.is_some_and(|hit| ground.is_none_or(|ground| hit.dist < ground.dist)) { ground = hit }
            });
        }
        let robots = self.others().filter(|(_, about, _)| about.intersects(&bounds));
        let robots = robots.flat_map(|(robot, _, parts)| parts.iter().filter_map(move |p| Some((robot, hits(&p.pose, &*p.shape)?))));
        solids.chain(robots).chain(ground.map(|hit| (SolidId::GROUND, hit)))
            .min_by(|a, b| a.1.dist.total_cmp(&b.1.dist))
            .map(|(solid, c)| (Touch { solid, point: geom::point(c.point1), normal: geom::vector(c.normal1) }, -c.dist))
    }

    /// The upright line that stands for a point when the question is 2D.
    fn upright<T: Float>(&self, p: &Point2<T>) -> (Segment, Pose) {
        let (low, high) = self.band;
        let line = Segment::new(Vec3::new(0.0, 0.0, low), Vec3::new(0.0, 0.0, high));
        (line, Pose::translation(p.x.to_f64(), p.y.to_f64(), 0.0))
    }

    /// Which part of the way a shape can slide before it comes within `room` of a solid, or of ground
    /// that rises above `low`.
    fn slide(&self, shape: &dyn ParryShape, at: Pose, by: Vec3, room: f64, low: f64) -> Option<f64> {
        let end = Pose::from_parts(at.translation + by, at.rotation);
        let path = shape.compute_swept_aabb(&at, &end).loosened(room);
        let options = ShapeCastOptions { target_distance: room, ..ShapeCastOptions::with_max_time_of_impact(1.0) };
        let until = |pose: &Pose, solid: &dyn ParryShape| {
            Some(query::cast_shapes(&at, by, shape, pose, Vec3::ZERO, solid, options).ok()??.time_of_impact)
        };
        let mut rises = f64::MAX;
        if let Some(uneven) = self.ground() {
            uneven.triangles(&path, |_, triangle| if top(&triangle) > low { rises = until(&Pose::IDENTITY, &triangle).unwrap_or(rises).min(rises) });
        }
        self.solid.tree
            .intersect_aabb(&path)
            .filter_map(|i| until(&self.solid.placed[i as usize].pose, &*self.solid.placed[i as usize].shape))
            .chain((rises < f64::MAX).then_some(rises))
            .min_by(f64::total_cmp)
    }

    /// The smallest distance `f` gives over all solids and the ground that rises above `low`,
    /// looking only where it could be smaller.
    fn nearest(&self, bounds: &Aabb, low: f64, f: impl Fn(&Pose, &dyn ParryShape) -> f64) -> f64 {
        let gap = |node: &Aabb| {
            let apart = (node.mins - bounds.maxs).max(bounds.mins - node.maxs).max(Vec3::ZERO);
            apart.length()
        };
        let to = |i: u32| { let p = &self.solid.placed[i as usize]; f(&p.pose, &*p.shape) };
        let solid = self.solid.tree.find_best(f64::MAX, |node, _| gap(&node.aabb()), |i, _| Some(to(i)));
        let solid = solid.map_or(f64::MAX, |(_, distance)| distance);
        self.ground().map_or(solid, |uneven| uneven.nearest(bounds, solid, |triangle: &Triangle| if top(triangle) > low { f(&Pose::IDENTITY, triangle) } else { f64::MAX }))
    }
}

/// How high its highest corner is.
fn top(triangle: &Triangle) -> f64 { triangle.a.z.max(triangle.b.z).max(triangle.c.z) }

/// The floor as parry knows it: everything below z = 0.
const FLOOR: HalfSpace = HalfSpace { normal: Vec3::Z };

/// In 3D a point is a point, and the floor counts.
impl<T: Float> Occupancy<3, T> for World {
    fn is_free(&self, point: &Point3<T>) -> bool {
        self.clearance(point) > Some(T::zero())
    }

    fn is_segment_free(&self, from: &Point3<T>, to: &Point3<T>) -> bool {
        self.is_free(from) && self.first_hit(from, to).is_none()
    }

    fn clearance(&self, point: &Point3<T>) -> Option<T> {
        let p = geom::vec(&point.coords);
        // Over the terrain, the floor begins at its edge.
        let inside = self.ground().map_or(0.0, |uneven| uneven.inside(p.x, p.y).max(0.0));
        let floor = if inside > 0.0 { (p.z.max(0.0).powi(2) + inside * inside).sqrt() } else { p.z };
        if self.rise(p.x, p.y).is_some_and(|(height, _)| p.z <= height) { return Some(T::zero()) }
        let solid = self.nearest(&Aabb::new(p, p), f64::MIN, |pose, shape| shape.distance_to_point(pose, p, true));
        Some(T::lit(solid.min(floor).max(0.0)))
    }

    fn is_sweep_free(&self, from: &Point3<T>, to: &Point3<T>, radius: T) -> bool {
        let clear = |p: &Point3<T>| self.clearance(p) > Some(radius);
        let by = to - from;
        clear(from) && (by == Vector3::zeros() || {
            let ball = Ball::new(radius.to_f64());
            clear(to) && self.slide(&ball, Pose::from_translation(geom::vec(&from.coords)), geom::vec(&by), 0.0, f64::MIN).is_none()
        })
    }

    fn first_hit(&self, from: &Point3<T>, to: &Point3<T>) -> Option<Point3<T>> {
        let along = to - from;
        let length = along.norm();
        let direction = along.try_normalize(T::default_epsilon())?;
        let hit = self.cast_ray(from, &direction, length)?;
        Some(from + direction * hit.range)
    }
}

/// In 2D a point is an upright line through `band`. The floor does not count, and neither do bumps
/// that are lower than the band.
impl<T: Float> Occupancy<2, T> for World {
    fn is_free(&self, point: &Point2<T>) -> bool {
        self.clearance(point) > Some(T::zero())
    }

    fn is_segment_free(&self, from: &Point2<T>, to: &Point2<T>) -> bool {
        self.is_free(from) && self.first_hit(from, to).is_none()
    }

    fn clearance(&self, point: &Point2<T>) -> Option<T> {
        let (line, at) = self.upright(point);
        let distance = |pose: &Pose, shape: &dyn ParryShape| {
            let apart = query::distance(&at, &line, pose, shape);
            apart.expect("parry can measure every shape here").distance
        };
        // Ground that is higher than the whole band is in the way too.
        if self.rise(at.translation.x, at.translation.y).is_some_and(|(height, _)| height >= self.band.0) { return Some(T::zero()) }
        Some(T::lit(self.nearest(&line.aabb(&at), self.band.0, distance)))
    }

    fn is_sweep_free(&self, from: &Point2<T>, to: &Point2<T>, radius: T) -> bool {
        let clear = |p: &Point2<T>| self.clearance(p) > Some(radius);
        let by = to - from;
        clear(from) && (by.x == T::zero() && by.y == T::zero() || {
            let (line, at) = self.upright(from);
            clear(to) && self.slide(&line, at, Vec3::new(by.x.to_f64(), by.y.to_f64(), 0.0), radius.to_f64(), self.band.0).is_none()
        })
    }

    fn first_hit(&self, from: &Point2<T>, to: &Point2<T>) -> Option<Point2<T>> {
        let along = to - from;
        let (line, at) = self.upright(from);
        self.slide(&line, at, Vec3::new(along.x.to_f64(), along.y.to_f64(), 0.0), 0.0, self.band.0)
            .map(|fraction| from + along * T::lit(fraction))
    }
}
