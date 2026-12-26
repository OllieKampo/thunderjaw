use crate::{Error, Result};
use parry3d_f64::bounding_volume::Aabb;
use parry3d_f64::math::Vector as Vec3;
use parry3d_f64::query::{Ray, RayCast as _, RayIntersection};
use parry3d_f64::shape::{HeightField, HeightFieldFlags, Triangle};
#[cfg(feature = "dynamics")]
use parry3d_f64::shape::TrianglePseudoNormals;
use parry3d_f64::utils::Array2;
use serde::{Deserialize, Serialize};
use thunderjaw_core::Rng;

/// Uneven ground: heights on a square grid, with two flat triangles to each cell. Around it the
/// floor goes on at zero, and one more row of cells on every side leads down, or up, to it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Terrain {
    /// m. One row for each step along y, and in it one height for each step along x.
    pub heights: Vec<Vec<f64>>,
    pub cell: f64, // m, between two of them
    /// Where the first height of the first row is.
    #[serde(default)]
    pub corner: [f64; 2],
}

impl Terrain {
    /// Smooth bumps up to `height` tall and about `spacing` apart, all over a place of this size
    /// with a corner at the origin. The same seed gives the same ground.
    pub fn rough([x, y]: [f64; 2], height: f64, spacing: f64, seed: u64) -> Self {
        let mut rng = Rng::new(seed);
        let across = (x / spacing) as usize + 2;
        let knots: Vec<f64> = (0..across * ((y / spacing) as usize + 2)).map(|_| rng.uniform::<f64>() * height).collect();
        // Between four knots, and level at each of them.
        let ease = |t: f64| t * t * (3.0 - 2.0 * t);
        let cell = 0.1_f64.min(spacing / 4.0);
        let at = |row: usize, column: usize| {
            let (u, v) = (column as f64 * cell / spacing, row as f64 * cell / spacing);
            let (i, j) = (u as usize, v as usize);
            let (a, b) = (ease(u - i as f64), ease(v - j as f64));
            let knot = |i: usize, j: usize| knots[j * across + i];
            let along = |j: usize| knot(i, j) + (knot(i + 1, j) - knot(i, j)) * a;
            along(j) + (along(j + 1) - along(j)) * b
        };
        let (rows, columns) = ((y / cell) as usize + 1, (x / cell) as usize + 1);
        Self { heights: (0..rows).map(|row| (0..columns).map(|column| at(row, column)).collect()).collect(), cell, corner: [0.0; 2] }
    }
}

/// The ground as parry knows it. Its height fields have y up and a middle, so everything is
/// turned on the way in and on the way out, here and nowhere else.
#[derive(Debug)]
pub(crate) struct Ground {
    pub terrain: Terrain,
    field: HeightField,
    middle: [f64; 2],
}

impl Ground {
    pub fn new(terrain: Terrain) -> Result<Self> {
        let Terrain { heights, cell, corner } = &terrain;
        let (rows, columns) = (heights.len(), heights.first().map_or(0, Vec::len));
        let is_even = heights.iter().all(|row| row.len() == columns && row.iter().all(|height| height.is_finite()));
        if columns == 0 || !is_even || !(*cell > 0.0 && cell.is_finite()) || !corner.iter().all(|v| v.is_finite()) {
            return Err(Error::Scenario("a terrain needs rows of the same length, finite heights, and cells larger than zero".into()));
        }
        // Rows go along parry's z, which is our y backwards.
        let mut all = Array2::repeat(rows + 2, columns + 2, 0.0);
        for (i, row) in heights.iter().enumerate() {
            for (j, &height) in row.iter().enumerate() { all[(rows - i, j + 1)] = height }
        }
        let size = Vec3::new((columns + 1) as f64 * cell, 1.0, (rows + 1) as f64 * cell);
        let middle = [corner[0] - cell + size.x * 0.5, corner[1] - cell + size.z * 0.5];
        let field = HeightField::with_flags(all, size, HeightFieldFlags::FIX_INTERNAL_EDGES);
        Ok(Self { terrain, field, middle })
    }

    fn turn_in(v: Vec3) -> Vec3 { Vec3::new(v.x, v.z, -v.y) }
    fn turn_out(v: Vec3) -> Vec3 { Vec3::new(v.x, -v.z, v.y) }
    fn move_in(&self, p: Vec3) -> Vec3 { Self::turn_in(p - Vec3::new(self.middle[0], self.middle[1], 0.0)) }
    fn move_out(&self, p: Vec3) -> Vec3 { Self::turn_out(p) + Vec3::new(self.middle[0], self.middle[1], 0.0) }

    /// How far inside its edge a place is, and below zero outside.
    pub fn inside(&self, x: f64, y: f64) -> f64 {
        let half = self.field.scale() * 0.5;
        (half.x - (x - self.middle[0]).abs()).min(half.z - (y - self.middle[1]).abs())
    }

    /// How high it is there, and which way it faces. `None` off its edge.
    pub fn at(&self, x: f64, y: f64) -> Option<(f64, Vec3)> {
        let p = self.move_in(Vec3::new(x, y, 0.0));
        let (i, j) = self.field.cell_at_point(p)?;
        // Which of the two: the line between them joins the ends of the cell's first sides.
        let (across, along) = ((p.x - self.field.x_at(j)) / self.field.cell_width(), (p.z - self.field.z_at(i)) / self.field.cell_height());
        let (first, second) = self.field.triangles_at(i, j);
        let triangle = if across + along <= 1.0 { first } else { second }?;
        let (normal, from) = (triangle.normal()?, triangle.a);
        Some((from.y - (normal.x * (p.x - from.x) + normal.z * (p.z - from.z)) / normal.y, Self::turn_out(normal)))
    }

    pub fn cast_ray(&self, ray: &Ray, reach: f64) -> Option<RayIntersection> {
        let own = Ray::new(self.move_in(ray.origin), Self::turn_in(ray.dir));
        let hit = self.field.cast_local_ray_and_get_normal(&own, reach, true)?;
        Some(RayIntersection { normal: Self::turn_out(hit.normal), ..hit })
    }

    /// Every triangle that reaches into a box, with a number to ask more about it.
    pub fn triangles(&self, within: &Aabb, mut f: impl FnMut(u32, Triangle)) {
        let (a, b) = (self.move_in(within.mins), self.move_in(within.maxs));
        self.field.map_elements_in_local_aabb(&Aabb::new(a.min(b), a.max(b)), &mut |id, t| {
            f(id, Triangle::new(self.move_out(t.a), self.move_out(t.b), self.move_out(t.c)));
        });
    }

    /// Every triangle there is, for drawing.
    #[cfg(feature = "mcap")]
    pub fn all(&self, mut f: impl FnMut(Triangle)) {
        let (low, high) = (self.field.root_aabb().mins, self.field.root_aabb().maxs);
        let ends = (self.move_out(low), self.move_out(high));
        self.triangles(&Aabb::new(ends.0.min(ends.1), ends.0.max(ends.1)), |_, triangle| f(triangle));
    }

    /// Which ways a triangle can push without its neighbours in between. A foot that slides over
    /// the edge of two level ones would trip on it otherwise.
    #[cfg(feature = "dynamics")]
    pub fn faces(&self, id: u32) -> Option<TrianglePseudoNormals> {
        let own = self.field.triangle_normal_constraints(id)?;
        Some(TrianglePseudoNormals { face: Self::turn_out(own.face), edges: own.edges.map(Self::turn_out), ..own })
    }

    /// The smallest distance that `f` gives over all triangles, or none below `far`. It looks
    /// around the place first, and further out only as long as something there could be nearer.
    pub fn nearest(&self, bounds: &Aabb, far: f64, f: impl Fn(&Triangle) -> f64) -> f64 {
        let (mut best, mut reach) = (far, self.terrain.cell);
        let all = self.field.root_aabb().half_extents().length() * 2.0 + self.move_in(bounds.center()).length();
        loop {
            let near = Aabb::new(bounds.mins - Vec3::splat(reach), bounds.maxs + Vec3::splat(reach));
            self.triangles(&near, |_, triangle| best = best.min(f(&triangle)));
            if best <= reach || reach >= all { return best }
            reach *= 2.0;
        }
    }
}
