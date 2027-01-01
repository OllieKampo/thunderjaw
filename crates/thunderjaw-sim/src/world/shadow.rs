//! What a solid covers of the floor, seen from straight above.

use parry3d_f64::bounding_volume::Aabb;
use parry3d_f64::math::Vector as Vec3;
use std::f64::consts::{PI, TAU};
use thunderjaw_core::nalgebra::ComplexField;
use thunderjaw_core::{Float, Point2, Shape, Solid, Vector2, Vector3};

/// How many corners each end of a leaning cylinder gets. Its shadow is half
/// of an ellipse at either end, which has no closed form for a distance. With
/// 32 corners it reaches further by 0.5% of the radius at the most.
const CORNERS: usize = 32;

/// A convex polygon and discs of one size, which may be there or not. They
/// lie over each other: a capsule's is a rectangle with a disc at each end.
#[derive(Clone)]
pub(super) struct Shadow {
    /// The corners of the polygon, anticlockwise.
    corners: Vec<Point2<f64>>,
    /// The box round the polygon.
    low: Point2<f64>,
    high: Point2<f64>,
    /// The middles of the discs.
    middles: Vec<Point2<f64>>,
    radius: f64,
}

impl Shadow {
    pub(super) fn of(solid: &Solid<f64>) -> Self {
        let at = |x, y, z| {
            let own = Vector3::new(x, y, z);
            Point2::from((solid.at.rotation * own + solid.at.translation).xy())
        };
        match solid.shape {
            Shape::Box { size } => {
                let half = size * 0.5;
                let ends = [-half, half];
                let corner = |i: usize| at(ends[i & 1].x, ends[i >> 1 & 1].y, ends[i >> 2].z);
                Self::new((0..8).map(corner).collect(), vec![], 0.0)
            }
            Shape::Sphere { radius } => Self::new(vec![], vec![at(0.0, 0.0, 0.0)], radius),
            Shape::Capsule { radius, height } => {
                let straight = height * 0.5 - radius;
                let ends = [at(0.0, 0.0, -straight), at(0.0, 0.0, straight)];
                let mut corners = Vec::new();
                // An upright one is round.
                if let Some(along) = (ends[1] - ends[0]).try_normalize(0.0) {
                    let aside = Vector2::new(-along.y, along.x) * radius;
                    corners.extend(ends.iter().flat_map(|end| [end - aside, end + aside]));
                }
                Self::new(corners, ends.to_vec(), radius)
            }
            Shape::Cylinder { radius, height } => {
                let half = height * 0.5;
                let (middle, top) = (at(0.0, 0.0, 0.0), at(0.0, 0.0, half));
                if (top - middle).norm() < 1e-9 {
                    return Self::new(vec![], vec![middle], radius);
                }
                // A little larger, so that the sides touch the circle.
                let outer = radius / ComplexField::cos(PI / CORNERS as f64);
                let corner = |i: usize| {
                    let (sin, cos) = ComplexField::sin_cos(TAU * i as f64 / CORNERS as f64);
                    [-half, half].map(|z| at(outer * cos, outer * sin, z))
                };
                Self::new((0..CORNERS).flat_map(corner).collect(), vec![], 0.0)
            }
        }
    }

    /// The polygon round some places, and some discs.
    fn new(places: Vec<Point2<f64>>, middles: Vec<Point2<f64>>, radius: f64) -> Self {
        let corners = hull(places);
        let none = Point2::new(f64::INFINITY, f64::INFINITY);
        Self {
            low: corners.iter().fold(none, |low, corner| low.inf(corner)),
            high: corners.iter().fold(-none, |high, corner| high.sup(corner)),
            corners,
            middles,
            radius,
        }
    }

    /// The box that it has in the tree of shadows, flat on the floor.
    pub(super) fn bounds(&self) -> Aabb {
        let round = Vector2::repeat(self.radius);
        let (mut low, mut high) = (self.low, self.high);
        for middle in &self.middles {
            low = low.inf(&(middle - round));
            high = high.sup(&(middle + round));
        }
        // The tree sorts its boxes by their volume, and without a height
        // they would have none. The little on every side is for rounding.
        let little = 1e-9;
        Aabb::new(
            Vec3::new(low.x - little, low.y - little, -0.5),
            Vec3::new(high.x + little, high.y + little, 0.5),
        )
    }

    /// Which part of a way lies before this, from 0 to 1, or none if it does
    /// not get here. It is 0 for a way that starts in it.
    pub(super) fn enter(&self, from: &Point2<f64>, to: &Point2<f64>) -> Option<f64> {
        let discs = self.middles.iter();
        let discs = discs.filter_map(|middle| enter_disc(from - middle, to - middle, self.radius));
        discs
            .chain(self.enter_polygon(from, to))
            .reduce(f64::smaller)
    }

    /// The way is cut off at the line along every side, and what is left is
    /// in the polygon (M. Cyrus and J. Beck, "Generalized two- and
    /// three-dimensional clipping", 1978).
    fn enter_polygon(&self, from: &Point2<f64>, to: &Point2<f64>) -> Option<f64> {
        let (mut enters, mut leaves) = (0.0, 1.0);
        // By how far outside of a line both ends are, in any unit.
        let mut cut = |start: f64, end: f64| {
            let share = start / (start - end);
            if start > end {
                enters = share.larger(enters);
            } else if start < end {
                leaves = share.smaller(leaves);
            } else if start > 0.0 {
                // Beside it all the way.
                leaves = -1.0;
            }
        };
        // First the box. A wall so thin that its two sides are one line in
        // an `f64` ends there, and with no polygon nothing is in the box.
        for axis in 0..2 {
            let (from, to) = (from[axis], to[axis]);
            let (low, high) = (self.low[axis], self.high[axis]);
            cut(low - from, low - to);
            cut(from - high, to - high);
        }
        for [start, end] in self.sides() {
            let outside = |place: &Point2<f64>| (place - start).perp(&(end - start));
            cut(outside(from), outside(to));
        }
        (enters <= leaves).then_some(enters)
    }

    /// How near a way comes to this. It is zero if the way gets here, and
    /// only then or by rounding.
    pub(super) fn gap(&self, from: &Point2<f64>, to: &Point2<f64>) -> f64 {
        if self.enter(from, to).is_some() {
            return 0.0;
        }
        let way = [*from, *to];
        let discs = self.middles.iter();
        let discs = discs.map(|middle| to_line(middle, way) - self.radius);
        // Two lines that do not cross are nearest at an end of one of them.
        // Every corner starts a side, so its end needs no look.
        let sides = self.sides().map(|side| {
            let ends = to_line(from, side).smaller(to_line(to, side));
            ends.smaller(to_line(&side[0], way))
        });
        discs
            .chain(sides)
            .fold(f64::INFINITY, f64::smaller)
            .larger(0.0)
    }

    fn sides(&self) -> impl Iterator<Item = [Point2<f64>; 2]> {
        let next = self.corners.iter().cycle().skip(1);
        self.corners
            .iter()
            .zip(next)
            .map(|(one, next)| [*one, *next])
    }
}

/// Which part of a way lies before a disc about the origin.
fn enter_disc(from: Vector2<f64>, to: Vector2<f64>, radius: f64) -> Option<f64> {
    let square = radius * radius;
    let outside = from.norm_squared() - square;
    if outside <= 0.0 {
        return Some(0.0);
    }
    let share = cross_disc(from, to - from, radius).map(|(enters, _)| enters);
    if to.norm_squared() <= square {
        // It does get there, whatever rounding makes of it.
        return Some(share.map_or(1.0, |share| share.larger(0.0).smaller(1.0)));
    }
    share.filter(|share| (0.0..=1.0).contains(share))
}

/// Where the line through a place enters a disc about the origin and where
/// it leaves it, in lengths of the direction. Both are infinite if it has no
/// direction and starts inside.
pub(super) fn cross_disc(from: Vector2<f64>, by: Vector2<f64>, radius: f64) -> Option<(f64, f64)> {
    let square = radius * radius;
    let outside = from.norm_squared() - square;
    let long = by.norm_squared();
    if long == 0.0 {
        return (outside <= 0.0).then_some((f64::NEG_INFINITY, f64::INFINITY));
    }
    // After a part s of it the line is `outside - 2 toward s + long s²`
    // outside. What is under the root is `toward² - long outside`, in a form
    // that subtracts less.
    let (toward, aside) = (-from.dot(&by), from.perp(&by));
    let under = long * square - aside * aside;
    if under < 0.0 {
        return None;
    }
    // The root that adds two numbers of one sign, and from it the other.
    let sum = toward + under.sqrt().copysign(toward);
    let (one, other) = match sum == 0.0 {
        true => (0.0, 0.0),
        false => (outside / sum, sum / long),
    };
    Some((one.smaller(other), one.larger(other)))
}

/// How far a place is from a line between two others.
fn to_line(place: &Point2<f64>, [start, end]: [Point2<f64>; 2]) -> f64 {
    let (own, along) = (place - start, end - start);
    let long = along.norm_squared();
    let share = match long > 0.0 {
        true => (own.dot(&along) / long).larger(0.0).smaller(1.0),
        false => 0.0,
    };
    (own - along * share).norm()
}

/// The corners of the smallest convex polygon round some places,
/// anticlockwise, by A. M. Andrew, "Another efficient algorithm for convex
/// hulls in two dimensions" (1979). Places on one line give its two ends.
fn hull(mut places: Vec<Point2<f64>>) -> Vec<Point2<f64>> {
    places.sort_by(|one, other| {
        let by_x = one.x.total_cmp(&other.x);
        by_x.then(one.y.total_cmp(&other.y))
    });
    places.dedup();
    if places.len() < 3 {
        return places;
    }
    // Along the lower side from left to right, and back along the upper.
    let mut corners = half_hull(places.iter());
    corners.extend(half_hull(places.iter().rev()));
    corners
}

/// One side of it, without its last corner, which the other starts with.
fn half_hull<'a>(places: impl Iterator<Item = &'a Point2<f64>>) -> Vec<Point2<f64>> {
    let mut corners: Vec<Point2<f64>> = Vec::new();
    for place in places {
        while let [.., before, last] = corners[..]
            && (last - before).perp(&(place - before)) <= 0.0
        {
            corners.pop();
        }
        corners.push(*place);
    }
    corners.pop();
    corners
}

#[cfg(test)]
mod tests {
    use super::*;
    use thunderjaw_core::{Rng, Rotation, Transform3};

    /// How far a shadow reaches along a direction, from the origin.
    fn reach(shadow: &Shadow, along: &Vector2<f64>) -> f64 {
        let corners = shadow.corners.iter().map(|corner| corner.coords.dot(along));
        let discs = shadow.middles.iter();
        let discs = discs.map(|middle| middle.coords.dot(along) + shadow.radius);
        corners.chain(discs).fold(f64::NEG_INFINITY, f64::larger)
    }

    #[test]
    fn a_shadow_reaches_as_far_as_its_solid() {
        let mut rng = Rng::new(1);
        let mut size = || 0.05 + 2.0 * rng.uniform::<f64>();
        for i in 0..2000 {
            let (radius, height) = (size(), size());
            let shape = match i % 4 {
                0 => Shape::Box {
                    size: Vector3::new(size(), size(), size()),
                },
                1 => Shape::Sphere { radius },
                2 => Shape::Cylinder { radius, height },
                _ => Shape::Capsule {
                    radius,
                    height: 2.0 * radius + height,
                },
            };
            // Upright, upside down, lying down, or any way at all.
            let (roll, pitch) = match i / 4 % 4 {
                0 => (0.0, 0.0),
                1 => (PI, 0.0),
                2 => (PI / 2.0, 0.0),
                _ => (3.0 * size(), 3.0 * size()),
            };
            let solid = Solid {
                shape,
                at: Transform3::new(
                    Rotation::from_euler_angles(roll, pitch, 3.0 * size()),
                    Vector3::new(size(), -size(), size()),
                ),
            };
            let shadow = Shadow::of(&solid);
            let leans = matches!(shape, Shape::Cylinder { .. }) && shadow.middles.is_empty();
            assert_eq!(leans, i % 4 == 2 && i / 4 % 4 > 1, "{solid:?}");
            let too_far = if leans { radius * 0.005 } else { 0.0 };
            let bounds = shadow.bounds();
            for turn in 0..64 {
                let (y, x) = ComplexField::sin_cos(TAU * f64::from(turn) / 64.0);
                let along = Vector2::new(x, y);
                let right = solid.at.translation.xy().dot(&along) + solid.extent(&along.push(0.0));
                let off = reach(&shadow, &along) - right;
                assert!(
                    off > -1e-9 && off < too_far + 1e-9,
                    "{solid:?} {along}: {off:e}"
                );
                // And the box in the tree holds it.
                let corner = Vec3::new(x.signum(), y.signum(), 0.0);
                let corner = bounds.center() + bounds.half_extents() * corner;
                assert!(corner.x * x + corner.y * y >= right);
            }
        }
    }

    #[test]
    fn a_hull_leaves_out_what_is_inside_and_on_its_sides() {
        let at = |(x, y): (i32, i32)| Point2::new(f64::from(x), f64::from(y));
        let square = [(0, 0), (2, 0), (2, 2), (0, 2)].map(at);
        let others = [(1, 1), (1, 0), (2, 1), (0, 1), (0, 0), (2, 2), (1, 2)].map(at);
        let all = others.into_iter().chain(square).collect();
        assert_eq!(hull(all), square);
        let line = [(1, 1), (3, 3), (0, 0), (2, 2)].map(at);
        assert_eq!(hull(line.to_vec()), [(0, 0), (3, 3)].map(at));
        assert_eq!(hull(vec![at((1, 1)); 8]), [at((1, 1))]);
        assert_eq!(hull(vec![]), []);
    }
}
