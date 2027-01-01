//! What a solid covers of the floor, seen from straight above.

use crate::geom;
use parry3d_f64::bounding_volume::Aabb;
use std::f64::consts::{PI, TAU};
use thunderjaw_core::nalgebra::ComplexField;
use thunderjaw_core::{Float, Point2, Shape, Solid, Vector2, Vector3};

/// How many corners each end of a leaning cylinder gets. Its shadow is half
/// of an ellipse at either end, which has no closed form for a distance. With
/// 32 corners it reaches further by 0.5% of the radius at the most.
const CORNERS: usize = 32;

/// A convex polygon and discs of one size, which may be there or not. They
/// lie over each other: a capsule's is a rectangle with a disc at each end.
///
/// Every shape is as long one way as the other, and so is every shadow.
#[derive(Clone)]
pub(super) struct Shadow {
    middle: Point2<f64>,
    /// What the polygon is in, for the questions of whether a way gets in.
    strips: Vec<Strip>,
    /// The corners of the polygon, anticlockwise, for the distances.
    corners: Vec<Point2<f64>>,
    /// The middles of the discs.
    discs: Vec<Point2<f64>>,
    radius: f64,
}

/// All that is between two parallel lines, as far from the middle of the
/// shadow on either side.
#[derive(Clone)]
struct Strip {
    /// Straight across it, with a length of 1.
    across: Vector2<f64>,
    half: f64,
}

impl Shadow {
    pub(super) fn of(solid: &Solid<f64>) -> Self {
        let turn = |x, y, z| (solid.at.rotation * Vector3::new(x, y, z)).xy();
        let middle = Point2::from(solid.at.translation.xy());
        let round = |discs, radius| Self {
            middle,
            strips: vec![],
            corners: vec![],
            discs,
            radius,
        };
        match solid.shape {
            Shape::Box { size } => {
                let half = size * 0.5;
                let ends = [-half, half];
                let corner = |i: usize| turn(ends[i & 1].x, ends[i >> 1 & 1].y, ends[i >> 2].z);
                let sides = [
                    turn(1.0, 0.0, 0.0),
                    turn(0.0, 1.0, 0.0),
                    turn(0.0, 0.0, 1.0),
                ];
                round(vec![], 0.0).with_polygon((0..8).map(corner), sides)
            }
            Shape::Sphere { radius } => round(vec![middle], radius),
            Shape::Capsule { radius, height } => {
                let (axis, straight) = (turn(0.0, 0.0, 1.0), height * 0.5 - radius);
                let ends = [middle - axis * straight, middle + axis * straight];
                let shadow = round(ends.to_vec(), radius);
                // An upright one is round.
                let Some(along) = axis.try_normalize(0.0) else {
                    return shadow;
                };
                let aside = Vector2::new(-along.y, along.x);
                let corner = |i: usize| {
                    let far = [-straight, straight][i & 1];
                    axis * far + aside * [-radius, radius][i >> 1]
                };
                shadow.with_polygon((0..4).map(corner), [along, aside])
            }
            Shape::Cylinder { radius, height } => {
                let (axis, half) = (turn(0.0, 0.0, 1.0), height * 0.5);
                if axis.norm() * half < 1e-9 {
                    return round(vec![middle], radius);
                }
                // A little larger, so that the sides touch the circle.
                let outer = radius / ComplexField::cos(PI / CORNERS as f64);
                let part = |i: f64| ComplexField::sin_cos(TAU * i / CORNERS as f64);
                let corner = |i: usize| {
                    let (sin, cos) = part((i / 2) as f64);
                    turn(outer * cos, outer * sin, [-half, half][i & 1])
                };
                // The side after each corner runs as the circle does halfway
                // to the next one. The second half of them runs back.
                let side = |i: usize| {
                    let (sin, cos) = part(i as f64 + 0.5);
                    turn(-sin, cos, 0.0)
                };
                let sides = (0..CORNERS / 2).map(side).chain([axis]);
                round(vec![], 0.0).with_polygon((0..2 * CORNERS).map(corner), sides)
            }
        }
    }

    /// Adds the convex polygon round some places, given from the middle, with
    /// the directions in which its sides run.
    ///
    /// The directions cannot be had from the corners. Of a solid that lies
    /// on its side, two corners are at one place but for the rounding, and the
    /// line through those two runs anywhere. A strip that is as wide as the
    /// polygon holds all of it, whichever way it runs.
    fn with_polygon(
        mut self,
        places: impl Iterator<Item = Vector2<f64>>,
        sides: impl IntoIterator<Item = Vector2<f64>>,
    ) -> Self {
        let corners = hull(places.map(Point2::from).collect());
        // None for a side that is upright, and a point from above.
        let sides = sides.into_iter().filter_map(|side| side.try_normalize(0.0));
        let strips = sides.map(|side| {
            let across = Vector2::new(-side.y, side.x);
            let reach = corners.iter().map(|corner| corner.coords.dot(&across));
            Strip {
                across,
                half: reach.fold(0.0, f64::larger),
            }
        });
        self.strips = strips.collect();
        let middle = self.middle.coords;
        self.corners = corners.iter().map(|corner| corner + middle).collect();
        self
    }

    /// The box that it has in the tree of shadows.
    pub(super) fn bounds(&self) -> Aabb {
        let round = Vector2::repeat(self.radius);
        let (mut low, mut high) = (self.middle, self.middle);
        for corner in &self.corners {
            (low, high) = (low.inf(corner), high.sup(corner));
        }
        for disc in &self.discs {
            (low, high) = (low.inf(&(disc - round)), high.sup(&(disc + round)));
        }
        geom::box_on_floor(&low, &high)
    }

    /// Which part of a way lies before this, from 0 to 1, or none if it does
    /// not get here. It is 0 for a way that starts in it.
    pub(super) fn enter(&self, from: &Point2<f64>, to: &Point2<f64>) -> Option<f64> {
        let discs = self.discs.iter();
        let discs = discs.filter_map(|disc| enter_disc(from - disc, to - disc, self.radius));
        discs
            .chain(self.enter_polygon(from, to))
            .reduce(f64::smaller)
    }

    /// The way is cut off at both lines of every strip, and what is left is
    /// in the polygon (M. Cyrus and J. Beck, "Generalized two- and
    /// three-dimensional clipping", 1978).
    fn enter_polygon(&self, from: &Point2<f64>, to: &Point2<f64>) -> Option<f64> {
        if self.strips.is_empty() {
            return None;
        }
        let (from, to) = (from - self.middle, to - self.middle);
        let (mut enters, mut leaves) = (0.0, 1.0);
        for Strip { across, half } in &self.strips {
            let (start, end) = (from.dot(across), to.dot(across));
            // By how far beyond a line both ends are, for either line.
            for (start, end) in [(start - half, end - half), (-start - half, -end - half)] {
                let share = start / (start - end);
                if start > end {
                    enters = share.larger(enters);
                } else if start < end {
                    leaves = share.smaller(leaves);
                } else if start > 0.0 {
                    // Beside it all the way.
                    return None;
                }
            }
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
        let discs = self.discs.iter();
        let discs = discs.map(|disc| to_line(disc, way) - self.radius);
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
        let discs = shadow.discs.iter();
        let discs = discs.map(|disc| disc.coords.dot(along) + shadow.radius);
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
            let leans = matches!(shape, Shape::Cylinder { .. }) && shadow.discs.is_empty();
            assert_eq!(leans, i % 4 == 2 && i / 4 % 4 > 1, "{solid:?}");
            let too_far = if leans { radius * 0.005 } else { 0.0 };
            // Whether a place is in it goes by its strips, which have to hold
            // every corner and so all that is between them.
            let inside = |place| shadow.enter(&place, &place).is_some();
            for corner in shadow.corners.iter().chain([&shadow.middle]) {
                let place = corner.lerp(&shadow.middle, 1e-9);
                assert!(inside(place), "{solid:?} {corner}");
            }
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
                let Aabb { mins, maxs } = bounds;
                let far = |along, low, high| if along > 0.0 { high } else { low };
                let corner = [far(x, mins.x, maxs.x), far(y, mins.y, maxs.y)];
                assert!(corner[0] * x + corner[1] * y >= right);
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
