//! How far a body gets on its way, and what stops it.

use super::{SolidId, World};
use crate::error::finite;
use crate::geom::{self, Form};
use crate::{Error, Result};
use parry3d_f64::query::{self, Contact};
use thunderjaw_core::{Float, Point3, Shape, Solid, Transform3, Twist3, Vector3};

/// How near a body gets to what stops it, in metres.
const NEAR: f64 = 1e-6;

/// Into how many parts a way may be cut.
const MOST_PARTS: f64 = 10_000.0;

/// How far below the floor still counts as on it, in metres, for the
/// rounding of a body that stands on it.
const ON_THE_FLOOR: f64 = 1e-9;

/// Where a body ran into something.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", deny_unknown_fields)
)]
pub struct Touch<T: Float = f64> {
    /// What it ran into.
    pub solid: SolidId,
    /// Where, on the surface of that solid, in the world's frame. Two flat
    /// sides touch in many places, and this is one of them.
    pub point: Point3<T>,
    /// Which way the surface faces there, so toward the body, in the world's
    /// frame. It has length 1.
    pub normal: Vector3<T>,
}

impl World {
    /// Moves a body along a steady motion until something stops it, and gives
    /// where its frame ends up. A solid that it ran into is added to
    /// `touches`, and so is a second one that it met at the same place.
    ///
    /// The body is placed in its own frame, which starts at `from` in the
    /// world. The motion is in the body's frame too, as [`Transform3::plus`]
    /// takes it, and holds for the whole way. The body stops within a
    /// micrometre of what is in its way, and never in it. It may slide along
    /// a side, and may leave what it touches.
    ///
    /// ```
    /// use thunderjaw_core::{Solid, Transform3, Twist3};
    /// use thunderjaw_sim::World;
    ///
    /// // A wall across x at 3 m, 20 cm thick.
    /// let mut world = World::new();
    /// let wall = world.add(Solid::block([0.2, 4.0, 1.0], 3.0, 0.0, 0.0))?;
    ///
    /// // A box 60 cm long that is to go 5 m ahead.
    /// let body = Solid::block([0.6, 0.4, 0.3], 0.0, 0.0, 0.0);
    /// let ahead = Twist3::planar(5.0, 0.0, 0.0);
    /// let mut touches = Vec::new();
    /// let end = world.travel(&body, &Transform3::identity(), &ahead, &mut touches)?;
    ///
    /// let (reached, touch) = (end.translation.x, touches[0]);
    /// assert!(reached < 2.6 && reached > 2.6 - 1e-6);
    /// assert_eq!(touch.solid, wall);
    /// assert!((touch.point.x - 2.9_f64).abs() < 1e-9);
    /// # Ok::<(), thunderjaw_sim::Error>(())
    /// ```
    ///
    /// The way is looked at in parts that are shorter than a quarter of the
    /// body's width, so it jumps over nothing. Between two looks a corner may
    /// brush past another, by half of the part's length at the most. A robot
    /// that goes 2 mm in a step has one part of that length. A way of more
    /// than 10,000 parts is refused. A body that is in a solid already does
    /// not move.
    pub fn travel<T: Float>(
        &self,
        body: &Solid<T>,
        from: &Transform3<T>,
        motion: &Twist3<T>,
        touches: &mut Vec<Touch<T>>,
    ) -> Result<Transform3<T>> {
        body.validate()?;
        finite("from", from.rotation.coords.as_slice())?;
        finite("from", from.translation.as_slice())?;
        finite("motion", motion.to_vector().as_slice())?;
        // At rest it stays where it is, to the last bit.
        if *motion == Twist3::zero() {
            return Ok(*from);
        }

        let body = Body::of(body);
        let far =
            motion.linear.map(T::to_f64).norm() + motion.angular.map(T::to_f64).norm() * body.reach;
        let parts = (far / (body.width * 0.25)).ceil().larger(1.0);
        // False for NaN as well.
        let can_look = parts <= MOST_PARTS;
        if !can_look {
            let most = body.width * 0.25 * MOST_PARTS;
            return Err(Error::TooFar { far, most });
        }

        // Every place that it may end up at is made in its own number type and
        // looked at as it is, so that rounding cannot put it into a solid.
        let after = |share: f64| from.plus(&(*motion * T::lit(share)));
        let (mut free, mut end) = (0.0, *from);
        for part in 1..=parts as u32 {
            let share = f64::from(part) / parts;
            let place = after(share);
            if self.is_clear(&body, &place) {
                (free, end) = (share, place);
                continue;
            }
            // Halved until what is left is too little to matter.
            let (mut blocked, mut place) = (share, place);
            while (blocked - free) * far > NEAR {
                let middle = (free + blocked) * 0.5;
                let there = after(middle);
                match self.is_clear(&body, &there) {
                    true => (free, end) = (middle, there),
                    false => (blocked, place) = (middle, there),
                }
            }
            self.touches(&body, &place, touches);
            break;
        }
        Ok(end)
    }

    fn is_clear<T: Float>(&self, body: &Body, at: &Transform3<T>) -> bool {
        let mut is_clear = true;
        self.each_overlap(body, at, |_, _| {
            is_clear = false;
            false
        });
        is_clear
    }

    /// Adds what the body overlaps here, in the order of the solids' numbers.
    fn touches<T: Float>(&self, body: &Body, at: &Transform3<T>, touches: &mut Vec<Touch<T>>) {
        let first = touches.len();
        self.each_overlap(body, at, |solid, contact| {
            touches.push(Touch {
                solid,
                point: geom::from_parry(contact.point1).map(T::lit).into(),
                normal: geom::from_parry(contact.normal1).map(T::lit),
            });
            true
        });
        touches[first..].sort_unstable_by_key(|touch| touch.solid);
    }

    /// Tells of everything that the body overlaps here, until it is told to
    /// stop.
    fn each_overlap<T: Float>(
        &self,
        body: &Body,
        at: &Transform3<T>,
        mut tell: impl FnMut(SolidId, Contact) -> bool,
    ) {
        let (form, at) = (body.form.shape(), body.place(at));
        let bounds = form.compute_aabb(&at);
        let overlap = |pose, solid| {
            // Parry knows each pair of these shapes.
            let contact = query::contact(pose, solid, &at, form, 0.0).ok()??;
            (contact.dist < 0.0).then_some(contact)
        };
        for i in self.tree.intersect_aabb(&bounds) {
            let placed = &self.placed[i as usize];
            if let Some(contact) = overlap(&placed.at, &*placed.shape)
                && !tell(SolidId(i), contact)
            {
                return;
            }
        }
        if bounds.mins.z < -ON_THE_FLOOR
            && let Some(contact) = overlap(&geom::FLOOR.0, &geom::FLOOR.1)
        {
            tell(SolidId::GROUND, contact);
        }
    }
}

/// A body as parry has it, and its sizes.
struct Body {
    form: Form,
    in_frame: Transform3<f64>,
    /// How far its furthest point may be from the origin of its frame.
    reach: f64,
    /// From side to side where it is narrowest.
    width: f64,
}

impl Body {
    fn of<T: Float>(body: &Solid<T>) -> Self {
        let Solid { shape, at }: Solid<f64> = body.cast();
        let (furthest, width) = match shape {
            Shape::Box { size } => (size.norm() * 0.5, size.x.smaller(size.y).smaller(size.z)),
            Shape::Sphere { radius } => (radius, radius * 2.0),
            Shape::Cylinder { radius, height } => (
                (radius * radius + height * height * 0.25).sqrt(),
                height.smaller(radius * 2.0),
            ),
            Shape::Capsule { radius, height } => (height * 0.5, radius * 2.0),
        };
        Self {
            form: Form::of(&shape),
            in_frame: at,
            reach: at.translation.norm() + furthest,
            width,
        }
    }

    fn place<T: Float>(&self, at: &Transform3<T>) -> parry3d_f64::math::Pose {
        self.form.place(&(at.cast() * self.in_frame))
    }
}
