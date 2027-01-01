//! How far a body gets on its way, and what stops it.

use super::{SolidId, World};
use crate::geom::{self, Form};
use crate::{Error, Result};
use parry3d_f64::bounding_volume::BoundingVolume;
use parry3d_f64::math::Pose;
use parry3d_f64::query::{self, ClosestPoints};
use parry3d_f64::shape::Shape as ParryShape;
use thunderjaw_core::checks::finite;
use thunderjaw_core::{Duration, Float, Point3, Shape, Solid, Transform3, Twist3, Vector3};

/// How exactly the place is found where something stops a body, in metres.
const EXACT: f64 = 1e-6;

/// The gap that a body leaves to what it moves toward, in metres.
///
/// Without one, rounding would decide whether it overlaps what it stands at,
/// and would hold it there. Of 1000 round robots that had run into something,
/// one could then not turn on the spot.
const GAP: f64 = 1e-6;

/// How steeply a body moves toward a surface, as a share of its speed, before
/// that counts.
const TOWARD: f64 = 1e-3;

/// Into how many parts a way may be cut.
const MOST_PARTS: f64 = 10_000.0;

/// How deep in a solid, or below the floor, still counts as beside it, in
/// metres. It is for the rounding of a body that was put there without a gap.
const BESIDE: f64 = 1e-9;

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
    /// How fast the body went there as it ran into it, in m/s. A body that
    /// turns on the spot has none at its middle and some at its corners.
    pub speed: T,
}

impl World {
    /// Moves a body at a steady velocity for one step, or until something
    /// stops it, and gives where its frame ends up. A solid that it ran into
    /// is added to `touches`, and so is a second one that it met at the same
    /// place.
    ///
    /// The body is placed in its own frame, which starts at `from` in the
    /// world. The velocity is along and about the axes of that frame, which
    /// turn with the body, so it goes along an arc. It stops a micrometre or
    /// two before what is in its way, and not in it. It may slide along a
    /// side, and may leave what it touches.
    ///
    /// ```
    /// use thunderjaw_core::{Duration, Solid, Transform3, Twist3};
    /// use thunderjaw_sim::World;
    ///
    /// // A wall across x at 3 m, 20 cm thick.
    /// let mut world = World::new();
    /// let wall = world.add(Solid::block([0.2, 4.0, 1.0], 3.0, 0.0, 0.0))?;
    ///
    /// // A box 60 cm long that is to go ahead for 5 s, at 1 m/s.
    /// let body = Solid::block([0.6, 0.4, 0.3], 0.0, 0.0, 0.0);
    /// let (start, ahead) = (Transform3::identity(), Twist3::planar(1.0, 0.0, 0.0));
    /// let mut touches = Vec::new();
    /// let end = world.travel(&body, &start, &ahead, Duration::from_secs(5.0), &mut touches)?;
    ///
    /// let (reached, touch) = (end.translation.x, touches[0]);
    /// assert!(reached < 2.6 && reached > 2.6 - 1e-5);
    /// assert_eq!(touch.solid, wall);
    /// assert!((touch.point.x - 2.9_f64).abs() < 1e-9);
    /// assert_eq!(touch.speed, 1.0);
    /// # Ok::<(), thunderjaw_sim::Error>(())
    /// ```
    ///
    /// The way is looked at in parts that are shorter than a quarter of the
    /// body's width, so it jumps over nothing. Between two looks a corner may
    /// brush past another, by half of the part's length at the most. A robot
    /// that goes 2 mm in a step has one part of that length. A way of more
    /// than 10,000 parts is refused. Where it starts is not looked at, so a
    /// body that is in a solid already moves only if the first part of its way
    /// leads out.
    pub fn travel<T: Float>(
        &self,
        body: &Solid<T>,
        from: &Transform3<T>,
        twist: &Twist3<T>,
        step: Duration,
        touches: &mut Vec<Touch<T>>,
    ) -> Result<Transform3<T>> {
        if step <= Duration::ZERO {
            return Err(Error::NotAStep { step });
        }
        body.validate()?;
        finite("from", from.rotation.coords.as_slice())?;
        finite("from", from.translation.as_slice())?;
        finite("twist", twist.to_vector().as_slice())?;
        let motion = *twist * step.as_secs::<T>();
        // At rest it stays where it is, to the last bit.
        if motion == Twist3::zero() {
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
        // looked at as it is, so that rounding cannot put it into a solid. Each
        // look gives the place if nothing stops the body there. What stops it
        // takes the place of what an earlier look found further on.
        let met = touches.len();
        let mut look = |share: f64| {
            let place = from.plus(&(motion * T::lit(share)));
            let before = touches.len();
            self.each_stop(&body, &place, twist, |touch| touches.push(touch));
            if touches.len() == before {
                return Some(place);
            }
            touches.drain(met..before);
            None
        };
        let (mut free, mut end) = (0.0, *from);
        for part in 1..=parts as u32 {
            let share = f64::from(part) / parts;
            if let Some(place) = look(share) {
                (free, end) = (share, place);
                continue;
            }
            // Halved until what is left is too little to matter. A robot that
            // pushes on is held where it stands, so the nearest place that
            // matters is looked at first. It is a little nearer than `EXACT`,
            // or rounding could ask for one look more.
            let mut blocked = share;
            let mut next = free + 0.999 * EXACT / far;
            while (blocked - free) * far > EXACT {
                match look(next) {
                    Some(place) => (free, end) = (next, place),
                    None => blocked = next,
                }
                next = (free + blocked) * 0.5;
            }
            break;
        }
        touches[met..].sort_unstable_by_key(|touch| touch.solid);
        Ok(end)
    }

    /// What a body overlaps at this pose, if anything.
    pub(crate) fn overlap<T: Float>(
        &self,
        body: &Solid<T>,
        at: &Transform3<T>,
    ) -> Result<Option<SolidId>> {
        body.validate()?;
        finite("pose", at.rotation.coords.as_slice())?;
        finite("pose", at.translation.as_slice())?;
        let mut found = None;
        self.each_stop(&Body::of(body), at, &Twist3::zero(), |touch| {
            found = Some(touch.solid);
        });
        Ok(found)
    }

    /// Whether a body at this pose is nearer to a solid than this.
    ///
    /// Parry's `contact` is no help here. It gives none for one in 1000 pairs
    /// of round shapes that all but touch.
    pub(crate) fn is_near<T: Float>(
        &self,
        solid: SolidId,
        body: &Solid<T>,
        at: &Transform3<T>,
        near: f64,
    ) -> bool {
        let body = Body::of(body);
        let (form, at) = (body.form.shape(), body.place(&at.cast()));
        let closest = match self.placed.get(solid.0 as usize) {
            Some(placed) => query::closest_points(&placed.at, &*placed.shape, &at, form, near),
            // The floor.
            None => query::closest_points(&geom::FLOOR.0, &geom::FLOOR.1, &at, form, near),
        };
        // Parry knows each pair of these shapes.
        !matches!(closest, Ok(ClosestPoints::Disjoint))
    }

    /// Tells of everything that stops a body which moves like this at this
    /// place. That is what it overlaps, and what it moves toward with less than
    /// the gap in between.
    fn each_stop<T: Float>(
        &self,
        body: &Body,
        at: &Transform3<T>,
        twist: &Twist3<T>,
        mut tell: impl FnMut(Touch<T>),
    ) {
        let (frame, twist): (Transform3<f64>, Twist3<f64>) = (at.cast(), twist.cast());
        let (form, at) = (body.form.shape(), body.place(&frame));
        let bounds = form.compute_aabb(&at);
        let mut look_at = |solid, pose: &Pose, shape: &dyn ParryShape, near| {
            let Some(contact) = geom::contact(pose, shape, &at, form, near) else {
                return;
            };
            // It gives the normal of two that overlap to 1e-4, but for a few
            // in a million, where it is off by up to 2e-3. That of two that all
            // but touch is that far off much more often, so they are put into
            // each other for it.
            let (mut surface, mut deeper) = (contact, at);
            deeper.translation -= contact.normal1 * (contact.dist + GAP);
            if contact.dist > -GAP
                && let Some(contact) = geom::contact(pose, shape, &deeper, form, 0.0)
            {
                surface = contact;
            }
            let point = Point3::from(geom::from_parry(surface.point1));
            let normal = geom::from_parry(surface.normal1);
            let arm = frame.to_child(point).coords;
            let velocity = frame.rotation * (twist.linear + twist.angular.cross(&arm));
            let speed = velocity.norm();
            if contact.dist >= -BESIDE && normal.dot(&velocity) >= -TOWARD * speed {
                return;
            }
            tell(Touch {
                solid,
                point: point.map(T::lit),
                normal: normal.map(T::lit),
                speed: T::lit(speed),
            });
        };
        for i in self.tree.intersect_aabb(&bounds.loosened(GAP)) {
            let placed = &self.placed[i as usize];
            look_at(SolidId(i), &placed.at, &*placed.shape, GAP);
        }
        if bounds.mins.z < -BESIDE {
            look_at(SolidId::GROUND, &geom::FLOOR.0, &geom::FLOOR.1, 0.0);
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

    fn place(&self, at: &Transform3<f64>) -> Pose {
        self.form.place(&(*at * self.in_frame))
    }
}
