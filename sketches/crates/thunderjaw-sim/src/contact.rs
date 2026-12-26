//! What a robot of links meets in a world.
use crate::{SolidId, World, geom};
use parry3d_f64::bounding_volume::{Aabb, BoundingVolume as _};
use parry3d_f64::math::{Pose, Vector as Vec3};
use parry3d_f64::query::{ContactManifold, DefaultQueryDispatcher, PersistentQueryDispatcher as _};
use parry3d_f64::query::details::NormalConstraints;
use parry3d_f64::shape::Shape as ParryShape;
use thunderjaw_core::{Float, Solid, Vector3};
use thunderjaw_dynamics::contact::{Floor, Meeting, Surroundings};

impl<T: Float> Surroundings<T> for World {
    fn meet(&self, part: &Solid<T>, reach: T, tell: &mut dyn FnMut(Meeting<T>)) {
        let friction = self.friction.map(T::lit);
        let mut tell = |meeting: Meeting<T>| {
            if self.patches.is_empty() || meeting.solid != SolidId::GROUND { return tell(meeting) }
            let [x, y] = [meeting.point.x.to_f64(), meeting.point.y.to_f64()];
            tell(Meeting { friction: self.grip_at(x, y).map(T::lit), ..meeting })
        };
        // The flat floor, wherever no terrain takes its place.
        Floor { friction }.meet(part, reach, &mut |meeting| {
            if self.rise(meeting.point.x.to_f64(), meeting.point.y.to_f64()).is_none() { tell(meeting) }
        });
        let middle = geom::vec(&part.at.translation);
        let far = Vector3::from_fn(|axis, _| part.extent(&Vector3::ith(axis, T::one())) + reach);
        let bounds = Aabb::new(middle - geom::vec(&far), middle + geom::vec(&far));
        let near = self.solid.tree.intersect_aabb(&bounds);
        let uneven = self.ground().filter(|ground| ground.inside(middle.x, middle.y) > -far.x.max(far.y).to_f64());

        // A part that is wholly under the ground has to come out the way the ground faces.
        if let Some((height, normal)) = self.rise(middle.x, middle.y).filter(|(height, _)| middle.z < *height) {
            let out = geom::vector(normal);
            let gap = T::lit((middle.z - height) * normal.z) - part.extent(&out);
            let point = part.at.translation - out * (part.extent(&out) + gap * T::lit(0.5));
            return tell(Meeting { solid: SolidId::GROUND, point: point.into(), normal: out, gap, friction });
        }
        geom::with(&part.shape, |shape, upright| {
            let at = geom::pose(&part.at) * upright;
            let mut found = ContactManifold::<(), ()>::new();
            let mut ask = |solid: SolidId, pose: &Pose, other: &dyn ParryShape, ways: Option<&dyn NormalConstraints>| {
                found.clear();
                let apart = pose.inv_mul(&at);
                DefaultQueryDispatcher
                    .contact_manifold_convex_convex(&apart, other, shape, ways, None, reach.to_f64(), &mut found)
                    .expect("parry knows every shape here");
                let normal = pose.rotation * found.local_n1;
                for touch in found.points.iter().filter(|touch| touch.dist < reach.to_f64()) {
                    let point = (pose.transform_point(touch.local_p1) + at.transform_point(touch.local_p2)) * 0.5;
                    tell(Meeting { solid, point: geom::point(point), normal: geom::vector(normal), gap: T::lit(touch.dist), friction });
                }
            };
            for i in near {
                let other = &self.solid.placed[i as usize];
                ask(SolidId(i), &other.pose, &*other.shape, None);
            }
            for (robot, _, parts) in self.others().filter(|(_, about, _)| about.intersects(&bounds)) {
                for other in parts { ask(robot, &other.pose, &*other.shape, None) }
            }
            if let Some(ground) = uneven {
                ground.triangles(&bounds, |id, triangle| {
                    let ways = ground.faces(id).expect("every triangle is there");
                    ask(SolidId::GROUND, &Pose::from_translation(Vec3::ZERO), &triangle, Some(&ways));
                });
            }
        });
    }
}
