//! Where every frame of a robot and its world is.

use super::FrameId;
use crate::error::finite;
use crate::{Error, Float, Result, Transform3};
use alloc::collections::BTreeMap;
use alloc::string::String;
use alloc::{vec, vec::Vec};

/// Every frame of one or more robots, each hung from another, and the step
/// between any two of them.
///
/// The world is there from the start, and every other frame hangs from it or
/// from one that does. The tree holds where each frame is now, and not where
/// it was. A file holds it as a list of frames, each after its parent.
///
/// ```
/// use thunderjaw_core::{FrameId, FrameTree, Transform3};
///
/// let mut frames = FrameTree::<f64>::new();
/// let at = Transform3::from_translation;
/// let rover = frames.add(FrameId::WORLD, "rover", at(2.0, 1.0, 0.0))?;
/// let lidar = frames.add(rover, "rover/lidar", at(0.1, 0.0, 0.4))?;
/// let camera = frames.add(rover, "rover/camera", at(0.3, 0.0, 0.2))?;
///
/// // The rover drives on, and its sensors go with it.
/// frames.set(rover, at(5.0, 1.0, 0.0))?;
/// let world_to_lidar = frames.between(FrameId::WORLD, lidar)?;
/// assert_eq!(world_to_lidar.translation.x, 5.1);
///
/// // Any frame from any other. The camera is ahead of the lidar, and lower.
/// let lidar_to_camera = frames.between(lidar, camera)?;
/// assert!((lidar_to_camera.translation.x - 0.2).abs() < 1e-15);
/// assert!((lidar_to_camera.translation.z + 0.2).abs() < 1e-15);
/// # Ok::<(), thunderjaw_core::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Deserialize),
    serde(bound = "", try_from = "Vec<super::stored::Read<T>>")
)]
pub struct FrameTree<T: Float = f64> {
    /// In the order they were added, and the world first. A parent therefore
    /// always stands before its children.
    frames: Vec<Frame<T>>,
    /// Where each stands in the list.
    places: BTreeMap<FrameId, usize>,
}

#[derive(Clone, Debug, PartialEq)]
struct Frame<T: Float> {
    name: String,
    /// Where its parent stands in the list. The world is its own.
    parent: usize,
    parent_to_child: Transform3<T>,
}

impl<T: Float> FrameTree<T> {
    /// A tree with nothing in it but the world.
    pub fn new() -> Self {
        let world = Frame {
            name: "world".into(),
            parent: 0,
            parent_to_child: Transform3::identity(),
        };
        Self {
            frames: vec![world],
            places: BTreeMap::from([(FrameId::WORLD, 0)]),
        }
    }

    /// Hangs a new frame from another one, at this pose in it, and gives its
    /// id. A robot hangs from [`FrameId::WORLD`], and its sensors from the
    /// robot.
    ///
    /// Refuses a parent that is not in the tree, a frame that already is, a
    /// name with the same number as another name, and a pose that is not
    /// finite. The tree is then as it was.
    pub fn add(
        &mut self,
        parent: FrameId,
        name: &str,
        parent_to_child: Transform3<T>,
    ) -> Result<FrameId> {
        let frame = FrameId::named(name);
        let parent = self.place(parent)?;
        if let Some(&place) = self.places.get(&frame) {
            return Err(match self.frames[place].name == name {
                true => Error::FrameAlreadyPlaced { frame },
                false => Error::FrameNameClash { frame },
            });
        }
        all_finite(&parent_to_child)?;
        self.places.insert(frame, self.frames.len());
        self.frames.push(Frame {
            name: name.into(),
            parent,
            parent_to_child,
        });
        Ok(frame)
    }

    /// Moves a frame to this pose in its parent, such as a robot after each
    /// step. What hangs from the frame goes with it.
    ///
    /// Refuses a frame that is not in the tree, the world, and a pose that is
    /// not finite. The frame then stays where it was.
    pub fn set(&mut self, frame: FrameId, parent_to_child: Transform3<T>) -> Result<()> {
        if frame == FrameId::WORLD {
            return Err(Error::WorldIsFixed);
        }
        let place = self.place(frame)?;
        all_finite(&parent_to_child)?;
        self.frames[place].parent_to_child = parent_to_child;
        Ok(())
    }

    /// The step from one frame to another, which is the pose of the second in
    /// the first: `between(world, lidar)` is `world_to_lidar`.
    ///
    /// It goes by the nearest frame that both hang from, and no further. So
    /// the step between two sensors of a robot is the same to the last bit
    /// wherever the robot is. Refuses a frame that is not in the tree.
    pub fn between(&self, parent: FrameId, child: FrameId) -> Result<Transform3<T>> {
        let (mut from, mut to) = (self.place(parent)?, self.place(child)?);
        // From where the two ways meet to each end, as far as it is known.
        let (mut to_parent, mut to_child) = (None, None);
        // The one further down the list cannot be above the other, so it is
        // the one to go up. They meet at the world at the latest.
        while from != to {
            let (end, way) = match from > to {
                true => (&mut from, &mut to_parent),
                false => (&mut to, &mut to_child),
            };
            let frame = &self.frames[*end];
            *way = Some(match way {
                None => frame.parent_to_child,
                Some(rest) => frame.parent_to_child * *rest,
            });
            *end = frame.parent;
        }
        let to_child = to_child.unwrap_or_default();
        Ok(to_parent.map_or(to_child, |to_parent| to_parent.inverse() * to_child))
    }

    /// Every frame but the world: its parent's name, its own, and its pose in
    /// the parent, as [`add`](Self::add) takes them. They come in the order
    /// they were added, so a parent comes before what hangs from it.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &str, &Transform3<T>)> {
        self.frames.iter().skip(1).map(|frame| {
            let parent = &self.frames[frame.parent].name;
            (parent.as_str(), frame.name.as_str(), &frame.parent_to_child)
        })
    }

    /// The same tree in the other number type.
    pub fn cast<U: Float>(&self) -> FrameTree<U> {
        let frames = self.frames.iter().map(|frame| Frame {
            name: frame.name.clone(),
            parent: frame.parent,
            parent_to_child: frame.parent_to_child.cast(),
        });
        FrameTree {
            frames: frames.collect(),
            places: self.places.clone(),
        }
    }

    /// The name of a frame, if one with its number is in the tree.
    #[cfg(feature = "serde")]
    pub(super) fn name(&self, frame: FrameId) -> Option<&str> {
        let place = self.places.get(&frame)?;
        Some(&self.frames[*place].name)
    }

    fn place(&self, frame: FrameId) -> Result<usize> {
        let place = self.places.get(&frame).copied();
        place.ok_or(Error::UnknownFrame { frame })
    }
}

/// [`new`](Self::new).
impl<T: Float> Default for FrameTree<T> {
    fn default() -> Self {
        Self::new()
    }
}

fn all_finite<T: Float>(pose: &Transform3<T>) -> Result<()> {
    finite("rotation", pose.rotation.coords.as_slice())?;
    finite("translation", pose.translation.as_slice())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Rng, Rotation, Vector3};
    use nalgebra::Matrix4;

    const WORLD: FrameId = FrameId::WORLD;

    /// A pose turned any way round, about this far off.
    fn somewhere<T: Float>(rng: &mut Rng, far: f64) -> Transform3<T> {
        let mut any = |far: f64| {
            let mut number = || rng.gaussian(T::zero(), T::lit(far));
            Vector3::new(number(), number(), number())
        };
        Transform3::new(Rotation::from_scaled_axis(any(1.0)), any(far))
    }

    /// A rover with a mast, a camera on the mast, and a lidar.
    fn rover<T: Float>(at: Transform3<T>, rng: &mut Rng) -> (FrameTree<T>, [FrameId; 4]) {
        let mut tree = FrameTree::new();
        let rover = tree.add(WORLD, "rover", at).unwrap();
        let mast = tree.add(rover, "rover/mast", somewhere(rng, 0.5)).unwrap();
        let camera = somewhere(rng, 0.1);
        let camera = tree.add(mast, "rover/camera", camera).unwrap();
        let lidar = tree.add(rover, "rover/lidar", somewhere(rng, 0.5)).unwrap();
        (tree, [rover, mast, camera, lidar])
    }

    /// The 4 by 4 matrix of a pose, written out from its numbers.
    fn matrix<T: Float>(pose: &Transform3<T>) -> Matrix4<f64> {
        let q = pose.rotation.coords.map(|value| value.to_f64());
        let q = q / q.norm();
        let (x, y, z, w) = (q.x, q.y, q.z, q.w);
        let at = pose.translation.map(|value| value.to_f64());
        Matrix4::new(
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
            at.x,
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
            at.y,
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
            at.z,
            0.0,
            0.0,
            0.0,
            1.0,
        )
    }

    /// What undoes the matrix of a pose: its turn mirrored, and its shift
    /// turned back.
    fn undone(matrix: &Matrix4<f64>) -> Matrix4<f64> {
        let turn = matrix.fixed_view::<3, 3>(0, 0).transpose();
        let shift = -(turn * matrix.fixed_view::<3, 1>(0, 3));
        let mut undone = Matrix4::identity();
        undone.fixed_view_mut::<3, 3>(0, 0).copy_from(&turn);
        undone.fixed_view_mut::<3, 1>(0, 3).copy_from(&shift);
        undone
    }

    #[test]
    fn a_step_is_what_the_matrices_give() {
        /// A frame as the test knows it.
        struct Known {
            id: FrameId,
            /// Itself and all that it hangs from, but the world.
            way: Vec<usize>,
            /// The matrix of its pose in its parent, and how far off it is.
            step: Matrix4<f64>,
            far: f64,
        }
        fn check<T: Float>() {
            let mut rng = Rng::new(4);
            let mut longest = 0;
            for _ in 0..10 {
                let mut tree = FrameTree::<T>::new();
                let mut known = vec![Known {
                    id: WORLD,
                    way: vec![],
                    step: Matrix4::identity(),
                    far: 0.0,
                }];
                for i in 1..40 {
                    // From one of the last few, so that long chains come up.
                    let parent = &known[i - 1 - rng.below(4.min(i as u64)) as usize];
                    let at = somewhere(&mut rng, 1.0);
                    let name = alloc::format!("frame {i}");
                    let id = tree.add(parent.id, &name, at).unwrap();
                    known.push(Known {
                        id,
                        way: parent.way.iter().copied().chain([i]).collect(),
                        step: matrix(&at),
                        far: at.translation.norm().to_f64(),
                    });
                }
                for a in &known {
                    for b in &known {
                        // Down to each from the last frame on both ways.
                        let down = |to: &Known, other: &Known| {
                            let way = to.way.iter().filter(|frame| !other.way.contains(frame));
                            way.fold((Matrix4::identity(), 0, 0.0), |(so_far, steps, far), &i| {
                                (so_far * known[i].step, steps + 1, far + known[i].far)
                            })
                        };
                        let ((to_a, up, back), (to_b, on, ahead)) = (down(a, b), down(b, a));
                        let off = matrix(&tree.between(a.id, b.id).unwrap()) - undone(&to_a) * to_b;
                        // A rounding is half of what the type calls epsilon.
                        let allowed = 8.0 * T::default_epsilon().to_f64() * f64::from(up + on);
                        let shift =
                            off.fixed_view::<3, 1>(0, 3).norm() / (back + ahead).larger(1.0);
                        let turn = off.fixed_view::<3, 3>(0, 0).norm();
                        assert!(
                            turn <= allowed && shift <= allowed,
                            "{turn} and {shift} off over {up} and {on} steps"
                        );
                        longest = longest.max(up + on);
                    }
                }
            }
            assert!(longest > 20, "only {longest} steps");
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_step_on_a_robot_is_the_same_wherever_the_robot_is() {
        fn check<T: Float>() {
            for seed in 0..100 {
                let on_the_robot = |far| {
                    let at = somewhere(&mut Rng::new(seed), far);
                    let (tree, frames) = rover::<T>(at, &mut Rng::new(seed + 1));
                    frames.map(|a| frames.map(|b| tree.between(a, b).unwrap()))
                };
                assert_eq!(on_the_robot(0.0), on_the_robot(1e5));
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_child_is_exactly_where_it_was_put() {
        fn check<T: Float>() {
            let mut rng = Rng::new(9);
            let at = somewhere(&mut rng, 10.0);
            let (mut tree, [rover, mast, camera, lidar]) = rover::<T>(at, &mut rng);
            assert_eq!(tree.between(WORLD, rover), Ok(at));
            assert_eq!(tree.between(rover, WORLD), Ok(at.inverse()));
            for frame in [WORLD, rover, mast, camera, lidar] {
                assert_eq!(tree.between(frame, frame), Ok(Transform3::identity()));
            }
            // It moves, and what hangs from it goes along.
            let (at, on) = (somewhere(&mut rng, 10.0), tree.between(rover, camera));
            tree.set(rover, at).unwrap();
            assert_eq!(tree.between(WORLD, rover), Ok(at));
            assert_eq!(tree.between(rover, camera), on);
            assert_eq!(tree.between(WORLD, camera), Ok(at * on.unwrap()));

            // Not even its last bit changes, as it would in one of a few
            // poses if the step began with a frame that is not turned.
            for _ in 0..200 {
                let at = somewhere(&mut rng, 10.0);
                tree.set(rover, at).unwrap();
                assert_eq!(tree.between(WORLD, rover), Ok(at));
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn what_does_not_fit_is_refused_and_changes_nothing() {
        fn check<T: Float>() {
            let (mut tree, [rover, ..]) = rover::<T>(Transform3::identity(), &mut Rng::new(1));
            // Two names a user could pick, which have the same number.
            let foot = "rover17/front_right_foot";
            let clash = tree.add(rover, foot, Transform3::identity()).unwrap();
            let before = tree.clone();

            let at = Transform3::from_translation(T::one(), T::zero(), T::zero());
            let nowhere = FrameId::named("nowhere");
            let unknown = Error::UnknownFrame { frame: nowhere };
            let placed = |frame| Error::FrameAlreadyPlaced { frame };
            for (parent, name, why) in [
                (nowhere, "new", unknown),
                (rover, "rover/lidar", placed(FrameId::named("rover/lidar"))),
                // Hanging it elsewhere is no different, nor from itself.
                (WORLD, "rover/lidar", placed(FrameId::named("rover/lidar"))),
                (rover, "rover", placed(rover)),
                (rover, "world", placed(WORLD)),
                (
                    rover,
                    "rover1116/rear_right_calf",
                    Error::FrameNameClash { frame: clash },
                ),
            ] {
                assert_eq!(tree.add(parent, name, at), Err(why));
            }
            assert_eq!(tree.set(nowhere, at), Err(unknown));
            assert_eq!(tree.set(WORLD, at), Err(Error::WorldIsFixed));
            assert_eq!(tree.between(nowhere, rover), Err(unknown));
            assert_eq!(tree.between(rover, nowhere), Err(unknown));
            assert_eq!(tree.between(nowhere, nowhere), Err(unknown));

            let mut part = |pose| match (tree.add(rover, "new", pose), tree.set(rover, pose)) {
                (Err(Error::NotFinite { part, place, .. }), Err(Error::NotFinite { .. })) => {
                    (part, place)
                }
                other => panic!("{other:?}"),
            };
            let mut lost = at;
            lost.translation.y = T::zero() / T::zero();
            assert_eq!(part(lost), ("translation", 2));
            lost.translation.y = T::INFINITY;
            assert_eq!(part(lost), ("translation", 2));
            let turn = nalgebra::Quaternion::new(T::INFINITY, T::zero(), T::zero(), T::zero());
            lost.rotation = Rotation::new_unchecked(turn);
            assert_eq!(part(lost), ("rotation", 4));

            assert_eq!(tree, before);
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn the_frames_are_listed_as_they_were_added() {
        let (tree, [rover, _, _, lidar]) = rover::<f64>(Transform3::identity(), &mut Rng::new(1));
        let names: Vec<_> = tree
            .iter()
            .map(|(parent, name, _)| (parent, name))
            .collect();
        let wanted = [
            ("world", "rover"),
            ("rover", "rover/mast"),
            ("rover/mast", "rover/camera"),
            ("rover", "rover/lidar"),
        ];
        assert_eq!(names, wanted);
        let (_, _, at) = tree.iter().last().unwrap();
        assert_eq!(tree.between(rover, lidar), Ok(*at));

        // What is listed is what `add` takes.
        let mut again = FrameTree::default();
        assert_eq!(again.iter().count(), 0);
        for (parent, name, at) in tree.iter() {
            again.add(FrameId::named(parent), name, *at).unwrap();
        }
        assert_eq!(again, tree);
    }

    #[test]
    fn a_tree_in_the_other_type_has_the_same_frames() {
        let mut rng = Rng::new(2);
        let at = somewhere(&mut rng, 10.0);
        let (double, frames) = rover::<f64>(at, &mut rng);
        let single = double.cast::<f32>();
        assert_eq!(single.cast::<f64>().cast::<f32>(), single);
        for a in frames {
            for b in frames {
                let off = double.between(a, b).unwrap().inverse()
                    * single.between(a, b).unwrap().cast::<f64>();
                assert!(off.translation.norm() < 1e-6 && off.rotation.angle() < 1e-6);
            }
        }
    }
}
