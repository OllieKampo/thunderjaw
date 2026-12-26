use crate::{Error, Result, Time};
#[cfg(feature = "alloc")]
use crate::{Float, Transform3};
#[cfg(feature = "alloc")]
use alloc::{collections::BTreeMap, string::String};

/// A frame's name as a small number. The number is a hash of the name, so `"world"` is the
/// same frame in every tree, log and process, with no registry and nothing to allocate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct FrameId(u32);

impl FrameId {
    pub const WORLD: Self = Self::named("world");
    pub const fn as_u32(self) -> u32 { self.0 }

    /// FNV-1a, which can run at compile time.
    pub const fn named(name: &str) -> Self {
        let bytes = name.as_bytes();
        let mut hash: u32 = 0x811c_9dc5;
        let mut i = 0;
        while i < bytes.len() {
            hash = (hash ^ bytes[i] as u32).wrapping_mul(0x0100_0193);
            i += 1;
        }
        Self(hash)
    }
}

/// A value with the instant it was measured and the frame it is given in.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Stamped<V> {
    pub time: Time,
    pub frame: FrameId,
    pub value: V,
}

/// A transform that knows which two frames it joins.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Framed<X> {
    pub parent: FrameId,
    pub child: FrameId,
    pub transform: X,
}

impl<X: core::ops::Mul<Output = X>> Framed<X> {
    /// Chains two transforms, and refuses a pair that does not meet at one frame.
    pub fn then(self, next: Self) -> Result<Self> {
        if self.child != next.parent {
            return Err(Error::FramesDoNotChain { expected: self.child, found: next.parent });
        }
        Ok(Self {
            parent: self.parent,
            child: next.child,
            transform: self.transform * next.transform,
        })
    }
}

/// Every frame of a robot and its world, each hung from one parent.
#[cfg(feature = "alloc")]
#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct FrameTree<T: Float = f64> {
    nodes: BTreeMap<FrameId, Node<T>>, // ordered, so a walk repeats exactly
}

#[cfg(feature = "alloc")]
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
struct Node<T: Float> {
    name: String,
    parent: FrameId,
    parent_to_child: Transform3<T>,
}

#[cfg(feature = "alloc")]
impl<T: Float> FrameTree<T> {
    pub fn new() -> Self {
        Self { nodes: BTreeMap::new() }
    }

    /// Hangs a new frame from `parent`: a lidar from its robot's body, say.
    pub fn add(&mut self, parent: FrameId, name: &str, at: Transform3<T>) -> Result<FrameId> {
        let id = FrameId::named(name);
        match self.nodes.get(&id) {
            Some(node) if node.name != name => return Err(Error::FrameNameClash(id)),
            Some(_) => return Err(Error::FrameAlreadyPlaced(id)),
            None if id == parent || id == FrameId::WORLD => {
                return Err(Error::FrameAlreadyPlaced(id));
            }
            None => {}
        }
        if parent != FrameId::WORLD && !self.nodes.contains_key(&parent) {
            return Err(Error::UnknownFrame(parent));
        }
        self.nodes.insert(id, Node { name: name.into(), parent, parent_to_child: at });
        Ok(id)
    }

    /// Moves a frame, such as the body after each step.
    pub fn set(&mut self, frame: FrameId, parent_to_child: Transform3<T>) -> Result<()> {
        let node = self.nodes.get_mut(&frame).ok_or(Error::UnknownFrame(frame))?;
        node.parent_to_child = parent_to_child;
        Ok(())
    }

    /// Every frame: its name, its parent's, and the step from the parent to it.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &str, &Transform3<T>)> {
        self.nodes.values().map(|node| {
            let parent = self.nodes.get(&node.parent).map_or("world", |parent| &parent.name);
            (&*node.name, parent, &node.parent_to_child)
        })
    }

    /// The step between any two frames: up to the world from one, and down to the other.
    pub fn between(&self, parent: FrameId, child: FrameId) -> Result<Transform3<T>> {
        Ok(self.world_to(parent)?.inverse() * self.world_to(child)?)
    }

    fn world_to(&self, frame: FrameId) -> Result<Transform3<T>> {
        let (mut frame, mut found) = (frame, Transform3::identity());
        while frame != FrameId::WORLD {
            let node = self.nodes.get(&frame).ok_or(Error::UnknownFrame(frame))?;
            found = node.parent_to_child * found;
            frame = node.parent;
        }
        Ok(found)
    }
}
