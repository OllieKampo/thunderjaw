//! A frame tree as it is written to a file or a message: a list of frames,
//! each by its name. Reading adds them one after another, so what the tree
//! refuses is refused here as well, and nothing can hang from itself.

use super::{FrameId, FrameTree};
use crate::transform::stored;
use crate::{Error, Float, Result, Transform3};
use alloc::{format, string::String, vec::Vec};
use serde::{Deserialize, Serialize, Serializer};

// Some formats write the name of a type, so both have the same.
#[derive(Serialize)]
#[serde(bound = "", rename = "Frame")]
struct Written<'a, T: Float> {
    parent: &'a str,
    name: &'a str,
    parent_to_child: &'a Transform3<T>,
}

#[derive(Deserialize)]
#[serde(bound = "", rename = "Frame")]
pub struct Read<T: Float> {
    parent: String,
    name: String,
    /// Not checked yet, so that the message can say which frame it is of.
    parent_to_child: stored::Transform3<T>,
}

impl<T: Float> Serialize for FrameTree<T> {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.collect_seq(self.iter().map(|(parent, name, parent_to_child)| Written {
            parent,
            name,
            parent_to_child,
        }))
    }
}

impl<T: Float> TryFrom<Vec<Read<T>>> for FrameTree<T> {
    type Error = String;

    fn try_from(frames: Vec<Read<T>>) -> Result<Self, String> {
        let mut tree = Self::new();
        for frame in frames {
            let (parent, name) = (frame.parent, frame.name);
            // `add` only sees the parent's number, which another frame may
            // have. Here the name is known as well.
            let id = FrameId::named(&parent);
            let added = match tree.name(id) {
                Some(other) if other != parent => Err(Error::FrameNameClash { frame: id }),
                _ => Transform3::try_from(frame.parent_to_child)
                    .and_then(|pose| tree.add(id, &name, pose)),
            };
            added.map_err(|why| format!("frame `{name}`, which hangs from `{parent}`: {why}"))?;
        }
        Ok(tree)
    }
}
