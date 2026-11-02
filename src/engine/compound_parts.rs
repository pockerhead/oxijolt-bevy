//! The parts a compound geometry is built from, and the one builder that turns a list of parts into
//! a [`CompoundRevision`].
//!
//! The ECS build and the engine's inline remainder of a partial detach batch both build through
//! [`CompoundRevision::from_parts`], so the same parts in the same order give the same child order,
//! the same `user_data` and the same slot table on either side.

use std::sync::Arc;

use oxijolt::{CompoundChild, Quat, Shape, ShapeError, Vec3};

use super::compounds::CompoundRevision;

/// One child of a compound: its collider owner, its shape (already scaled) and its pose in the
/// compound frame (meters).
#[derive(Clone, Debug)]
pub(crate) struct CompoundPart {
    /// The owner word of the child's collider; it goes into the revision's slot table.
    pub(crate) owner: u64,
    /// The child's shape, with the collider's scale already applied.
    pub(crate) shape: Arc<Shape>,
    /// The child's position in the compound frame, meters.
    pub(crate) position: Vec3,
    /// The child's rotation in the compound frame.
    pub(crate) rotation: Quat,
}

impl CompoundRevision {
    /// The compound of `parts` in the given order as revision `revision`: child `i` has
    /// `user_data == i` and slot `i` is its owner.
    ///
    /// Errors: `InvalidValue` for more than `u32::MAX` children, and every error of
    /// `Shape::new_compound` (an empty list, an invalid pose, extents beyond the limit).
    pub(crate) fn from_parts<'a>(
        parts: impl IntoIterator<Item = &'a CompoundPart>,
        revision: u64,
    ) -> Result<Arc<Self>, ShapeError> {
        let parts: Vec<&CompoundPart> = parts.into_iter().collect();
        let children = parts
            .iter()
            .enumerate()
            .map(|(slot, part)| {
                Ok(CompoundChild {
                    shape: &part.shape,
                    position: part.position,
                    rotation: part.rotation,
                    user_data: u32::try_from(slot)
                        .map_err(|_| ShapeError::InvalidValue("too many compound children"))?,
                })
            })
            .collect::<Result<Vec<_>, ShapeError>>()?;
        let shape = Shape::new_compound(&children)?;
        Ok(Arc::new(Self {
            revision,
            shape: Arc::new(shape),
            slots: parts.iter().map(|part| part.owner).collect(),
        }))
    }
}
