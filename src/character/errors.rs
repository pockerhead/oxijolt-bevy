//! The typed failures of characters and the messages that carry them.

use std::fmt;

use bevy::ecs::entity::Entity;
use bevy::ecs::message::Message;
use bevy::math::Vec3;
use oxijolt::{CharacterError, CharacterId};

/// A [`CharacterController`](crate::CharacterController) entity got no native character, written in
/// [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare). Reported once per distinct
/// creation inputs (controller, collider, `Transform`, parent, `RigidBody`, `StableId`); changing
/// one of them retries the creation.
#[derive(Message, Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct CharacterCreationFailed {
    /// The entity whose character was not created.
    pub entity: Entity,
    /// Why.
    pub error: CharacterCreationError,
}

/// Why a character could not be created, or, for [`HasRigidBody`](Self::HasRigidBody), why a live
/// one was removed.
///
/// ```
/// use oxijolt_bevy::CharacterCreationError;
///
/// let error = CharacterCreationError::NotRoot;
/// assert_eq!(error.to_string(), "a character must be a root entity (it has a ChildOf)");
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum CharacterCreationError {
    /// The entity has no [`Collider`](crate::Collider): a character takes its shape from it.
    MissingCollider,
    /// The collider is a convex hull. Characters use primitive colliders only (capsule, sphere,
    /// cuboid, cylinder).
    UnsupportedCollider,
    /// `Transform.scale` is not exactly `Vec3::ONE`; the payload is the scale.
    UnsupportedScale(Vec3),
    /// The entity has a parent (`ChildOf`); characters must be root entities.
    NotRoot,
    /// The entity also has a [`RigidBody`](crate::RigidBody). The body wins: it gets its native
    /// body, and a live character of the entity is removed at the same `Prepare`. Removing
    /// `RigidBody` retries the character.
    HasRigidBody,
    /// The entity has no `Transform` (it was removed before the character was created).
    MissingTransform,
    /// The entity got its components before the plugin was added, so it has no spawn order.
    MissingSpawnOrder,
    /// oxijolt refused the character: a setting out of range
    /// ([`CharacterError::InvalidValue`]), a full world for the inner body
    /// ([`CharacterError::TooManyBodies`]), or no character ids left.
    Native(CharacterError),
}

impl fmt::Display for CharacterCreationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingCollider => f.write_str("a character takes its shape from a Collider"),
            Self::UnsupportedCollider => {
                f.write_str("a character needs a primitive collider, not a convex hull")
            }
            Self::UnsupportedScale(scale) => write!(
                f,
                "a character's Transform scale must be exactly ONE, got {scale}"
            ),
            Self::NotRoot => f.write_str("a character must be a root entity (it has a ChildOf)"),
            Self::HasRigidBody => f.write_str("the entity is a rigid body, not a character"),
            Self::MissingTransform => f.write_str("a character is created from its Transform"),
            Self::MissingSpawnOrder => f.write_str(
                "the entity has no spawn order: add JoltPlugin before spawning characters",
            ),
            Self::Native(error) => write!(f, "oxijolt refused the character: {error}"),
        }
    }
}

impl std::error::Error for CharacterCreationError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Native(error) => Some(error),
            _ => None,
        }
    }
}

/// oxijolt refused an input to a live character; the character keeps its state.
#[derive(Message, Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct CharacterInputRejected {
    /// The character's entity.
    pub entity: Entity,
    /// Which input, and oxijolt's error.
    pub error: CharacterInputError,
}

/// Which input of a live character oxijolt refused.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum CharacterInputError {
    /// The [`CharacterVelocity`](crate::CharacterVelocity).
    Velocity(CharacterError),
    /// A new pose (`Transform` or [`Teleport`](crate::Teleport)).
    Teleport(CharacterError),
    /// The penetration recovery speed of the controller.
    PenetrationRecoverySpeed(CharacterError),
    /// The update or contact refresh: its [`CharacterUpdateSettings`](crate::CharacterUpdateSettings),
    /// the [`CharacterFilter`](crate::CharacterFilter) (an object layer the world does not have
    /// gives [`CharacterError::Query`]), or the weight impulse of mass, gravity and timestep.
    Update(CharacterError),
    /// A setting of the [`CharacterController`](crate::CharacterController) applied live, or a new
    /// [`Collider`](crate::Collider), that oxijolt refused: a value out of range
    /// ([`CharacterError::InvalidValue`], for a collider also a shape the inner body cannot take)
    /// or, for a collider, the [`CharacterFilter`](crate::CharacterFilter)
    /// ([`CharacterError::Query`]). The character keeps the value it has. Reported once per value;
    /// a collider refused for its filter is retried once the filter changes.
    Setting(CharacterChange, CharacterError),
    /// The new [`Collider`](crate::Collider) penetrates something deeper than 1.5 times the
    /// world's penetration slop at the character's pose. The character keeps its shape (and its
    /// shape offset, if that changed with the collider); the change is retried on every tick the
    /// character is not held, and lands once there is room. Reported once per collider.
    ColliderDidNotFit,
}

impl fmt::Display for CharacterInputError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Velocity(error) => write!(f, "velocity refused: {error}"),
            Self::Teleport(error) => write!(f, "pose refused: {error}"),
            Self::PenetrationRecoverySpeed(error) => {
                write!(f, "penetration recovery speed refused: {error}")
            }
            Self::Update(error) => write!(f, "update refused: {error}"),
            Self::Setting(change, error) => write!(f, "{change:?} refused: {error}"),
            Self::ColliderDidNotFit => f.write_str(
                "the new collider does not fit at the character's pose; the old shape is kept",
            ),
        }
    }
}

impl std::error::Error for CharacterInputError {}

/// A change to a live character that Jolt cannot apply; the character keeps its creation value.
/// Remove [`CharacterController`](crate::CharacterController) and add it again for a new character.
///
/// Reported for the creation-only settings (`PredictiveContactDistance`, `CharacterPadding`,
/// `CollisionTolerance`, `BackFaceCollision`, `MaxCollisionIterations`, `MaxConstraintIterations`,
/// `MinTimeRemaining`, `InnerBody`), a convex hull [`Collider`](crate::Collider), a scale other
/// than `Vec3::ONE`, and the entries into a hold (`Parent`, `TransformRemoved`,
/// `ColliderRemoved`). The other settings and primitive colliders are applied live; their
/// refusals are [`CharacterInputError::Setting`] and [`CharacterInputError::ColliderDidNotFit`].
#[derive(Message, Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct CharacterLiveChangeUnsupported {
    /// The character's entity.
    pub entity: Entity,
    /// The native character.
    pub character: CharacterId,
    /// What changed.
    pub change: CharacterChange,
}

/// What changed on a live character. One variant per field of
/// [`CharacterController`](crate::CharacterController) except the penetration recovery speed, plus
/// the collider and the inputs a character cannot follow.
///
/// [`CharacterLiveChangeUnsupported`] carries the creation-only fields, a hull `Collider`,
/// `Scale` and the holds. `MaxSlopeAngle`, `Mass`, `MaxStrength`, `ShapeOffset`,
/// `EnhancedInternalEdgeRemoval`, `MaxNumHits`, `HitReductionCosMaxAngle`, `SupportingVolume`
/// and a primitive `Collider` are applied live: they only name a refused change inside
/// [`CharacterInputError::Setting`].
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum CharacterChange {
    /// `max_slope_angle`.
    MaxSlopeAngle,
    /// `mass`.
    Mass,
    /// `max_strength`.
    MaxStrength,
    /// `shape_offset`.
    ShapeOffset,
    /// `predictive_contact_distance`.
    PredictiveContactDistance,
    /// `character_padding`.
    CharacterPadding,
    /// `collision_tolerance`.
    CollisionTolerance,
    /// `back_face_collision`.
    BackFaceCollision,
    /// `enhanced_internal_edge_removal`.
    EnhancedInternalEdgeRemoval,
    /// `max_num_hits`.
    MaxNumHits,
    /// `hit_reduction_cos_max_angle`.
    HitReductionCosMaxAngle,
    /// `max_collision_iterations`.
    MaxCollisionIterations,
    /// `max_constraint_iterations`.
    MaxConstraintIterations,
    /// `min_time_remaining`.
    MinTimeRemaining,
    /// `supporting_volume`.
    SupportingVolume,
    /// `inner_body`.
    InnerBody,
    /// A new [`Collider`](crate::Collider).
    Collider,
    /// `Transform.scale` is not `Vec3::ONE`; the payload is the scale.
    Scale(Vec3),
    /// The entity got a parent: the character is held until `ChildOf` is removed.
    Parent,
    /// `Transform` was removed: the character is held until it is back.
    TransformRemoved,
    /// `Collider` was removed: the character is held until one is back.
    ColliderRemoved,
}
