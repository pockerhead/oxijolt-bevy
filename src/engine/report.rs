//! Typed outcomes of a prepare and of the ownership check.

use std::time::Duration;

use oxijolt::{AnyConstraintId, BodyError, BodyId, ConstraintError, ConstraintType};
#[cfg(feature = "character")]
use oxijolt::{CharacterError, CharacterId};

#[cfg(feature = "character")]
use super::characters::CharacterReadback;

use super::compounds::{DetachBatchOutcome, DetachProfile, ShapeCommitOutcome};
use super::order::StableId;

/// Several objects of one creation batch share a stable identity. They were created in `SpawnSeq`
/// order, which is no promise across runs.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct DuplicateStableId {
    /// The shared identity.
    pub(crate) stable: StableId,
    /// The owner keys that use it, in `SpawnSeq` order.
    pub(crate) owners: Vec<u64>,
}

/// Why a queued object was not created. Nothing is registered or created natively on any of them.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum CreationError {
    /// Native body creation failed.
    Body(BodyError),
    /// Native constraint creation failed.
    Joint(ConstraintError),
    /// The owner key already has an object of this kind, live or still waiting for removal.
    OwnerTaken,
    /// The joint names a body owner that has no live body.
    MissingBody {
        /// The referenced body owner.
        owner: u64,
    },
    /// The coupling names a joint owner that has no live joint.
    MissingReference {
        /// The referenced joint owner.
        owner: u64,
    },
    /// The coupling names a joint of the wrong kind (a gear needs hinges, a rack and pinion a hinge
    /// and a slider).
    WrongReferenceKind {
        /// The referenced joint owner.
        owner: u64,
        /// The kind that joint has.
        kind: ConstraintType,
    },
}

/// The kind of request a creation outcome belongs to. One owner key can hold both a body and a
/// joint, and [`CreationError::OwnerTaken`] comes from both.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CreationObject {
    /// A body request.
    Body,
    /// A joint request.
    Joint,
}

/// A queued object that was not created. The request is consumed: there is no automatic retry.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CreationFailure {
    /// The owner key of the request.
    pub(crate) owner: u64,
    /// Whether the request was a body or a joint.
    pub(crate) object: CreationObject,
    /// Why it failed.
    pub(crate) error: CreationError,
}

/// A native object the engine owns.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum NativeObject {
    /// A rigid body.
    Body(BodyId),
    /// A constraint.
    Joint(AnyConstraintId),
}

/// The native error of a failed removal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum RemovalError {
    /// `remove_body` failed.
    Body(BodyError),
    /// `remove_constraint` failed.
    Joint(ConstraintError),
}

/// A native removal that failed. The ownership record is kept (waiting for removal) and the removal
/// is retried at every later prepare, which reports it again while it keeps failing.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RemovalFailure {
    /// The owner key of the object.
    pub(crate) owner: u64,
    /// The object that is still native.
    pub(crate) object: NativeObject,
    /// The native error.
    pub(crate) error: RemovalError,
}

/// A joint removed because the removal closure pulled it in (a body it uses or a joint it
/// references went), not because it was queued itself.
///
/// It is emitted only after the native removal succeeded. The ECS side turns it into the
/// `JointOrphaned` message, `JointDisabled` and a cleared handle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct JointOrphaned {
    /// The owner key of the joint.
    pub(crate) owner: u64,
    /// The removed native joint.
    pub(crate) joint: AnyConstraintId,
}

/// Why a removal could not be queued: the id names no record of this engine (stale sequence,
/// another world, never created, or already removed). A record already waiting for removal is
/// accepted again.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum QueueError {
    /// No record has this body id.
    UnknownBody(BodyId),
    /// No record has this constraint id.
    UnknownJoint(AnyConstraintId),
}

/// Why a queued character was not created. Nothing is registered; there is no automatic retry
/// except through a new request.
#[cfg(feature = "character")]
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum CharacterFailure {
    /// The owner key already has a character, live or still waiting for removal. No native call.
    OwnerTaken,
    /// Native creation failed.
    Native(CharacterError),
}

/// A character created by a prepare, read back right after its contact refresh.
#[cfg(feature = "character")]
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CreatedCharacter {
    pub(crate) owner: u64,
    pub(crate) id: CharacterId,
    pub(crate) readback: CharacterReadback,
    /// The refresh after creation failed (the filter): the character exists, its contacts are
    /// unknown until its next update.
    pub(crate) refresh_error: Option<CharacterError>,
}

/// What one prepare did. Every list is in execution order, which is the documented order: joint
/// removals (couplings, then other constraints, each ascending raw id), body removals (ascending raw
/// id), character removals (ascending raw id), body creations (ascending `(key, spawn)`), shape
/// commits and detach transactions (each ascending parent `(key, spawn)`), character creations
/// (ascending `(key, spawn)`), joint creations (non-couplings, then couplings, each ascending
/// `(key, spawn)`).
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct PrepareReport {
    /// Joints removed natively, with their owners.
    pub(crate) removed_joints: Vec<(u64, AnyConstraintId)>,
    /// Bodies removed natively, with their owners.
    pub(crate) removed_bodies: Vec<(u64, BodyId)>,
    /// Removed joints that were not queued themselves.
    pub(crate) orphaned_joints: Vec<JointOrphaned>,
    /// Native removals that failed and stay queued.
    pub(crate) removal_failures: Vec<RemovalFailure>,
    /// Bodies created natively, with their owners.
    pub(crate) created_bodies: Vec<(u64, BodyId)>,
    /// Joints created natively, with their owners.
    pub(crate) created_joints: Vec<(u64, AnyConstraintId)>,
    /// Queued objects that were not created.
    pub(crate) creation_failures: Vec<CreationFailure>,
    /// Stable identities shared within the body batch.
    pub(crate) duplicate_body_stable_ids: Vec<DuplicateStableId>,
    /// Stable identities shared within the joint batch.
    pub(crate) duplicate_joint_stable_ids: Vec<DuplicateStableId>,
    /// Whether any record is still waiting for removal after this prepare.
    pub(crate) pending_after: bool,
    /// The compound shape commits applied or refused.
    pub(crate) shape_commits: Vec<ShapeCommitOutcome>,
    /// The detach transactions run or refused, one per parent, each with one outcome per output.
    pub(crate) detach_batches: Vec<DetachBatchOutcome>,
    /// Where the detach transactions and the broad-phase optimization spent their time.
    pub(crate) detach_profile: DetachProfile,
    /// Where the body removals, the body batch and the broad-phase optimization spent their time.
    pub(crate) body_profile: BodyProfile,
    /// Characters created natively.
    #[cfg(feature = "character")]
    pub(crate) created_characters: Vec<CreatedCharacter>,
    /// Queued characters that were not created.
    #[cfg(feature = "character")]
    pub(crate) character_failures: Vec<(u64, CharacterFailure)>,
    /// Characters removed natively, with their owners.
    #[cfg(feature = "character")]
    pub(crate) removed_characters: Vec<(u64, CharacterId)>,
    /// Native character removals that failed and stay queued.
    #[cfg(feature = "character")]
    pub(crate) character_removal_failures: Vec<(u64, CharacterId, CharacterError)>,
    /// Stable identities shared within the character batch.
    #[cfg(feature = "character")]
    pub(crate) duplicate_character_stable_ids: Vec<DuplicateStableId>,
}

/// Where one prepare spent its time on bodies outside detach transactions, for profiling.
/// Wall-clock durations: they differ between runs and carry no physics state.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct BodyProfile {
    /// The bodies removed natively.
    pub(crate) removed: u32,
    /// The body removal loop.
    pub(crate) remove: Duration,
    /// The bodies of the body batch created natively (leaf and compound root bodies), detached
    /// and then added in one batch.
    pub(crate) created: u32,
    /// Detached creation of the body batch and its one `add_bodies`.
    pub(crate) create: Duration,
    /// Every native body the prepare created, detach outputs included.
    pub(crate) created_native: u32,
    /// Whether the prepare optimized the broad phase.
    pub(crate) optimized: bool,
    /// The broad-phase optimization.
    pub(crate) optimize: Duration,
    /// The native calls of the body batch: its detached creations and its one `add_bodies`.
    pub(crate) create_native: Duration,
    /// The native removal calls: the one `remove_bodies`, and the per-body fallback when refused.
    pub(crate) remove_native: Duration,
    /// The removal closure of the queued bodies and joints.
    pub(crate) closure: Duration,
    /// The compound shape commits.
    pub(crate) commit: Duration,
}

/// The ownership tables compared with the native world. Every list is ascending by raw id.
///
/// The orphan law reads this report. A removal blocked by a native object the engine does not own
/// stays pending by design: the owned record stays intact, but the blocker shows up as untracked, so
/// such a world is neither consistent nor settled; that is not a pass.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct OrphanReport {
    /// Native bodies with no record.
    pub(crate) untracked_bodies: Vec<BodyId>,
    /// Native constraints with no record.
    pub(crate) untracked_joints: Vec<AnyConstraintId>,
    /// Body records whose native body is gone.
    pub(crate) missing_bodies: Vec<(u64, BodyId)>,
    /// Joint records whose native constraint is gone.
    pub(crate) missing_joints: Vec<(u64, AnyConstraintId)>,
    /// Body records waiting for removal.
    pub(crate) pending_bodies: Vec<(u64, BodyId)>,
    /// Joint records waiting for removal.
    pub(crate) pending_joints: Vec<(u64, AnyConstraintId)>,
    /// Native characters with no record.
    #[cfg(feature = "character")]
    pub(crate) untracked_characters: Vec<CharacterId>,
    /// Character records whose native character is gone.
    #[cfg(feature = "character")]
    pub(crate) missing_characters: Vec<(u64, CharacterId)>,
    /// Character records waiting for removal.
    #[cfg(feature = "character")]
    pub(crate) pending_characters: Vec<(u64, CharacterId)>,
}

impl OrphanReport {
    /// Every native object has a record and every record has its native object.
    #[cfg_attr(
        not(test),
        expect(
            dead_code,
            reason = "read by the engine's own tests; the ECS side builds its own verdict"
        )
    )]
    pub(crate) fn is_consistent(&self) -> bool {
        self.untracked_bodies.is_empty()
            && self.untracked_joints.is_empty()
            && self.missing_bodies.is_empty()
            && self.missing_joints.is_empty()
            && self.characters_consistent()
    }

    /// No untracked character and no record without its native character.
    #[cfg(feature = "character")]
    #[cfg_attr(not(test), expect(dead_code, reason = "read by `is_consistent`"))]
    fn characters_consistent(&self) -> bool {
        self.untracked_characters.is_empty() && self.missing_characters.is_empty()
    }

    #[cfg(not(feature = "character"))]
    #[cfg_attr(not(test), expect(dead_code, reason = "read by `is_consistent`"))]
    fn characters_consistent(&self) -> bool {
        true
    }

    /// No character record waits for removal.
    #[cfg(feature = "character")]
    #[cfg_attr(not(test), expect(dead_code, reason = "read by `is_settled`"))]
    fn characters_settled(&self) -> bool {
        self.pending_characters.is_empty()
    }

    #[cfg(not(feature = "character"))]
    #[cfg_attr(not(test), expect(dead_code, reason = "read by `is_settled`"))]
    fn characters_settled(&self) -> bool {
        true
    }

    /// Consistent, and no record is waiting for removal: the state right after a prepare whose
    /// removals all succeeded.
    #[cfg_attr(
        not(test),
        expect(
            dead_code,
            reason = "read by the engine's own tests; the ECS side builds its own verdict"
        )
    )]
    pub(crate) fn is_settled(&self) -> bool {
        self.is_consistent()
            && self.pending_bodies.is_empty()
            && self.pending_joints.is_empty()
            && self.characters_settled()
    }
}
