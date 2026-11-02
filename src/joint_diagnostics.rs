//! Typed joint diagnostics: creation and removal failures, orphans and unsupported live edits.

use std::error::Error;
use std::fmt;

use bevy::ecs::entity::Entity;
use bevy::ecs::message::Message;
use oxijolt::{AnyConstraintId, ConstraintError, ConstraintType};

/// Why a joint could not be created.
///
/// ```
/// use oxijolt_bevy::JointCreationError;
///
/// let error = JointCreationError::SeveralKinds;
/// assert_eq!(error.to_string(), "the entity has more than one joint component");
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum JointCreationError {
    /// oxijolt refused the joint, for example
    /// [`ConstraintError::NotDynamic`] for a gear, rack and pinion or pulley with a static or
    /// kinematic body, or [`ConstraintError::InvalidValue`] for settings out of range.
    Native(ConstraintError),
    /// A body entity of the joint has no live native body (no body yet, failed, removed, or not
    /// an entity with a [`RigidBody`](crate::RigidBody)). Retried once it has one.
    MissingBody {
        /// The body entity.
        entity: Entity,
    },
    /// A reference entity of a coupling has no live native joint. Retried once it has one.
    MissingReference {
        /// The referenced joint entity.
        entity: Entity,
    },
    /// A reference of a coupling is a joint of the wrong kind: a gear needs two hinges, a rack and
    /// pinion a hinge and a slider.
    WrongReferenceKind {
        /// The referenced joint entity.
        entity: Entity,
        /// The kind that joint has.
        kind: ConstraintType,
    },
    /// The entity has more than one joint component; one entity holds one joint.
    SeveralKinds,
    /// The entity got its joint component before the plugin was added, so it has no spawn order.
    MissingSpawnOrder,
}

impl fmt::Display for JointCreationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Native(error) => write!(f, "oxijolt refused the joint: {error}"),
            Self::MissingBody { entity } => write!(f, "body entity {entity} has no live body"),
            Self::MissingReference { entity } => {
                write!(f, "referenced joint entity {entity} has no live joint")
            }
            Self::WrongReferenceKind { entity, kind } => write!(
                f,
                "referenced joint entity {entity} holds a {kind:?} joint of the wrong kind"
            ),
            Self::SeveralKinds => write!(f, "the entity has more than one joint component"),
            Self::MissingSpawnOrder => write!(
                f,
                "the entity has no spawn order: add JoltPlugin before spawning joints"
            ),
        }
    }
}

impl Error for JointCreationError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Native(error) => Some(error),
            _ => None,
        }
    }
}

/// A joint could not be created. Written once per distinct set of creation inputs (the bodies and
/// references the entities resolve to, the spawn order and the `StableId`); the entity keeps its
/// component without a native joint and is retried after an input or the component changes.
///
/// ```
/// use bevy::ecs::message::Messages;
/// use bevy::prelude::*;
/// use bevy::time::TimeUpdateStrategy;
/// use oxijolt_bevy::oxijolt::PointConstraintSettings;
/// use oxijolt_bevy::{JointCreationError, JointCreationFailed, JoltPlugin, JoltSettings, PointJoint};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
///     .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
/// // Neither entity has a body.
/// let (a, b) = (app.world_mut().spawn_empty().id(), app.world_mut().spawn_empty().id());
/// let joint = app
///     .world_mut()
///     .spawn(PointJoint::new(a, b, PointConstraintSettings::default()))
///     .id();
/// app.update(); // the first update only starts the clock
/// app.update(); // one fixed tick: creation fails
/// app.update(); // nothing changed: not reported again
///
/// let messages = app.world().resource::<Messages<JointCreationFailed>>();
/// let mut cursor = messages.get_cursor();
/// let failed: Vec<_> = cursor.read(messages).collect();
/// assert_eq!(failed.len(), 1);
/// assert_eq!(failed[0].entity, joint);
/// assert_eq!(failed[0].error, JointCreationError::MissingBody { entity: a });
/// # Ok(())
/// # }
/// ```
#[derive(Message, Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct JointCreationFailed {
    /// The entity whose joint was not created.
    pub entity: Entity,
    /// Why.
    pub error: JointCreationError,
}

/// A native joint removal that keeps failing. The joint stays native (and hidden) and its removal
/// is retried at every `Prepare`; listed in
/// [`JoltDiagnostics::joint_removal_failures`](crate::JoltDiagnostics::joint_removal_failures).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct JointRemovalFailure {
    /// The entity that owned the joint.
    pub entity: Entity,
    /// The joint that is still native.
    pub joint: AnyConstraintId,
    /// oxijolt's error, for example [`ConstraintError::UsedByConstraint`] when a coupling the plugin
    /// does not own references the joint.
    pub error: ConstraintError,
}

/// A native joint removal started failing. Written once when the failure first appears (or its
/// error changes); while it keeps failing it stays listed in
/// [`JoltDiagnostics::joint_removal_failures`](crate::JoltDiagnostics::joint_removal_failures).
#[derive(Message, Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct JointRemovalFailed {
    /// The entity that owned the joint.
    pub entity: Entity,
    /// The joint that is still native.
    pub joint: AnyConstraintId,
    /// oxijolt's error.
    pub error: ConstraintError,
}

/// A joint was removed natively because a body it uses or a joint it references went, not because
/// its own component was removed or its entity despawned.
///
/// Written exactly once per removed joint, by the `Prepare` whose native removal of it succeeded
/// (a removal blocked by a native object the plugin does not own waits, and the joint keeps its
/// place until then). The entity keeps its joint component and gets [`JointDisabled`], so it is not
/// recreated against whatever its body entities hold next; remove `JointDisabled` to try a new
/// creation.
///
/// [`JointDisabled`]: crate::JointDisabled
#[derive(Message, Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct JointOrphaned {
    /// The entity of the joint.
    pub entity: Entity,
    /// The removed native joint.
    pub joint: AnyConstraintId,
}

/// The joint component of an entity whose native joint is live was changed; the native joint
/// does not follow.
///
/// Joint settings and body entities are read at creation only, and the native joint is never
/// rebuilt behind the user's back (that would change its id and reset its solver state). Written
/// once per change by the next fixed tick's `Prepare`: writing the same value again is not
/// reported, a further different value is. The joint keeps its id and handle. Toggling
/// [`JointDisabled`](crate::JointDisabled) is not a change. Remove the component and add it again
/// for a joint with the new values.
#[derive(Message, Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct JointLiveChangeUnsupported {
    /// The entity of the joint.
    pub entity: Entity,
    /// The live native joint, unchanged.
    pub joint: AnyConstraintId,
    /// The joint kind.
    pub kind: ConstraintType,
}
