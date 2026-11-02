//! Crate-private joint state on entities and the hooks that keep it in step with the engine.

use bevy::ecs::component::Component;
use bevy::ecs::lifecycle::HookContext;
use bevy::ecs::world::DeferredWorld;
use bevy::log::error;
use oxijolt::{AnyConstraintId, ConstraintType};

use crate::breakables::{BreakableJoint, BreakableJointError};
use crate::engine::{Engine, SolverValues};
use crate::joints::JointAuthoring;
use crate::ownership::assign_spawn_seq;
use crate::resource::JoltWorld;

/// The native joint an entity owns. Inserted only by `Prepare`, right after the native creation.
///
/// Removing it (directly, through the joint component's removal, or by despawn) queues the native
/// removal for the next `Prepare` and hides the joint at once. A joint the removal closure took
/// keeps its handle until its native removal succeeded; `Prepare` then clears it as an orphan.
#[derive(Component, Debug)]
#[component(on_remove = joint_handle_removed, clone_behavior = Ignore)]
pub(crate) struct JointHandle(pub(crate) AnyConstraintId);

/// The value cache of one live joint: the native enabled state last applied and the authoring
/// value last seen, so a toggle is applied once and a live edit reported once per change.
#[derive(Component, Debug)]
#[component(clone_behavior = Ignore)]
pub(crate) struct JointSync {
    pub(crate) enabled: bool,
    pub(crate) authored: JointAuthoring,
}

/// The breakable state `Prepare` last applied for one entity with [`BreakableJoint`]: the native
/// joint it registered, the value it saw, and what came of it, so each value is handled and
/// reported once.
#[derive(Component, Clone, Copy, Debug)]
#[component(clone_behavior = Ignore)]
pub(crate) struct BreakableSync {
    pub(crate) joint: Option<AnyConstraintId>,
    pub(crate) authored: BreakableJoint,
    pub(crate) outcome: BreakableOutcome,
}

impl BreakableSync {
    /// Value equality with bit-equal floats.
    pub(crate) fn same(&self, other: &Self) -> bool {
        self.joint == other.joint
            && self.authored.same_bits(&other.authored)
            && self.outcome.same(&other.outcome)
    }
}

/// What `Prepare` did with a [`BreakableJoint`] value.
#[derive(Clone, Copy, Debug)]
pub(crate) enum BreakableOutcome {
    /// Registered for the joint in [`BreakableSync::joint`].
    Registered,
    /// The value is invalid.
    Rejected(BreakableJointError),
    /// The entity holds a joint kind that cannot break.
    Unsupported(ConstraintType),
    /// No native fixed joint yet (or several kinds); retried every `Prepare`.
    Waiting,
}

impl BreakableOutcome {
    /// Equality by variant and kind; a rejection's error follows from the value, so its payload is
    /// not compared (it may be NaN).
    pub(crate) fn same(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Registered, Self::Registered)
            | (Self::Rejected(_), Self::Rejected(_))
            | (Self::Waiting, Self::Waiting) => true,
            (Self::Unsupported(a), Self::Unsupported(b)) => a == b,
            _ => false,
        }
    }
}

/// The solver values of one native joint: the values it had after creation (`baseline`, read before
/// the plugin's first write to it) and the values last applied.
#[derive(Component, Clone, Copy, Debug)]
#[component(clone_behavior = Ignore)]
pub(crate) struct JointSolverSync {
    pub(crate) joint: AnyConstraintId,
    pub(crate) baseline: SolverValues,
    pub(crate) applied: SolverValues,
}

/// The creation inputs of a joint creation that failed or was rejected, so it is retried only
/// after they change.
#[derive(Component, Debug)]
#[component(storage = "SparseSet", clone_behavior = Ignore)]
pub(crate) struct JointRejected(pub(crate) JointAttemptInputs);

/// What a joint creation depends on besides its authoring component.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct JointAttemptInputs {
    pub(crate) stable: Option<u64>,
    pub(crate) has_order: bool,
    /// The raw ids of the live bodies the body entities resolve to.
    pub(crate) bodies: [Option<u32>; 2],
    /// The raw ids of the live joints the reference entities resolve to.
    pub(crate) references: [Option<u32>; 2],
}

impl JointAttemptInputs {
    /// The inputs of an attempt as the engine resolves its entities now.
    pub(crate) fn resolve(
        engine: &Engine,
        stable: Option<u64>,
        has_order: bool,
        authoring: Option<&JointAuthoring>,
    ) -> Self {
        let (bodies, references) = authoring.map_or(([None, None], [None, None]), |authoring| {
            (
                authoring
                    .bodies()
                    .map(|entity| engine.body_of(entity.to_bits()).map(|id| id.to_raw())),
                authoring.references().map(|entity| {
                    entity
                        .and_then(|entity| engine.joint_of(entity.to_bits()).map(|id| id.to_raw()))
                }),
            )
        });
        Self {
            stable,
            has_order,
            bodies,
            references,
        }
    }
}

/// `on_add` of each joint kind. `on_add` fires only when that kind was absent, so a handle the
/// entity holds belongs to another kind: dropping it removes that joint (one kind per entity).
pub(crate) fn joint_added(mut world: DeferredWorld, ctx: HookContext) {
    assign_spawn_seq(&mut world, ctx.entity);
    world
        .commands()
        .entity(ctx.entity)
        .try_remove::<(JointHandle, JointSync, JointRejected)>();
}

/// `on_remove` of each joint kind: the native joint goes with it, and a later re-add is a fresh
/// attempt.
pub(crate) fn joint_removed(mut world: DeferredWorld, ctx: HookContext) {
    world
        .commands()
        .entity(ctx.entity)
        .try_remove::<(JointHandle, JointSync, JointRejected)>();
}

/// `on_remove` of `JointHandle`: queues the native removal and hides the joint at once. The handle
/// is still readable here. A record that is already gone is the orphan path: `Prepare` clears the
/// handle after the native removal.
fn joint_handle_removed(mut world: DeferredWorld, ctx: HookContext) {
    let Some(id) = world.get::<JointHandle>(ctx.entity).map(|handle| handle.0) else {
        return;
    };
    match world.get_resource_mut::<JoltWorld>() {
        Some(mut jolt) => {
            if jolt.engine().joint_record(id).is_none() {
                return;
            }
            if let Err(err) = jolt.engine_mut().queue_joint_removal(id) {
                // Unreachable: the record was just found.
                error!("joint {id:?} of {} has no record: {err:?}", ctx.entity);
            }
        }
        None => error!(
            "joint {id:?} of {} cannot be removed: the JoltWorld resource is gone",
            ctx.entity
        ),
    }
}
