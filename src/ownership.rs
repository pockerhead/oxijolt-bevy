//! Crate-private ownership state on entities and the hooks that keep it in step with the engine.

use bevy::ecs::component::Component;
use bevy::ecs::entity::Entity;
use bevy::ecs::hierarchy::ChildOf;
use bevy::ecs::lifecycle::HookContext;
use bevy::ecs::resource::Resource;
use bevy::ecs::world::DeferredWorld;
use bevy::log::error;
use oxijolt::BodyId;

use crate::components::RigidBody;
use crate::compound_sync::{CompoundMember, dirty_parents, mark_dirty};
use crate::engine::SpawnSeq;
use crate::property_sync::{PropertyCache, ResolvedProperties};
use crate::resource::JoltWorld;

/// The native body an entity owns. Inserted only by `Prepare`, right after the native creation.
///
/// Removing it (directly, through `RigidBody` removal, or by despawn) queues the native removal for
/// the next `Prepare` and hides the body at once.
#[derive(Component, Debug)]
#[component(on_remove = body_handle_removed, clone_behavior = Ignore)]
pub(crate) struct BodyHandle(pub(crate) BodyId);

/// The spawn sequence of an entity, assigned once by the first authoring hook that sees it.
///
/// Never cloned: two entities with one sequence would break the engine's unique-spawn precondition.
#[derive(Component, Debug, Default)]
#[component(clone_behavior = Ignore)]
pub(crate) struct SpawnOrder(pub(crate) Option<SpawnSeq>);

/// Counts the `Collider` inserts and `RigidBody` adds of an entity, so a body request that waits
/// for its hull sees a remove and re-add even when both happen between two `Prepare`s.
#[derive(Component, Debug, Default)]
#[component(clone_behavior = Ignore)]
pub(crate) struct ColliderGeneration(pub(crate) u64);

/// The creation inputs of a creation that failed or was rejected, so it is retried only after they
/// change.
#[derive(Component, Debug)]
#[component(storage = "SparseSet", clone_behavior = Ignore)]
pub(crate) struct CreationFailed(pub(crate) CreationSignature);

/// The bits of every creation input of a body.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct CreationSignature {
    pub(crate) motion: RigidBody,
    pub(crate) collider: [u32; 4],
    pub(crate) translation: [u32; 3],
    pub(crate) rotation: [u32; 4],
    pub(crate) scale: [u32; 3],
    pub(crate) linear: [u32; 3],
    pub(crate) angular: [u32; 3],
    pub(crate) stable: Option<u64>,
    pub(crate) has_parent: bool,
    pub(crate) has_order: bool,
    /// Whether `Transform`, `LinearVelocity` and `AngularVelocity` were present; the value bits of a
    /// missing one are zero, so presence alone tells a re-insert of zero values from absence.
    pub(crate) present: [bool; 3],
    /// The property components resolved against `motion`.
    pub(crate) properties: ResolvedProperties,
    /// The compound revision a compound body is created with; `None` for a leaf body.
    pub(crate) compound: Option<u64>,
}

/// The bit cache of one live body (ADR 0001, D10): the motion type it was created with and the
/// exact component bits last accepted by Jolt or written by the plugin. A component whose bits
/// differ from the cache is a user input.
#[derive(Component, Debug)]
#[component(clone_behavior = Ignore)]
pub(crate) struct BodySync {
    pub(crate) motion: RigidBody,
    pub(crate) translation: [u32; 3],
    pub(crate) rotation: [u32; 4],
    pub(crate) scale: [u32; 3],
    /// The bits of the `Transform.scale` the native body was created with; never changed.
    pub(crate) created_scale: [u32; 3],
    pub(crate) linear: [u32; 3],
    pub(crate) angular: [u32; 3],
    /// The last rejected bits of each input, so a rejection is reported once per value (and, except
    /// for a kinematic target, tried once per value).
    pub(crate) rejected: Rejections,
    /// Which synced components were missing when `SyncToPhysics` last looked, so a removal is
    /// reported once per missing period.
    pub(crate) missing: Missing,
    /// The property values Jolt holds and the refused property requests.
    pub(crate) properties: PropertyCache,
    /// Incremented each time `SyncToPhysics` accepts a pose; interpolation resets its history when
    /// it changes.
    pub(crate) pose_generation: u64,
}

impl BodySync {
    /// The cache of a body created from `signature`.
    pub(crate) fn created(signature: &CreationSignature) -> Self {
        Self {
            motion: signature.motion,
            translation: signature.translation,
            rotation: signature.rotation,
            scale: signature.scale,
            created_scale: signature.scale,
            linear: signature.linear,
            angular: signature.angular,
            rejected: Rejections::default(),
            missing: Missing::default(),
            properties: PropertyCache::created(&signature.properties),
            pose_generation: 0,
        }
    }
}

/// The bits of the last rejected value of each input to a live body; `None` after an accepted one.
#[derive(Debug, Default)]
pub(crate) struct Rejections {
    pub(crate) pose: Option<([u32; 3], [u32; 4])>,
    pub(crate) linear: Option<[u32; 3]>,
    pub(crate) angular: Option<[u32; 3]>,
    pub(crate) kinematic: Option<([u32; 3], [u32; 4])>,
    pub(crate) force: Option<[u32; 3]>,
    pub(crate) torque: Option<[u32; 3]>,
    pub(crate) impulse: Option<[u32; 3]>,
}

/// Each flag is true while its component was last seen missing from the body's entity.
#[derive(Debug, Default)]
pub(crate) struct Missing {
    pub(crate) transform: bool,
    pub(crate) linear: bool,
    pub(crate) angular: bool,
}

/// The next spawn sequence to hand out.
#[derive(Resource, Debug, Default)]
pub(crate) struct SpawnCounter(u64);

/// Gives `entity` a spawn sequence if it has none yet. The first assignment wins: re-adding an
/// authoring component keeps the sequence.
///
/// This is the hook point of every authoring component that creates a native object (`RigidBody`,
/// `Collider` and the nine joint components). Without the plugin's counter (the plugin was not
/// added yet) nothing is assigned.
pub(crate) fn assign_spawn_seq(world: &mut DeferredWorld, entity: Entity) {
    if !matches!(world.get::<SpawnOrder>(entity), Some(SpawnOrder(None))) {
        return;
    }
    let Some(mut counter) = world.get_resource_mut::<SpawnCounter>() else {
        return;
    };
    let seq = SpawnSeq(counter.0);
    counter.0 += 1;
    if let Some(mut order) = world.get_mut::<SpawnOrder>(entity) {
        order.0 = Some(seq);
    }
}

/// `on_add` of the authoring components.
pub(crate) fn assign_spawn_seq_hook(mut world: DeferredWorld, ctx: HookContext) {
    assign_spawn_seq(&mut world, ctx.entity);
}

/// `on_add` of `RigidBody`: a spawn sequence, and a new collider generation, so a waiting body
/// request of an earlier `RigidBody` is not taken for this one.
pub(crate) fn rigid_body_added(mut world: DeferredWorld, ctx: HookContext) {
    assign_spawn_seq(&mut world, ctx.entity);
    bump_generation(&mut world, ctx.entity);
}

fn bump_generation(world: &mut DeferredWorld, entity: Entity) {
    if let Some(mut generation) = world.get_mut::<ColliderGeneration>(entity) {
        generation.0 += 1;
    }
}

/// `on_remove` of `RigidBody`: the native body goes with it, and a later re-add is a fresh attempt.
/// A compound root loses its compound, and a child collider of a body may become its member.
pub(crate) fn rigid_body_removed(mut world: DeferredWorld, ctx: HookContext) {
    mark_dirty(&mut world, ctx.entity);
    if let Some(parent) = world.get::<ChildOf>(ctx.entity).map(ChildOf::parent) {
        mark_dirty(&mut world, parent);
    }
    world
        .commands()
        .entity(ctx.entity)
        .try_remove::<(BodyHandle, BodySync, CreationFailed)>();
}

/// `on_insert` of `Collider` (immutable, so every change is an insert): the compounds of its parent
/// and of its recorded member parent are rescanned, and the collider generation moves on.
pub(crate) fn collider_inserted(mut world: DeferredWorld, ctx: HookContext) {
    dirty_parents(&mut world, ctx.entity);
    bump_generation(&mut world, ctx.entity);
}

/// `on_insert` of `StableId` (immutable): a member's order may change.
pub(crate) fn stable_id_inserted(mut world: DeferredWorld, ctx: HookContext) {
    dirty_parents(&mut world, ctx.entity);
}

/// `on_remove` of `Collider`: a later re-add is a fresh creation attempt, and a compound member
/// leaves its parent's compound.
pub(crate) fn collider_removed(mut world: DeferredWorld, ctx: HookContext) {
    if let Some(parent) = world
        .get::<CompoundMember>(ctx.entity)
        .and_then(|m| m.parent)
    {
        mark_dirty(&mut world, parent);
    }
    world
        .commands()
        .entity(ctx.entity)
        .try_remove::<CreationFailed>();
}

/// `on_remove` of `BodyHandle`: queues the native removal and hides the body at once. The handle is
/// still readable here.
fn body_handle_removed(mut world: DeferredWorld, ctx: HookContext) {
    let Some(id) = world.get::<BodyHandle>(ctx.entity).map(|handle| handle.0) else {
        return;
    };
    match world.get_resource_mut::<JoltWorld>() {
        Some(mut jolt) => {
            if let Err(err) = jolt.engine_mut().queue_body_removal(id) {
                // A handle exists only for a body the engine recorded.
                error!("body {id:?} of {} has no record: {err:?}", ctx.entity);
            }
        }
        None => error!(
            "body {id:?} of {} cannot be removed: the JoltWorld resource is gone",
            ctx.entity
        ),
    }
}
