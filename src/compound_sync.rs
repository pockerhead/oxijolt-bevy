//! Compound bodies on the ECS side: which colliders are children of which body, the per-root build
//! state, the hooks and observers that mark a root for a rescan, and the pure geometry build.
//!
//! A root is an entity with a `RigidBody` and no `ChildOf`. Its members are its direct children
//! (`Children`) with a `Collider`, no `RigidBody` and a spawn sequence, ordered by
//! `(OrderKey, SpawnSeq)`. Deeper descendants are ignored.
//!
//! A root with a body that gains `ChildOf` is held: it keeps its body, its geometry and its
//! members, is neither rescanned nor rebuilt, and refuses detaches with
//! [`DetachError::ParentNotRoot`], until it loses `ChildOf` again.

use std::collections::{BTreeSet, VecDeque};
use std::sync::Arc;

use bevy::ecs::component::Component;
use bevy::ecs::entity::Entity;
use bevy::ecs::hierarchy::ChildOf;
use bevy::ecs::lifecycle::{HookContext, Insert, Remove};
use bevy::ecs::observer::On;
use bevy::ecs::query::With;
use bevy::ecs::resource::Resource;
use bevy::ecs::system::{Query, ResMut};
use bevy::ecs::world::{DeferredWorld, World};
use bevy::math::{Quat, Vec3};
use bevy::tasks::Task;
use bevy::transform::components::Transform;
use oxijolt::{CompoundChild, Shape, ShapeError};

use crate::components::RigidBody;
use crate::compounds::{CompoundError, DetachError, DetachFailed, DetachQueue, DetachRequest};
use crate::convert::{quat_to_jolt, vec3_to_jolt};
use crate::engine::{CompoundRevision, DetachShape, OrderKey, SpawnSeq};
use crate::ownership::BodyHandle;

/// Marks a collider as a member of the compound of `parent`. Written only by `Prepare`.
///
/// Its removal (directly or by despawn) marks the parent for a rescan.
#[derive(Component, Debug)]
#[component(on_remove = member_removed, clone_behavior = Ignore)]
pub(crate) struct CompoundMember {
    pub(crate) parent: Entity,
}

/// The roots whose membership must be rescanned at the next `Prepare`.
#[derive(Resource, Debug, Default)]
pub(crate) struct DirtyCompounds(pub(crate) BTreeSet<Entity>);

/// Marks `entity` for a rescan, if the plugin's resource exists.
pub(crate) fn mark_dirty(world: &mut DeferredWorld, entity: Entity) {
    if let Some(mut dirty) = world.get_resource_mut::<DirtyCompounds>() {
        dirty.0.insert(entity);
    }
}

/// `on_remove` of [`CompoundMember`]: the parent loses a member.
fn member_removed(mut world: DeferredWorld, ctx: HookContext) {
    if let Some(parent) = world.get::<CompoundMember>(ctx.entity).map(|m| m.parent) {
        mark_dirty(&mut world, parent);
    }
}

/// Observer: removing `T` (`ChildOf`, `Transform`, `StableId`) from a member changes its parent's
/// compound.
pub(crate) fn member_input_removed<T: Component>(
    on: On<Remove<T>>,
    members: Query<&CompoundMember>,
    mut dirty: ResMut<DirtyCompounds>,
) {
    if let Ok(member) = members.get(on.entity) {
        dirty.0.insert(member.parent);
    }
}

/// Observer: a `RigidBody` inserted on a member takes it out of its parent's compound, and one
/// inserted on an entity with children may make it a compound root.
pub(crate) fn rigid_body_inserted(
    on: On<Insert<RigidBody>>,
    members: Query<&CompoundMember>,
    mut dirty: ResMut<DirtyCompounds>,
) {
    dirty.0.insert(on.entity);
    if let Ok(member) = members.get(on.entity) {
        dirty.0.insert(member.parent);
    }
}

/// Observer: a compound root that gains `ChildOf` is held, one that loses it is rescanned.
pub(crate) fn root_parent_inserted(
    on: On<Insert<ChildOf>>,
    roots: Query<(), With<CompoundRoot>>,
    mut dirty: ResMut<DirtyCompounds>,
) {
    if roots.contains(on.entity) {
        dirty.0.insert(on.entity);
    }
}

/// Observer: see [`root_parent_inserted`].
pub(crate) fn root_parent_removed(
    on: On<Remove<ChildOf>>,
    roots: Query<(), With<CompoundRoot>>,
    mut dirty: ResMut<DirtyCompounds>,
) {
    if roots.contains(on.entity) {
        dirty.0.insert(on.entity);
    }
}

/// Whether `root` is a held compound root: it has a body and a `ChildOf`.
pub(crate) fn is_held(world: &World, root: Entity) -> bool {
    world.get_entity(root).is_ok_and(|entity| {
        entity.contains::<CompoundRoot>()
            && entity.contains::<BodyHandle>()
            && entity.contains::<ChildOf>()
    })
}

/// One member as a build reads it.
#[derive(Clone, Debug)]
pub(crate) struct MemberInput {
    /// The member's entity.
    pub(crate) entity: Entity,
    /// Its `(key, spawn)`, the order of the children in the compound.
    pub(crate) order: (OrderKey, SpawnSeq),
    /// The bits of its collider's primitive.
    pub(crate) desc: [u32; 4],
    /// Its collider's shape.
    pub(crate) shape: Arc<Shape>,
    /// Its local `Transform`; `None` when it has none.
    pub(crate) pose: Option<Transform>,
}

impl MemberInput {
    /// Bit equality of every input except the shape's identity, which `desc` stands for.
    fn same(&self, other: &Self) -> bool {
        let bits = |pose: &Option<Transform>| {
            pose.map(|t| {
                (
                    t.translation.to_array().map(f32::to_bits),
                    t.rotation.to_array().map(f32::to_bits),
                    t.scale.to_array().map(f32::to_bits),
                )
            })
        };
        self.entity == other.entity
            && self.order == other.order
            && self.desc == other.desc
            && bits(&self.pose) == bits(&other.pose)
    }
}

/// The root's own collider, which the compound holds first, at identity.
#[derive(Clone, Debug)]
pub(crate) struct LeafInput {
    /// The root entity, which hits on the leaf name.
    pub(crate) entity: Entity,
    /// The bits of the root collider's primitive.
    pub(crate) desc: [u32; 4],
    /// The shape.
    pub(crate) shape: Arc<Shape>,
}

/// Everything a compound geometry is built from.
#[derive(Clone, Debug, Default)]
pub(crate) struct Snapshot {
    /// The root's own collider.
    pub(crate) leaf: Option<LeafInput>,
    /// The members in `(key, spawn)` order.
    pub(crate) members: Vec<MemberInput>,
}

impl Snapshot {
    /// Bit equality of the inputs.
    pub(crate) fn same(&self, other: &Self) -> bool {
        let leaf = match (&self.leaf, &other.leaf) {
            (None, None) => true,
            (Some(a), Some(b)) => a.entity == b.entity && a.desc == b.desc,
            _ => false,
        };
        leaf && self.members.len() == other.members.len()
            && self
                .members
                .iter()
                .zip(&other.members)
                .all(|(a, b)| a.same(b))
    }

    /// No child at all: nothing to build.
    pub(crate) fn is_empty(&self) -> bool {
        self.leaf.is_none() && self.members.is_empty()
    }

    /// This snapshot without the members in `removed`.
    pub(crate) fn without(&self, removed: &[Entity]) -> Self {
        Self {
            leaf: self.leaf.clone(),
            members: self
                .members
                .iter()
                .filter(|m| !removed.contains(&m.entity))
                .cloned()
                .collect(),
        }
    }

    /// Only the members in `kept`, without the leaf.
    pub(crate) fn only(&self, kept: &[Entity]) -> Self {
        Self {
            leaf: None,
            members: self
                .members
                .iter()
                .filter(|m| kept.contains(&m.entity))
                .cloned()
                .collect(),
        }
    }
}

/// The inputs of one build: a full rebuild, or a detach (the remainder and the new body's shape).
#[derive(Debug)]
pub(crate) struct BuildInputs {
    /// The revision the parent's geometry gets.
    pub(crate) revision: u64,
    /// The parent's members when the build was requested.
    pub(crate) snapshot: Snapshot,
    /// The detach the build is for.
    pub(crate) detach: Option<DetachRequest>,
}

/// The result of a build.
#[derive(Clone, Debug)]
pub(crate) enum Built {
    /// The parent's new geometry.
    Rebuild(Arc<CompoundRevision>),
    /// A detach: the parent's remainder, the new body's shape, and the new body's pose in the
    /// parent frame (identity for an island).
    Detach {
        remainder: Arc<CompoundRevision>,
        output: DetachShape,
        local: (oxijolt::Vec3, oxijolt::Quat),
    },
}

/// The revision a [`DetachIsland`](crate::DetachIsland) destination's first geometry gets.
pub(crate) const ISLAND_REVISION: u64 = 1;

/// Builds the geometry `inputs` describe. Pure: the same inputs give the same shapes, on any
/// thread.
pub(crate) fn build(inputs: &BuildInputs) -> Result<Built, CompoundError> {
    match &inputs.detach {
        None => compound(&inputs.snapshot, inputs.revision).map(Built::Rebuild),
        Some(request) => {
            let removed = request.children();
            let remainder = compound(&inputs.snapshot.without(&removed), inputs.revision)?;
            let (output, local) = match request {
                DetachRequest::Collider { child, .. } => {
                    let member = inputs
                        .snapshot
                        .members
                        .iter()
                        .find(|m| m.entity == *child)
                        .ok_or(CompoundError::EmptyParent)?;
                    let pose = member.pose.ok_or(CompoundError::MissingTransform(*child))?;
                    (
                        DetachShape::Leaf(Arc::clone(&member.shape)),
                        (vec3_to_jolt(pose.translation), quat_to_jolt(pose.rotation)),
                    )
                }
                DetachRequest::Island { .. } => {
                    let island = compound(&inputs.snapshot.only(&removed), ISLAND_REVISION)?;
                    (
                        DetachShape::Island(island),
                        (oxijolt::Vec3::ZERO, oxijolt::Quat::IDENTITY),
                    )
                }
            };
            Ok(Built::Detach {
                remainder,
                output,
                local,
            })
        }
    }
}

/// The compound of `snapshot` with revision `revision`: the leaf first at identity, then the
/// members, each scaled when its scale is not exactly one. `user_data` is the slot index.
fn compound(snapshot: &Snapshot, revision: u64) -> Result<Arc<CompoundRevision>, CompoundError> {
    if snapshot.is_empty() {
        return Err(CompoundError::EmptyParent);
    }
    let mut shapes: Vec<(Arc<Shape>, Vec3, Quat)> = Vec::new();
    let mut slots = Vec::new();
    if let Some(leaf) = &snapshot.leaf {
        shapes.push((Arc::clone(&leaf.shape), Vec3::ZERO, Quat::IDENTITY));
        slots.push(leaf.entity.to_bits());
    }
    for member in &snapshot.members {
        let pose = member
            .pose
            .ok_or(CompoundError::MissingTransform(member.entity))?;
        let shape = if pose.scale == Vec3::ONE {
            Arc::clone(&member.shape)
        } else {
            Arc::new(
                Shape::new_scaled(&member.shape, vec3_to_jolt(pose.scale)).map_err(|error| {
                    CompoundError::Child {
                        child: member.entity,
                        error,
                    }
                })?,
            )
        };
        shapes.push((shape, pose.translation, pose.rotation));
        slots.push(member.entity.to_bits());
    }
    let children = shapes
        .iter()
        .enumerate()
        .map(|(slot, (shape, translation, rotation))| {
            Ok(CompoundChild {
                shape,
                position: vec3_to_jolt(*translation),
                rotation: quat_to_jolt(*rotation),
                user_data: u32::try_from(slot)
                    .map_err(|_| ShapeError::InvalidValue("too many compound children"))?,
            })
        })
        .collect::<Result<Vec<_>, ShapeError>>()
        .map_err(CompoundError::Compound)?;
    let shape = Shape::new_compound(&children).map_err(CompoundError::Compound)?;
    Ok(Arc::new(CompoundRevision {
        revision,
        shape: Arc::new(shape),
        slots,
    }))
}

/// One requested build: `Requested` and `InFlight` (a task, or none without a task pool) until its
/// eligibility tick.
#[derive(Debug)]
pub(crate) struct Build {
    /// The root incarnation it was requested for.
    pub(crate) incarnation: u64,
    /// The revision it was requested as.
    pub(crate) revision: u64,
    /// The first `PhysicsStep` at which it may be applied.
    pub(crate) eligible: u64,
    /// The inputs, shared with the task.
    pub(crate) inputs: Arc<BuildInputs>,
    /// The task on `AsyncComputeTaskPool`; `None` without a pool.
    pub(crate) task: Option<Task<Result<Built, CompoundError>>>,
}

/// What a root asked to be built last.
#[derive(Debug)]
pub(crate) struct Wanted {
    /// The revision of the request.
    pub(crate) revision: u64,
    /// The members it was built from.
    pub(crate) snapshot: Snapshot,
    /// The detach it is for.
    pub(crate) detach: Option<DetachRequest>,
    /// It was taken at its eligibility tick (built or failed); no build is waiting for it.
    pub(crate) resolved: bool,
}

/// The compound state of one root. Written only by `Prepare`.
///
/// Its removal (the entity stopped being a root, or was despawned) refuses the detaches still
/// waiting on it.
#[derive(Component, Debug, Default)]
#[component(on_remove = compound_root_removed, clone_behavior = Ignore)]
pub(crate) struct CompoundRoot {
    /// Bumped when the root loses its body, so builds for the earlier body are stale.
    pub(crate) incarnation: u64,
    /// The last revision number handed out.
    pub(crate) revision: u64,
    /// The members as last scanned.
    pub(crate) snapshot: Snapshot,
    /// The last request.
    pub(crate) wanted: Option<Wanted>,
    /// The newest built geometry and the members it was built from: what the body should have.
    pub(crate) latest: Option<(Snapshot, Arc<CompoundRevision>)>,
    /// Requested builds not yet at their eligibility tick.
    pub(crate) builds: Vec<Build>,
    /// Whether the root's body exists (created or found by the compound path).
    pub(crate) has_body: bool,
    /// Detach requests on this root, the first one active.
    pub(crate) detaches: VecDeque<DetachRequest>,
    /// The last reported failure, `(revision, error)`, so each is reported once.
    pub(crate) reported: Option<(u64, CompoundError)>,
}

/// `on_remove` of [`CompoundRoot`]: every detach still waiting on the root is refused with
/// [`DetachError::ParentGone`], written by the next `Prepare`.
fn compound_root_removed(mut world: DeferredWorld, ctx: HookContext) {
    let Some(waiting) = world
        .get::<CompoundRoot>(ctx.entity)
        .map(|state| state.detaches.clone())
    else {
        return;
    };
    if waiting.is_empty() {
        return;
    }
    if let Some(mut queue) = world.get_resource_mut::<DetachQueue>() {
        queue
            .orphaned
            .extend(waiting.into_iter().map(|request| DetachFailed {
                target: request.target(),
                parent: Some(ctx.entity),
                error: DetachError::ParentGone,
            }));
    }
}

impl DetachRequest {
    /// The children the request takes off the parent.
    pub(crate) fn children(&self) -> Vec<Entity> {
        match self {
            Self::Collider { child, .. } => vec![*child],
            Self::Island { children, .. } => children.clone(),
        }
    }

    /// The entity the command was queued on.
    pub(crate) fn target(&self) -> Entity {
        match self {
            Self::Collider { child, .. } => *child,
            Self::Island { destination, .. } => *destination,
        }
    }

    /// The new body's motion type.
    pub(crate) fn motion(&self) -> RigidBody {
        match self {
            Self::Collider { motion, .. } | Self::Island { motion, .. } => *motion,
        }
    }
}
