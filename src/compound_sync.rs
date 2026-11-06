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

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::sync::Arc;

use bevy::ecs::component::Component;
use bevy::ecs::entity::Entity;
use bevy::ecs::hierarchy::ChildOf;
use bevy::ecs::lifecycle::{HookContext, Insert, Remove};
use bevy::ecs::observer::On;
use bevy::ecs::query::{Or, With, Without};
use bevy::ecs::resource::Resource;
use bevy::ecs::system::{Query, ResMut};
use bevy::ecs::world::{DeferredWorld, World};
use bevy::log::info_span;
use bevy::math::Vec3;
use bevy::tasks::Task;
use bevy::transform::components::Transform;
use oxijolt::Shape;
use oxijolt::limits::MAX_SHAPE_EXTENT;

use crate::components::{Collider, RigidBody, ShapeRef};
use crate::compounds::{CompoundError, DetachError, DetachFailed, DetachQueue, DetachRequest};
use crate::convert::{quat_to_jolt, vec3_to_jolt};
use crate::engine::{CompoundPart, CompoundRevision, DetachShape, OrderKey, SpawnSeq};
use crate::hulls::{ColliderError, HullSource};
use crate::ownership::{BodyHandle, BodySync};

/// The compound membership of a collider: `Some(parent)` while it is a member of the compound of
/// `parent`. Written only by `Prepare` and the detach commit.
///
/// Required by [`Collider`], so it is in the collider's archetype from its spawn and joining or
/// leaving a compound is a write, never an insert or a removal: making 500k children members
/// moves no entity and grows no storage. Its presence means nothing, only `parent` does. Its
/// removal by despawn marks the parent for a rescan. A clone starts as no member.
#[derive(Component, Debug, Default)]
#[component(on_remove = member_removed, clone_behavior = Ignore)]
pub(crate) struct CompoundMember {
    pub(crate) parent: Option<Entity>,
}

/// The compound parent `entity` is a member of, if any.
pub(crate) fn member_parent(world: &World, entity: Entity) -> Option<Entity> {
    world.get::<CompoundMember>(entity).and_then(|m| m.parent)
}

/// Marks a member whose in-place `Transform` changes are watched every `Prepare`: a member of a
/// root without [`FixedChildPoses`](crate::FixedChildPoses), or one without a `Transform`. Written only by `Prepare` and
/// the detach commit.
#[derive(Component, Debug)]
#[component(storage = "SparseSet", clone_behavior = Ignore)]
pub(crate) struct WatchedPose;

/// The roots whose membership must be rescanned at the next `Prepare`.
#[derive(Resource, Debug, Default)]
pub(crate) struct DirtyCompounds(pub(crate) BTreeSet<Entity>);

/// Marks `entity` for a rescan, if the plugin's resource exists.
pub(crate) fn mark_dirty(world: &mut DeferredWorld, entity: Entity) {
    if let Some(mut dirty) = world.get_resource_mut::<DirtyCompounds>() {
        dirty.0.insert(entity);
    }
}

/// Marks the parent (`ChildOf`) and the recorded member parent of `entity` for a rescan, each when
/// present.
pub(crate) fn dirty_parents(world: &mut DeferredWorld, entity: Entity) {
    let parent = world.get::<ChildOf>(entity).map(ChildOf::parent);
    let member = world.get::<CompoundMember>(entity).and_then(|m| m.parent);
    for root in [parent, member].into_iter().flatten() {
        mark_dirty(world, root);
    }
}

/// `on_insert` and `on_remove` of [`FixedChildPoses`](crate::FixedChildPoses): the root is rescanned, which re-reads every
/// child pose and re-derives which members are watched.
pub(crate) fn fixed_child_poses_changed(mut world: DeferredWorld, ctx: HookContext) {
    mark_dirty(&mut world, ctx.entity);
}

/// Child colliders that are not bodies, with their recorded member parent.
#[cfg(not(feature = "character"))]
type ChildColliders<'w, 's> = Query<
    'w,
    's,
    (&'static ChildOf, Option<&'static CompoundMember>),
    (With<Collider>, Without<RigidBody>),
>;

/// Child colliders that are not bodies or characters, with their recorded member parent.
#[cfg(feature = "character")]
type ChildColliders<'w, 's> = Query<
    'w,
    's,
    (&'static ChildOf, Option<&'static CompoundMember>),
    (
        With<Collider>,
        Without<RigidBody>,
        Without<crate::CharacterController>,
    ),
>;

/// Observer: a collider child that gains a parent (or a new one) changes the compounds of the new
/// parent and of its recorded member parent.
pub(crate) fn member_parent_inserted(
    on: On<Insert<ChildOf>>,
    colliders: ChildColliders,
    mut dirty: ResMut<DirtyCompounds>,
) {
    if let Ok((child_of, member)) = colliders.get(on.entity) {
        dirty.0.insert(child_of.parent());
        if let Some(parent) = member.and_then(|m| m.parent) {
            dirty.0.insert(parent);
        }
    }
}

/// `on_remove` of [`CompoundMember`]: the parent loses a member.
fn member_removed(mut world: DeferredWorld, ctx: HookContext) {
    if let Some(parent) = world
        .get::<CompoundMember>(ctx.entity)
        .and_then(|m| m.parent)
    {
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
    if let Some(parent) = members.get(on.entity).ok().and_then(|m| m.parent) {
        dirty.0.insert(parent);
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
    if let Some(parent) = members.get(on.entity).ok().and_then(|m| m.parent) {
        dirty.0.insert(parent);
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

/// Compound roots and bodies.
type RootsOrBodies<'w, 's> = Query<'w, 's, (), Or<(With<CompoundRoot>, With<RigidBody>)>>;

/// Observer: see [`root_parent_inserted`]. An entity with a body that loses its parent may become a
/// compound root, so it is rescanned too.
pub(crate) fn root_parent_removed(
    on: On<Remove<ChildOf>>,
    roots: RootsOrBodies,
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

/// Whether `root` has a body created with a `Transform.scale` other than exactly one: such a
/// body stays a leaf, so it builds no compound and refuses detaches.
pub(crate) fn is_scaled_root(world: &World, root: Entity) -> bool {
    world.get_entity(root).is_ok_and(|entity| {
        entity.contains::<BodyHandle>()
            && entity
                .get::<BodySync>()
                .is_some_and(|sync| sync.created_scale != Vec3::ONE.to_array().map(f32::to_bits))
    })
}

/// One member as a build reads it.
#[derive(Clone, Debug)]
pub(crate) struct MemberInput {
    /// The member's entity.
    pub(crate) entity: Entity,
    /// Its `(key, spawn)`, the order of the children in the compound.
    pub(crate) order: (OrderKey, SpawnSeq),
    /// The bits of its collider's primitive or hull.
    pub(crate) desc: [u32; 4],
    /// Its collider's shape, a hull not yet resolved: the build resolves it.
    pub(crate) shape: ShapeRef,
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
    /// The bits of the root collider's primitive or hull, or [`UNKNOWN_DESC`] when `shape` is
    /// not the root's current collider.
    pub(crate) desc: [u32; 4],
    /// The shape, a hull not yet resolved: the build resolves it.
    pub(crate) shape: ShapeRef,
}

/// The leaf bits of a body whose creation shape its current `Collider` no longer describes (it
/// was replaced while the body was a leaf): the shape's bounds are unknown, so the extent
/// certificate does not hold for that root.
pub(crate) const UNKNOWN_DESC: [u32; 4] = [u32::MAX; 4];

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
    pub(crate) fn without(&self, removed: &BTreeSet<Entity>) -> Self {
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
    pub(crate) fn only(&self, kept: &BTreeSet<Entity>) -> Self {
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

/// The inputs of one build: a full rebuild, or a detach batch.
#[derive(Debug)]
pub(crate) struct BuildInputs {
    /// The revision the parent's geometry gets.
    pub(crate) revision: u64,
    /// The parent's members when the build was requested.
    pub(crate) snapshot: Snapshot,
    /// The parent's latest geometry, only when it was built from a snapshot `same` as `snapshot`:
    /// the certificate then needs no build of the whole parent.
    pub(crate) latest: Option<Arc<CompoundRevision>>,
    /// The detach batch, each request with its target's `(key, spawn)` read when the batch was
    /// formed, sorted by that key; empty for a rebuild.
    pub(crate) batch: Vec<(DetachRequest, (OrderKey, SpawnSeq))>,
}

/// The result of a build.
#[derive(Clone, Debug)]
pub(crate) enum Built {
    /// The parent's new geometry.
    Rebuild(Arc<CompoundRevision>),
    /// A detach batch.
    Detach(BuiltBatch),
}

/// A built detach batch: the parent's parts, its planned remainder and one output per accepted
/// command.
#[derive(Clone, Debug)]
pub(crate) struct BuiltBatch {
    /// The parent's current children in build order (the leaf first, then the members): outputs
    /// and the engine's inline remainder name them by index.
    pub(crate) parts: Arc<[CompoundPart]>,
    /// The parent without the children of every output; `None` when no output was accepted.
    pub(crate) planned: Option<Arc<CompoundRevision>>,
    /// Whether the parent is extent certified (every subset of `parts` builds).
    pub(crate) certified: bool,
    /// The accepted commands, in captured order. With `refused`, they are the requests this build
    /// decides: every request of the batch when certified, the first one otherwise.
    pub(crate) outputs: Vec<BuiltOutput>,
    /// The covered commands refused by the build, each with its error.
    pub(crate) refused: Vec<(Entity, DetachError)>,
}

/// One new body of a built detach batch.
#[derive(Clone, Debug)]
pub(crate) struct BuiltOutput {
    /// The command's target.
    pub(crate) target: Entity,
    /// The target's `(key, spawn)` captured when the batch was formed.
    pub(crate) order: (OrderKey, SpawnSeq),
    /// The parent's children it takes, ascending indices into the batch's parts.
    pub(crate) parts: Vec<usize>,
    /// The new body's shape.
    pub(crate) shape: DetachShape,
    /// The new body's pose in the parent frame (identity for an island).
    pub(crate) local: (oxijolt::Vec3, oxijolt::Quat),
}

/// The revision a [`DetachIsland`](crate::DetachIsland) destination's first geometry gets.
pub(crate) const ISLAND_REVISION: u64 = 1;

/// Builds the geometry `inputs` describe. Pure: the same inputs give the same shapes, on any
/// thread.
pub(crate) fn build(inputs: &BuildInputs) -> Result<Built, CompoundError> {
    let _span = info_span!("oxijolt_bevy_compound_build").entered();
    if inputs.batch.is_empty() {
        compound(&inputs.snapshot, inputs.revision).map(Built::Rebuild)
    } else {
        build_batch(inputs).map(Built::Detach)
    }
}

/// Builds a detach batch.
///
/// Extent certificate: a parent whose children's bounding spheres and the parent origin span at
/// most `0.999 * MAX_SHAPE_EXTENT` on every axis, and whose compound of all children builds, builds
/// every non-empty subset of its children. Jolt's compound bounds are the union of the children's
/// transformed bounds (each inside its child's bounding sphere: a rotated box of half-diagonal `h`
/// spans at most `h` per axis, a scale multiplies `h` by at most its largest component; a convex
/// hull lies inside the box of its input points, so the norm of that box's corner, which its
/// collider bits carry, is its `h`), shifted by the subset's centre of mass. That centre is the
/// mass-weighted mean of the centres of the
/// children with a positive computed mass, inside the union box, or the parent origin when every
/// computed mass of the subset is zero (Jolt divides only by a positive total,
/// `StaticCompoundShape.cpp` and `MutableCompoundShape.cpp`; a thin enough primitive has an `f32`
/// mass of zero). Either way it lies in the certified box, so every coordinate stays within the
/// certified span. The other compound checks (child pose, sub-shape id width, child count) hold
/// for the whole compound and hold for any subset. The margin absorbs the `f32` rounding of the
/// centre of mass; with masses in the subnormal range that rounding is at most about 1 m: each
/// child adds at most two roundings of `2^-150` to the weighted sum and at least `2^-149` to the
/// total mass.
///
/// A certified parent covers every request; an uncertified one only the first in captured order
/// (the others wait). An output that cannot be built is refused alone. Then, for a parent without
/// a collider of its own, walking in captured order, the command that would take all the
/// remaining children is refused with [`DetachError::EmptyParent`] and keeps them, so at most one
/// command (the last that would empty the parent) is refused this way. A failure of the parent's
/// parts or of the planned remainder fails the whole build.
fn build_batch(inputs: &BuildInputs) -> Result<BuiltBatch, CompoundError> {
    let snapshot = &inputs.snapshot;
    let parts = parts_of(snapshot)?;
    let first = usize::from(snapshot.leaf.is_some());
    let index: BTreeMap<Entity, usize> = snapshot
        .members
        .iter()
        .enumerate()
        .map(|(slot, member)| (member.entity, first + slot))
        .collect();
    // Captured order, whatever the order given.
    let mut batch: Vec<&(DetachRequest, (OrderKey, SpawnSeq))> = inputs.batch.iter().collect();
    batch.sort_by_key(|(_, key)| *key);
    let certified = batch.len() > 1 && certified(snapshot, &parts, inputs.latest.as_ref());
    let covered = if certified { &batch[..] } else { &batch[..1] };
    let mut outputs = Vec::new();
    let mut refused = Vec::new();
    for (request, order) in covered.iter().copied() {
        match output(request, *order, &parts, &index) {
            Ok(output) => outputs.push(output),
            Err(error) => refused.push((request.target(), error)),
        }
    }
    if snapshot.leaf.is_none() {
        let mut remaining = snapshot.members.len();
        outputs.retain(|output| {
            if output.parts.len() >= remaining {
                refused.push((output.target, DetachError::EmptyParent));
                false
            } else {
                remaining -= output.parts.len();
                true
            }
        });
    }
    let planned = if outputs.is_empty() {
        None
    } else {
        let taken: BTreeSet<usize> = outputs
            .iter()
            .flat_map(|output| output.parts.iter().copied())
            .collect();
        let kept = parts
            .iter()
            .enumerate()
            .filter(|(slot, _)| !taken.contains(slot))
            .map(|(_, part)| part);
        Some(CompoundRevision::from_parts(kept, inputs.revision).map_err(CompoundError::Compound)?)
    };
    Ok(BuiltBatch {
        parts: Arc::from(parts),
        planned,
        certified,
        outputs,
        refused,
    })
}

/// The output of one request, or its refusal.
fn output(
    request: &DetachRequest,
    order: (OrderKey, SpawnSeq),
    parts: &[CompoundPart],
    index: &BTreeMap<Entity, usize>,
) -> Result<BuiltOutput, DetachError> {
    let target = request.target();
    let mut taken = Vec::new();
    for child in request.children() {
        taken.push(
            *index
                .get(&child)
                .ok_or(DetachError::NotCompoundChild(child))?,
        );
    }
    taken.sort_unstable();
    let (shape, local) = match request {
        DetachRequest::Collider { .. } => {
            let part = &parts[taken[0]];
            (
                DetachShape::Leaf(Arc::clone(&part.shape)),
                (part.position, part.rotation),
            )
        }
        DetachRequest::Island { .. } => {
            let island = CompoundRevision::from_parts(
                taken.iter().map(|&slot| &parts[slot]),
                ISLAND_REVISION,
            )
            .map_err(|error| DetachError::Child {
                child: target,
                error: ColliderError::Shape(error),
            })?;
            (
                DetachShape::Island(island),
                (oxijolt::Vec3::ZERO, oxijolt::Quat::IDENTITY),
            )
        }
    };
    Ok(BuiltOutput {
        target,
        order,
        parts: taken,
        shape,
        local,
    })
}

/// Whether the parent of `snapshot` is extent certified (see [`build_batch`]). `latest` is its
/// geometry built from the same inputs, when there is one.
fn certified(
    snapshot: &Snapshot,
    parts: &[CompoundPart],
    latest: Option<&Arc<CompoundRevision>>,
) -> bool {
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    let mut extend = |center: [f64; 3], radius: f64| {
        for axis in 0..3 {
            low[axis] = low[axis].min(center[axis] - radius);
            high[axis] = high[axis].max(center[axis] + radius);
        }
    };
    // The centre of mass of a subset whose computed masses are all zero.
    extend([0.0; 3], 0.0);
    if let Some(leaf) = &snapshot.leaf {
        extend([0.0; 3], half_diagonal(leaf.desc));
    }
    for member in &snapshot.members {
        let Some(pose) = member.pose else {
            return false;
        };
        let scale = f64::from(pose.scale.abs().max_element());
        extend(
            pose.translation.to_array().map(f64::from),
            half_diagonal(member.desc) * scale,
        );
    }
    let limit = 0.999 * f64::from(MAX_SHAPE_EXTENT);
    // A non-finite input makes a comparison false: not certified.
    let spans = (0..3).all(|axis| high[axis] - low[axis] <= limit);
    spans && (latest.is_some() || CompoundRevision::from_parts(parts, 0).is_ok())
}

/// The half-diagonal of a primitive's local bounding box, from its collider bits (meters): a
/// radius of a sphere around the child's origin that holds the primitive at any rotation.
fn half_diagonal(desc: [u32; 4]) -> f64 {
    let [kind, a, b, c] = desc;
    let [a, b, c] = [a, b, c].map(|bits| f64::from(f32::from_bits(bits)));
    match kind {
        // sphere: radius `a`
        0 => 3.0_f64.sqrt() * a,
        // cuboid: half extents `a, b, c`
        1 => (a * a + b * b + c * c).sqrt(),
        // capsule: half height `a`, radius `b`
        2 => (2.0 * b * b + (a + b) * (a + b)).sqrt(),
        // cylinder: half height `a`, radius `b`
        3 => (2.0 * b * b + a * a).sqrt(),
        // convex hull: `c` bounds the distance from the origin of every point of the hull
        4 => c,
        _ => f64::INFINITY,
    }
}

/// The native shapes of `snapshot`, the leaf first, then the members. Every hull is resolved, in
/// that order, so every hull cell of the snapshot is set afterwards; the first child whose hull
/// cannot be built fails the build.
fn resolve_shapes(snapshot: &Snapshot) -> Result<Vec<Arc<Shape>>, CompoundError> {
    let leaf = snapshot.leaf.iter().map(|leaf| (leaf.entity, &leaf.shape));
    let members = snapshot.members.iter().map(|m| (m.entity, &m.shape));
    let mut first_error = None;
    let mut shapes = Vec::with_capacity(snapshot.members.len() + 1);
    for (child, shape) in leaf.chain(members) {
        match shape.resolve() {
            Ok(shape) => shapes.push(shape),
            Err(error) => {
                first_error.get_or_insert(CompoundError::Child { child, error });
            }
        }
    }
    match first_error {
        Some(error) => Err(error),
        None => Ok(shapes),
    }
}

/// The hull sources of `snapshot`, in snapshot order.
pub(crate) fn hull_sources(snapshot: &Snapshot) -> impl Iterator<Item = &Arc<HullSource>> {
    let leaf = snapshot.leaf.iter().map(|leaf| &leaf.shape);
    leaf.chain(snapshot.members.iter().map(|m| &m.shape))
        .filter_map(ShapeRef::hull)
}

/// The parts of `snapshot`: the leaf first at identity, then the members, each scaled when its
/// scale is not exactly one.
fn parts_of(snapshot: &Snapshot) -> Result<Vec<CompoundPart>, CompoundError> {
    let mut shapes = resolve_shapes(snapshot)?.into_iter();
    let mut parts = Vec::with_capacity(snapshot.members.len() + 1);
    if let Some(leaf) = &snapshot.leaf {
        parts.push(CompoundPart {
            owner: leaf.entity.to_bits(),
            shape: shapes.next().expect("one shape per child"),
            position: oxijolt::Vec3::ZERO,
            rotation: oxijolt::Quat::IDENTITY,
        });
    }
    for member in &snapshot.members {
        let shape = shapes.next().expect("one shape per child");
        let pose = member
            .pose
            .ok_or(CompoundError::MissingTransform(member.entity))?;
        let shape = if pose.scale == Vec3::ONE {
            shape
        } else {
            Arc::new(
                Shape::new_scaled(&shape, vec3_to_jolt(pose.scale)).map_err(|error| {
                    CompoundError::Child {
                        child: member.entity,
                        error: ColliderError::Shape(error),
                    }
                })?,
            )
        };
        parts.push(CompoundPart {
            owner: member.entity.to_bits(),
            shape,
            position: vec3_to_jolt(pose.translation),
            rotation: quat_to_jolt(pose.rotation),
        });
    }
    Ok(parts)
}

/// The compound of `snapshot` with revision `revision`: its parts in order, `user_data` the slot
/// index.
pub(crate) fn compound(
    snapshot: &Snapshot,
    revision: u64,
) -> Result<Arc<CompoundRevision>, CompoundError> {
    if snapshot.is_empty() {
        return Err(CompoundError::EmptyParent);
    }
    CompoundRevision::from_parts(&parts_of(snapshot)?, revision).map_err(CompoundError::Compound)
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
    /// The task on `AsyncComputeTaskPool`; `None` without a pool, and for an inline build.
    pub(crate) task: Option<Task<Result<Built, CompoundError>>>,
    /// The root had [`InlineCompoundBuilds`](crate::InlineCompoundBuilds) when the build was
    /// requested: it is eligible at its request step and built in that `Prepare`, with no task.
    pub(crate) inline: bool,
}

/// What a root asked to be built last.
#[derive(Debug)]
pub(crate) struct Wanted {
    /// The revision of the request.
    pub(crate) revision: u64,
    /// The members it was built from.
    pub(crate) snapshot: Snapshot,
    /// The detach batch it is for, in captured order; empty for a rebuild.
    pub(crate) batch: Vec<DetachRequest>,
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
    /// The newest current build taken at the last admission pass with eligible builds was dropped
    /// for a newer wanted build: the next pass applies its newest eligible build instead (bounds
    /// the publication delay at 2 x latency).
    pub(crate) overtaken: bool,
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

#[cfg(test)]
#[path = "compound_sync_tests.rs"]
mod tests;
