//! The detach half of `Prepare`: validation of the queued commands, the transactions of
//! admitted detach builds, and the ECS side of a committed detach.

use std::collections::BTreeSet;
use std::mem;
use std::sync::Arc;

use bevy::ecs::entity::Entity;
use bevy::ecs::hierarchy::{ChildOf, Children};
use bevy::ecs::world::{DeferredWorld, World};
use bevy::log::error;
use bevy::math::Vec3;
use bevy::transform::components::Transform;
use oxijolt::{BodyId, BodySettings, MotionType, ShapeError};

use crate::components::{AngularVelocity, Collider, LinearVelocity, RigidBody, StableId};
use crate::compound_sync::{
    CompoundMember, CompoundRoot, ISLAND_REVISION, MemberInput, Snapshot, is_held,
};
use crate::compounds::{
    CompoundError, ConstraintBlocker, DetachError, DetachFailed, DetachQueue, DetachRequest,
};
use crate::convert::{quat_from_jolt, translation_from_jolt};
use crate::engine::{Blocker, CompoundRevision, DetachShape, DetachTxn, OrderKey, SpawnSeq};
use crate::ownership::{BodyHandle, BodySync, SpawnOrder, assign_spawn_seq};
use crate::property_sync::{PropertyQuery, ResolvedProperties};
use crate::resource::JoltWorld;
use crate::systems::prepare::creation_signature;
use crate::systems::prepare_compounds::{CompoundBatch, order_of};

/// A detach transaction queued this `Prepare`, with what its success changes in the ECS.
pub(crate) struct PendingDetach {
    pub(crate) root: Entity,
    pub(crate) request: DetachRequest,
    /// The parent's members after the detach.
    pub(crate) remainder: Snapshot,
    /// The parent's geometry after the detach.
    pub(crate) remainder_revision: Arc<CompoundRevision>,
    /// The island's members and geometry, for a [`DetachRequest::Island`].
    pub(crate) island: Option<(Snapshot, Arc<CompoundRevision>)>,
    /// The new body's resolved properties.
    pub(crate) properties: ResolvedProperties,
}

/// Validates the queued detach commands in command-apply order and hands the valid ones to their
/// parent's queue.
pub(crate) fn validate_detaches(
    world: &mut World,
    batch: &mut CompoundBatch,
    touched: &mut BTreeSet<Entity>,
) {
    let requests = mem::take(&mut world.resource_mut::<DetachQueue>().requests);
    if requests.is_empty() {
        return;
    }
    let mut reserved: BTreeSet<Entity> = BTreeSet::new();
    let mut all = world.query::<&CompoundRoot>();
    for state in all.iter(world) {
        for request in &state.detaches {
            reserved.insert(request.target());
            reserved.extend(request.children());
        }
    }
    for request in requests {
        match check_detach(world, &request, &reserved) {
            Ok(parent) => {
                reserved.insert(request.target());
                reserved.extend(request.children());
                if let DetachRequest::Island { destination, .. } = &request {
                    give_spawn_order(world, *destination);
                }
                if let Some(mut state) = world.get_mut::<CompoundRoot>(parent) {
                    state.detaches.push_back(request);
                }
                touched.insert(parent);
            }
            Err((parent, error)) => batch.detach_failed.push(DetachFailed {
                target: request.target(),
                parent,
                error,
            }),
        }
    }
}

/// Gives `entity` a spawn sequence if it has none, so the body it becomes has a creation key.
fn give_spawn_order(world: &mut World, entity: Entity) {
    if world.get::<SpawnOrder>(entity).is_none() {
        world.entity_mut(entity).insert(SpawnOrder::default());
    }
    let mut deferred = DeferredWorld::from(&mut *world);
    assign_spawn_seq(&mut deferred, entity);
}

/// Whether `destination` holds nothing that a new compound body would conflict with.
fn is_empty_destination(world: &World, destination: Entity) -> bool {
    world.get_entity(destination).is_ok_and(|entity| {
        !entity.contains::<RigidBody>()
            && !entity.contains::<Collider>()
            && !entity.contains::<ChildOf>()
            && !entity.contains::<BodyHandle>()
            && !entity.contains::<Children>()
    })
}

/// The parent of a valid detach request, or its refusal with the parent when known.
fn check_detach(
    world: &World,
    request: &DetachRequest,
    reserved: &BTreeSet<Entity>,
) -> Result<Entity, (Option<Entity>, DetachError)> {
    let target = request.target();
    if world.get_entity(target).is_err() {
        return Err((None, DetachError::TargetGone(target)));
    }
    let children = request.children();
    if let DetachRequest::Island { destination, .. } = request {
        if !is_empty_destination(world, *destination) {
            return Err((None, DetachError::DestinationNotEmpty));
        }
        if children.is_empty() {
            return Err((None, DetachError::EmptySelection));
        }
        for (index, child) in children.iter().enumerate() {
            if children[..index].contains(child) {
                return Err((None, DetachError::DuplicateChild(*child)));
            }
        }
    }
    let mut parent = None;
    for &child in &children {
        let Some(member) = world.get::<CompoundMember>(child) else {
            return Err((parent, DetachError::NotCompoundChild(child)));
        };
        match parent {
            None => parent = Some(member.parent),
            Some(parent) if parent != member.parent => {
                return Err((Some(parent), DetachError::MixedParents));
            }
            Some(_) => {}
        }
    }
    let Some(parent) = parent else {
        return Err((None, DetachError::EmptySelection));
    };
    if world.get::<CompoundRoot>(parent).is_none() {
        return Err((Some(parent), DetachError::NotCompoundChild(children[0])));
    }
    if is_held(world, parent) {
        return Err((Some(parent), DetachError::ParentNotRoot));
    }
    if let DetachRequest::Collider { child, .. } = request
        && let Some(scale) = world.get::<Transform>(*child).map(|t| t.scale)
        && scale != Vec3::ONE
    {
        return Err((
            Some(parent),
            DetachError::ScaledCollider {
                child: *child,
                scale,
            },
        ));
    }
    match world.get::<RigidBody>(parent) {
        Some(RigidBody::Static) => {}
        Some(&motion) => return Err((Some(parent), DetachError::MovingParent(motion))),
        None => return Err((Some(parent), DetachError::NotCompoundChild(children[0]))),
    }
    if let Some(entity) = std::iter::once(target)
        .chain(children.iter().copied())
        .find(|entity| reserved.contains(entity))
    {
        return Err((Some(parent), DetachError::Overlap(entity)));
    }
    if let Some(handle) = world.get::<BodyHandle>(parent) {
        // Constraints whose removal is queued are gone before this `Prepare`'s detaches run.
        let engine = world.resource::<JoltWorld>().engine();
        let blockers = public_blockers(&engine.blockers_after_removals(handle.0));
        if !blockers.is_empty() {
            return Err((Some(parent), DetachError::UsedByConstraint(blockers)));
        }
    }
    Ok(parent)
}

/// Why the active detach of `root` can no longer run, checked against its current members (the
/// inputs its build reads), its `ChildOf`, its motion type and the island's destination.
pub(crate) fn revalidate(
    world: &World,
    root: Entity,
    request: &DetachRequest,
    members: &[MemberInput],
) -> Option<DetachError> {
    let target = request.target();
    if world.get_entity(target).is_err() {
        return Some(DetachError::TargetGone(target));
    }
    if is_held(world, root) {
        return Some(DetachError::ParentNotRoot);
    }
    let member = |child: Entity| members.iter().find(|m| m.entity == child);
    if let Some(child) = request
        .children()
        .into_iter()
        .find(|&child| member(child).is_none())
    {
        return Some(DetachError::NotCompoundChild(child));
    }
    if let DetachRequest::Collider { child, .. } = request
        && let Some(scale) = member(*child).and_then(|m| m.pose).map(|pose| pose.scale)
        && scale != Vec3::ONE
    {
        return Some(DetachError::ScaledCollider {
            child: *child,
            scale,
        });
    }
    if let Some(&motion) = world.get::<RigidBody>(root)
        && motion != RigidBody::Static
    {
        return Some(DetachError::MovingParent(motion));
    }
    match request {
        DetachRequest::Island { destination, .. } if !is_empty_destination(world, *destination) => {
            Some(DetachError::DestinationNotEmpty)
        }
        _ => None,
    }
}

/// A detach build taken at its eligibility tick, waiting for its transaction.
pub(crate) struct AdmittedDetach {
    pub(crate) root: Entity,
    pub(crate) order: (OrderKey, SpawnSeq),
    pub(crate) request: DetachRequest,
    pub(crate) snapshot: Snapshot,
    pub(crate) remainder: Arc<CompoundRevision>,
    pub(crate) output: DetachShape,
    pub(crate) local: (oxijolt::Vec3, oxijolt::Quat),
}

/// Builds the transaction of an admitted detach.
pub(crate) fn queue_detach(world: &mut World, detach: AdmittedDetach, batch: &mut CompoundBatch) {
    let Some(body) = world.get::<BodyHandle>(detach.root).map(|handle| handle.0) else {
        // The root lost its body this tick; the next incarnation asks again.
        return;
    };
    let target = detach.request.target();
    let motion = detach.request.motion();
    let properties = world
        .query::<PropertyQuery>()
        .get(world, target)
        .map(|item| item.resolve(motion))
        .ok();
    let Some(properties) = properties else {
        return;
    };
    let base = world
        .resource::<JoltWorld>()
        .engine()
        .compound_of(body)
        .map(|revision| revision.revision);
    let (key, _) = order_of(world, target);
    let settings = properties.apply(new_settings(motion), motion);
    let children = detach.request.children();
    let island = match &detach.output {
        DetachShape::Island(revision) => {
            Some((detach.snapshot.only(&children), Arc::clone(revision)))
        }
        DetachShape::Leaf(_) => None,
    };
    batch.detaches.push(DetachTxn {
        parent: detach.root.to_bits(),
        order: detach.order,
        base,
        remainder: Some(Arc::clone(&detach.remainder)),
        owner: target.to_bits(),
        key,
        shape: detach.output,
        settings,
        local: detach.local,
    });
    batch.incoming.insert(target);
    batch.pending.push(PendingDetach {
        root: detach.root,
        request: detach.request,
        remainder: detach.snapshot.without(&children),
        remainder_revision: detach.remainder,
        island,
        properties,
    });
}

/// The creation settings of a body of motion type `motion`, before properties and pose.
fn new_settings(motion: RigidBody) -> BodySettings {
    match motion {
        RigidBody::Static => BodySettings::new_static(),
        RigidBody::Dynamic => BodySettings::new_dynamic(),
        RigidBody::Kinematic => BodySettings::new_kinematic(),
    }
}

/// The detach refusal of a failed detach build.
pub(crate) fn detach_error(error: CompoundError, target: Entity) -> DetachError {
    match error {
        CompoundError::EmptyParent => DetachError::EmptyParent,
        CompoundError::Child { child, error } => DetachError::Child { child, error },
        CompoundError::MissingTransform(child) => DetachError::Child {
            child,
            error: ShapeError::InvalidValue("the child has no Transform"),
        },
        CompoundError::Compound(error) => DetachError::Child {
            child: target,
            error,
        },
        CompoundError::UsedByConstraint(blockers) => DetachError::UsedByConstraint(blockers),
        CompoundError::Native(error) => DetachError::Native(error),
        CompoundError::NotRoot => DetachError::ParentNotRoot,
    }
}

/// The plugin's motion type for a native one.
pub(crate) fn motion_of(motion: MotionType) -> RigidBody {
    match motion {
        MotionType::Static => RigidBody::Static,
        MotionType::Kinematic => RigidBody::Kinematic,
        MotionType::Dynamic => RigidBody::Dynamic,
    }
}

/// The public blocker list of an engine one.
pub(crate) fn public_blockers(list: &[Blocker]) -> Vec<ConstraintBlocker> {
    list.iter()
        .map(|blocker| ConstraintBlocker {
            id: blocker.id,
            joint: blocker.owner.and_then(Entity::try_from_bits),
        })
        .collect()
}

/// The ECS side of a committed detach: the parent keeps its remainder, the target becomes a body
/// at its native pose with zero velocities, and an island's children move to it.
pub(crate) fn apply_detach(world: &mut World, detach: &PendingDetach, id: BodyId) {
    if let Some(mut state) = world.get_mut::<CompoundRoot>(detach.root) {
        state.detaches.pop_front();
        state.wanted = None;
        state.snapshot = detach.remainder.clone();
        state.latest = Some((
            detach.remainder.clone(),
            Arc::clone(&detach.remainder_revision),
        ));
    }
    let pose = world
        .resource::<JoltWorld>()
        .engine()
        .world()
        .body(id)
        .map(|body| (body.position(), body.rotation()));
    let Ok((position, rotation)) = pose else {
        error!("detached body {id:?} cannot be read back");
        return;
    };
    let transform = Transform {
        translation: translation_from_jolt(position),
        rotation: quat_from_jolt(rotation),
        scale: Vec3::ONE,
    };
    let motion = detach.request.motion();
    let target = detach.request.target();
    let velocities = (LinearVelocity(Vec3::ZERO), AngularVelocity(Vec3::ZERO));
    let order = world.get::<SpawnOrder>(target).map(|o| SpawnOrder(o.0));
    let stable = world.get::<StableId>(target).copied();
    let Some(order) = order else {
        error!("detached body {id:?} of {target} has no spawn order");
        return;
    };
    let collider = world
        .get::<Collider>(target)
        .map_or([0; 4], Collider::desc_bits);
    let compound = detach.island.as_ref().map(|_| ISLAND_REVISION);
    let signature = creation_signature(
        motion,
        collider,
        (Some(&transform), Some(&velocities.0), Some(&velocities.1)),
        &order,
        stable.as_ref(),
        false,
        detach.properties.clone(),
        compound,
    );
    let sync = BodySync::created(&signature);
    match &detach.island {
        None => {
            world
                .entity_mut(target)
                .remove::<(ChildOf, CompoundMember)>()
                .insert((
                    motion,
                    transform,
                    velocities.0,
                    velocities.1,
                    BodyHandle(id),
                    sync,
                ));
        }
        Some((snapshot, revision)) => {
            world.entity_mut(target).insert((
                motion,
                transform,
                velocities.0,
                velocities.1,
                BodyHandle(id),
                sync,
                CompoundRoot {
                    revision: ISLAND_REVISION,
                    snapshot: snapshot.clone(),
                    latest: Some((snapshot.clone(), Arc::clone(revision))),
                    has_body: true,
                    ..CompoundRoot::default()
                },
            ));
            for member in &snapshot.members {
                world
                    .entity_mut(member.entity)
                    .insert((ChildOf(target), CompoundMember { parent: target }));
            }
        }
    }
}
