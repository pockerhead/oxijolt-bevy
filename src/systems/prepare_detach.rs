//! The detach half of `Prepare`: validation of the queued commands, the transactions of
//! admitted detach batches, and the ECS side of their outcomes.
//!
//! A batch is every valid request queued on a parent when its build is requested, in the
//! `(key, spawn)` order of the targets read at that moment. One transaction per parent runs it:
//! the outputs are created in that order, the parent publishes its remainder once, and each
//! request ends in a commit, a typed failure, or stays queued for a retry (missing body, stale
//! base, owner taken). Requests leave the parent's queue by target, never by position.

use std::collections::{BTreeMap, BTreeSet};
use std::mem;
use std::sync::Arc;

use bevy::ecs::entity::Entity;
use bevy::ecs::hierarchy::{ChildOf, Children};
use bevy::ecs::world::{DeferredWorld, World};
use bevy::log::error;
use bevy::math::Vec3;
use bevy::transform::components::Transform;
use oxijolt::{BodyError, BodyId, BodySettings, ShapeError};

use crate::components::{AngularVelocity, Collider, LinearVelocity, RigidBody, StableId};
use crate::compound_sync::{
    BuiltBatch, CompoundMember, CompoundRoot, DirtyCompounds, ISLAND_REVISION, MemberInput,
    Snapshot, WatchedPose, is_held, is_scaled_root, member_parent,
};
use crate::compounds::{
    CompoundError, ConstraintBlocker, DetachError, DetachFailed, DetachQueue, DetachRequest,
    FixedChildPoses,
};
use crate::convert::{quat_from_jolt, translation_from_jolt, vec3_from_jolt};
use crate::engine::{
    Blocker, CompoundCommitError, CompoundRevision, DetachBatchOutcome, DetachOutcome,
    DetachOutput, DetachShape, DetachTxn, OrderKey, SpawnSeq,
};
use crate::ownership::{BodyHandle, BodySync, SpawnOrder, assign_spawn_seq};
use crate::properties::Mass;
use crate::property_sync::{PropertyQuery, ResolvedProperties};
use crate::resource::JoltWorld;
use crate::systems::prepare::creation_signature;
use crate::systems::prepare_compounds::CompoundBatch;
use crate::systems::sync_candidates::SyncRecheck;

/// The detach transaction of one parent queued this `Prepare`, with what its outcomes change in
/// the ECS.
pub(crate) struct PendingDetach {
    pub(crate) root: Entity,
    /// The parent's members the batch was built from.
    pub(crate) snapshot: Snapshot,
    /// The outputs, in captured order.
    pub(crate) outputs: Vec<PendingOutput>,
    /// The bits of the parent's accepted mass when the transaction was queued: its `Mass` is
    /// rewritten to the remainder's share only while it still holds them.
    pub(crate) accepted_mass_before: Option<u32>,
}

/// One output of a [`PendingDetach`].
pub(crate) struct PendingOutput {
    pub(crate) request: DetachRequest,
    /// The island's members and geometry, for a [`DetachRequest::Island`].
    pub(crate) island: Option<(Snapshot, Arc<CompoundRevision>)>,
    /// The new body's resolved properties.
    pub(crate) properties: ResolvedProperties,
    /// The new body's `Transform.scale`: the target's scale in the snapshot the batch was built
    /// from (its shape is already scaled by it), `Vec3::ONE` for an island.
    pub(crate) scale: Vec3,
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
        let Some(member) = member_parent(world, child) else {
            return Err((parent, DetachError::NotCompoundChild(child)));
        };
        match parent {
            None => parent = Some(member),
            Some(parent) if parent != member => {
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
    if is_scaled_root(world, parent) {
        return Err((Some(parent), DetachError::ScaledRoot));
    }
    if world.get::<RigidBody>(parent).is_none() {
        return Err((Some(parent), DetachError::NotCompoundChild(children[0])));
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

/// Why a queued detach of `root` can no longer run, checked against its current members (the
/// inputs its build reads, by entity), its `ChildOf` and the island's destination.
pub(crate) fn revalidate(
    world: &World,
    root: Entity,
    request: &DetachRequest,
    members: &BTreeMap<Entity, &MemberInput>,
) -> Option<DetachError> {
    let target = request.target();
    if world.get_entity(target).is_err() {
        return Some(DetachError::TargetGone(target));
    }
    if is_held(world, root) {
        return Some(DetachError::ParentNotRoot);
    }
    if is_scaled_root(world, root) {
        return Some(DetachError::ScaledRoot);
    }
    if let Some(child) = request
        .children()
        .into_iter()
        .find(|child| !members.contains_key(child))
    {
        return Some(DetachError::NotCompoundChild(child));
    }
    match request {
        DetachRequest::Island { destination, .. } if !is_empty_destination(world, *destination) => {
            Some(DetachError::DestinationNotEmpty)
        }
        _ => None,
    }
}

/// A detach batch taken at its eligibility tick, waiting for its transaction.
pub(crate) struct AdmittedBatch {
    pub(crate) root: Entity,
    pub(crate) order: (OrderKey, SpawnSeq),
    /// The requests of the batch, in captured order.
    pub(crate) requests: Vec<DetachRequest>,
    /// The parent's members the batch was built from.
    pub(crate) snapshot: Snapshot,
    pub(crate) built: BuiltBatch,
    /// An inline build from children that differ from the root's published geometry: a static
    /// parent whose outputs all fail publishes them whole (`DetachTxn::publish_whole`).
    pub(crate) inline_edit: bool,
}

/// Builds the one transaction of an admitted batch, an output per accepted command.
///
/// A target whose properties cannot be read (it was despawned, which revalidation excludes) fails
/// alone with [`DetachError::TargetGone`]; the planned remainder is then rebuilt for the outputs
/// that stay. A root that lost its body this tick queues nothing: its next incarnation asks again.
/// Returns whether a transaction was queued.
pub(crate) fn queue_batch(
    world: &mut World,
    admitted: AdmittedBatch,
    batch: &mut CompoundBatch,
) -> bool {
    let AdmittedBatch {
        root,
        order,
        requests,
        snapshot,
        built,
        inline_edit,
    } = admitted;
    let Some(mut planned) = built.planned else {
        return false;
    };
    let Some(body) = world.get::<BodyHandle>(root).map(|handle| handle.0) else {
        return false;
    };
    let base = world
        .resource::<JoltWorld>()
        .engine()
        .compound_of(body)
        .map(|revision| revision.revision);
    // A static parent resolves no mass; the engine ignores it for a natively static one anyway.
    let accepted_mass = world
        .get::<BodySync>(root)
        .and_then(|sync| sync.properties.accepted.mass);
    let mut query = world.query::<PropertyQuery>();
    let mut outputs = Vec::new();
    let mut pending = Vec::new();
    let mut gone = BTreeSet::new();
    let by_target: BTreeMap<Entity, &DetachRequest> =
        requests.iter().map(|r| (r.target(), r)).collect();
    for output in built.outputs {
        let target = output.target;
        let Some(request) = by_target.get(&target).map(|&r| r.clone()) else {
            continue;
        };
        let motion = request.motion();
        let Ok(properties) = query.get(world, target).map(|item| item.resolve(motion)) else {
            gone.insert(target);
            continue;
        };
        let settings = properties.apply(new_settings(motion), motion);
        let (island, scale) = match &output.shape {
            DetachShape::Island(revision) => {
                let children: BTreeSet<Entity> = request.children().into_iter().collect();
                (
                    Some((snapshot.only(&children), Arc::clone(revision))),
                    Vec3::ONE,
                )
            }
            DetachShape::Leaf(_) => {
                let pose = snapshot.members.iter().find(|m| m.entity == target);
                let scale = pose.and_then(|m| m.pose).map_or(Vec3::ONE, |p| p.scale);
                (None, scale)
            }
        };
        outputs.push(DetachOutput {
            owner: target.to_bits(),
            key: output.order,
            parts: output.parts,
            shape: output.shape,
            settings,
            local: output.local,
            is_static: motion == RigidBody::Static,
            inherit_mass: motion != RigidBody::Static && properties.mass.is_none(),
        });
        pending.push(PendingOutput {
            request,
            island,
            properties,
            scale,
        });
    }
    let mut failed: Vec<(Entity, DetachError)> = gone
        .iter()
        .map(|&target| (target, DetachError::TargetGone(target)))
        .collect();
    if !gone.is_empty() && !outputs.is_empty() {
        let taken: BTreeSet<usize> = outputs
            .iter()
            .flat_map(|output| output.parts.iter().copied())
            .collect();
        let kept = built
            .parts
            .iter()
            .enumerate()
            .filter(|(slot, _)| !taken.contains(slot))
            .map(|(_, part)| part);
        match CompoundRevision::from_parts(kept, planned.revision) {
            Ok(revision) => planned = revision,
            Err(error) => {
                failed.extend(pending.drain(..).map(|output| {
                    let target = output.request.target();
                    (target, detach_error(CompoundError::Compound(error), target))
                }));
                outputs.clear();
            }
        }
    }
    if !failed.is_empty() {
        let targets: BTreeSet<Entity> = failed.iter().map(|(target, _)| *target).collect();
        if let Some(mut state) = world.get_mut::<CompoundRoot>(root) {
            state.detaches.retain(|r| !targets.contains(&r.target()));
            state.wanted = None;
        }
        batch
            .detach_failed
            .extend(failed.into_iter().map(|(target, error)| DetachFailed {
                target,
                parent: Some(root),
                error,
            }));
        world.resource_mut::<DirtyCompounds>().0.insert(root);
    }
    if outputs.is_empty() {
        return false;
    }
    batch
        .incoming
        .extend(pending.iter().map(|o| o.request.target()));
    batch.detaches.push(DetachTxn {
        parent: root.to_bits(),
        order,
        base,
        revision: planned.revision,
        parts: built.parts,
        planned,
        certified: built.certified,
        whole_mass: accepted_mass.map(f32::from_bits),
        outputs,
        publish_whole: inline_edit,
    });
    batch.pending.push(PendingDetach {
        root,
        snapshot,
        outputs: pending,
        accepted_mass_before: accepted_mass,
    });
    true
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
            error: ShapeError::InvalidValue("the child has no Transform").into(),
        },
        CompoundError::Compound(error) => DetachError::Child {
            child: target,
            error: error.into(),
        },
        CompoundError::UsedByConstraint(blockers) => DetachError::UsedByConstraint(blockers),
        CompoundError::Native(error) => DetachError::Native(error),
        CompoundError::NotRoot => DetachError::ParentNotRoot,
        CompoundError::ScaledRoot => DetachError::ScaledRoot,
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

/// The ECS side of one detach transaction's outcome: every committed or finally failed request
/// leaves the parent's queue (by target), the others stay for a retry; the parent's bookkeeping
/// is updated once; then each committed target, in captured order, becomes its body.
pub(crate) fn apply_batch(
    world: &mut World,
    pending: &PendingDetach,
    outcome: &DetachBatchOutcome,
    failed: &mut Vec<DetachFailed>,
) {
    let root = pending.root;
    let mut committed = Vec::new();
    let mut done = BTreeSet::new();
    let mut breach = false;
    let by_owner: BTreeMap<u64, &PendingOutput> = pending
        .outputs
        .iter()
        .map(|o| (o.request.target().to_bits(), o))
        .collect();
    for result in &outcome.outputs {
        let Some(&output) = by_owner.get(&result.owner) else {
            continue;
        };
        let target = output.request.target();
        breach |= result.breach;
        let error = match &result.result {
            Ok(id) => {
                committed.push((output, result, *id));
                done.insert(target);
                continue;
            }
            Err(error) => error,
        };
        let error = match error {
            CompoundCommitError::MassShareUnknown => DetachError::MassShareUnknown,
            CompoundCommitError::RemainderRefused(error) => DetachError::RemainderRefused(*error),
            CompoundCommitError::UsedByConstraint(list) => {
                DetachError::UsedByConstraint(public_blockers(list))
            }
            CompoundCommitError::Native(error) => DetachError::Native(*error),
            CompoundCommitError::Remainder(error) => DetachError::Child {
                child: target,
                error: (*error).into(),
            },
            // Not a refusal of the request: it is built again at the next `Prepare`.
            CompoundCommitError::MissingBody
            | CompoundCommitError::Stale { .. }
            | CompoundCommitError::OwnerTaken => continue,
        };
        done.insert(target);
        failed.push(DetachFailed {
            target,
            parent: Some(root),
            error,
        });
    }
    if breach {
        let allocation = outcome.outputs.iter().any(|o| {
            o.breach && o.result == Err(CompoundCommitError::Native(BodyError::AllocationFailed))
        });
        let what = if allocation {
            "a native allocation failed (a resource failure, not a refusal)"
        } else {
            "a native call failed (a breach of the extent certificate or of a native check)"
        };
        if outcome.contained {
            error!(
                "detach from {root}: {what} after the checks passed; the bodies created for this \
                 batch were removed again and its commands failed"
            );
        } else {
            error!(
                "detach from {root}: {what} after the checks passed, in the remainder fallback; \
                 only the commands that failed this way failed, nothing was removed"
            );
        }
    }
    if let Some(mut state) = world.get_mut::<CompoundRoot>(root) {
        state.detaches.retain(|r| !done.contains(&r.target()));
        state.wanted = None;
        if let Some(published) = &outcome.published {
            let children: BTreeSet<Entity> = committed
                .iter()
                .flat_map(|(output, _, _)| output.request.children())
                .collect();
            let remainder = pending.snapshot.without(&children);
            state.snapshot = remainder.clone();
            state.latest = Some((remainder, Arc::clone(published)));
        }
    }
    if outcome.published.is_some() {
        apply_remainder_motion(world, pending, outcome);
    }
    world.resource_mut::<DirtyCompounds>().0.insert(root);
    for (output, result, id) in committed {
        apply_output(world, output, result, id);
    }
}

/// The ECS side of a published remainder of a moving parent: its mass share becomes the accepted
/// mass (and its `Mass`, unless that was changed or removed while the detach waited), and a
/// dynamic parent's corrected linear velocity is read back (unless `LinearVelocity` was changed).
fn apply_remainder_motion(
    world: &mut World,
    pending: &PendingDetach,
    outcome: &DetachBatchOutcome,
) {
    let root = pending.root;
    let Some((dynamic, cached_linear)) = world
        .get::<BodySync>(root)
        .map(|sync| (sync.motion == RigidBody::Dynamic, sync.linear))
    else {
        return;
    };
    let mass_unchanged =
        world.get::<Mass>(root).map(|mass| mass.0.to_bits()) == pending.accepted_mass_before;
    let linear = if dynamic {
        let id = world.get::<BodyHandle>(root).map(|handle| handle.0);
        let engine = world.resource::<JoltWorld>().engine();
        id.and_then(|id| engine.world().body(id).ok())
            .map(|body| vec3_from_jolt(body.linear_velocity()))
    } else {
        None
    };
    let linear_unchanged = world
        .get::<LinearVelocity>(root)
        .is_some_and(|v| v.0.to_array().map(f32::to_bits) == cached_linear);
    // `sync_properties` compares the `Mass` request with the accepted mass written below.
    if outcome.remainder_mass.is_some()
        && let Some(mut recheck) = world.get_resource_mut::<SyncRecheck>()
    {
        recheck.properties.insert(root);
    }
    let mut entity = world.entity_mut(root);
    if let Some(share) = outcome.remainder_mass {
        if let Some(mut sync) = entity.get_mut::<BodySync>() {
            sync.properties.accepted.mass = Some(share.to_bits());
            sync.properties.rejected.mass = None;
        }
        if mass_unchanged && let Some(mut mass) = entity.get_mut::<Mass>() {
            mass.0 = share;
        }
    }
    if let Some(linear) = linear
        && linear_unchanged
    {
        if let Some(mut velocity) = entity.get_mut::<LinearVelocity>() {
            velocity.0 = linear;
        }
        if let Some(mut sync) = entity.get_mut::<BodySync>() {
            sync.linear = linear.to_array().map(f32::to_bits);
        }
    }
}

/// The ECS side of a committed output: the target becomes a body at its native pose with its
/// native velocities (and its inherited `Mass`, if any), and an island's children move to it.
fn apply_output(world: &mut World, detach: &PendingOutput, outcome: &DetachOutcome, id: BodyId) {
    let state = world
        .resource::<JoltWorld>()
        .engine()
        .world()
        .body(id)
        .map(|body| {
            (
                body.position(),
                body.rotation(),
                body.linear_velocity(),
                body.angular_velocity(),
            )
        });
    let Ok((position, rotation, linear, angular)) = state else {
        error!("detached body {id:?} cannot be read back");
        return;
    };
    let transform = Transform {
        translation: translation_from_jolt(position),
        rotation: quat_from_jolt(rotation),
        scale: detach.scale,
    };
    let motion = detach.request.motion();
    let target = detach.request.target();
    let velocities = (
        LinearVelocity(vec3_from_jolt(linear)),
        AngularVelocity(vec3_from_jolt(angular)),
    );
    let mut properties = detach.properties.clone();
    if let Some(mass) = outcome.mass {
        properties.mass = Some(mass.to_bits());
    }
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
        properties,
        compound,
    );
    let sync = BodySync::created(&signature);
    match &detach.island {
        None => {
            // `ChildOf` goes while the membership still names the parent, so its removal
            // observer marks the parent for a rescan.
            let mut entity = world.entity_mut(target);
            entity.remove::<(ChildOf, WatchedPose)>();
            if let Some(mut membership) = entity.get_mut::<CompoundMember>() {
                membership.parent = None;
            }
            entity.insert((
                motion,
                transform,
                velocities.0,
                velocities.1,
                BodyHandle(id),
                sync,
            ));
            if let Some(mass) = outcome.mass {
                entity.insert(Mass(mass));
            }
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
            if let Some(mass) = outcome.mass {
                world.entity_mut(target).insert(Mass(mass));
            }
            // The same watch policy as a rescan, so the next one changes nothing.
            let fixed = world.get::<FixedChildPoses>(target).is_some();
            for member in &snapshot.members {
                let mut entity = world.entity_mut(member.entity);
                entity.insert((
                    ChildOf(target),
                    CompoundMember {
                        parent: Some(target),
                    },
                ));
                if fixed && entity.contains::<Transform>() {
                    entity.remove::<WatchedPose>();
                } else {
                    entity.insert(WatchedPose);
                }
            }
        }
    }
}
