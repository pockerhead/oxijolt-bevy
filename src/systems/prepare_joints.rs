//! The joint half of `Prepare`: joint requests, their outcomes, the enabled toggle and live edits.

use std::collections::{BTreeMap, BTreeSet};

use bevy::ecs::change_detection::{DetectChanges, Ref};
use bevy::ecs::entity::Entity;
use bevy::ecs::query::{AnyOf, Has, QueryState, Without};
use bevy::ecs::world::World;
use bevy::log::{error, warn};
use oxijolt::AnyConstraintId;

use crate::components::StableId;
use crate::diagnostics::JoltDiagnostics;
use crate::engine::{
    CreationError, CreationObject, JointRequest, NativeObject, OrderKey, PrepareReport,
    RemovalError,
};
use crate::joint_diagnostics::{
    JointCreationError, JointCreationFailed, JointLiveChangeUnsupported, JointOrphaned,
    JointRemovalFailed, JointRemovalFailure,
};
use crate::joint_ownership::{JointAttemptInputs, JointHandle, JointRejected, JointSync};
use crate::joints::{
    DistanceJoint, FixedJoint, GearJoint, HingeJoint, JointAuthoring, JointDisabled, PointJoint,
    PulleyJoint, RackAndPinionJoint, SixDofJoint, SliderJoint,
};
use crate::ownership::SpawnOrder;
use crate::resource::JoltWorld;

/// Every joint kind, at least one present.
pub(crate) type AnyJoint = AnyOf<(
    Ref<'static, FixedJoint>,
    Ref<'static, PointJoint>,
    Ref<'static, HingeJoint>,
    Ref<'static, SliderJoint>,
    Ref<'static, DistanceJoint>,
    Ref<'static, SixDofJoint>,
    Ref<'static, PulleyJoint>,
    Ref<'static, GearJoint>,
    Ref<'static, RackAndPinionJoint>,
)>;

/// One item of [`AnyJoint`].
type JointRefs<'a> = (
    Option<Ref<'a, FixedJoint>>,
    Option<Ref<'a, PointJoint>>,
    Option<Ref<'a, HingeJoint>>,
    Option<Ref<'a, SliderJoint>>,
    Option<Ref<'a, DistanceJoint>>,
    Option<Ref<'a, SixDofJoint>>,
    Option<Ref<'a, PulleyJoint>>,
    Option<Ref<'a, GearJoint>>,
    Option<Ref<'a, RackAndPinionJoint>>,
);

/// Entities with a joint component and no native joint, not held back by `JointDisabled`.
pub(crate) type JointCandidates = QueryState<
    (
        Entity,
        AnyJoint,
        &'static SpawnOrder,
        Option<Ref<'static, StableId>>,
        Option<&'static JointRejected>,
    ),
    (Without<JointHandle>, Without<JointDisabled>),
>;

/// Entities holding a native joint handle.
pub(crate) type LiveJoints = QueryState<(
    Entity,
    &'static JointHandle,
    &'static JointSync,
    Has<JointDisabled>,
    AnyJoint,
)>;

/// A joint creation the ECS side asked for or rejected, with what its retry rule needs.
struct Attempt {
    entity: Entity,
    stable: Option<u64>,
    has_order: bool,
    /// The first present joint component (in kind order); the only one unless `SeveralKinds`.
    authoring: JointAuthoring,
}

/// The joint creations of one `Prepare`.
pub(crate) struct JointBatch {
    pub(crate) requests: Vec<JointRequest>,
    attempts: BTreeMap<u64, Attempt>,
    rejections: Vec<(Attempt, JointCreationError)>,
}

/// How many kinds are present, whether any of them changed since the last `Prepare`, and the first
/// one present.
fn read_joint(refs: &JointRefs<'_>) -> (usize, bool, Option<JointAuthoring>) {
    let (fixed, point, hinge, slider, distance, six_dof, pulley, gear, rack) = refs;
    let mut count = 0;
    let mut changed = false;
    let mut first = None;
    macro_rules! visit {
        ($component:expr, $wrap:expr) => {
            if let Some(component) = $component {
                count += 1;
                changed |= component.is_changed();
                if first.is_none() {
                    first = Some($wrap((**component).clone()));
                }
            }
        };
    }
    visit!(fixed, JointAuthoring::Fixed);
    visit!(point, JointAuthoring::Point);
    visit!(hinge, JointAuthoring::Hinge);
    visit!(slider, JointAuthoring::Slider);
    visit!(distance, JointAuthoring::Distance);
    visit!(six_dof, |joint| JointAuthoring::SixDof(Box::new(joint)));
    visit!(pulley, JointAuthoring::Pulley);
    visit!(gear, JointAuthoring::Gear);
    visit!(rack, JointAuthoring::RackAndPinion);
    (count, changed, first)
}

/// Whether any joint component changed since the last `Prepare`, without cloning it.
fn any_changed(refs: &JointRefs<'_>) -> bool {
    let (fixed, point, hinge, slider, distance, six_dof, pulley, gear, rack) = refs;
    fixed.as_ref().is_some_and(DetectChanges::is_changed)
        || point.as_ref().is_some_and(DetectChanges::is_changed)
        || hinge.as_ref().is_some_and(DetectChanges::is_changed)
        || slider.as_ref().is_some_and(DetectChanges::is_changed)
        || distance.as_ref().is_some_and(DetectChanges::is_changed)
        || six_dof.as_ref().is_some_and(DetectChanges::is_changed)
        || pulley.as_ref().is_some_and(DetectChanges::is_changed)
        || gear.as_ref().is_some_and(DetectChanges::is_changed)
        || rack.as_ref().is_some_and(DetectChanges::is_changed)
}

/// Builds the joint requests and the local rejections of this `Prepare`.
///
/// A candidate rejected before is skipped while its component and `StableId` are unchanged, the
/// entities it names resolve to the same live bodies and joints, and none of its bodies is in
/// `incoming` (entities that become bodies through a detach in this `Prepare`, before the joints
/// are created). Iteration order does not matter: the engine sorts by `(OrderKey, SpawnSeq)`, never
/// by entity.
pub(crate) fn gather_joints(
    world: &World,
    candidates: &mut JointCandidates,
    incoming: &BTreeSet<Entity>,
) -> JointBatch {
    let engine = world.resource::<JoltWorld>().engine();
    let mut batch = JointBatch {
        requests: Vec::new(),
        attempts: BTreeMap::new(),
        rejections: Vec::new(),
    };
    for (entity, refs, order, stable, rejected) in candidates.iter(world) {
        let (count, changed, authoring) = read_joint(&refs);
        let Some(authoring) = authoring else {
            continue;
        };
        let stable_changed = stable.as_ref().is_some_and(DetectChanges::is_changed);
        let stable = stable.map(|id| id.0);
        let has_order = order.0.is_some();
        if let Some(JointRejected(previous)) = rejected
            && !changed
            && !stable_changed
            && !authoring
                .bodies()
                .iter()
                .any(|body| incoming.contains(body))
            && *previous == JointAttemptInputs::resolve(engine, stable, has_order, Some(&authoring))
        {
            continue;
        }
        let attempt = Attempt {
            entity,
            stable,
            has_order,
            authoring,
        };
        if count > 1 {
            batch
                .rejections
                .push((attempt, JointCreationError::SeveralKinds));
            continue;
        }
        let Some(seq) = order.0 else {
            batch
                .rejections
                .push((attempt, JointCreationError::MissingSpawnOrder));
            continue;
        };
        let owner = entity.to_bits();
        batch.requests.push(JointRequest {
            owner,
            key: OrderKey::new(stable.map(crate::engine::StableId), seq),
            spawn: seq,
            bodies: attempt.authoring.bodies().map(Entity::to_bits),
            desc: attempt.authoring.desc(),
        });
        batch.attempts.insert(owner, attempt);
    }
    batch
}

/// Applies the joint outcomes of `report`: orphans lose their handle and get `JointDisabled`,
/// created joints get their handle, failures their retry cache. Returns the orphan and creation
/// failure messages.
pub(crate) fn apply_joint_outcomes(
    world: &mut World,
    mut batch: JointBatch,
    report: &PrepareReport,
) -> (Vec<JointOrphaned>, Vec<JointCreationFailed>) {
    let mut orphaned = Vec::new();
    for orphan in &report.orphaned_joints {
        let entity = Entity::try_from_bits(orphan.owner);
        let held =
            entity.and_then(|entity| world.get::<JointHandle>(entity).map(|handle| handle.0));
        match (entity, held) {
            (Some(entity), Some(id)) if id == orphan.joint => {
                // The record is gone, so the handle hook queues nothing.
                world
                    .entity_mut(entity)
                    .remove::<(JointHandle, JointSync)>()
                    .insert(JointDisabled);
                orphaned.push(JointOrphaned {
                    entity,
                    joint: orphan.joint,
                });
            }
            // Unreachable: a despawn or an explicit removal marks the joint requested, and a
            // requested removal is not an orphan.
            _ => error!(
                "orphaned joint {:?} of owner {} has no matching handle",
                orphan.joint, orphan.owner
            ),
        }
    }

    for &(owner, id) in &report.created_joints {
        let Some(attempt) = batch.attempts.get(&owner) else {
            continue;
        };
        let sync = JointSync {
            enabled: true,
            authored: attempt.authoring.clone(),
        };
        match world.get_entity_mut(attempt.entity) {
            Ok(mut entity) => {
                entity
                    .insert((JointHandle(id), sync))
                    .remove::<JointRejected>();
            }
            Err(_) => {
                // Unreachable: the entity was alive at the start of this exclusive system.
                error!(
                    "joint {id:?} was created for a dead entity {}; removing it",
                    attempt.entity
                );
                if let Err(err) = world
                    .resource_mut::<JoltWorld>()
                    .engine_mut()
                    .queue_joint_removal(id)
                {
                    error!("joint {id:?} has no record: {err:?}");
                }
            }
        }
    }

    for failure in &report.creation_failures {
        if failure.object != CreationObject::Joint {
            continue;
        }
        let Some(attempt) = batch.attempts.remove(&failure.owner) else {
            continue;
        };
        let error = match failure.error {
            CreationError::Joint(error) => JointCreationError::Native(error),
            CreationError::MissingBody { owner } => match Entity::try_from_bits(owner) {
                Some(entity) => JointCreationError::MissingBody { entity },
                None => continue,
            },
            CreationError::MissingReference { owner } => match Entity::try_from_bits(owner) {
                Some(entity) => JointCreationError::MissingReference { entity },
                None => continue,
            },
            CreationError::WrongReferenceKind { owner, kind } => {
                match Entity::try_from_bits(owner) {
                    Some(entity) => JointCreationError::WrongReferenceKind { entity, kind },
                    None => continue,
                }
            }
            // No native call happened: the owner's previous joint still waits for removal (that
            // failure is reported on its own). Retried at the next `Prepare`.
            CreationError::OwnerTaken => continue,
            CreationError::Body(_) => {
                error!(
                    "unexpected creation outcome for joint of {}: {failure:?}",
                    attempt.entity
                );
                continue;
            }
        };
        batch.rejections.push((attempt, error));
    }

    // The inputs are taken after this `Prepare`: a dependency created in it changes them, so the
    // next `Prepare` retries only once something changes again.
    let rejections: Vec<(Entity, JointAttemptInputs, JointCreationError)> = {
        let engine = world.resource::<JoltWorld>().engine();
        batch
            .rejections
            .into_iter()
            .map(|(attempt, error)| {
                let inputs = JointAttemptInputs::resolve(
                    engine,
                    attempt.stable,
                    attempt.has_order,
                    Some(&attempt.authoring),
                );
                (attempt.entity, inputs, error)
            })
            .collect()
    };
    let mut creation_failed = Vec::new();
    for (entity, inputs, error) in rejections {
        if let Ok(mut entity_mut) = world.get_entity_mut(entity) {
            entity_mut.insert(JointRejected(inputs));
        }
        warn!("joint of {entity} was not created: {error}");
        creation_failed.push(JointCreationFailed { entity, error });
    }
    (orphaned, creation_failed)
}

/// Updates the joint lists of the diagnostics from `report` and returns the removal failures that
/// are new since the last `Prepare`.
pub(crate) fn record_joint_diagnostics(
    world: &mut World,
    report: &PrepareReport,
) -> Vec<JointRemovalFailed> {
    let failures: Vec<JointRemovalFailure> = report
        .removal_failures
        .iter()
        .filter_map(|failure| match (failure.object, failure.error) {
            (NativeObject::Joint(joint), RemovalError::Joint(error)) => Some(JointRemovalFailure {
                entity: Entity::try_from_bits(failure.owner)?,
                joint,
                error,
            }),
            _ => None,
        })
        .collect();
    let duplicates: Vec<(StableId, Vec<Entity>)> = report
        .duplicate_joint_stable_ids
        .iter()
        .map(|duplicate| {
            let entities = duplicate
                .owners
                .iter()
                .filter_map(|&owner| Entity::try_from_bits(owner))
                .collect();
            (StableId(duplicate.stable.0), entities)
        })
        .collect();

    let mut diagnostics = world.resource_mut::<JoltDiagnostics>();
    let new: Vec<JointRemovalFailed> = failures
        .iter()
        .filter(|failure| !diagnostics.joint_removal_failures.contains(failure))
        .map(|failure| JointRemovalFailed {
            entity: failure.entity,
            joint: failure.joint,
            error: failure.error,
        })
        .collect();
    diagnostics.joint_removal_failures = failures;
    if !duplicates.is_empty() {
        warn!("joints share a StableId in one creation batch: {duplicates:?}");
    }
    diagnostics.duplicate_joint_stable_ids = duplicates;
    for message in &new {
        warn!(
            "native removal of joint {:?} of {} fails: {}",
            message.joint, message.entity, message.error
        );
    }
    new
}

/// Applies `JointDisabled` changes to live joints, in ascending raw id order, and reports live
/// edits of joint components. Only joints whose record is live and owned by their entity take part.
///
/// The enabled state is a value cache (`JointSync`), not a removal buffer: a removal of
/// `JointDisabled` between two fixed ticks is still seen. A failed native call leaves the cache as
/// it was, so it is tried again at the next `Prepare`.
pub(crate) fn sync_live_joints(
    world: &mut World,
    live: &mut LiveJoints,
) -> Vec<JointLiveChangeUnsupported> {
    let mut toggles = Vec::new();
    let mut toggled: BTreeMap<u32, Entity> = BTreeMap::new();
    let mut edits: Vec<(Entity, AnyConstraintId, JointAuthoring)> = Vec::new();
    {
        let world: &World = world;
        let engine = world.resource::<JoltWorld>().engine();
        for (entity, handle, sync, disabled, refs) in live.iter(world) {
            let id = handle.0;
            if engine.owner_of_joint(id) != Some(entity.to_bits()) {
                continue;
            }
            if sync.enabled == disabled {
                toggles.push((id, !disabled));
                toggled.insert(id.to_raw(), entity);
            }
            if any_changed(&refs)
                && let (_, _, Some(authoring)) = read_joint(&refs)
                && !authoring.same_value(&sync.authored)
            {
                edits.push((entity, id, authoring));
            }
        }
    }

    if !toggles.is_empty() {
        let applied = world
            .resource_mut::<JoltWorld>()
            .engine_mut()
            .set_joints_enabled(toggles);
        for (id, enabled, result) in applied {
            let Some(&entity) = toggled.get(&id.to_raw()) else {
                continue;
            };
            match result {
                Ok(()) => {
                    if let Some(mut sync) = world.get_mut::<JointSync>(entity) {
                        sync.enabled = enabled;
                    }
                }
                Err(err) => error!(
                    "joint {id:?} of {entity} could not be {}: {err}",
                    if enabled { "enabled" } else { "disabled" }
                ),
            }
        }
    }

    edits.sort_by_key(|(_, id, _)| id.to_raw());
    let mut messages = Vec::with_capacity(edits.len());
    for (entity, joint, authoring) in edits {
        let kind = authoring.kind();
        if let Some(mut sync) = world.get_mut::<JointSync>(entity) {
            sync.authored = authoring;
        }
        warn!("joint {joint:?} of {entity} was edited live; the native joint keeps its values");
        messages.push(JointLiveChangeUnsupported {
            entity,
            joint,
            kind,
        });
    }
    messages
}
