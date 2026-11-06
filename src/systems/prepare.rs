//! `Prepare`: the tick decision, native removals and creations, and the handles they give.

use std::collections::BTreeMap;
use std::mem;
use std::sync::Arc;
use std::time::Instant;

use bevy::ecs::entity::Entity;
use bevy::ecs::error::Result;
use bevy::ecs::hierarchy::ChildOf;
use bevy::ecs::query::{Has, QueryItem, QueryState, Without};
use bevy::ecs::world::World;
use bevy::log::{debug, error, info_span, warn};
use bevy::math::Vec3;
use bevy::time::{Fixed, Time};
use bevy::transform::components::Transform;
use oxijolt::{BodySettings, Shape};

#[cfg(feature = "character")]
use crate::character::prepare::{CharacterQueries, apply_characters, queue_characters};
use crate::components::{AngularVelocity, Collider, LinearVelocity, RigidBody, ShapeRef, StableId};
use crate::compound_sync::CompoundRoot;
use crate::convert::{quat_to_jolt, translation_to_jolt, vec3_to_jolt};
use crate::diagnostics::{
    BodyCreationError, BodyCreationFailed, BodyRemovalFailed, BodyRemovalFailure, JoltDiagnostics,
};
use crate::engine::{
    BodyRequest, CompoundRevision, CreationError, CreationObject, Engine, NativeObject, OrderKey,
    PrepareReport, RemovalError, SpawnSeq,
};
use crate::ownership::{
    BodyHandle, BodySync, ColliderGeneration, CreationFailed, CreationSignature, SpawnOrder,
};
use crate::property_sync::{PropertyQuery, ResolvedProperties};
use crate::resource::JoltWorld;
use crate::schedule::{PhysicsPaused, PhysicsStep, StepConfig, TickPlan};
use crate::systems::prepare_breakables::{BreakableEntities, StaleBreakables, sync_breakables};
use crate::systems::prepare_budget::{
    Admission, GatherProfile, admit_within_budget, count, end_deferred, log_body_profile,
    reconcile_deferred, record_deferred,
};
use crate::systems::prepare_compounds::{
    CompoundQueries, apply_compound_outcomes, prepare_compounds,
};
use crate::systems::prepare_hulls::{
    HullWorld, Waiting, admit_and_reconcile, end_records, record_waiting,
};
use crate::systems::prepare_joint_solver::{SolverJoints, StaleSolverJoints, sync_joint_solver};
use crate::systems::prepare_joints::{
    JointCandidates, LiveJoints, apply_joint_outcomes, gather_joints, record_joint_diagnostics,
    sync_live_joints,
};

/// Writes where this `Prepare`'s detach transactions spent their time, as one debug event of
/// target `oxijolt_bevy::detach_profile` (durations in nanoseconds), when any ran. Its
/// `optimize_ns` is the same call as `optimize_ns` of the `body_profile` event: never sum the two.
fn log_detach_profile(report: &PrepareReport) {
    let profile = &report.detach_profile;
    if profile.batches == 0 {
        return;
    }
    let nanos =
        |duration: std::time::Duration| u64::try_from(duration.as_nanos()).unwrap_or(u64::MAX);
    debug!(
        target: "oxijolt_bevy::detach_profile",
        batches = profile.batches,
        outputs = profile.outputs,
        created = profile.created,
        create_ns = nanos(profile.create),
        set_shape_ns = nanos(profile.set_shape),
        remainder_ns = nanos(profile.remainder),
        whole_ns = nanos(profile.whole),
        check_ns = nanos(profile.check),
        checks = profile.checks,
        body_check_ns = nanos(profile.body_check),
        body_checks = profile.body_checks,
        fallback_commits = profile.fallback_commits,
        fallback_outputs = profile.fallback_outputs,
        optimize_ns = nanos(profile.optimize),
        "detach batches"
    );
}

/// The query items of a leaf body candidate.
pub(crate) type CandidateData = (
    Entity,
    &'static RigidBody,
    &'static Collider,
    Option<&'static Transform>,
    Option<&'static LinearVelocity>,
    Option<&'static AngularVelocity>,
    &'static SpawnOrder,
    Option<&'static StableId>,
    Has<ChildOf>,
    Option<&'static CreationFailed>,
    PropertyQuery,
    Option<&'static ColliderGeneration>,
);

/// Entities with `RigidBody` and `Collider` and no native body yet; a missing creation input is
/// reported.
pub(crate) type Candidates =
    QueryState<CandidateData, (Without<BodyHandle>, Without<CompoundRoot>)>;

/// One leaf body candidate.
pub(crate) type CandidateRow<'w, 's> = QueryItem<'w, 's, CandidateData>;

/// What the leaf candidates of one `Prepare` gave: requests (with the compound roots' requests
/// queued before them), rejections and hull waits.
pub(crate) struct LeafGather {
    /// The owner key of every request, with its entity and creation signature.
    pub(crate) owners: BTreeMap<u64, (Entity, CreationSignature)>,
    pub(crate) requests: Vec<BodyRequest>,
    pub(crate) rejections: Vec<(Entity, CreationSignature, BodyCreationError)>,
    pub(crate) waiting: Vec<Waiting>,
    /// The leaf requests queued.
    pub(crate) admitted: u32,
}

impl LeafGather {
    /// Turns one candidate into a request, a rejection or a hull wait, or skips it when its
    /// inputs equal a recorded failure. Returns whether it queued a request.
    pub(crate) fn row(&mut self, row: &CandidateRow<'_, '_>, hulls: &HullWorld) -> bool {
        let &(
            entity,
            motion,
            collider,
            transform,
            linear,
            angular,
            order,
            stable,
            has_parent,
            failed,
            _,
            generation,
        ) = row;
        let signature = signature_of(row);
        if failed.is_some_and(|failed| failed.0 == signature) {
            return false;
        }
        let shape = match collider.shape_ref() {
            ShapeRef::Ready(shape) => Arc::clone(shape),
            ShapeRef::Hull(source) => {
                let spawn = match precheck(order, has_parent, (transform, linear, angular)) {
                    Ok((spawn, ..)) => spawn,
                    Err(error) => {
                        self.rejections.push((entity, signature, error));
                        return false;
                    }
                };
                if !hulls.is_ready(source.id()) {
                    self.waiting.push(Waiting {
                        entity,
                        source: Arc::clone(source),
                        generation: generation.map_or(0, |g| g.0),
                        spawn,
                    });
                    return false;
                }
                match source.resolve() {
                    Ok(shape) => shape,
                    Err(error) => {
                        self.rejections.push((
                            entity,
                            signature,
                            BodyCreationError::Collider(error),
                        ));
                        return false;
                    }
                }
            }
        };
        match attempt(
            entity,
            *motion,
            (&shape, None),
            (transform, linear, angular),
            order,
            stable,
            has_parent,
            &signature.properties,
        ) {
            Attempt::Request(request) => {
                self.owners.insert(request.owner, (entity, signature));
                self.requests.push(request);
                self.admitted += 1;
                true
            }
            Attempt::Rejected(error) => {
                self.rejections.push((entity, signature, error));
                false
            }
        }
    }
}

/// The creation signature of a leaf candidate.
pub(crate) fn signature_of(row: &CandidateRow<'_, '_>) -> CreationSignature {
    let (
        _,
        motion,
        collider,
        transform,
        linear,
        angular,
        order,
        stable,
        has_parent,
        _,
        properties,
        _,
    ) = row;
    creation_signature(
        **motion,
        collider.desc_bits(),
        (*transform, *linear, *angular),
        order,
        *stable,
        *has_parent,
        properties.resolve(**motion),
        None,
    )
}

/// One body creation the ECS side asks for, or a rejection found before any native call.
pub(crate) enum Attempt {
    Request(BodyRequest),
    Rejected(BodyCreationError),
}

/// The queries of the per-joint options: breakables and solver overrides.
pub(crate) type JointOptionQueries<'a> = (
    &'a mut BreakableEntities,
    &'a mut StaleBreakables,
    &'a mut SolverJoints,
    &'a mut StaleSolverJoints,
);

/// Decides the tick, removes and creates native bodies and joints, attaches handles, applies the
/// joint toggle, the solver overrides and the breakable registry, and reports failures.
///
/// Exclusive, so nothing runs between a native creation and its handle insert: at an update
/// boundary no live record lacks its handle. Expected failures are reported, never returned.
pub(crate) fn prepare(
    world: &mut World,
    candidates: &mut Candidates,
    joint_candidates: &mut JointCandidates,
    live_joints: &mut LiveJoints,
    (breakables, stale_breakables, solver_joints, stale_solver): JointOptionQueries<'_>,
    compound_queries: CompoundQueries<'_>,
    #[cfg(feature = "character")] character_queries: CharacterQueries<'_>,
) -> Result {
    let _span = info_span!("oxijolt_bevy_prepare").entered();
    let paused = world.resource::<PhysicsPaused>().0;
    let dt = world
        .get_resource::<Time<Fixed>>()
        .map_or(0.0, |time| time.timestep().as_secs_f32());
    let substeps = world.resource::<StepConfig>().substeps;
    let latency = u64::from(world.resource::<StepConfig>().compound_latency.get());
    let budget = world.resource::<StepConfig>().creation_budget;
    let physics_step = world.resource::<PhysicsStep>().get();
    let check = Engine::check_step(dt, substeps);
    let steps = !paused && check.is_ok();
    *world.resource_mut::<TickPlan>() = TickPlan {
        steps,
        executed: false,
        dt,
        substeps,
    };
    world.resource_mut::<JoltDiagnostics>().step_error = check.err();

    let mut compound = {
        let _s = info_span!("oxijolt_bevy_prepare_compounds").entered();
        prepare_compounds(world, compound_queries, physics_step, latency)
    };

    // Iteration order does not matter: the engine sorts by `(OrderKey, SpawnSeq)`, never by entity.
    let mut leaves = LeafGather {
        owners: compound
            .owners
            .iter()
            .map(|(owner, entity, signature)| (*owner, (*entity, signature.clone())))
            .collect(),
        requests: mem::take(&mut compound.bodies),
        rejections: mem::take(&mut compound.rejections),
        waiting: Vec::new(),
        admitted: 0,
    };
    let compound_rejections = leaves.rejections.len();
    let _s = info_span!("oxijolt_bevy_prepare_ledgers").entered();
    let mut invalidated = admit_and_reconcile(world, physics_step);
    invalidated.extend(reconcile_deferred(world));
    drop(_s);
    let _s = info_span!("oxijolt_bevy_prepare_gather").entered();
    let gather_start = Instant::now();
    let mut gather = GatherProfile::default();
    let admission = {
        let hulls = world.resource::<JoltWorld>().hulls();
        let rows = candidates.iter(world).inspect(|_| gather.candidates += 1);
        match budget {
            None => {
                for row in rows {
                    leaves.row(&row, hulls);
                }
                Admission::default()
            }
            Some(budget) => admit_within_budget(rows, hulls, budget, &mut leaves),
        }
    };
    gather.gather = gather_start.elapsed();
    gather.admitted = leaves.admitted;
    gather.rejected = count(leaves.rejections.len() - compound_rejections);
    drop(_s);
    let LeafGather {
        owners,
        requests,
        mut rejections,
        waiting,
        ..
    } = leaves;
    let _s = info_span!("oxijolt_bevy_prepare_records").entered();
    record_waiting(world, waiting, physics_step, latency);
    record_deferred(world, admission.deferred);
    drop(_s);

    let _s = info_span!("oxijolt_bevy_prepare_joints_gather").entered();
    let mut joints = gather_joints(world, joint_candidates, &compound.incoming);
    #[cfg(feature = "character")]
    let characters = queue_characters(world, character_queries);
    drop(_s);

    let (report, optimizations) = {
        let _s = info_span!("oxijolt_bevy_prepare_native").entered();
        let mut jolt = world.resource_mut::<JoltWorld>();
        let engine = jolt.engine_mut();
        for request in requests {
            engine.queue_body(request);
        }
        for commit in mem::take(&mut compound.commits) {
            engine.queue_shape_commit(commit);
        }
        for txn in mem::take(&mut compound.detaches) {
            engine.queue_detach(txn);
        }
        for request in joints.requests.drain(..) {
            engine.queue_joint(request);
        }
        let report = engine.prepare();
        if !steps {
            engine.drain_maintenance(physics_step);
        }
        (report, engine.broad_phase_optimizations())
    };
    log_detach_profile(&report);

    let _s = info_span!("oxijolt_bevy_prepare_apply").entered();
    let apply_start = Instant::now();
    let mut ended = Vec::new();
    for &(owner, id) in &report.created_bodies {
        let Some((entity, signature)) = owners.get(&owner) else {
            continue;
        };
        let entity = *entity;
        ended.push(entity);
        match world.get_entity_mut(entity) {
            Ok(mut entity) => {
                entity
                    .insert((BodyHandle(id), BodySync::created(signature)))
                    .remove::<CreationFailed>();
            }
            Err(_) => {
                // Unreachable: the entity was alive at the start of this exclusive system.
                error!("body {id:?} was created for a dead entity {entity}; removing it");
                if let Err(err) = world
                    .resource_mut::<JoltWorld>()
                    .engine_mut()
                    .queue_body_removal(id)
                {
                    error!("body {id:?} has no record: {err:?}");
                }
            }
        }
    }
    gather.apply = apply_start.elapsed();
    drop(_s);

    let _s = info_span!("oxijolt_bevy_prepare_compound_outcomes").entered();
    #[cfg(feature = "character")]
    apply_characters(world, characters, &report, physics_step);

    let compound_messages = apply_compound_outcomes(world, compound, &report);
    drop(_s);

    let _s = info_span!("oxijolt_bevy_prepare_outcomes").entered();
    let mut creation_failed = invalidated;
    let mut owner_taken = Vec::new();
    for failure in &report.creation_failures {
        if failure.object != CreationObject::Body {
            continue;
        }
        let Some((entity, signature)) = owners.get(&failure.owner) else {
            continue;
        };
        match failure.error {
            CreationError::Body(error) => {
                rejections.push((*entity, signature.clone(), BodyCreationError::Native(error)));
            }
            // No native call happened: the owner's previous body still waits for removal (that
            // failure is reported on its own). Retried at the next `Prepare`; under a creation
            // budget the request stays deferred until then.
            CreationError::OwnerTaken => {
                owner_taken.extend(admission.admitted.get(&failure.owner).copied());
            }
            // Joint-only outcomes; a body request cannot produce them.
            CreationError::Joint(_)
            | CreationError::MissingBody { .. }
            | CreationError::MissingReference { .. }
            | CreationError::WrongReferenceKind { .. } => {
                error!("unexpected creation outcome for body of {entity}: {failure:?}");
            }
        }
    }
    for (entity, signature, error) in rejections {
        ended.push(entity);
        if let Ok(mut entity_mut) = world.get_entity_mut(entity) {
            entity_mut.insert(CreationFailed(signature));
        }
        warn!("body of {entity} was not created: {error}");
        creation_failed.push(BodyCreationFailed { entity, error });
    }
    record_deferred(world, owner_taken);
    end_records(world, ended.iter().copied());
    end_deferred(world, &ended);
    let deferred = world.resource::<JoltWorld>().budget().len();
    log_body_profile(&report, &gather, deferred);
    drop(_s);

    let failures: Vec<BodyRemovalFailure> = report
        .removal_failures
        .iter()
        .filter_map(|failure| match (failure.object, failure.error) {
            (NativeObject::Body(body), RemovalError::Body(error)) => Some(BodyRemovalFailure {
                entity: Entity::try_from_bits(failure.owner)?,
                body,
                error,
            }),
            // Joint removal failures are recorded by `record_joint_diagnostics`.
            _ => None,
        })
        .collect();
    let duplicates: Vec<(StableId, Vec<Entity>)> = report
        .duplicate_body_stable_ids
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

    let removal_failed = {
        let mut diagnostics = world.resource_mut::<JoltDiagnostics>();
        let new: Vec<BodyRemovalFailed> = failures
            .iter()
            .filter(|failure| !diagnostics.body_removal_failures.contains(failure))
            .map(|failure| BodyRemovalFailed {
                entity: failure.entity,
                body: failure.body,
                error: failure.error,
            })
            .collect();
        diagnostics.body_removal_failures = failures;
        if !duplicates.is_empty() {
            warn!("bodies share a StableId in one creation batch: {duplicates:?}");
        }
        diagnostics.duplicate_stable_ids = duplicates;
        diagnostics.prepares += 1;
        diagnostics.broad_phase_optimizations = optimizations;
        diagnostics.deferred_body_creations = deferred;
        new
    };

    let _s = info_span!("oxijolt_bevy_prepare_joints_apply").entered();
    let (joint_orphaned, joint_creation_failed) = apply_joint_outcomes(world, joints, &report);
    let joint_removal_failed = record_joint_diagnostics(world, &report);
    let joint_live_changes = sync_live_joints(world, live_joints);
    sync_joint_solver(world, solver_joints, stale_solver);
    let breakable_messages = sync_breakables(world, breakables, stale_breakables);
    drop(_s);

    let _s = info_span!("oxijolt_bevy_prepare_messages").entered();
    for message in removal_failed {
        warn!(
            "native removal of body {:?} of {} fails: {}",
            message.body, message.entity, message.error
        );
        world.write_message(message);
    }
    for message in creation_failed {
        world.write_message(message);
    }
    for message in joint_removal_failed {
        world.write_message(message);
    }
    for message in joint_orphaned {
        world.write_message(message);
    }
    for message in joint_creation_failed {
        world.write_message(message);
    }
    for message in joint_live_changes {
        world.write_message(message);
    }
    for message in breakable_messages.rejected {
        world.write_message(message);
    }
    for message in breakable_messages.unsupported {
        world.write_message(message);
    }
    compound_messages.write(world);
    drop(_s);
    Ok(())
}

/// The optional pose and velocity components of a candidate.
pub(crate) type Motion<'a> = (
    Option<&'a Transform>,
    Option<&'a LinearVelocity>,
    Option<&'a AngularVelocity>,
);

/// The bits of every creation input of a candidate; `compound` is the revision of a compound
/// body's first geometry.
#[expect(
    clippy::too_many_arguments,
    reason = "one argument per query item of the candidate"
)]
pub(crate) fn creation_signature(
    motion: RigidBody,
    collider: [u32; 4],
    (transform, linear, angular): Motion<'_>,
    order: &SpawnOrder,
    stable: Option<&StableId>,
    has_parent: bool,
    properties: ResolvedProperties,
    compound: Option<u64>,
) -> CreationSignature {
    CreationSignature {
        motion,
        collider,
        translation: transform.map_or([0; 3], |t| t.translation.to_array().map(f32::to_bits)),
        rotation: transform.map_or([0; 4], |t| t.rotation.to_array().map(f32::to_bits)),
        scale: transform.map_or([0; 3], |t| t.scale.to_array().map(f32::to_bits)),
        linear: linear.map_or([0; 3], |v| v.0.to_array().map(f32::to_bits)),
        angular: angular.map_or([0; 3], |v| v.0.to_array().map(f32::to_bits)),
        stable: stable.map(|id| id.0),
        has_parent,
        has_order: order.0.is_some(),
        present: [transform.is_some(), linear.is_some(), angular.is_some()],
        properties,
        compound,
    }
}

/// The checks of a candidate that need no shape: a spawn order, no parent, and the pose and
/// velocity components, which it returns.
pub(crate) fn precheck<'a>(
    order: &SpawnOrder,
    has_parent: bool,
    (transform, linear, angular): Motion<'a>,
) -> Result<
    (
        SpawnSeq,
        &'a Transform,
        &'a LinearVelocity,
        &'a AngularVelocity,
    ),
    BodyCreationError,
> {
    let Some(seq) = order.0 else {
        return Err(BodyCreationError::MissingSpawnOrder);
    };
    if has_parent {
        return Err(BodyCreationError::NotRoot);
    }
    let (Some(transform), Some(linear), Some(angular)) = (transform, linear, angular) else {
        return Err(BodyCreationError::MissingComponents {
            transform: transform.is_none(),
            linear_velocity: linear.is_none(),
            angular_velocity: angular.is_none(),
        });
    };
    Ok((seq, transform, linear, angular))
}

/// The creation request for one candidate, or why it cannot be created. `shape` is the body's
/// shape with the compound revision it belongs to, if any.
#[expect(
    clippy::too_many_arguments,
    reason = "one argument per query item of the candidate"
)]
pub(crate) fn attempt(
    entity: Entity,
    motion: RigidBody,
    (shape, compound): (&Arc<Shape>, Option<&Arc<CompoundRevision>>),
    (transform, linear, angular): Motion<'_>,
    order: &SpawnOrder,
    stable: Option<&StableId>,
    has_parent: bool,
    properties: &ResolvedProperties,
) -> Attempt {
    let (seq, transform, linear, angular) =
        match precheck(order, has_parent, (transform, linear, angular)) {
            Ok(checked) => checked,
            Err(error) => return Attempt::Rejected(error),
        };
    // A compound body is unit-scale; a leaf body gets its shape scaled.
    let scaled;
    let shape = if transform.scale == Vec3::ONE {
        shape
    } else if compound.is_some() {
        return Attempt::Rejected(BodyCreationError::UnsupportedScale(transform.scale));
    } else {
        match Shape::new_scaled(shape, vec3_to_jolt(transform.scale)) {
            Ok(shape) => {
                scaled = Arc::new(shape);
                &scaled
            }
            Err(error) => {
                return Attempt::Rejected(BodyCreationError::InvalidScale {
                    scale: transform.scale,
                    error,
                });
            }
        }
    };
    let settings = match motion {
        RigidBody::Static => BodySettings::new_static(),
        RigidBody::Dynamic => BodySettings::new_dynamic(),
        RigidBody::Kinematic => BodySettings::new_kinematic(),
    }
    .position(translation_to_jolt(transform.translation))
    .rotation(quat_to_jolt(transform.rotation));
    let settings = match motion {
        RigidBody::Static => settings,
        RigidBody::Dynamic | RigidBody::Kinematic => settings
            .linear_velocity(vec3_to_jolt(linear.0))
            .angular_velocity(vec3_to_jolt(angular.0)),
    };
    let settings = properties.apply(settings, motion);
    Attempt::Request(BodyRequest {
        owner: entity.to_bits(),
        key: OrderKey::new(stable.map(|&id| id.into()), seq),
        spawn: seq,
        shape: Arc::clone(shape),
        settings,
        compound: compound.cloned(),
    })
}
