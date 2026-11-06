//! The compound half of `Prepare`: member scans, detach admission, the deterministic build
//! pipeline, shape commits and compound root creations, and the ECS side of their outcomes.
//!
//! Each `Prepare`, before the leaf body candidates:
//! 1. roots that lost their body get a new incarnation; the roots marked dirty (hooks and
//!    observers on `Collider`, `StableId`, `ChildOf`, `Transform`, `RigidBody` and
//!    `FixedChildPoses`) and the parents of watched members whose `Transform` changed are
//!    rescanned, except held roots (a body and a `ChildOf`), which keep their members, request
//!    no build and get no shape commit. Nothing else is scanned, so an unchanged world of roots
//!    with `FixedChildPoses` costs no work per child;
//! 2. queued detach commands are validated against the fresh membership, and every detach queued
//!    on a root is checked again (target, members, scaled parent, parent motion, destination);
//!    each invalid one is refused by target, the others stay;
//! 3. every rescanned root whose wanted geometry changed requests one build on
//!    `AsyncComputeTaskPool`, eligible at `PhysicsStep + latency` (a root with
//!    `InlineCompoundBuilds` at request time: no task, eligible at `PhysicsStep`, built in step 4
//!    of this `Prepare`). A root with a body and queued
//!    detaches requests one batch build for all of them, keyed by each target's `(key, spawn)`
//!    read now; a detach accepted while that build is in flight waits for the next batch, unless
//!    the members change or a request of the batch is refused, which replaces the build;
//! 4. builds at their eligibility tick are taken in root `(key, spawn)` order: the newest eligible
//!    build of the current incarnation is applied if it is still the wanted one, or if the
//!    previous pass dropped one for a newer request and it is newer than the root's geometry
//!    (applied as superseded, exact for a detach batch), so continuous edits still publish; an
//!    unfinished task is replaced by the same pure build run inline, so the outcome never depends
//!    on thread timing. A detach batch build refuses the commands it could not build and queues
//!    one transaction per parent;
//! 5. roots whose body lacks the newest geometry queue a shape commit, roots without a body a
//!    creation request; the waiting detaches of a root without a body that cannot get one (its
//!    creation refused, or its geometry not built) are refused.

use std::collections::{BTreeMap, BTreeSet};
use std::mem;
use std::sync::Arc;
use std::time::{Duration, Instant};

use bevy::ecs::entity::Entity;
use bevy::ecs::hierarchy::{ChildOf, Children};
use bevy::ecs::query::{Changed, Has, QueryState, With, Without};
use bevy::ecs::world::World;
use bevy::log::{error, info_span};
use bevy::tasks::AsyncComputeTaskPool;
use bevy::tasks::futures::check_ready;
use bevy::transform::components::Transform;

use crate::components::{AngularVelocity, Collider, LinearVelocity, RigidBody, ShapeRef, StableId};
use crate::compound_sync::{
    Build, BuildInputs, Built, CompoundMember, CompoundRoot, DirtyCompounds, LeafInput,
    MemberInput, Snapshot, UNKNOWN_DESC, Wanted, WatchedPose, build, hull_sources, is_held,
    is_scaled_root, member_parent,
};
use crate::compounds::{
    CompoundError, CompoundRebuildFailed, DetachError, DetachFailed, DetachQueue, DetachRequest,
    FixedChildPoses, InlineCompoundBuilds,
};
use crate::diagnostics::{BodyCreationError, JoltDiagnostics};
use crate::engine::{
    BodyRequest, CompoundCommitError, DetachTxn, OrderKey, PrepareReport, ShapeCommit, SpawnSeq,
};
use crate::ownership::{BodyHandle, CreationFailed, CreationSignature, SpawnOrder};
use crate::property_sync::PropertyQuery;
use crate::resource::JoltWorld;
use crate::systems::prepare::{Attempt, attempt, creation_signature};
use crate::systems::prepare_detach::{
    AdmittedBatch, PendingDetach, apply_batch, detach_error, public_blockers, queue_batch,
    revalidate, validate_detaches,
};
use crate::systems::prepare_hulls::mark_built_ready;
use crate::systems::prepare_inline::{independent_edit, publish_edits, published_revision};

use admission::{batch_inputs_current, batch_outcome_current, batch_still_queued, select};

pub(super) mod admission;

/// Watched members whose `Transform` changed since the last `Prepare`. Every other compound input
/// is pushed into [`DirtyCompounds`] by hooks and observers.
pub(crate) type MemberChanges =
    QueryState<&'static CompoundMember, (With<WatchedPose>, Changed<Transform>)>;

/// Every compound root.
pub(crate) type Roots = QueryState<Entity, With<CompoundRoot>>;

/// Compound roots without a native body yet.
pub(crate) type RootCandidates = QueryState<
    (
        Entity,
        &'static RigidBody,
        Option<&'static Collider>,
        Option<&'static Transform>,
        Option<&'static LinearVelocity>,
        Option<&'static AngularVelocity>,
        &'static SpawnOrder,
        Option<&'static StableId>,
        Has<ChildOf>,
        Option<&'static CreationFailed>,
        PropertyQuery,
        &'static CompoundRoot,
    ),
    Without<BodyHandle>,
>;

/// The queries of the compound half of `Prepare`.
pub(crate) type CompoundQueries<'a> =
    (&'a mut MemberChanges, &'a mut Roots, &'a mut RootCandidates);

/// The compound work of one `Prepare`.
#[derive(Default)]
pub(crate) struct CompoundBatch {
    /// Creations of compound roots.
    pub(crate) bodies: Vec<BodyRequest>,
    /// The entity and creation signature of each compound root creation, by owner.
    pub(crate) owners: Vec<(u64, Entity, CreationSignature)>,
    /// Compound roots whose creation was rejected before any native call.
    pub(crate) rejections: Vec<(Entity, CreationSignature, BodyCreationError)>,
    /// Shape commits.
    pub(crate) commits: Vec<ShapeCommit>,
    /// Detach transactions.
    pub(crate) detaches: Vec<DetachTxn>,
    /// The entities that become bodies through a detach this `Prepare`.
    pub(crate) incoming: BTreeSet<Entity>,
    /// The detach transactions with what their success changes.
    pub(crate) pending: Vec<PendingDetach>,
    commit_roots: BTreeMap<u64, Entity>,
    /// Refused detach commands.
    pub(crate) detach_failed: Vec<DetachFailed>,
    rebuild_failed: Vec<CompoundRebuildFailed>,
    stale: u64,
    late: u64,
    /// The inline builds applied (roots with `InlineCompoundBuilds`).
    inline: u64,
    /// The wall time of the inline builds and their full-snapshot fallbacks.
    pub(crate) inline_time: Duration,
}

/// The compound messages of one `Prepare`, written after the native pass.
pub(crate) struct CompoundMessages {
    detach_failed: Vec<DetachFailed>,
    rebuild_failed: Vec<CompoundRebuildFailed>,
}

impl CompoundMessages {
    /// Writes the messages.
    pub(crate) fn write(self, world: &mut World) {
        for message in self.rebuild_failed {
            world.write_message(message);
        }
        for message in self.detach_failed {
            world.write_message(message);
        }
    }
}

/// Runs the compound half of `Prepare` up to the native pass. `step` is the current
/// [`PhysicsStep`](crate::PhysicsStep), `latency` the compound build latency.
pub(crate) fn prepare_compounds(
    world: &mut World,
    (changes, roots, candidates): CompoundQueries<'_>,
    step: u64,
    latency: u64,
) -> CompoundBatch {
    let mut batch = CompoundBatch::default();
    let _s = info_span!("oxijolt_bevy_prepare_compounds_scan").entered();
    let mut touched = mem::take(&mut world.resource_mut::<DirtyCompounds>().0);
    changes.update_archetypes(world);
    // Candidate rows before the change filter: the work of the detector, not what it yields.
    let mut scanned: usize = changes
        .matched_archetypes()
        .filter_map(|id| world.archetypes().get(id))
        .map(|archetype| archetype.len() as usize)
        .sum();
    for member in changes.iter(world) {
        touched.extend(member.parent);
    }
    let existing: Vec<Entity> = roots.iter(world).collect();
    for root in existing {
        if lifecycle(world, root) {
            touched.insert(root);
        }
    }
    for &root in &touched {
        refresh(world, root, &mut scanned);
    }
    drop(_s);
    let _s = info_span!("oxijolt_bevy_prepare_compounds_validate").entered();
    // Detaches of roots despawned or removed since the last `Prepare`, or just now by `refresh`.
    let orphaned = mem::take(&mut world.resource_mut::<DetachQueue>().orphaned);
    batch.detach_failed.extend(orphaned);
    validate_detaches(world, &mut batch, &mut touched);
    let mut waiting: Vec<Entity> = roots.iter(world).collect();
    waiting.sort();
    for root in waiting {
        if refuse_invalid(world, root, &mut batch) {
            touched.insert(root);
        }
    }
    drop(_s);
    let _s = info_span!("oxijolt_bevy_prepare_compounds_request").entered();
    for &root in &touched {
        request(world, root, step, latency, &mut batch);
    }
    drop(_s);

    let _s = info_span!("oxijolt_bevy_prepare_compounds_admit").entered();
    let mut ordered: Vec<((OrderKey, SpawnSeq), Entity)> = roots
        .iter(world)
        .map(|root| (order_of(world, root), root))
        .collect();
    ordered.sort();
    admit(world, &ordered, step, &mut batch);
    drop(_s);
    let _s = info_span!("oxijolt_bevy_prepare_compounds_reconcile").entered();
    reconcile(world, &ordered, candidates, &mut batch);
    drop(_s);

    let mut diagnostics = world.resource_mut::<JoltDiagnostics>();
    diagnostics.stale_compound_builds += batch.stale;
    diagnostics.late_compound_builds += batch.late;
    diagnostics.inline_compound_builds += batch.inline;
    // Assigned: a `Prepare` without inline builds reads zero. The engine's part is added later.
    diagnostics.last_inline_compound_build_duration = batch.inline_time;
    diagnostics.compound_children_scanned = scanned;
    batch
}

/// The `(key, spawn)` of `entity`; entities without a spawn sequence sort last.
pub(crate) fn order_of(world: &World, entity: Entity) -> (OrderKey, SpawnSeq) {
    let stable = world.get::<StableId>(entity).map(|&id| id.into());
    match world.get::<SpawnOrder>(entity).and_then(|order| order.0) {
        Some(seq) => (OrderKey::new(stable, seq), seq),
        None => (OrderKey::Spawn(SpawnSeq(u64::MAX)), SpawnSeq(u64::MAX)),
    }
}

/// Detects a root that lost its body (a new incarnation) or, without a body, changed its own
/// collider. Returns whether the root needs a rescan.
fn lifecycle(world: &mut World, root: Entity) -> bool {
    let has_handle = world.get::<BodyHandle>(root).is_some();
    let collider = world.get::<Collider>(root).map(Collider::desc_bits);
    let Some(mut state) = world.get_mut::<CompoundRoot>(root) else {
        return false;
    };
    if state.has_body && !has_handle {
        state.incarnation += 1;
        state.overtaken = false;
        state.has_body = false;
        state.latest = None;
        state.wanted = None;
        return true;
    }
    !state.has_body && state.snapshot.leaf.as_ref().map(|leaf| leaf.desc) != collider
}

/// Rescans the members of `root`, keeps `CompoundMember::parent` in step, and adds or drops its
/// [`CompoundRoot`]. A held root keeps its members as they are. Members of a root with
/// [`FixedChildPoses`] are watched only while they have no `Transform`, the others always. Adds
/// every direct child it examines to `scanned`.
fn refresh(world: &mut World, root: Entity, scanned: &mut usize) {
    let Ok(entity) = world.get_entity(root) else {
        return;
    };
    if is_held(world, root) {
        return;
    }
    let is_root = entity.contains::<RigidBody>() && !entity.contains::<ChildOf>();
    let body = entity.get::<BodyHandle>().map(|handle| handle.0);
    let fixed = entity.contains::<FixedChildPoses>();
    let mut members = Vec::new();
    if is_root && let Some(children) = entity.get::<Children>() {
        *scanned += children.len();
        for &child in &**children {
            let Ok(child_ref) = world.get_entity(child) else {
                continue;
            };
            if child_ref.contains::<RigidBody>() {
                continue;
            }
            // A character is no compound member; its controller's hooks rescan this root.
            #[cfg(feature = "character")]
            if child_ref.contains::<crate::CharacterController>() {
                continue;
            }
            let (Some(collider), Some(seq)) = (
                child_ref.get::<Collider>(),
                child_ref.get::<SpawnOrder>().and_then(|order| order.0),
            ) else {
                continue;
            };
            let stable = child_ref.get::<StableId>().map(|&id| id.into());
            members.push(MemberInput {
                entity: child,
                order: (OrderKey::new(stable, seq), seq),
                desc: collider.desc_bits(),
                shape: collider.shape_ref().clone(),
                pose: child_ref.get::<Transform>().copied(),
            });
        }
    }
    members.sort_by_key(|member| member.order);

    let current_leaf = || {
        let collider = entity.get::<Collider>()?;
        Some(LeafInput {
            entity: root,
            desc: collider.desc_bits(),
            shape: collider.shape_ref().clone(),
        })
    };
    let (leaf, old) = match world.get::<CompoundRoot>(root) {
        Some(state) => {
            let leaf = if state.has_body {
                state.snapshot.leaf.clone()
            } else {
                current_leaf()
            };
            let old: Vec<Entity> = state.snapshot.members.iter().map(|m| m.entity).collect();
            (leaf, Some((old, state.has_body)))
        }
        None if is_root && !members.is_empty() => {
            // A leaf body that gains children keeps the shape it was created with as its leaf.
            let leaf = match body {
                Some(id) => {
                    let engine = world.resource::<JoltWorld>().engine();
                    match (engine.shape_of(id), current_leaf()) {
                        // An uncooked hull cannot be the body's shape: unknown, conservatively.
                        (Some(shape), Some(leaf)) => Some(LeafInput {
                            desc: if leaf
                                .shape
                                .cooked()
                                .is_some_and(|cooked| Arc::ptr_eq(shape, &cooked))
                            {
                                leaf.desc
                            } else {
                                UNKNOWN_DESC
                            },
                            shape: ShapeRef::Ready(Arc::clone(shape)),
                            ..leaf
                        }),
                        _ => None,
                    }
                }
                None => current_leaf(),
            };
            (leaf, None)
        }
        None => return,
    };

    for member in &members {
        let held = member_parent(world, member.entity);
        let watched = world.get::<WatchedPose>(member.entity).is_some();
        let watch = !fixed || member.pose.is_none();
        let mut entity = world.entity_mut(member.entity);
        if held != Some(root)
            // `Collider` requires `CompoundMember`, so every member (clones included) has one.
            && let Some(mut membership) = entity.get_mut::<CompoundMember>()
        {
            membership.parent = Some(root);
        }
        if watch && !watched {
            entity.insert(WatchedPose);
        } else if !watch && watched {
            entity.remove::<WatchedPose>();
        }
    }
    let has_body = match &old {
        Some((old, has_body)) => {
            let current: BTreeSet<Entity> = members.iter().map(|m| m.entity).collect();
            for &entity in old {
                if current.contains(&entity) {
                    continue;
                }
                if member_parent(world, entity) == Some(root)
                    && let Ok(mut entity) = world.get_entity_mut(entity)
                {
                    entity.remove::<WatchedPose>();
                    if let Some(mut membership) = entity.get_mut::<CompoundMember>() {
                        membership.parent = None;
                    }
                }
            }
            *has_body
        }
        None => {
            world.entity_mut(root).insert(CompoundRoot {
                has_body: body.is_some(),
                ..CompoundRoot::default()
            });
            body.is_some()
        }
    };
    if !has_body && (!is_root || members.is_empty()) {
        world.entity_mut(root).remove::<CompoundRoot>();
        return;
    }
    if let Some(mut state) = world.get_mut::<CompoundRoot>(root) {
        state.snapshot = Snapshot { leaf, members };
    }
}

/// Refuses every detach queued on `root` that can no longer run, by target; the others stay.
/// Returns whether any was refused (the root then needs a new request).
fn refuse_invalid(world: &mut World, root: Entity, batch: &mut CompoundBatch) -> bool {
    let Some(state) = world.get::<CompoundRoot>(root) else {
        return false;
    };
    if state.detaches.is_empty() {
        return false;
    }
    let members: BTreeMap<Entity, &MemberInput> = state
        .snapshot
        .members
        .iter()
        .map(|member| (member.entity, member))
        .collect();
    let refused: Vec<DetachFailed> = state
        .detaches
        .iter()
        .filter_map(|request| {
            revalidate(world, root, request, &members).map(|error| DetachFailed {
                target: request.target(),
                parent: Some(root),
                error,
            })
        })
        .collect();
    if refused.is_empty() {
        return false;
    }
    let targets: BTreeSet<Entity> = refused.iter().map(|failed| failed.target).collect();
    if let Some(mut state) = world.get_mut::<CompoundRoot>(root) {
        state.detaches.retain(|r| !targets.contains(&r.target()));
    }
    batch.detach_failed.extend(refused);
    true
}

/// Requests one build for `root` when its wanted geometry (its members and its detach batch)
/// differs from the last request and from the geometry it has. An unresolved batch build whose
/// members are unchanged and whose requests are all still queued is kept: newcomers wait for the
/// next batch. A held root requests nothing, drops its waiting builds and reports
/// [`CompoundError::NotRoot`] once per hold. A root whose body was created scaled requests
/// nothing either and reports [`CompoundError::ScaledRoot`] once while it has members.
fn request(world: &mut World, root: Entity, step: u64, latency: u64, batch: &mut CompoundBatch) {
    let has_handle = world.get::<BodyHandle>(root).is_some();
    let held = is_held(world, root);
    let scaled = is_scaled_root(world, root);
    let inline = world.get::<InlineCompoundBuilds>(root).is_some();
    // The batch, each request keyed by its target's `(key, spawn)` read now.
    let mut detaches: Vec<(DetachRequest, (OrderKey, SpawnSeq))> =
        match world.get::<CompoundRoot>(root) {
            Some(state) if state.has_body && has_handle => state
                .detaches
                .iter()
                .map(|request| (request.clone(), order_of(world, request.target())))
                .collect(),
            _ => Vec::new(),
        };
    detaches.sort_by_key(|(_, key)| *key);
    let Some(mut state) = world.get_mut::<CompoundRoot>(root) else {
        return;
    };
    let held_reported = matches!(state.reported, Some((_, CompoundError::NotRoot)));
    if held {
        state.wanted = None;
        if !held_reported {
            state.reported = Some((state.revision, CompoundError::NotRoot));
            batch.rebuild_failed.push(CompoundRebuildFailed {
                parent: root,
                error: CompoundError::NotRoot,
            });
        }
        return;
    }
    if held_reported {
        state.reported = None;
    }
    let scaled_reported = matches!(state.reported, Some((_, CompoundError::ScaledRoot)));
    if scaled {
        state.wanted = None;
        if state.snapshot.members.is_empty() {
            // The body keeps its leaf shape; a later child is reported again.
            if scaled_reported {
                state.reported = None;
            }
        } else if !scaled_reported {
            state.reported = Some((state.revision, CompoundError::ScaledRoot));
            batch.rebuild_failed.push(CompoundRebuildFailed {
                parent: root,
                error: CompoundError::ScaledRoot,
            });
        }
        return;
    }
    if scaled_reported {
        state.reported = None;
    }
    if detaches.is_empty() {
        if state
            .latest
            .as_ref()
            .is_some_and(|(snapshot, _)| snapshot.same(&state.snapshot))
        {
            state.wanted = None;
            return;
        }
        if state.snapshot.is_empty() {
            state.wanted = None;
            let key = (state.revision, CompoundError::EmptyParent);
            if state.has_body && state.reported.as_ref() != Some(&key) {
                state.reported = Some(key);
                batch.rebuild_failed.push(CompoundRebuildFailed {
                    parent: root,
                    error: CompoundError::EmptyParent,
                });
            }
            return;
        }
    }
    let requests: Vec<DetachRequest> = detaches.iter().map(|(r, _)| r.clone()).collect();
    if let Some(wanted) = &state.wanted
        && wanted.snapshot.same(&state.snapshot)
    {
        let unchanged = wanted.batch == requests;
        let in_flight = !wanted.resolved
            && !wanted.batch.is_empty()
            && batch_still_queued(&wanted.batch, &state.detaches);
        if unchanged || in_flight {
            return;
        }
    }
    let latest = if detaches.is_empty() {
        None
    } else {
        state
            .latest
            .as_ref()
            .filter(|(snapshot, _)| snapshot.same(&state.snapshot))
            .map(|(_, revision)| Arc::clone(revision))
    };
    state.revision += 1;
    let revision = state.revision;
    let inputs = Arc::new(BuildInputs {
        revision,
        snapshot: state.snapshot.clone(),
        latest,
        batch: detaches,
    });
    // An inline build runs in this `Prepare`'s admission: no task.
    let (task, eligible) = if inline {
        (None, step)
    } else {
        let task = AsyncComputeTaskPool::try_get().map(|pool| {
            let inputs = Arc::clone(&inputs);
            pool.spawn(async move { build(&inputs) })
        });
        (task, step + latency)
    };
    let incarnation = state.incarnation;
    state.builds.push(Build {
        incarnation,
        revision,
        eligible,
        inputs,
        task,
        inline,
    });
    let snapshot = state.snapshot.clone();
    state.wanted = Some(Wanted {
        revision,
        snapshot,
        batch: requests,
        resolved: false,
    });
}

/// Takes the builds at their eligibility tick, in root order: the newest eligible build is
/// applied if it is still the wanted one, or if the previous pass dropped one for a newer request
/// and it is newer than the root's geometry (applied as superseded, exact for a detach batch);
/// either way its task's result, or the same build inline when the task has not finished. The
/// others are dropped as stale.
fn admit(
    world: &mut World,
    ordered: &[((OrderKey, SpawnSeq), Entity)],
    step: u64,
    batch: &mut CompoundBatch,
) {
    let mut admitted = Vec::new();
    let mut retry = Vec::new();
    // Inline batches with an independent edit: published whole if they queue no transaction.
    let mut fallback = Vec::new();
    // The hull sources of the chosen builds: built, so ready in this world from now on.
    let mut sources = Vec::new();
    for &(order, root) in ordered {
        if world
            .get::<CompoundRoot>(root)
            .is_none_or(|state| state.builds.iter().all(|b| b.eligible > step))
        {
            continue;
        }
        let published = published_revision(world, root);
        let Some(mut state) = world.get_mut::<CompoundRoot>(root) else {
            continue;
        };
        let incarnation = state.incarnation;
        let wanted = state
            .wanted
            .as_ref()
            .filter(|wanted| !wanted.resolved)
            .map(|wanted| wanted.revision);
        let (eligible, waiting): (Vec<Build>, Vec<Build>) = mem::take(&mut state.builds)
            .into_iter()
            .partition(|b| b.eligible <= step);
        state.builds = waiting;
        let latest = state.latest.as_ref().map(|(_, revision)| revision.revision);
        let selection = select(&eligible, incarnation, wanted, latest, state.overtaken);
        let mut chosen = None;
        for (index, candidate) in eligible.into_iter().enumerate() {
            if Some(index) == selection.chosen {
                chosen = Some(candidate);
            } else {
                batch.stale += 1;
            }
        }
        if let Some(newest) = selection.newest {
            state.overtaken = chosen.is_none() && wanted.is_some_and(|wanted| wanted > newest);
        }
        let Some(mut chosen) = chosen else {
            continue;
        };
        // A superseded detach batch lands only with the outcome the current state would give;
        // otherwise it is dropped like any stale build.
        let superseded_batch = selection.superseded && !chosen.inputs.batch.is_empty();
        if superseded_batch && !batch_inputs_current(&chosen.inputs, &state) {
            batch.stale += 1;
            state.overtaken = true;
            continue;
        }
        let result = if chosen.inline {
            batch.inline += 1;
            let start = Instant::now();
            let result = build(&chosen.inputs);
            batch.inline_time += start.elapsed();
            result
        } else {
            let ready = chosen
                .task
                .as_mut()
                .filter(|task| task.is_finished())
                .and_then(check_ready);
            ready.unwrap_or_else(|| {
                batch.late += 1;
                build(&chosen.inputs)
            })
        };
        if superseded_batch && !batch_outcome_current(&result, &state.snapshot) {
            batch.stale += 1;
            state.overtaken = true;
            continue;
        }
        sources.extend(hull_sources(&chosen.inputs.snapshot).cloned());
        let inline_edit = independent_edit(&chosen, published);
        if inline_edit {
            fallback.push((root, Arc::clone(&chosen.inputs)));
        }
        if !selection.superseded
            && let Some(wanted) = state.wanted.as_mut()
        {
            wanted.resolved = true;
        }
        let batch_requests = &chosen.inputs.batch;
        match (result, batch_requests.first()) {
            (Ok(Built::Rebuild(revision)), _) => {
                state.latest = Some((chosen.inputs.snapshot.clone(), revision));
            }
            (Err(error), None) => {
                let key = (chosen.revision, error);
                if state.reported.as_ref() != Some(&key) {
                    batch.rebuild_failed.push(CompoundRebuildFailed {
                        parent: root,
                        error: key.1.clone(),
                    });
                    state.reported = Some(key);
                }
            }
            (Ok(Built::Detach(built)), Some(_)) => {
                let refused: BTreeSet<Entity> =
                    built.refused.iter().map(|(target, _)| *target).collect();
                state.detaches.retain(|r| !refused.contains(&r.target()));
                if !refused.is_empty() {
                    // The batch is no longer queued: a command queued again before the next
                    // `Prepare` is a new one and gets its own build.
                    state.wanted = None;
                }
                batch
                    .detach_failed
                    .extend(built.refused.iter().map(|(target, error)| DetachFailed {
                        target: *target,
                        parent: Some(root),
                        error: error.clone(),
                    }));
                if built.outputs.is_empty() {
                    retry.push(root);
                } else {
                    admitted.push(AdmittedBatch {
                        root,
                        order,
                        requests: batch_requests.iter().map(|(r, _)| r.clone()).collect(),
                        snapshot: chosen.inputs.snapshot.clone(),
                        built,
                        inline_edit,
                    });
                }
            }
            (Ok(Built::Detach(_)), None) => {
                error!("a rebuild of {root} produced a detach result");
            }
            // Only a build that covers one request fails as a whole (an uncertified parent), so
            // this refuses every request it covers: the first in captured order.
            (Err(error), Some((request, _))) => {
                let target = request.target();
                state.detaches.retain(|r| r.target() != target);
                state.wanted = None;
                batch.detach_failed.push(DetachFailed {
                    target,
                    parent: Some(root),
                    error: detach_error(error, target),
                });
                retry.push(root);
            }
        }
    }
    world.resource_mut::<DirtyCompounds>().0.extend(retry);
    mark_built_ready(world, sources);
    let mut queued = BTreeSet::new();
    for admitted in admitted {
        let root = admitted.root;
        if queue_batch(world, admitted, batch) {
            queued.insert(root);
        }
    }
    fallback.retain(|(root, _)| !queued.contains(root));
    publish_edits(world, fallback, batch);
}

/// Queues a shape commit for every root whose body lacks its newest geometry, and a creation
/// request for every compound root without a body. Refuses the waiting detaches of every root
/// without a body that cannot get one with its current inputs.
fn reconcile(
    world: &mut World,
    ordered: &[((OrderKey, SpawnSeq), Entity)],
    candidates: &mut RootCandidates,
    batch: &mut CompoundBatch,
) {
    let detaching: BTreeSet<Entity> = batch.pending.iter().map(|p| p.root).collect();
    let mut properties = world.query::<(&RigidBody, PropertyQuery)>();
    for &(order, root) in ordered {
        if detaching.contains(&root) || is_held(world, root) {
            continue;
        }
        let (Some(state), Some(handle)) = (
            world.get::<CompoundRoot>(root),
            world.get::<BodyHandle>(root),
        ) else {
            continue;
        };
        let Some((_, latest)) = &state.latest else {
            continue;
        };
        let current = world
            .resource::<JoltWorld>()
            .engine()
            .compound_of(handle.0)
            .map(|revision| revision.revision);
        if current == Some(latest.revision) {
            continue;
        }
        let mass = properties
            .get(world, root)
            .ok()
            .and_then(|(&motion, item)| item.resolve(motion).mass)
            .map(f32::from_bits);
        let owner = root.to_bits();
        batch.commits.push(ShapeCommit {
            owner,
            order,
            revision: Arc::clone(latest),
            mass,
        });
        batch.commit_roots.insert(owner, root);
    }

    let mut uncreated = BTreeSet::new();
    for (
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
        properties,
        state,
    ) in candidates.iter(world)
    {
        let Some((_, latest)) = &state.latest else {
            if build_failed(state) {
                uncreated.insert(entity);
            }
            continue;
        };
        let signature = creation_signature(
            *motion,
            collider.map_or([0; 4], Collider::desc_bits),
            (transform, linear, angular),
            order,
            stable,
            has_parent,
            properties.resolve(*motion),
            Some(latest.revision),
        );
        if failed.is_some_and(|failed| failed.0 == signature) {
            uncreated.insert(entity);
            continue;
        }
        match attempt(
            entity,
            *motion,
            (&latest.shape, Some(latest)),
            (transform, linear, angular),
            order,
            stable,
            has_parent,
            &signature.properties,
        ) {
            Attempt::Request(request) => {
                batch.owners.push((request.owner, entity, signature));
                batch.bodies.push(request);
            }
            Attempt::Rejected(error) => {
                uncreated.insert(entity);
                batch.rejections.push((entity, signature, error));
            }
        }
    }

    for &(_, root) in ordered {
        if !uncreated.contains(&root) {
            continue;
        }
        let Some(mut state) = world.get_mut::<CompoundRoot>(root) else {
            continue;
        };
        for request in mem::take(&mut state.detaches) {
            batch.detach_failed.push(DetachFailed {
                target: request.target(),
                parent: Some(root),
                error: DetachError::ParentNotCreated,
            });
        }
    }
}

/// Whether a root without a body has no geometry and none on the way: its last build failed and
/// nothing new is requested until its inputs change.
fn build_failed(state: &CompoundRoot) -> bool {
    !state.has_body
        && state.builds.is_empty()
        && state.wanted.as_ref().is_some_and(|wanted| wanted.resolved)
}

/// Applies the outcomes of the shape commits, compound creations and detach transactions of
/// `report`: diagnostics, failures, and the ECS side of each committed detach.
pub(crate) fn apply_compound_outcomes(
    world: &mut World,
    batch: CompoundBatch,
    report: &PrepareReport,
) -> CompoundMessages {
    let CompoundBatch {
        owners,
        pending,
        commit_roots,
        mut detach_failed,
        mut rebuild_failed,
        ..
    } = batch;
    let mut rebuilds = 0;

    for outcome in &report.shape_commits {
        let Some(&root) = commit_roots.get(&outcome.owner) else {
            continue;
        };
        let error = match &outcome.result {
            Ok(_) => {
                rebuilds += 1;
                if let Some(mut state) = world.get_mut::<CompoundRoot>(root) {
                    state.reported = None;
                }
                continue;
            }
            Err(CompoundCommitError::UsedByConstraint(list)) => {
                CompoundError::UsedByConstraint(public_blockers(list))
            }
            Err(CompoundCommitError::Native(error)) => CompoundError::Native(*error),
            // Retried at the next `Prepare`.
            Err(_) => continue,
        };
        if let Some(mut state) = world.get_mut::<CompoundRoot>(root) {
            let key = (outcome.revision, error);
            if state.reported.as_ref() != Some(&key) {
                rebuild_failed.push(CompoundRebuildFailed {
                    parent: root,
                    error: key.1.clone(),
                });
                state.reported = Some(key);
            }
        }
    }

    for &(owner, _) in &report.created_bodies {
        let Some(&(_, entity, _)) = owners.iter().find(|(o, _, _)| *o == owner) else {
            continue;
        };
        let Some(mut state) = world.get_mut::<CompoundRoot>(entity) else {
            continue;
        };
        state.has_body = true;
        // A detach queued before the body existed is requested at the next `Prepare`.
        if !state.detaches.is_empty() {
            world.resource_mut::<DirtyCompounds>().0.insert(entity);
        }
    }

    // One publication per parent: a detach batch counts once.
    let _s = info_span!("oxijolt_bevy_prepare_detach_apply").entered();
    for outcome in &report.detach_batches {
        if outcome.published.is_some() {
            rebuilds += 1;
        }
        let Some(detach) = pending.iter().find(|p| p.root.to_bits() == outcome.parent) else {
            continue;
        };
        apply_batch(world, detach, outcome, &mut detach_failed);
    }
    drop(_s);

    let profile = &report.detach_profile;
    let mut diagnostics = world.resource_mut::<JoltDiagnostics>();
    diagnostics.compound_rebuilds += rebuilds;
    diagnostics.detach_fallback_commits += u64::from(profile.fallback_commits);
    diagnostics.detach_fallback_outputs += u64::from(profile.fallback_outputs);
    diagnostics.last_inline_compound_build_duration += profile.whole;
    CompoundMessages {
        detach_failed,
        rebuild_failed,
    }
}

#[cfg(test)]
mod inline_tests;
