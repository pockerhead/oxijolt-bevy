//! The creation budget of `Prepare`: which leaf body requests one `Prepare` admits, and the ledger
//! of the ones that wait.
//!
//! With a budget of `n`, `Prepare` first sorts out every leaf candidate in query order (a recorded
//! failure with equal inputs, the checks that need no shape, a hull that is not ready), then walks
//! the remaining ones in `(OrderKey, SpawnSeq)` order and turns them into requests until `n` were
//! queued. A rejection does not use the budget. Every candidate not reached is recorded by entity
//! with its collider generation and spawn sequence, and read again from its current components at
//! the next `Prepare`. A request whose owner still holds a body waiting for removal
//! (`OwnerTaken`) stays recorded too.
//!
//! Each record ends with exactly one outcome: its body, one creation failure, or, when its inputs
//! moved on (entity gone, `RigidBody` or `Collider` gone or replaced, compound root, a body), one
//! `BodyCreationError::RequestInvalidated`. An entity is in at most one of this ledger and the hull
//! ledger: a fresh record here ends the hull record silently.

use std::collections::BTreeMap;
use std::fmt;
use std::num::NonZeroU32;
use std::sync::Arc;
use std::time::Duration;

use bevy::ecs::entity::Entity;
use bevy::ecs::world::World;
use bevy::log::debug;

use crate::components::{Collider, RigidBody, ShapeRef};
use crate::compound_sync::CompoundRoot;
use crate::diagnostics::{BodyCreationError, BodyCreationFailed};
use crate::engine::{OrderKey, PrepareReport, SpawnSeq};
use crate::ownership::{BodyHandle, ColliderGeneration, CreationFailed};
use crate::resource::JoltWorld;
use crate::systems::prepare::{CandidateRow, LeafGather, precheck, signature_of};
use crate::systems::prepare_hulls::{HullWorld, Waiting, end_records};

/// The leaf body requests of one `JoltWorld` that the creation budget deferred.
#[derive(Default)]
pub(crate) struct BudgetWorld {
    ledger: BTreeMap<Entity, Deferred>,
}

/// A deferred leaf body request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Deferred {
    generation: u64,
    spawn: SpawnSeq,
}

/// A request to keep deferred: its entity, collider generation and spawn sequence.
pub(crate) type DeferredRow = (Entity, u64, SpawnSeq);

/// What the budgeted walk admitted and left over.
#[derive(Default)]
pub(crate) struct Admission {
    /// The candidates not reached, in walk order.
    pub(crate) deferred: Vec<DeferredRow>,
    /// The admitted leaf requests by owner key, for the `OwnerTaken` outcome.
    pub(crate) admitted: BTreeMap<u64, DeferredRow>,
}

/// What `Prepare`'s leaf gather counted and where it spent its time, for the body profile.
#[derive(Default)]
pub(crate) struct GatherProfile {
    pub(crate) candidates: u32,
    pub(crate) admitted: u32,
    pub(crate) rejected: u32,
    pub(crate) gather: Duration,
    pub(crate) apply: Duration,
}

impl BudgetWorld {
    /// Whether the request of `entity` waits under the budget.
    pub(crate) fn is_deferred(&self, entity: Entity) -> bool {
        self.ledger.contains_key(&entity)
    }

    /// How many requests wait under the budget.
    pub(crate) fn len(&self) -> usize {
        self.ledger.len()
    }

    /// Whether the record of `entity` still describes the entity's current inputs.
    fn still_wanted(world: &World, entity: Entity, record: &Deferred) -> bool {
        let Ok(entity) = world.get_entity(entity) else {
            return false;
        };
        entity.contains::<RigidBody>()
            && entity.contains::<Collider>()
            && !entity.contains::<CompoundRoot>()
            && !entity.contains::<BodyHandle>()
            && entity.get::<ColliderGeneration>().map(|g| g.0) == Some(record.generation)
    }
}

impl fmt::Debug for BudgetWorld {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("BudgetWorld")
            .field("deferred_bodies", &self.ledger.len())
            .finish()
    }
}

/// Ends every deferred request whose inputs moved on, in `(spawn, entity)` order. Returns the
/// invalidations; they insert no `CreationFailed`, so a new request with equal inputs is tried.
pub(crate) fn reconcile_deferred(world: &mut World) -> Vec<BodyCreationFailed> {
    let budget = world.resource::<JoltWorld>().budget();
    if budget.ledger.is_empty() {
        return Vec::new();
    }
    let mut ended: Vec<(SpawnSeq, Entity)> = budget
        .ledger
        .iter()
        .filter(|(entity, record)| !BudgetWorld::still_wanted(world, **entity, record))
        .map(|(&entity, record)| (record.spawn, entity))
        .collect();
    ended.sort();
    let mut jolt = world.resource_mut::<JoltWorld>();
    let ledger = &mut jolt.budget_mut().ledger;
    ended
        .into_iter()
        .map(|(_, entity)| {
            ledger.remove(&entity);
            BodyCreationFailed {
                entity,
                error: BodyCreationError::RequestInvalidated,
            }
        })
        .collect()
}

/// Records the requests that wait for a later `Prepare` (kept when they are already). A fresh
/// record drops the entity's `CreationFailed`, so the request ends with an outcome of its own even
/// if its inputs return to a rejected value, and ends the entity's hull record silently.
pub(crate) fn record_deferred(world: &mut World, rows: Vec<DeferredRow>) {
    if rows.is_empty() {
        return;
    }
    let mut fresh = Vec::new();
    {
        let mut jolt = world.resource_mut::<JoltWorld>();
        let ledger = &mut jolt.budget_mut().ledger;
        for (entity, generation, spawn) in rows {
            let record = Deferred { generation, spawn };
            if ledger.insert(entity, record) != Some(record) {
                fresh.push(entity);
            }
        }
    }
    end_records(world, fresh.iter().copied());
    for entity in fresh {
        if let Ok(mut entity) = world.get_entity_mut(entity)
            && entity.contains::<CreationFailed>()
        {
            entity.remove::<CreationFailed>();
        }
    }
}

/// Ends the records of `entities`, which got their body or a creation failure in this `Prepare`.
pub(crate) fn end_deferred(world: &mut World, entities: &[Entity]) {
    let mut jolt = world.resource_mut::<JoltWorld>();
    let ledger = &mut jolt.budget_mut().ledger;
    if ledger.is_empty() {
        return;
    }
    for entity in entities {
        ledger.remove(entity);
    }
}

/// The budgeted leaf gather. Phase 1, in query order: skips a candidate whose inputs equal its
/// recorded failure, rejects one that fails the checks that need no shape, and records a hull wait.
/// Phase 2, in `(OrderKey, SpawnSeq)` order: runs the usual per-candidate code until `budget`
/// requests were queued; the rest is deferred.
pub(crate) fn admit_within_budget<'w, 's>(
    rows: impl Iterator<Item = CandidateRow<'w, 's>>,
    hulls: &HullWorld,
    budget: NonZeroU32,
    leaves: &mut LeafGather,
) -> Admission {
    let mut ready = Vec::new();
    for row in rows {
        let (
            entity,
            _,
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
        ) = &row;
        if failed.is_some_and(|failed| failed.0 == signature_of(&row)) {
            continue;
        }
        let spawn = match precheck(order, *has_parent, (*transform, *linear, *angular)) {
            Ok((spawn, ..)) => spawn,
            Err(error) => {
                leaves.rejections.push((*entity, signature_of(&row), error));
                continue;
            }
        };
        if let ShapeRef::Hull(source) = collider.shape_ref()
            && !hulls.is_ready(source.id())
        {
            leaves.waiting.push(Waiting {
                entity: *entity,
                source: Arc::clone(source),
                generation: generation.map_or(0, |g| g.0),
                spawn,
            });
            continue;
        }
        let key = OrderKey::new(stable.map(|&id| id.into()), spawn);
        ready.push((key, spawn, row));
    }
    ready.sort_by_key(|&(key, spawn, _)| (key, spawn));

    let mut admission = Admission::default();
    let mut admitted = 0;
    for (_, spawn, row) in ready {
        let entity = row.0;
        let generation = row.11.map_or(0, |g| g.0);
        if admitted == budget.get() {
            admission.deferred.push((entity, generation, spawn));
            continue;
        }
        if leaves.row(&row, hulls) {
            admitted += 1;
            admission
                .admitted
                .insert(entity.to_bits(), (entity, generation, spawn));
        }
    }
    admission
}

/// A list length as a profile count.
pub(crate) fn count(len: usize) -> u32 {
    u32::try_from(len).unwrap_or(u32::MAX)
}

/// Writes where this `Prepare` spent its time on bodies outside detach transactions, as one debug
/// event of target `oxijolt_bevy::body_profile` (durations in nanoseconds), when it created or
/// removed any such body, requests wait under the creation budget, or it optimized the broad
/// phase. Diagnostics only. `optimize_ns` is the same call as `optimize_ns` of the
/// `detach_profile` event: the two must not be summed.
pub(crate) fn log_body_profile(report: &PrepareReport, gather: &GatherProfile, deferred: usize) {
    let profile = &report.body_profile;
    if profile.created == 0 && profile.removed == 0 && deferred == 0 && !profile.optimized {
        return;
    }
    let nanos = |duration: Duration| u64::try_from(duration.as_nanos()).unwrap_or(u64::MAX);
    debug!(
        target: "oxijolt_bevy::body_profile",
        candidates = gather.candidates,
        admitted = gather.admitted,
        deferred = deferred,
        rejected = gather.rejected,
        gather_ns = nanos(gather.gather),
        apply_ns = nanos(gather.apply),
        created = profile.created,
        create_ns = nanos(profile.create),
        removed = profile.removed,
        remove_ns = nanos(profile.remove),
        created_native = profile.created_native,
        optimized = profile.optimized,
        optimize_ns = nanos(profile.optimize),
        create_native_ns = nanos(profile.create_native),
        remove_native_ns = nanos(profile.remove_native),
        closure_ns = nanos(profile.closure),
        commit_ns = nanos(profile.commit),
        "bodies"
    );
}
