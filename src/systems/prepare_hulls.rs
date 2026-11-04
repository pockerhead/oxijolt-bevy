//! The hull half of `Prepare`: per-world hull readiness and the ledger of leaf body requests that
//! wait for a hull.
//!
//! A hull source is ready in a world only once that world has waited for it: its first use there
//! records it as pending, eligible at `PhysicsStep + latency`, whatever the shared cell already
//! holds, so creation times never depend on another world or on thread timing. A cook is spawned
//! on `AsyncComputeTaskPool` when the cell is empty; at eligibility the cell's shape is taken, or
//! the same pure cook runs inline. A compound build applied at its eligibility tick also makes its
//! hulls ready (`mark_built_ready`); for a root with `InlineCompoundBuilds` that is the `Prepare`
//! of the request. The worker never touches this state.
//!
//! Each leaf request that waits is recorded by entity with its collider generation and source.
//! It ends with exactly one outcome: its body, one creation failure, or, when its inputs moved on
//! (entity gone, `RigidBody` or `Collider` gone or replaced, compound root),
//! `BodyCreationError::RequestInvalidated`.

use std::collections::BTreeMap;
use std::fmt;
use std::sync::{Arc, Weak};

use bevy::ecs::entity::Entity;
use bevy::ecs::world::World;
use bevy::tasks::{AsyncComputeTaskPool, Task};

use crate::components::{Collider, RigidBody, ShapeRef};
use crate::compound_sync::CompoundRoot;
use crate::diagnostics::{BodyCreationError, BodyCreationFailed, JoltDiagnostics};
use crate::engine::SpawnSeq;
use crate::hulls::HullSource;
use crate::ownership::{ColliderGeneration, CreationFailed};
use crate::resource::JoltWorld;

/// The hull state of one `JoltWorld`.
#[derive(Default)]
pub(crate) struct HullWorld {
    /// Sources this world has waited for, by id; a dead entry is pruned in amortised batches.
    ready: BTreeMap<u64, Weak<HullSource>>,
    /// Sources this world waits for, by id.
    pending: BTreeMap<u64, PendingCook>,
    /// Leaf body requests that wait for their hull.
    ledger: BTreeMap<Entity, LeafRequest>,
    /// Size of `ready` above which dead entries are pruned.
    prune_at: usize,
}

/// A source this world waits for.
struct PendingCook {
    source: Arc<HullSource>,
    /// The `PhysicsStep` from which the source is ready.
    eligible: u64,
    /// The cook on the task pool, if one was spawned; dropped at eligibility.
    task: Option<Task<()>>,
}

/// A leaf body request that waits for its hull.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct LeafRequest {
    generation: u64,
    source: u64,
    spawn: SpawnSeq,
}

/// A candidate whose hull is not ready in this world.
pub(crate) struct Waiting {
    pub(crate) entity: Entity,
    pub(crate) source: Arc<HullSource>,
    pub(crate) generation: u64,
    pub(crate) spawn: SpawnSeq,
}

impl HullWorld {
    /// Whether this world has waited for the source `id`.
    pub(crate) fn is_ready(&self, id: u64) -> bool {
        self.ready.contains_key(&id)
    }

    /// Starts waiting for `source` unless it is ready or pending; returns whether it is new.
    fn wait_for(&mut self, source: &Arc<HullSource>, eligible: u64) -> bool {
        let id = source.id();
        if self.is_ready(id) || self.pending.contains_key(&id) {
            return false;
        }
        let task = if source.is_cooked() {
            None
        } else {
            AsyncComputeTaskPool::try_get().map(|pool| {
                let source = Arc::clone(source);
                pool.spawn(async move {
                    let _ = source.resolve();
                })
            })
        };
        self.pending.insert(
            id,
            PendingCook {
                source: Arc::clone(source),
                eligible,
                task,
            },
        );
        true
    }

    /// Records `source` as ready; prunes dead entries when `ready` outgrew its threshold.
    fn mark_ready(&mut self, source: &Arc<HullSource>) {
        self.ready.insert(source.id(), Arc::downgrade(source));
        if self.ready.len() > self.prune_at {
            self.ready.retain(|_, weak| weak.strong_count() > 0);
            self.prune_at = 2 * self.ready.len().max(32);
        }
    }

    /// Moves every pending source eligible at `step` into `ready`, cooking inline the ones whose
    /// cell is still empty; returns how many were cooked inline.
    fn admit(&mut self, step: u64) -> u64 {
        let due: Vec<u64> = self
            .pending
            .iter()
            .filter(|(_, pending)| pending.eligible <= step)
            .map(|(&id, _)| id)
            .collect();
        let mut late = 0;
        for id in due {
            let Some(pending) = self.pending.remove(&id) else {
                continue;
            };
            drop(pending.task);
            if !pending.source.is_cooked() {
                late += 1;
            }
            // The outcome stays in the cell; a failed cook is reported per body.
            let _ = pending.source.resolve();
            self.mark_ready(&pending.source);
        }
        late
    }

    /// Whether the record of `entity` still describes the entity's current inputs.
    fn still_wanted(world: &World, entity: Entity, record: &LeafRequest) -> bool {
        let Ok(entity) = world.get_entity(entity) else {
            return false;
        };
        entity.contains::<RigidBody>()
            && !entity.contains::<CompoundRoot>()
            && entity.get::<Collider>().and_then(hull_of).map(|s| s.id()) == Some(record.source)
            && entity.get::<ColliderGeneration>().map(|g| g.0) == Some(record.generation)
    }
}

impl fmt::Debug for HullWorld {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("HullWorld")
            .field("ready", &self.ready.len())
            .field("pending", &self.pending.len())
            .field("waiting_bodies", &self.ledger.len())
            .finish()
    }
}

/// The hull source of a hull collider.
pub(crate) fn hull_of(collider: &Collider) -> Option<&Arc<HullSource>> {
    match collider.shape_ref() {
        ShapeRef::Hull(source) => Some(source),
        ShapeRef::Ready(_) => None,
    }
}

/// Admits the pending sources eligible at `step`, then ends every waiting request whose inputs
/// moved on, in spawn order. Returns the invalidations; they insert no `CreationFailed`, so a new
/// request with equal inputs is tried.
pub(crate) fn admit_and_reconcile(world: &mut World, step: u64) -> Vec<BodyCreationFailed> {
    let late = world.resource_mut::<JoltWorld>().hulls_mut().admit(step);
    world.resource_mut::<JoltDiagnostics>().late_hull_cooks += late;
    let hulls = world.resource::<JoltWorld>().hulls();
    let mut ended: Vec<(SpawnSeq, Entity)> = hulls
        .ledger
        .iter()
        .filter(|(entity, record)| !HullWorld::still_wanted(world, **entity, record))
        .map(|(&entity, record)| (record.spawn, entity))
        .collect();
    ended.sort();
    let mut jolt = world.resource_mut::<JoltWorld>();
    let ledger = &mut jolt.hulls_mut().ledger;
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

/// Records the candidates whose hull is not ready: each source not yet ready or pending starts
/// waiting, eligible at `step + latency`, and each request is recorded (kept when it is already).
/// A new record drops the entity's `CreationFailed`, so the request ends with an outcome of its
/// own even if its inputs return to a rejected value.
pub(crate) fn record_waiting(world: &mut World, waiting: Vec<Waiting>, step: u64, latency: u64) {
    let mut cooks = 0;
    let mut fresh = Vec::new();
    {
        let mut jolt = world.resource_mut::<JoltWorld>();
        let hulls = jolt.hulls_mut();
        for waiting in waiting {
            if hulls.wait_for(&waiting.source, step + latency) {
                cooks += 1;
            }
            let record = LeafRequest {
                generation: waiting.generation,
                source: waiting.source.id(),
                spawn: waiting.spawn,
            };
            if hulls.ledger.insert(waiting.entity, record) != Some(record) {
                fresh.push(waiting.entity);
            }
        }
    }
    world.resource_mut::<JoltDiagnostics>().hull_cooks += cooks;
    for entity in fresh {
        if let Ok(mut entity) = world.get_entity_mut(entity)
            && entity.contains::<CreationFailed>()
        {
            entity.remove::<CreationFailed>();
        }
    }
}

/// Marks the hull sources of compound builds taken at their eligibility tick as ready: the build
/// resolved them, and this world waited for them as long as for a leaf's first use. A source new
/// to this world counts as a hull cook; one pending for a leaf stops waiting.
pub(crate) fn mark_built_ready(world: &mut World, sources: Vec<Arc<HullSource>>) {
    if sources.is_empty() {
        return;
    }
    let mut cooks = 0;
    let mut jolt = world.resource_mut::<JoltWorld>();
    let hulls = jolt.hulls_mut();
    for source in sources {
        let id = source.id();
        if hulls.is_ready(id) {
            continue;
        }
        if hulls.pending.remove(&id).is_none() {
            cooks += 1;
        }
        hulls.mark_ready(&source);
    }
    world.resource_mut::<JoltDiagnostics>().hull_cooks += cooks;
}

/// Ends the records of `entities`, which got their body or a creation failure in this `Prepare`.
pub(crate) fn end_records(world: &mut World, entities: impl IntoIterator<Item = Entity>) {
    let mut jolt = world.resource_mut::<JoltWorld>();
    let ledger = &mut jolt.hulls_mut().ledger;
    if ledger.is_empty() {
        return;
    }
    for entity in entities {
        ledger.remove(&entity);
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use bevy::math::Vec3;

    use super::HullWorld;
    use crate::hulls::HullSource;

    fn source() -> Arc<HullSource> {
        let points: Vec<Vec3> = vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
        Arc::new(HullSource::new(points.into(), None).expect("the cheap checks pass"))
    }

    #[test]
    fn hull_world_prunes_dead_sources() {
        let mut hulls = HullWorld::default();
        let kept = source();
        hulls.mark_ready(&kept);
        for _ in 0..1000 {
            hulls.mark_ready(&source());
        }
        assert!(hulls.is_ready(kept.id()), "a live source stays ready");
        assert!(
            hulls.ready.len() <= 2 * 32 + 1,
            "{} entries kept for one live source",
            hulls.ready.len()
        );
        assert!(
            hulls.prune_at <= 64,
            "the threshold follows the live entries"
        );
    }
}
