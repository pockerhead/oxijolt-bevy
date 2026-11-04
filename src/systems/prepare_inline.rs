//! Inline builds of roots with [`InlineCompoundBuilds`](crate::InlineCompoundBuilds): the
//! full-snapshot publication of a detach batch that commits nothing.
//!
//! An inline batch has an *independent edit* when the children it was built from differ from the
//! root's published geometry: always, unless `BuildInputs::latest` (the newest geometry built from
//! the same children) is the revision the root's body has. A built edit whose shape commit was
//! refused (a constrained root) is newest but not published, so it still counts. If such a batch
//! queues no transaction (every command refused by the build, or every output gone), the root
//! publishes its full children here, as an ordinary shape commit, so the edit appears in the same
//! `Prepare`. A transaction that runs and creates nothing is covered by the engine
//! (`DetachTxn::publish_whole`).

use std::sync::Arc;
use std::time::Instant;

use bevy::ecs::entity::Entity;
use bevy::ecs::world::World;

use crate::compound_sync::{Build, BuildInputs, CompoundRoot, compound};
use crate::ownership::BodyHandle;
use crate::resource::JoltWorld;
use crate::systems::prepare_compounds::CompoundBatch;

/// Whether `build` is an inline detach batch built from children that differ from the root's
/// published geometry, `published` (the revision of the root's body, if any).
pub(crate) fn independent_edit(build: &Build, published: Option<u64>) -> bool {
    let unchanged = build
        .inputs
        .latest
        .as_ref()
        .is_some_and(|latest| Some(latest.revision) == published);
    build.inline && !build.inputs.batch.is_empty() && !unchanged
}

/// The revision of the geometry `root`'s body has; `None` without a body.
pub(crate) fn published_revision(world: &World, root: Entity) -> Option<u64> {
    let body = world.get::<BodyHandle>(root)?.0;
    let engine = world.get_resource::<JoltWorld>()?.engine();
    engine.compound_of(body).map(|revision| revision.revision)
}

/// Builds the full children of every root in `roots` (inline batches with an independent edit that
/// queued no transaction) and makes it the root's newest geometry, which `reconcile` then commits.
/// A build that fails reports nothing: the root is dirty already, so the next `Prepare` requests an
/// ordinary rebuild, which reports the failure once.
pub(crate) fn publish_edits(
    world: &mut World,
    roots: Vec<(Entity, Arc<BuildInputs>)>,
    batch: &mut CompoundBatch,
) {
    for (root, inputs) in roots {
        let start = Instant::now();
        let built = compound(&inputs.snapshot, inputs.revision);
        batch.inline_time += start.elapsed();
        let Ok(revision) = built else {
            continue;
        };
        if let Some(mut state) = world.get_mut::<CompoundRoot>(root) {
            state.latest = Some((inputs.snapshot.clone(), revision));
        }
    }
}
