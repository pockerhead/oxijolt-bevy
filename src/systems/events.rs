//! `Events`: the collision messages and raw batches of the tick.

use std::collections::BTreeSet;

use bevy::ecs::entity::Entity;
use bevy::ecs::message::MessageWriter;
use bevy::ecs::query::{Added, With};
use bevy::ecs::system::{Query, ResMut};
use bevy::log::{error, info_span, warn};

use crate::convert::{translation_from_jolt, vec3_from_jolt};
use crate::engine::{ContactIssue, EndFact, StartFact, StartImpact, StepFacts};
use crate::events::{
    CollisionEnd, CollisionEventsEnabled, CollisionSide, CollisionStart, ImpactEstimate, StepEvents,
};
use crate::resource::JoltWorld;

/// Reduces the step and maintenance facts held since the last executed step and writes them: every
/// batch as a [`StepEvents`], oldest first, then the ends, then the starts, each in the engine's
/// order. A pair is reported when either owner has [`CollisionEventsEnabled`]; owners that gained
/// the marker since this system last ran get a synthesized start for their untold contacts.
pub(crate) fn publish_events(
    mut jolt: ResMut<JoltWorld>,
    opted: Query<(), With<CollisionEventsEnabled>>,
    newly: Query<Entity, Added<CollisionEventsEnabled>>,
    mut starts: MessageWriter<CollisionStart>,
    mut ends: MessageWriter<CollisionEnd>,
    mut raw: MessageWriter<StepEvents>,
) {
    let _span = info_span!("oxijolt_bevy_events").entered();
    let opted_in: BTreeSet<u64> = newly.iter().map(Entity::to_bits).collect();
    let eligible = |owner: u64| Entity::try_from_bits(owner).is_some_and(|e| opted.contains(e));
    let published = jolt.engine_mut().publish(eligible, &opted_in);
    if let Some(first) = published.issues.first() {
        warn_issues(published.issues.len(), first);
    }
    raw.write_batch(published.batches.into_iter().map(step_events));
    ends.write_batch(published.ends.iter().filter_map(collision_end));
    starts.write_batch(published.starts.into_iter().filter_map(collision_start));
}

fn warn_issues(count: usize, first: &ContactIssue) {
    warn!(
        "{count} unexpected contact record(s) in the events of step {}; first: {:?} for pair {:?}. \
         Expected only after an incomplete step.",
        first.step, first.kind, first.pair
    );
}

fn step_events(facts: StepFacts) -> StepEvents {
    StepEvents {
        step: facts.step,
        maintenance: facts.maintenance,
        events: facts.events,
        revisions: facts.revisions,
    }
}

/// The entity an owner word names; `None`, with an error, for a word no entity has.
fn owner_entity(owner: u64) -> Option<Entity> {
    let entity = Entity::try_from_bits(owner);
    if entity.is_none() {
        error!("contact owner {owner:#x} is not an entity; its collision message is skipped");
    }
    entity
}

fn collision_end(end: &EndFact) -> Option<CollisionEnd> {
    let side = |owner: u64, live: bool| {
        owner_entity(owner).map(|entity| match live {
            true => CollisionSide::Live(entity),
            false => CollisionSide::Removed(entity),
        })
    };
    Some(CollisionEnd {
        side1: side(end.owners[0], end.live[0])?,
        side2: side(end.owners[1], end.live[1])?,
        collider1: owner_entity(end.colliders[0])?,
        collider2: owner_entity(end.colliders[1])?,
        pair: end.pair,
        step: end.step,
    })
}

fn collision_start(start: StartFact) -> Option<CollisionStart> {
    let record = start.record;
    let manifold = record.manifold;
    Some(CollisionStart {
        entity1: owner_entity(start.owners[0])?,
        entity2: owner_entity(start.owners[1])?,
        collider1: owner_entity(start.colliders[0])?,
        collider2: owner_entity(start.colliders[1])?,
        pair: start.pair,
        step: start.step,
        normal: vec3_from_jolt(manifold.normal),
        penetration_depth: manifold.penetration_depth,
        points: manifold
            .points
            .iter()
            .map(|point| {
                [
                    translation_from_jolt(point.point_on1),
                    translation_from_jolt(point.point_on2),
                ]
            })
            .collect(),
        impact: match record.impact {
            StartImpact::Estimated(estimate) => ImpactEstimate::Estimated(estimate),
            StartImpact::Sensor => ImpactEstimate::Sensor,
            StartImpact::NoPoints => ImpactEstimate::NoPoints,
            StartImpact::NotRecorded => ImpactEstimate::NotRecorded,
        },
        recorded_at: record.recorded_at,
    })
}
