//! The character half of `Prepare`: creation candidates and their prechecks before the native
//! pass, handles, poses, statuses and failures after it.

use std::collections::BTreeMap;
use std::sync::Arc;

use bevy::ecs::entity::{Entities, Entity};
use bevy::ecs::hierarchy::ChildOf;
use bevy::ecs::query::{Has, QueryState, With, Without};
use bevy::ecs::world::World;
use bevy::log::{error, warn};
use bevy::math::Vec3;
use bevy::transform::components::Transform;

use super::components::{
    CharacterContact, CharacterController, CharacterFailed, CharacterFilter, CharacterGround,
    CharacterHandle, CharacterSignature, CharacterStatus, CharacterSync, CharacterUpdateSettings,
    CharacterVelocity, UpdateRejection,
};
use super::errors::{
    CharacterCreationError, CharacterCreationFailed, CharacterInputError, CharacterInputRejected,
};
use super::sync::update_inputs;
use crate::components::{Collider, RigidBody, ShapeRef, StableId};
use crate::convert::{
    quat_from_jolt, quat_to_jolt, translation_from_jolt, translation_to_jolt, vec3_from_jolt,
};
use crate::diagnostics::JoltDiagnostics;
use crate::engine::{
    BodyWord, CharacterFailure, CharacterReadback, CharacterRequest, CharacterScope, OrderKey,
    PrepareReport,
};
use crate::ownership::{ColliderGeneration, SpawnOrder};
use crate::resource::JoltWorld;

/// Entities with a controller and no native character yet.
pub(crate) type CharacterCandidates = QueryState<
    (
        Entity,
        &'static CharacterController,
        Option<&'static Collider>,
        Option<&'static Transform>,
        Option<&'static SpawnOrder>,
        Option<&'static StableId>,
        Has<ChildOf>,
        Has<RigidBody>,
        Option<&'static CharacterFilter>,
        Option<&'static CharacterFailed>,
        Option<&'static ColliderGeneration>,
    ),
    Without<CharacterHandle>,
>;

/// Live characters whose entity got a `RigidBody`: the body wins.
pub(crate) type CharacterBodies = QueryState<
    (
        Entity,
        &'static CharacterController,
        Option<&'static Collider>,
        Option<&'static Transform>,
        Option<&'static SpawnOrder>,
        Option<&'static StableId>,
        Has<ChildOf>,
    ),
    (With<CharacterHandle>, With<RigidBody>),
>;

/// The queries of the character half of `Prepare`.
pub(crate) type CharacterQueries<'a> = (&'a mut CharacterCandidates, &'a mut CharacterBodies);

/// The character work of one `Prepare`, from before the native pass to after it.
#[derive(Default)]
pub(crate) struct CharacterBatch {
    /// The entity, its controller, collider generation and signature of each queued creation.
    owners: BTreeMap<u64, (Entity, CharacterController, u64, CharacterSignature)>,
    /// Creations refused before any native call, and live characters a body replaced.
    rejected: Vec<(Entity, CharacterSignature, CharacterCreationError)>,
}

/// The bits of every creation input of a character.
fn signature(
    controller: &CharacterController,
    collider: Option<&Collider>,
    transform: Option<&Transform>,
    (order, stable, has_parent, has_rigid_body): (
        Option<&SpawnOrder>,
        Option<&StableId>,
        bool,
        bool,
    ),
) -> CharacterSignature {
    CharacterSignature {
        spec: controller.bits(),
        collider: collider.map(Collider::desc_bits),
        // A body's pose is the body's output, not a creation input of the character.
        transform: transform.filter(|_| !has_rigid_body).map(|t| {
            let mut bits = [0; 10];
            bits[..3].copy_from_slice(&t.translation.to_array().map(f32::to_bits));
            bits[3..7].copy_from_slice(&t.rotation.to_array().map(f32::to_bits));
            bits[7..].copy_from_slice(&t.scale.to_array().map(f32::to_bits));
            bits
        }),
        stable: stable.map(|id| id.0),
        has_parent,
        has_rigid_body,
        has_order: order.is_some_and(|order| order.0.is_some()),
    }
}

/// The engine scope of a filter; absent selects everything.
pub(crate) fn scope_of(filter: Option<&CharacterFilter>) -> CharacterScope {
    filter.map_or_else(CharacterScope::default, |filter| CharacterScope {
        layers: filter.layers.clone(),
        excluded_owners: filter.excluded.iter().map(|e| e.to_bits()).collect(),
    })
}

/// Before the native pass: removes the characters a body replaced and queues the creations.
pub(crate) fn queue_characters(
    world: &mut World,
    (candidates, bodies): CharacterQueries<'_>,
) -> CharacterBatch {
    let mut batch = CharacterBatch::default();

    let replaced: Vec<(Entity, CharacterSignature)> = bodies
        .iter(world)
        .map(
            |(entity, controller, collider, transform, order, stable, has_parent)| {
                let inputs = (order, stable, has_parent, true);
                (entity, signature(controller, collider, transform, inputs))
            },
        )
        .collect();
    for (entity, signature) in replaced {
        // The handle's hook queues the native removal, which runs in this `Prepare`.
        world
            .entity_mut(entity)
            .remove::<(CharacterHandle, CharacterSync)>();
        batch
            .rejected
            .push((entity, signature, CharacterCreationError::HasRigidBody));
    }

    let mut requests = Vec::new();
    for (
        entity,
        controller,
        collider,
        transform,
        order,
        stable,
        has_parent,
        has_rigid_body,
        filter,
        failed,
        generation,
    ) in candidates.iter(world)
    {
        let inputs = (order, stable, has_parent, has_rigid_body);
        let signature = signature(controller, collider, transform, inputs);
        let reported = batch
            .rejected
            .iter()
            .any(|(rejected, ..)| *rejected == entity);
        if reported || failed.is_some_and(|failed| failed.0 == signature) {
            continue;
        }
        let checked = (|| {
            let seq = order
                .and_then(|order| order.0)
                .ok_or(CharacterCreationError::MissingSpawnOrder)?;
            if has_rigid_body {
                return Err(CharacterCreationError::HasRigidBody);
            }
            if has_parent {
                return Err(CharacterCreationError::NotRoot);
            }
            let collider = collider.ok_or(CharacterCreationError::MissingCollider)?;
            let ShapeRef::Ready(shape) = collider.shape_ref() else {
                return Err(CharacterCreationError::UnsupportedCollider);
            };
            let transform = transform.ok_or(CharacterCreationError::MissingTransform)?;
            if transform.scale != Vec3::ONE {
                return Err(CharacterCreationError::UnsupportedScale(transform.scale));
            }
            Ok(CharacterRequest {
                owner: entity.to_bits(),
                key: OrderKey::new(stable.map(|&id| id.into()), seq),
                spawn: seq,
                shape: Arc::clone(shape),
                spec: controller.spec(),
                position: translation_to_jolt(transform.translation),
                rotation: quat_to_jolt(transform.rotation),
                scope: scope_of(filter),
            })
        })();
        match checked {
            Ok(request) => {
                let generation = generation.map_or(0, |g| g.0);
                batch
                    .owners
                    .insert(request.owner, (entity, *controller, generation, signature));
                requests.push(request);
            }
            Err(error) => batch.rejected.push((entity, signature, error)),
        }
    }

    let mut jolt = world.resource_mut::<JoltWorld>();
    let engine = jolt.engine_mut();
    for request in requests {
        engine.queue_character(request);
    }
    batch
}

/// The status of a readback, its bodies decoded into entities that are alive now.
pub(crate) fn status_of(
    entities: &Entities,
    character: oxijolt::CharacterId,
    step: u64,
    readback: &CharacterReadback,
) -> CharacterStatus {
    let entity = |owner: Option<u64>| {
        owner
            .and_then(Entity::try_from_bits)
            .filter(|&entity| entities.contains_spawned(entity))
    };
    let decode = |word: &BodyWord| {
        (
            entity(word.owner),
            entity(word.collider),
            entity(word.inner_body_of),
        )
    };
    CharacterStatus {
        character: Some(character),
        step,
        ground_state: readback.ground_state,
        ground_normal: vec3_from_jolt(readback.ground_normal),
        ground_position: translation_from_jolt(readback.ground_position),
        ground_velocity: vec3_from_jolt(readback.ground_velocity),
        ground: readback.ground.as_ref().map(|word| {
            let (entity, collider, inner_body_of) = decode(word);
            CharacterGround {
                entity,
                collider,
                inner_body_of,
                body: word.body,
                sub_shape: word.sub_shape,
                layer: word.layer,
            }
        }),
        velocity: vec3_from_jolt(readback.velocity),
        contacts: readback
            .contacts
            .iter()
            .map(|contact| {
                let (entity, collider, inner_body_of) = decode(&contact.word);
                let native = &contact.contact;
                CharacterContact {
                    entity,
                    collider,
                    inner_body_of,
                    body: contact.word.body,
                    sub_shape: contact.word.sub_shape,
                    layer: contact.word.layer,
                    motion_type: native.motion_type,
                    position: translation_from_jolt(native.position),
                    contact_normal: vec3_from_jolt(native.contact_normal),
                    surface_normal: vec3_from_jolt(native.surface_normal),
                    distance: native.distance,
                    fraction: native.fraction,
                    velocity: vec3_from_jolt(native.linear_velocity),
                    had_collision: native.had_collision,
                    was_discarded: native.was_discarded,
                    is_sensor: native.is_sensor,
                    is_back_facing: native.is_back_facing,
                }
            })
            .collect(),
        max_hits_exceeded: readback.max_hits_exceeded,
    }
}

/// After the native pass: handles, poses and statuses of the new characters, then the failures
/// as messages.
pub(crate) fn apply_characters(
    world: &mut World,
    batch: CharacterBatch,
    report: &PrepareReport,
    step: u64,
) {
    let CharacterBatch {
        owners,
        mut rejected,
    } = batch;
    let mut refused = Vec::new();
    for created in &report.created_characters {
        let Some(&(entity, controller, generation, _)) = owners.get(&created.owner) else {
            continue;
        };
        let readback = &created.readback;
        let status = status_of(world.entities(), created.id, step, readback);
        let Ok(mut entity_mut) = world.get_entity_mut(entity) else {
            // Unreachable: the entity was alive at the start of this exclusive system.
            error!(
                "character {:?} was created for a dead entity {entity}",
                created.id
            );
            let mut jolt = world.resource_mut::<JoltWorld>();
            if let Err(err) = jolt.engine_mut().queue_character_removal(created.id) {
                error!("character {:?} has no record: {err:?}", created.id);
            }
            continue;
        };
        let translation = translation_from_jolt(readback.position);
        let rotation = quat_from_jolt(readback.rotation);
        let mut sync = CharacterSync::new(
            controller,
            generation,
            (
                translation.to_array().map(f32::to_bits),
                rotation.to_array().map(f32::to_bits),
            ),
            step,
        );
        if let Some(error) = created.refresh_error {
            // The update path reports the same refusal for the same inputs only once.
            let input = update_inputs(
                entity_mut.get::<CharacterVelocity>(),
                entity_mut.get::<CharacterUpdateSettings>(),
                entity_mut.get::<CharacterFilter>(),
            );
            sync.rejected.update = Some(UpdateRejection::new(
                CharacterInputError::Update(error),
                &input,
                sync.applied.mass(),
            ));
            refused.push(CharacterInputRejected {
                entity,
                error: CharacterInputError::Update(error),
            });
        }
        if let Some(mut transform) = entity_mut.get_mut::<Transform>() {
            transform.translation = translation;
            transform.rotation = rotation;
        }
        entity_mut
            .insert((CharacterHandle(created.id), sync, status))
            .remove::<CharacterFailed>();
    }
    for (owner, failure) in &report.character_failures {
        let Some((entity, _, _, signature)) = owners.get(owner) else {
            continue;
        };
        match failure {
            CharacterFailure::Native(error) => rejected.push((
                *entity,
                signature.clone(),
                CharacterCreationError::Native(*error),
            )),
            // No native call: the owner's previous character still waits for removal. Retried
            // at the next `Prepare`.
            CharacterFailure::OwnerTaken => {}
        }
    }
    for (owner, id, error) in &report.character_removal_failures {
        error!("native removal of character {id:?} of owner {owner} fails: {error}");
    }
    let duplicates: Vec<(StableId, Vec<Entity>)> = report
        .duplicate_character_stable_ids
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
    if !duplicates.is_empty() {
        warn!("characters share a StableId in one creation batch: {duplicates:?}");
    }
    world
        .resource_mut::<JoltDiagnostics>()
        .duplicate_character_stable_ids = duplicates;

    let mut failed = Vec::new();
    for (entity, signature, error) in rejected {
        if let Ok(mut entity_mut) = world.get_entity_mut(entity) {
            entity_mut.insert(CharacterFailed(signature));
        }
        warn!("character of {entity} was not created: {error}");
        failed.push(CharacterCreationFailed { entity, error });
    }
    for message in failed {
        world.write_message(message);
    }
    for message in refused {
        world.write_message(message);
    }
}
