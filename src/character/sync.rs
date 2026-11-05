//! `PhysicsSystems::Characters`: the inputs of live characters on every tick (holds, live changes,
//! the penetration recovery speed, teleports), then the update of every character on ticks that
//! step, written back to `Transform` and `CharacterStatus`.

use std::collections::BTreeMap;

use bevy::ecs::entity::{Entities, Entity};
use bevy::ecs::hierarchy::ChildOf;
use bevy::ecs::message::MessageWriter;
use bevy::ecs::query::Has;
use bevy::ecs::system::{Commands, Query, Res, ResMut};
use bevy::log::{error, info_span, warn};
use bevy::math::{Quat, Vec3};
use bevy::transform::components::Transform;
use oxijolt::{CharacterError, ExtendedUpdateSettings};

use super::components::{
    CharacterController, CharacterFilter, CharacterHandle, CharacterHold, CharacterStatus,
    CharacterSync, CharacterUpdateSettings, CharacterVelocity, UpdateRejection,
};
use super::errors::{
    CharacterChange, CharacterInputError, CharacterInputRejected, CharacterLiveChangeUnsupported,
};
use super::prepare::{scope_of, status_of};
use crate::components::{Collider, Teleport};
use crate::convert::{
    quat_from_jolt, quat_to_jolt, translation_from_jolt, translation_to_jolt, vec3_to_jolt,
};
use crate::engine::{CharacterInput, CharacterUpdateError};
use crate::ownership::ColliderGeneration;
use crate::resource::JoltWorld;
use crate::schedule::{PhysicsStep, TickPlan};

fn bits3(v: Vec3) -> [u32; 3] {
    v.to_array().map(f32::to_bits)
}

fn bits4(q: Quat) -> [u32; 4] {
    q.to_array().map(f32::to_bits)
}

/// The update input of a character from its components; absent ones are their defaults.
pub(crate) fn update_inputs(
    velocity: Option<&CharacterVelocity>,
    settings: Option<&CharacterUpdateSettings>,
    filter: Option<&CharacterFilter>,
) -> CharacterInput {
    CharacterInput {
        velocity: vec3_to_jolt(velocity.map_or(Vec3::ZERO, |velocity| velocity.0)),
        settings: settings.map_or_else(ExtendedUpdateSettings::default, |settings| settings.0),
        scope: scope_of(filter),
    }
}

/// The live characters as `sync_characters` sees them.
type SyncQuery<'w, 's> = Query<
    'w,
    's,
    (
        &'static CharacterHandle,
        &'static CharacterController,
        Option<&'static Collider>,
        Option<&'static ColliderGeneration>,
        Option<&'static Transform>,
        Has<ChildOf>,
        Has<Teleport>,
        Option<&'static CharacterFilter>,
        &'static mut CharacterSync,
        &'static mut CharacterStatus,
    ),
>;

/// The live characters as `update_characters` sees them.
type UpdateQuery<'w, 's> = Query<
    'w,
    's,
    (
        Entity,
        &'static CharacterHandle,
        Option<&'static CharacterVelocity>,
        Option<&'static CharacterUpdateSettings>,
        Option<&'static CharacterFilter>,
        Option<&'static mut Transform>,
        &'static mut CharacterSync,
        &'static mut CharacterStatus,
    ),
>;

/// The creation-only settings of a controller that differ between `a` and `b`, in declaration
/// order of [`CharacterChange`].
fn changed_settings(a: &CharacterController, b: &CharacterController) -> Vec<CharacterChange> {
    let f = |x: f32, y: f32| x.to_bits() != y.to_bits();
    let v = |x: Vec3, y: Vec3| bits3(x) != bits3(y);
    let (va, vb) = (a.supporting_volume(), b.supporting_volume());
    [
        (
            f(a.max_slope_angle(), b.max_slope_angle()),
            CharacterChange::MaxSlopeAngle,
        ),
        (f(a.mass(), b.mass()), CharacterChange::Mass),
        (
            f(a.max_strength(), b.max_strength()),
            CharacterChange::MaxStrength,
        ),
        (
            v(a.shape_offset(), b.shape_offset()),
            CharacterChange::ShapeOffset,
        ),
        (
            f(
                a.predictive_contact_distance(),
                b.predictive_contact_distance(),
            ),
            CharacterChange::PredictiveContactDistance,
        ),
        (
            f(a.character_padding(), b.character_padding()),
            CharacterChange::CharacterPadding,
        ),
        (
            f(a.collision_tolerance(), b.collision_tolerance()),
            CharacterChange::CollisionTolerance,
        ),
        (
            a.back_face_collision() != b.back_face_collision(),
            CharacterChange::BackFaceCollision,
        ),
        (
            a.enhanced_internal_edge_removal() != b.enhanced_internal_edge_removal(),
            CharacterChange::EnhancedInternalEdgeRemoval,
        ),
        (
            a.max_num_hits() != b.max_num_hits(),
            CharacterChange::MaxNumHits,
        ),
        (
            f(
                a.hit_reduction_cos_max_angle(),
                b.hit_reduction_cos_max_angle(),
            ),
            CharacterChange::HitReductionCosMaxAngle,
        ),
        (
            a.max_collision_iterations() != b.max_collision_iterations(),
            CharacterChange::MaxCollisionIterations,
        ),
        (
            a.max_constraint_iterations() != b.max_constraint_iterations(),
            CharacterChange::MaxConstraintIterations,
        ),
        (
            f(a.min_time_remaining(), b.min_time_remaining()),
            CharacterChange::MinTimeRemaining,
        ),
        (
            v(va.0, vb.0) || f(va.1, vb.1),
            CharacterChange::SupportingVolume,
        ),
        (a.inner_body() != b.inner_body(), CharacterChange::InnerBody),
    ]
    .into_iter()
    .filter_map(|(changed, change)| changed.then_some(change))
    .collect()
}

/// The live changes of one character not reported yet: creation-only settings, the collider and
/// the scale, each once per new value that differs from the creation value; then entries into a
/// hold. Updates the memory in `sync`.
fn live_changes(
    sync: &mut CharacterSync,
    controller: &CharacterController,
    generation: Option<u64>,
    transform: Option<&Transform>,
    hold: CharacterHold,
) -> Vec<CharacterChange> {
    let mut changes = Vec::new();
    if controller.bits() != sync.seen.bits() {
        let from_creation = changed_settings(controller, &sync.created);
        let from_seen = changed_settings(controller, &sync.seen);
        changes.extend(
            from_creation
                .into_iter()
                .filter(|change| from_seen.contains(change)),
        );
        sync.seen = *controller;
    }
    if let Some(generation) = generation
        && generation != sync.seen_generation
    {
        sync.seen_generation = generation;
        if generation != sync.generation {
            changes.push(CharacterChange::Collider);
        }
    }
    if let Some(transform) = transform {
        let scale = bits3(transform.scale);
        if scale != sync.seen_scale {
            sync.seen_scale = scale;
            if scale != bits3(Vec3::ONE) {
                changes.push(CharacterChange::Scale(transform.scale));
            }
        }
    }
    let entered = |now: bool, before: bool| now && !before;
    if entered(hold.parent, sync.held.parent) {
        changes.push(CharacterChange::Parent);
    }
    if entered(hold.transform, sync.held.transform) {
        changes.push(CharacterChange::TransformRemoved);
    }
    if entered(hold.collider, sync.held.collider) {
        changes.push(CharacterChange::ColliderRemoved);
    }
    sync.held = hold;
    changes
}

/// `PhysicsSystems::Characters`, every tick (also a paused one), per live character in
/// `(key, spawn)` order: reports live changes and entries into a hold, applies a changed
/// penetration recovery speed, then, unless held, a teleport (a changed translation or a
/// [`Teleport`]) with a contact refresh and a new status, or a turn without refresh. Every refusal
/// is reported once per value; a refused pose keeps `Teleport` and is retried once the
/// `Transform` changes, a teleport refused by its filter (`CharacterError::Query`) also once the
/// [`CharacterFilter`] changes.
pub(crate) fn sync_characters(
    mut jolt: ResMut<JoltWorld>,
    step: Res<PhysicsStep>,
    entities: &Entities,
    mut characters: SyncQuery,
    mut commands: Commands,
    mut changes: MessageWriter<CharacterLiveChangeUnsupported>,
    mut rejected: MessageWriter<CharacterInputRejected>,
) {
    let _span = info_span!("oxijolt_bevy_characters_sync").entered();
    let engine = jolt.engine_mut();
    for (owner, id) in engine.characters_in_order() {
        let Some(entity) = Entity::try_from_bits(owner) else {
            continue;
        };
        let Ok((
            handle,
            controller,
            collider,
            generation,
            transform,
            has_parent,
            teleport,
            filter,
            mut sync,
            mut status,
        )) = characters.get_mut(entity)
        else {
            error!("live character {id:?} has no entity {entity} with a handle");
            continue;
        };
        if handle.0 != id {
            error!(
                "entity {entity} holds {:?}, not its live character {id:?}",
                handle.0
            );
            continue;
        }
        let mut reject = |error: CharacterInputError| {
            warn!("input to character {id:?} of {entity} rejected: {error}");
            rejected.write(CharacterInputRejected { entity, error });
        };

        let hold = CharacterHold {
            parent: has_parent,
            transform: transform.is_none(),
            collider: collider.is_none(),
        };
        let generation = collider.and(generation).map(|generation| generation.0);
        for change in live_changes(&mut sync, controller, generation, transform, hold) {
            warn!("character {id:?} of {entity} cannot follow {change:?}");
            changes.write(CharacterLiveChangeUnsupported {
                entity,
                character: id,
                change,
            });
        }

        let recovery = controller.penetration_recovery_speed();
        let bits = recovery.to_bits();
        if bits != sync.recovery && sync.rejected.recovery != Some(bits) {
            match engine.set_penetration_recovery_speed(owner, recovery) {
                Some(Ok(())) => {
                    sync.recovery = bits;
                    sync.rejected.recovery = None;
                }
                Some(Err(error)) => {
                    reject(CharacterInputError::PenetrationRecoverySpeed(error));
                    sync.rejected.recovery = Some(bits);
                }
                None => {}
            }
        }

        let Some(transform) = transform.filter(|_| !hold.any()) else {
            continue;
        };
        let pose = (bits3(transform.translation), bits4(transform.rotation));
        let scope = scope_of(filter);
        if sync.rejected.pose == Some(pose)
            && sync
                .rejected
                .pose_scope
                .as_ref()
                .is_none_or(|refused| *refused == scope)
        {
            continue;
        }
        let moved = pose.0 != sync.translation;
        let turned = pose.1 != sync.rotation;
        if teleport || moved {
            let position = translation_to_jolt(transform.translation);
            let rotation = quat_to_jolt(transform.rotation);
            match engine.teleport_character(owner, position, rotation, &scope) {
                Some(Ok(readback)) => {
                    (sync.translation, sync.rotation) = pose;
                    sync.pose_generation = sync.pose_generation.wrapping_add(1);
                    sync.rejected.pose = None;
                    sync.rejected.pose_scope = None;
                    *status = status_of(entities, id, step.get(), &readback);
                    if teleport {
                        commands.entity(entity).try_remove::<Teleport>();
                    }
                }
                Some(Err(error)) => {
                    // Only a refusal for the filter can be lifted by a new filter.
                    let for_filter = matches!(error, CharacterError::Query(_));
                    reject(CharacterInputError::Teleport(error));
                    sync.rejected.pose = Some(pose);
                    sync.rejected.pose_scope = for_filter.then_some(scope);
                }
                None => {}
            }
        } else if turned {
            match engine.set_character_rotation(owner, quat_to_jolt(transform.rotation)) {
                Some(Ok(())) => {
                    // A turn is an input, not a teleport: the interpolation history is kept.
                    sync.rotation = pose.1;
                    sync.rejected.pose = None;
                    sync.rejected.pose_scope = None;
                }
                Some(Err(error)) => {
                    reject(CharacterInputError::Teleport(error));
                    sync.rejected.pose = Some(pose);
                    sync.rejected.pose_scope = None;
                }
                None => {}
            }
        }
    }
}

/// `PhysicsSystems::Characters`, on ticks that step, after `sync_characters`: one update of every
/// live character that is not held and whose `Transform` is not a refused pose, in `(key, spawn)` order (the engine's), with its
/// [`CharacterVelocity`], [`CharacterUpdateSettings`] and [`CharacterFilter`]; the result goes to
/// `Transform` and [`CharacterStatus`]. A refused update moves nothing and is reported once per
/// error and inputs.
pub(crate) fn update_characters(
    mut jolt: ResMut<JoltWorld>,
    plan: Res<TickPlan>,
    step: Res<PhysicsStep>,
    entities: &Entities,
    mut characters: UpdateQuery,
    mut rejected: MessageWriter<CharacterInputRejected>,
) {
    let _span = info_span!("oxijolt_bevy_characters_update").entered();
    let mut inputs = BTreeMap::new();
    for (entity, _, velocity, settings, filter, transform, sync, _) in &characters {
        // Held, or waiting for a pose that replaces a refused one: not updated.
        let Some(transform) = transform.filter(|_| !sync.held.any()) else {
            continue;
        };
        let pose = (bits3(transform.translation), bits4(transform.rotation));
        if sync.rejected.pose == Some(pose) {
            continue;
        }
        inputs.insert(entity.to_bits(), update_inputs(velocity, settings, filter));
    }
    if inputs.is_empty() {
        return;
    }
    let tick = step.get() + 1;
    let results = jolt.engine_mut().update_characters(plan.dt, &inputs);
    for (owner, result) in results {
        let Some(entity) = Entity::try_from_bits(owner) else {
            continue;
        };
        let Ok((_, handle, _, _, _, transform, mut sync, mut status)) = characters.get_mut(entity)
        else {
            continue;
        };
        match result {
            Ok(readback) => {
                let translation = translation_from_jolt(readback.position);
                let rotation = quat_from_jolt(readback.rotation);
                let pose = (bits3(translation), bits4(rotation));
                if let Some(mut transform) = transform
                    && (bits3(transform.translation), bits4(transform.rotation)) != pose
                {
                    transform.translation = translation;
                    transform.rotation = rotation;
                }
                (sync.translation, sync.rotation) = pose;
                sync.updated_tick = tick;
                sync.rejected.update = None;
                *status = status_of(entities, handle.0, tick, &readback);
            }
            Err(error) => {
                let error = match error {
                    CharacterUpdateError::Velocity(error) => CharacterInputError::Velocity(error),
                    CharacterUpdateError::Update(error) => CharacterInputError::Update(error),
                };
                let Some(input) = inputs.get(&owner) else {
                    continue;
                };
                let rejection = UpdateRejection::new(error, input);
                if sync.rejected.update.as_ref() != Some(&rejection) {
                    warn!(
                        "update of character {:?} of {entity} rejected: {error}",
                        handle.0
                    );
                    rejected.write(CharacterInputRejected { entity, error });
                    sync.rejected.update = Some(rejection);
                }
            }
        }
    }
}
