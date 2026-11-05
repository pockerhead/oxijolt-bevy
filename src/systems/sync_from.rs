//! `SyncFromPhysics`: native poses and velocities back to the components.

use bevy::ecs::entity::Entity;
use bevy::ecs::system::{Query, Res, ResMut};
use bevy::log::{error, info_span};
use bevy::transform::components::Transform;

use crate::components::{AngularVelocity, LinearVelocity};
use crate::convert::{quat_from_jolt, translation_from_jolt, vec3_from_jolt};
use crate::engine::BodyState;
use crate::ownership::{BodyHandle, BodySync};
use crate::resource::JoltWorld;
use crate::systems::sync_candidates::SyncRecheck;

/// The live bodies with their synced components, each optional, and bit caches.
type Bodies<'w, 's> = Query<
    'w,
    's,
    (
        &'static BodyHandle,
        Option<&'static mut Transform>,
        Option<&'static mut LinearVelocity>,
        Option<&'static mut AngularVelocity>,
        &'static mut BodySync,
    ),
>;

/// Writes the pose and velocities of every awake body and of every body the step put to sleep, in
/// ascending `BodyId` order, and records the written bits in each body's cache. Scale is left as
/// it is. A removed `Transform`, `LinearVelocity` or `AngularVelocity` gets no readback and its
/// cache stays as it was; `SyncToPhysics` already reported the removal in the same tick. The
/// number of bodies read goes to [`SyncRecheck::readback`].
pub(crate) fn sync_from_physics(
    jolt: Res<JoltWorld>,
    mut bodies: Bodies,
    mut recheck: ResMut<SyncRecheck>,
) {
    let _span = info_span!("oxijolt_bevy_sync_from").entered();
    let engine = jolt.engine();
    let synced = engine.synced_bodies();
    recheck.readback = synced.len();
    for (id, pose) in synced {
        let Some(entity) = engine.owner_of_body(id).and_then(Entity::try_from_bits) else {
            continue;
        };
        let Ok((handle, transform, linear, angular, mut sync)) = bodies.get_mut(entity) else {
            error!("live body {id:?} has no entity {entity} with a handle");
            continue;
        };
        if handle.0 != id {
            error!(
                "entity {entity} holds {:?}, not its live body {id:?}",
                handle.0
            );
            continue;
        }
        // An awake body's pose was read under one lock with the others; only its velocities are
        // read here, through the same getters `body_state` uses.
        let state = match pose {
            Some((position, rotation)) => {
                engine
                    .body_velocities(id)
                    .map(|(linear, angular)| BodyState {
                        position,
                        rotation,
                        linear,
                        angular,
                    })
            }
            None => engine.body_state(id),
        };
        let state = match state {
            Ok(state) => state,
            Err(err) => {
                error!("cannot read live body {id:?}: {err}");
                continue;
            }
        };
        // The cache holds the written (narrowed) bits, so readback is never taken for a user edit.
        if let Some(mut transform) = transform {
            transform.translation = translation_from_jolt(state.position);
            transform.rotation = quat_from_jolt(state.rotation);
            sync.translation = transform.translation.to_array().map(f32::to_bits);
            sync.rotation = transform.rotation.to_array().map(f32::to_bits);
        }
        if let Some(mut linear) = linear {
            linear.0 = vec3_from_jolt(state.linear);
            sync.linear = linear.0.to_array().map(f32::to_bits);
        }
        if let Some(mut angular) = angular {
            angular.0 = vec3_from_jolt(state.angular);
            sync.angular = angular.0.to_array().map(f32::to_bits);
        }
    }
}
