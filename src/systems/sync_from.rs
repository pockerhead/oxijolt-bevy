//! `SyncFromPhysics`: native poses and velocities back to the components.

use bevy::ecs::entity::Entity;
use bevy::ecs::system::{Query, Res};
use bevy::log::error;
use bevy::transform::components::Transform;

use crate::components::{AngularVelocity, LinearVelocity};
use crate::convert::{quat_from_jolt, translation_from_jolt, vec3_from_jolt};
use crate::ownership::{BodyHandle, BodySync};
use crate::resource::JoltWorld;

/// Writes the pose and velocities of every awake body and of every body the step put to sleep, in
/// ascending `BodyId` order, and records the written bits in each body's cache. Scale is left as
/// it is.
pub(crate) fn sync_from_physics(
    jolt: Res<JoltWorld>,
    mut bodies: Query<(
        &BodyHandle,
        &mut Transform,
        &mut LinearVelocity,
        &mut AngularVelocity,
        &mut BodySync,
    )>,
) {
    let engine = jolt.engine();
    for id in engine.synced_bodies() {
        let Some(entity) = engine.owner_of_body(id).and_then(Entity::try_from_bits) else {
            continue;
        };
        let Ok((handle, mut transform, mut linear, mut angular, mut sync)) = bodies.get_mut(entity)
        else {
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
        let state = match engine.body_state(id) {
            Ok(state) => state,
            Err(err) => {
                error!("cannot read live body {id:?}: {err}");
                continue;
            }
        };
        transform.translation = translation_from_jolt(state.position);
        transform.rotation = quat_from_jolt(state.rotation);
        linear.0 = vec3_from_jolt(state.linear);
        angular.0 = vec3_from_jolt(state.angular);
        // The cache holds the written (narrowed) bits, so readback is never taken for a user edit.
        sync.translation = transform.translation.to_array().map(f32::to_bits);
        sync.rotation = transform.rotation.to_array().map(f32::to_bits);
        sync.linear = linear.0.to_array().map(f32::to_bits);
        sync.angular = angular.0.to_array().map(f32::to_bits);
    }
}
