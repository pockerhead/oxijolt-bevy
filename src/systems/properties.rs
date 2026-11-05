//! `SyncToPhysics`: property components of live bodies applied through oxijolt's setters, on the
//! same native body.

use bevy::ecs::entity::Entity;
use bevy::ecs::message::MessageWriter;
use std::collections::BTreeSet;

use bevy::ecs::system::{Local, Query, ResMut};
use bevy::log::{error, info_span, warn};
use oxijolt::{Activation, BodyError, BodyId};

use crate::components::RigidBody;
use crate::diagnostics::{BodyInputError, BodyInputRejected};
use crate::engine::Engine;
use crate::ownership::{BodyHandle, BodySync};
use crate::property_sync::{PropertyCache, PropertyQuery, PropertyRejections};
use crate::resource::JoltWorld;
use crate::systems::sync_candidates::{PropertyCandidates, SyncRecheck};

/// The live bodies with their property components and caches.
type Bodies<'w, 's> = Query<'w, 's, (&'static BodyHandle, PropertyQuery, &'static mut BodySync)>;

/// Applies `desired` unless Jolt already holds it or it was refused under the same `key`. Updates
/// the field's cache and rejection memory and returns the refusal to report.
fn sync_field<V: PartialEq, K: PartialEq>(
    desired: V,
    key: K,
    accepted: &mut V,
    rejected: &mut Option<K>,
    set: impl FnOnce(&V) -> Result<(), BodyError>,
) -> Option<BodyError> {
    if desired == *accepted {
        *rejected = None;
        return None;
    }
    if rejected.as_ref() == Some(&key) {
        return None;
    }
    match set(&desired) {
        Ok(()) => {
            *accepted = desired;
            *rejected = None;
            None
        }
        Err(error) => {
            *rejected = Some(key);
            Some(error)
        }
    }
}

/// The sensor flag of one body, keyed on `(sensor, ccd)` so a change of the CCD request rearms it.
fn sync_sensor(
    engine: &mut Engine,
    id: BodyId,
    (sensor, ccd): (bool, bool),
    cache: &mut PropertyCache,
    activation: Activation,
) -> Option<BodyError> {
    sync_field(
        sensor,
        (sensor, ccd),
        &mut cache.accepted.sensor,
        &mut cache.rejected.sensor,
        |&sensor| engine.set_sensor(id, sensor, activation),
    )
}

/// Applies the property components of every live body to Jolt, in ascending `BodyId` order, on
/// every fixed tick (also one that does not step). Runs before
/// [`sync_to_physics`](super::sync_to_physics), whose persistent forces would make a mass change
/// fail.
///
/// Per body the fields go in this order: friction, restitution, object layer, collision group,
/// gravity factor, linear damping, angular damping, then the sensor flag when it turns off, the
/// motion quality, the sensor flag when it turns on, and the mass last. So a body can switch
/// between sensor and continuous collision detection in one tick. Each field is compared by bits
/// with the value Jolt holds and set alone when it differs: a refusal keeps the field's previous
/// value, the other fields still apply, and the refusal is reported once per request. A refused
/// field other than the mass is not tried again until its request changes (for the sensor flag and
/// the motion quality, also when the other of the two changes). A refused mass is tried again on
/// every tick while it differs from the applied one, since a constraint or pending loads may go
/// away; it is reported again only for another request or another error. A dynamic or kinematic
/// body is woken by the filter and mass changes, a static one is not.
///
/// Only the bodies whose visit can change something are visited: those with a property component
/// changed, inserted or removed, new bodies, bodies whose accepted mass `Prepare` rewrote, bodies
/// re-enabled after Bevy's `Disabled`, and bodies whose mass request differed from the applied
/// mass after their last visit. Any other body's request equals what Jolt holds. A write that
/// bypasses change detection is not guaranteed to be seen: it is applied only when the body is
/// visited for another reason.
pub(crate) fn sync_properties(
    mut jolt: ResMut<JoltWorld>,
    mut bodies: Bodies,
    candidates: PropertyCandidates,
    mut retry: Local<BTreeSet<Entity>>,
    mut recheck: ResMut<SyncRecheck>,
    mut rejected: MessageWriter<BodyInputRejected>,
) {
    let _span = info_span!("oxijolt_bevy_sync_properties").entered();
    let engine = jolt.engine_mut();
    let candidates = candidates.gather(
        engine,
        std::mem::take(&mut recheck.properties),
        std::mem::take(&mut retry),
    );
    for (id, entity) in candidates {
        let Ok((handle, properties, mut sync)) = bodies.get_mut(entity) else {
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
        let desired = properties.resolve(sync.motion);
        // Every field holds its request: no call, and every refusal memory is cleared, as the
        // per-field rule below would clear it.
        if desired == sync.properties.accepted {
            sync.properties.rejected = PropertyRejections::default();
            continue;
        }
        let activation = match sync.motion {
            RigidBody::Static => Activation::DontActivate,
            RigidBody::Dynamic | RigidBody::Kinematic => Activation::Activate,
        };
        let mut report = |error: BodyInputError| {
            warn!("property of body {id:?} of {entity} rejected: {error}");
            rejected.write(BodyInputRejected {
                entity,
                body: id,
                error,
            });
        };
        let cache = &mut sync.properties;
        let (accepted, refused) = (&mut cache.accepted, &mut cache.rejected);

        if let Some(error) = sync_field(
            desired.friction,
            desired.friction,
            &mut accepted.friction,
            &mut refused.friction,
            |&bits| engine.set_friction(id, f32::from_bits(bits)),
        ) {
            report(BodyInputError::Friction(error));
        }
        if let Some(error) = sync_field(
            desired.restitution,
            desired.restitution,
            &mut accepted.restitution,
            &mut refused.restitution,
            |&bits| engine.set_restitution(id, f32::from_bits(bits)),
        ) {
            report(BodyInputError::Restitution(error));
        }
        if let Some(error) = sync_field(
            desired.layer,
            desired.layer,
            &mut accepted.layer,
            &mut refused.layer,
            |&layer| engine.set_object_layer(id, layer, activation),
        ) {
            report(BodyInputError::CollisionLayer(error));
        }
        if let Some(error) = sync_field(
            desired.group.clone(),
            desired.group.clone(),
            &mut accepted.group,
            &mut refused.group,
            |group| engine.set_collision_group(id, group.as_ref(), activation),
        ) {
            report(BodyInputError::CollisionGroup(error));
        }
        if let Some(error) = sync_field(
            desired.gravity,
            desired.gravity,
            &mut accepted.gravity,
            &mut refused.gravity,
            |&bits| engine.set_gravity_factor(id, f32::from_bits(bits)),
        ) {
            report(BodyInputError::GravityScale(error));
        }
        if let Some(error) = sync_field(
            desired.linear_damping,
            desired.linear_damping,
            &mut accepted.linear_damping,
            &mut refused.linear_damping,
            |&bits| engine.set_linear_damping(id, f32::from_bits(bits)),
        ) {
            report(BodyInputError::LinearDamping(error));
        }
        if let Some(error) = sync_field(
            desired.angular_damping,
            desired.angular_damping,
            &mut accepted.angular_damping,
            &mut refused.angular_damping,
            |&bits| engine.set_angular_damping(id, f32::from_bits(bits)),
        ) {
            report(BodyInputError::AngularDamping(error));
        }

        let sensor_key = (desired.sensor, desired.ccd);
        if !desired.sensor
            && let Some(error) = sync_sensor(engine, id, sensor_key, cache, activation)
        {
            report(BodyInputError::Sensor(error));
        }
        let quality = desired.motion_quality();
        if let Some(error) = sync_field(
            desired.ccd,
            (desired.ccd, desired.sensor),
            &mut cache.accepted.ccd,
            &mut cache.rejected.ccd,
            |_| engine.set_motion_quality(id, quality),
        ) {
            report(BodyInputError::Ccd(error));
        }
        if desired.sensor
            && let Some(error) = sync_sensor(engine, id, sensor_key, cache, activation)
        {
            report(BodyInputError::Sensor(error));
        }

        // Tried on every tick while it differs: a constraint or pending loads may be gone by then.
        // Never called for an applied mass, since every successful call wakes the neighbours and
        // invalidates snapshots.
        if desired.mass == cache.accepted.mass {
            cache.rejected.mass = None;
        } else {
            match engine.set_mass(id, desired.mass.map(f32::from_bits), activation) {
                Ok(()) => {
                    cache.accepted.mass = desired.mass;
                    cache.rejected.mass = None;
                }
                Err(error) => {
                    if cache.rejected.mass != Some((desired.mass, error)) {
                        report(BodyInputError::Mass(error));
                    }
                    cache.rejected.mass = Some((desired.mass, error));
                    // The body is visited again on the next tick for the retry.
                    retry.insert(entity);
                }
            }
        }
    }
}
