//! `SyncToPhysics`: user inputs on live bodies written to Jolt (ADR 0001, D10).

use bevy::ecs::entity::Entity;
use bevy::ecs::message::MessageWriter;
use bevy::ecs::query::Has;
use bevy::ecs::system::{Commands, Query, Res, ResMut};
use bevy::log::{error, warn};
use bevy::math::{Quat, Vec3};
use bevy::transform::components::Transform;

use crate::components::{
    AngularVelocity, ExternalForce, ExternalImpulse, ExternalTorque, LinearVelocity, RigidBody,
    Teleport,
};
use crate::convert::{quat_to_jolt, translation_to_jolt, vec3_to_jolt};
use crate::diagnostics::{BodyInputError, BodyInputRejected};
use crate::ownership::{BodyHandle, BodySync};
use crate::resource::JoltWorld;
use crate::schedule::TickPlan;

/// The live bodies with their inputs and bit caches.
type Bodies<'w, 's> = Query<
    'w,
    's,
    (
        &'static BodyHandle,
        &'static Transform,
        &'static mut LinearVelocity,
        &'static mut AngularVelocity,
        Option<&'static ExternalForce>,
        Option<&'static ExternalTorque>,
        Option<&'static mut ExternalImpulse>,
        Has<Teleport>,
        &'static mut BodySync,
    ),
>;

fn bits3(v: Vec3) -> [u32; 3] {
    v.to_array().map(f32::to_bits)
}

fn bits4(q: Quat) -> [u32; 4] {
    q.to_array().map(f32::to_bits)
}

/// Writes the inputs of every live body to Jolt, in ascending `BodyId` order.
///
/// Per body: a live scale change is reported; a changed pose of a dynamic or static body, or any
/// pose under [`Teleport`], is set in Jolt (also on ticks that do not step). Only on a tick that
/// steps: changed velocities of a dynamic body, the kinematic move toward the `Transform`, then
/// persistent force and torque, then the impulse, which is consumed. Every rejection is reported
/// once per value. A rejected kinematic target stops the body and is tried again on every stepping
/// tick, since the body's pose and the timestep decide whether it is reachable; any other rejected
/// value is not retried until it changes.
pub(crate) fn sync_to_physics(
    mut jolt: ResMut<JoltWorld>,
    plan: Res<TickPlan>,
    mut bodies: Bodies,
    mut commands: Commands,
    mut rejected: MessageWriter<BodyInputRejected>,
) {
    let engine = jolt.engine_mut();
    for (owner, id) in engine.live_bodies() {
        let Some(entity) = Entity::try_from_bits(owner) else {
            continue;
        };
        let Ok((
            handle,
            transform,
            mut linear,
            mut angular,
            force,
            torque,
            impulse,
            teleport,
            mut sync,
        )) = bodies.get_mut(entity)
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
        let mut report = |error: BodyInputError| {
            warn!("input to body {id:?} of {entity} rejected: {error}");
            rejected.write(BodyInputRejected {
                entity,
                body: id,
                error,
            });
        };

        let scale = bits3(transform.scale);
        if scale != sync.scale {
            sync.scale = scale;
            if transform.scale != Vec3::ONE {
                report(BodyInputError::UnsupportedScale(transform.scale));
            }
        }

        let kinematic = sync.motion == RigidBody::Kinematic;
        let pose = (bits3(transform.translation), bits4(transform.rotation));
        let moved = pose != (sync.translation, sync.rotation);
        // A kinematic pose change without `Teleport` is a target for the step, not a teleport.
        if (teleport || (moved && !kinematic)) && sync.rejected.pose != Some(pose) {
            let position = translation_to_jolt(transform.translation);
            match engine.set_pose(id, position, quat_to_jolt(transform.rotation)) {
                Ok(()) => {
                    (sync.translation, sync.rotation) = pose;
                    sync.rejected.pose = None;
                    if teleport {
                        commands.entity(entity).try_remove::<Teleport>();
                    }
                    if kinematic {
                        match engine.stop(id) {
                            Ok(()) => {
                                linear.0 = Vec3::ZERO;
                                angular.0 = Vec3::ZERO;
                                sync.linear = bits3(Vec3::ZERO);
                                sync.angular = bits3(Vec3::ZERO);
                            }
                            Err(error) => report(BodyInputError::Pose(error)),
                        }
                    }
                }
                Err(error) => {
                    report(BodyInputError::Pose(error));
                    sync.rejected.pose = Some(pose);
                }
            }
        }

        // `PhysicsPaused` or a rejected timestep: step-only inputs wait for a tick that steps.
        if !plan.steps {
            continue;
        }

        match sync.motion {
            RigidBody::Dynamic => {
                let bits = bits3(linear.0);
                if bits != sync.linear && sync.rejected.linear != Some(bits) {
                    match engine.set_linear_velocity(id, vec3_to_jolt(linear.0)) {
                        Ok(()) => {
                            sync.linear = bits;
                            sync.rejected.linear = None;
                        }
                        Err(error) => {
                            report(BodyInputError::LinearVelocity(error));
                            sync.rejected.linear = Some(bits);
                        }
                    }
                }
                let bits = bits3(angular.0);
                if bits != sync.angular && sync.rejected.angular != Some(bits) {
                    match engine.set_angular_velocity(id, vec3_to_jolt(angular.0)) {
                        Ok(()) => {
                            sync.angular = bits;
                            sync.rejected.angular = None;
                        }
                        Err(error) => {
                            report(BodyInputError::AngularVelocity(error));
                            sync.rejected.angular = Some(bits);
                        }
                    }
                }
                if let Some(&ExternalForce(force)) = force
                    && force != Vec3::ZERO
                    && sync.rejected.force != Some(bits3(force))
                {
                    match engine.add_force(id, vec3_to_jolt(force)) {
                        Ok(()) => sync.rejected.force = None,
                        Err(error) => {
                            report(BodyInputError::Force(error));
                            sync.rejected.force = Some(bits3(force));
                        }
                    }
                }
                if let Some(&ExternalTorque(torque)) = torque
                    && torque != Vec3::ZERO
                    && sync.rejected.torque != Some(bits3(torque))
                {
                    match engine.add_torque(id, vec3_to_jolt(torque)) {
                        Ok(()) => sync.rejected.torque = None,
                        Err(error) => {
                            report(BodyInputError::Torque(error));
                            sync.rejected.torque = Some(bits3(torque));
                        }
                    }
                }
                if let Some(mut impulse) = impulse
                    && impulse.0 != Vec3::ZERO
                    && sync.rejected.impulse != Some(bits3(impulse.0))
                {
                    match engine.add_impulse(id, vec3_to_jolt(impulse.0)) {
                        Ok(()) => {
                            impulse.0 = Vec3::ZERO;
                            sync.rejected.impulse = None;
                        }
                        Err(error) => {
                            report(BodyInputError::Impulse(error));
                            sync.rejected.impulse = Some(bits3(impulse.0));
                        }
                    }
                }
            }
            // Always tried: whether a target is reachable depends on the body's current pose and
            // the timestep, not on the target alone. Only the report is once per target. A failed
            // move leaves the previous velocities in Jolt, so the body is stopped instead.
            RigidBody::Kinematic => {
                let position = translation_to_jolt(transform.translation);
                let rotation = quat_to_jolt(transform.rotation);
                match engine.move_kinematic(id, position, rotation, plan.dt) {
                    Ok(()) => sync.rejected.kinematic = None,
                    Err(error) => {
                        if sync.rejected.kinematic != Some(pose) {
                            report(BodyInputError::KinematicTarget(error));
                        }
                        sync.rejected.kinematic = Some(pose);
                        match engine.stop(id) {
                            Ok(()) => {
                                linear.0 = Vec3::ZERO;
                                angular.0 = Vec3::ZERO;
                            }
                            Err(error) => report(BodyInputError::KinematicTarget(error)),
                        }
                    }
                }
            }
            // Velocities and loads of a static body make no native call.
            RigidBody::Static => {}
        }
    }
}
