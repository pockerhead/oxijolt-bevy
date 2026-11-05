//! `SyncToPhysics`: user inputs on live bodies written to Jolt (ADR 0001, D10).

use bevy::ecs::message::MessageWriter;
use bevy::ecs::query::Has;
use bevy::ecs::system::{Commands, ParamSet, Query, Res, ResMut};
use bevy::log::{error, info_span, warn};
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
use crate::systems::sync_candidates::{SyncRecheck, SyncToCandidates};

/// The live bodies with their inputs and bit caches. The synced components are optional so that a
/// removed one is reported instead of hiding the whole body.
type Bodies<'w, 's> = Query<
    'w,
    's,
    (
        &'static BodyHandle,
        Option<&'static Transform>,
        Option<&'static mut LinearVelocity>,
        Option<&'static mut AngularVelocity>,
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

/// Records whether a synced component is missing now; true only on a present-to-missing change.
fn newly_missing(flag: &mut bool, present: bool) -> bool {
    let newly = !*flag && !present;
    *flag = !present;
    newly
}

/// Zeroes the velocity components the entity still has.
fn zero_velocities(linear: Option<&mut LinearVelocity>, angular: Option<&mut AngularVelocity>) {
    if let Some(linear) = linear {
        linear.0 = Vec3::ZERO;
    }
    if let Some(angular) = angular {
        angular.0 = Vec3::ZERO;
    }
}

/// Writes the inputs of every live body to Jolt, in ascending `BodyId` order.
///
/// Only the bodies whose visit can change something are visited: those with a changed
/// `Transform`, velocity, impulse or handle, a pending [`Teleport`], a missing synced component or
/// a nonzero persistent load, every kinematic body on a stepping tick, the bodies with a step-only
/// input seen on a tick that did not step, and the bodies re-enabled after Bevy's `Disabled`. Any
/// other body holds the inputs its cache holds and no load, so its visit would be a no-op. On a
/// stepping tick after a readback that wrote at least half of the owned bodies, every live body is
/// visited instead, which visits the same bodies whose visit changes something. A write that
/// bypasses change detection is not guaranteed to be seen: it is applied only when the body is
/// visited for another reason.
///
/// Per body: a removed `Transform`, [`LinearVelocity`] or [`AngularVelocity`] is reported once per
/// missing period (on every tick, also one that does not step); the body keeps simulating and only
/// that field gets no input, and a kinematic body without a `Transform` is stopped on every
/// stepping tick. Then a live scale change is reported; a changed pose of a dynamic or static body,
/// or any pose under [`Teleport`], is set in Jolt (also on ticks that do not step). Only on a tick
/// that steps: changed velocities of a dynamic body, the kinematic move toward the `Transform`,
/// then persistent force and torque, then the impulse, which is consumed. Every rejection is
/// reported once per value. A rejected kinematic target stops the body and is tried again on every
/// stepping tick, since the body's pose and the timestep decide whether it is reachable; it is
/// reported once per target, however many ticks pass, until a different user target is accepted.
/// Any other rejected value is not retried until it changes.
pub(crate) fn sync_to_physics(
    mut jolt: ResMut<JoltWorld>,
    plan: Res<TickPlan>,
    mut queries: ParamSet<(Bodies, SyncToCandidates)>,
    mut recheck: ResMut<SyncRecheck>,
    mut commands: Commands,
    mut rejected: MessageWriter<BodyInputRejected>,
) {
    let _span = info_span!("oxijolt_bevy_sync_to").entered();
    let engine = jolt.engine_mut();
    let candidates = queries.p1().gather(engine, plan.steps, &mut recheck);
    // Live bodies whose entity the query cannot see; a full walk also names the ones Bevy's
    // `Disabled` hides, which are not reported.
    let mut unseen = Vec::new();
    let mut bodies = queries.p0();
    for (id, entity) in candidates {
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
            unseen.push((id, entity));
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

        if newly_missing(&mut sync.missing.transform, transform.is_some()) {
            report(BodyInputError::TransformRemoved);
        }
        if newly_missing(&mut sync.missing.linear, linear.is_some()) {
            report(BodyInputError::LinearVelocityRemoved);
        }
        if newly_missing(&mut sync.missing.angular, angular.is_some()) {
            report(BodyInputError::AngularVelocityRemoved);
        }

        let kinematic = sync.motion == RigidBody::Kinematic;
        // The pose input: the `Transform`, its bits, and whether they differ from the cache.
        let input = transform.map(|transform| {
            let pose = (bits3(transform.translation), bits4(transform.rotation));
            (transform, pose, pose != (sync.translation, sync.rotation))
        });
        if let Some((transform, pose, moved)) = input {
            let scale = bits3(transform.scale);
            if scale != sync.scale {
                sync.scale = scale;
                if scale != sync.created_scale {
                    report(BodyInputError::UnsupportedScale(transform.scale));
                }
            }

            // A kinematic pose change without `Teleport` is a target for the step, not a teleport.
            if (teleport || (moved && !kinematic)) && sync.rejected.pose != Some(pose) {
                let position = translation_to_jolt(transform.translation);
                match engine.set_pose(id, position, quat_to_jolt(transform.rotation)) {
                    Ok(()) => {
                        (sync.translation, sync.rotation) = pose;
                        sync.pose_generation = sync.pose_generation.wrapping_add(1);
                        sync.rejected.pose = None;
                        if teleport {
                            commands.entity(entity).try_remove::<Teleport>();
                        }
                        if kinematic {
                            match engine.stop(id) {
                                Ok(()) => {
                                    zero_velocities(linear.as_deref_mut(), angular.as_deref_mut());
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
        }

        // `PhysicsPaused` or a rejected timestep: step-only inputs wait for a tick that steps.
        if !plan.steps {
            continue;
        }

        match sync.motion {
            RigidBody::Dynamic => {
                if let Some(linear) = &linear {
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
                }
                if let Some(angular) = &angular {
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
            // the timestep, not on the target alone. Only the report is once per target: the
            // memory is cleared by an accepted user target (one that differs from the bit cache),
            // never by a move toward the plugin's own readback. A failed move leaves the previous
            // velocities in Jolt, so the body is stopped instead.
            RigidBody::Kinematic => match input {
                Some((transform, pose, moved)) => {
                    let position = translation_to_jolt(transform.translation);
                    let rotation = quat_to_jolt(transform.rotation);
                    match engine.move_kinematic(id, position, rotation, plan.dt) {
                        Ok(()) => {
                            if moved {
                                sync.rejected.kinematic = None;
                            }
                        }
                        Err(error) => {
                            if sync.rejected.kinematic != Some(pose) {
                                report(BodyInputError::KinematicTarget(error));
                            }
                            sync.rejected.kinematic = Some(pose);
                            match engine.stop(id) {
                                Ok(()) => {
                                    zero_velocities(linear.as_deref_mut(), angular.as_deref_mut());
                                }
                                Err(error) => report(BodyInputError::KinematicTarget(error)),
                            }
                        }
                    }
                }
                // No `Transform`, no target: the body is held where it is.
                None => match engine.stop(id) {
                    Ok(()) => zero_velocities(linear.as_deref_mut(), angular.as_deref_mut()),
                    Err(error) => report(BodyInputError::KinematicTarget(error)),
                },
            },
            // Velocities and loads of a static body make no native call.
            RigidBody::Static => {}
        }
    }
    let candidates = queries.p1();
    for (id, entity) in unseen {
        if !candidates.is_disabled(entity) {
            error!("live body {id:?} has no entity {entity} with a handle");
        }
    }
}
