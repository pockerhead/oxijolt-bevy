//! Typed raw impulse readouts of live joints.

use bevy::ecs::entity::Entity;
use bevy::ecs::system::{Query, Res, SystemParam};
use bevy::math::Vec3;

use crate::convert::vec3_from_jolt;
use crate::engine::RawJointImpulse;
use crate::joint_ownership::JointHandle;
use crate::resource::JoltWorld;

/// The raw impulse readouts of one joint, one variant per joint kind, each field a native
/// `total_lambda*` value unchanged.
///
/// # Units and freshness
///
/// - Linear parts are impulses in N·s, angular parts angular impulses in N·m·s. Each is the
///   impulse the solver applied in the last collision step in which it solved the constraint:
///   with `n` substeps ([`JoltSettings::with_substeps`](crate::JoltSettings::with_substeps)) the
///   force is `impulse / (dt / n)` of the step that produced the value (`n == 1` is the whole
///   step). Never divide an older value by the current `dt`.
/// - The value belongs to the last executed step and does not change on a tick without a step
///   ([`PhysicsPaused`](crate::PhysicsPaused), no fixed tick, a rejected timestep).
/// - A sleeping or [`JointDisabled`](crate::JointDisabled) constraint is not solved and keeps the
///   values of the last step it was solved in, which can be older than the last executed step.
///   All zeros before its first solve.
/// - Sign and frame are oxijolt's, as documented on each getter of oxijolt's constraint types
///   (for example [`FixedConstraint`](oxijolt::FixedConstraint)): an impulse acts on body 2 and
///   the opposite on body 1, except where the getter names body 1 (gear, rack and pinion,
///   pulley). A `Vec3` is a world-space vector or the per-axis parts of the constraint's own
///   frame; the six-DOF frame depends on its axis configuration.
/// - A threshold compares the length of a vector, not one component.
/// - Motor fields include the friction a motor-less axis applies while the motor is off; the plugin
///   has no motor API.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum JointImpulse {
    /// A [`FixedJoint`](crate::FixedJoint), the input of a break threshold (D9 of the
    /// architecture): `position` in N·s and `rotation` in N·m·s, from the last collision step, so
    /// the force is `position / (dt / substeps)` and the torque `rotation / (dt / substeps)`.
    Fixed {
        /// `total_lambda_position`, N·s.
        position: Vec3,
        /// `total_lambda_rotation`, N·m·s.
        rotation: Vec3,
    },
    /// A [`PointJoint`](crate::PointJoint).
    Point {
        /// `total_lambda_position`, N·s.
        position: Vec3,
    },
    /// A [`DistanceJoint`](crate::DistanceJoint).
    Distance {
        /// `total_lambda_position`, N·s along the rod.
        position: f32,
    },
    /// A [`HingeJoint`](crate::HingeJoint).
    Hinge {
        /// `total_lambda_position`, N·s.
        position: Vec3,
        /// `total_lambda_rotation`, N·m·s about the two axes perpendicular to the hinge axis.
        rotation: [f32; 2],
        /// `total_lambda_motor`, N·m·s (friction while the motor is off).
        motor: f32,
        /// `total_lambda_rotation_limits`, N·m·s.
        rotation_limits: f32,
    },
    /// A [`SliderJoint`](crate::SliderJoint).
    Slider {
        /// `total_lambda_position`, N·s along the two axes perpendicular to the slider axis.
        position: [f32; 2],
        /// `total_lambda_motor`, N·s (friction while the motor is off).
        motor: f32,
        /// `total_lambda_position_limits`, N·s.
        position_limits: f32,
        /// `total_lambda_rotation`, N·m·s.
        rotation: Vec3,
    },
    /// A [`SixDofJoint`](crate::SixDofJoint).
    SixDof {
        /// `total_lambda_position`, N·s.
        position: Vec3,
        /// `total_lambda_rotation`, N·m·s.
        rotation: Vec3,
        /// `total_lambda_motor_translation`, N·s (friction while the motors are off).
        motor_translation: Vec3,
        /// `total_lambda_motor_rotation`, N·m·s (friction while the motors are off).
        motor_rotation: Vec3,
    },
    /// A [`GearJoint`](crate::GearJoint).
    Gear {
        /// `total_lambda`, N·m·s.
        lambda: f32,
    },
    /// A [`RackAndPinionJoint`](crate::RackAndPinionJoint).
    RackAndPinion {
        /// `total_lambda`, the coupling's impulse (N·m·s on the pinion side).
        lambda: f32,
    },
    /// A [`PulleyJoint`](crate::PulleyJoint).
    Pulley {
        /// `total_lambda_position`, N·s along the rope.
        position: f32,
    },
}

impl From<RawJointImpulse> for JointImpulse {
    fn from(raw: RawJointImpulse) -> Self {
        match raw {
            RawJointImpulse::Fixed { position, rotation } => Self::Fixed {
                position: vec3_from_jolt(position),
                rotation: vec3_from_jolt(rotation),
            },
            RawJointImpulse::Point { position } => Self::Point {
                position: vec3_from_jolt(position),
            },
            RawJointImpulse::Distance { position } => Self::Distance { position },
            RawJointImpulse::Hinge {
                position,
                rotation,
                motor,
                rotation_limits,
            } => Self::Hinge {
                position: vec3_from_jolt(position),
                rotation,
                motor,
                rotation_limits,
            },
            RawJointImpulse::Slider {
                position,
                motor,
                position_limits,
                rotation,
            } => Self::Slider {
                position,
                motor,
                position_limits,
                rotation: vec3_from_jolt(rotation),
            },
            RawJointImpulse::SixDof {
                position,
                rotation,
                motor_translation,
                motor_rotation,
            } => Self::SixDof {
                position: vec3_from_jolt(position),
                rotation: vec3_from_jolt(rotation),
                motor_translation: vec3_from_jolt(motor_translation),
                motor_rotation: vec3_from_jolt(motor_rotation),
            },
            RawJointImpulse::Gear { lambda } => Self::Gear { lambda },
            RawJointImpulse::RackAndPinion { lambda } => Self::RackAndPinion { lambda },
            RawJointImpulse::Pulley { position } => Self::Pulley { position },
        }
    }
}

/// Reads the [`JointImpulse`] of a joint entity, lazily: each call reads the native getters of
/// that one joint, nothing is copied per tick.
///
/// [`get`](Self::get) gives `Some` only for an entity whose native joint is live and owned by it.
/// No joint yet, a pending removal (also a joint the removal closure took whose removal is
/// blocked), an orphaned, despawned or foreign entity give `None`. The units and the freshness
/// rule are on [`JointImpulse`].
///
/// ```
/// use bevy::ecs::system::RunSystemOnce;
/// use bevy::prelude::*;
/// use bevy::time::TimeUpdateStrategy;
/// use oxijolt_bevy::oxijolt::{FixedConstraintSettings, RVec3, Vec3 as JoltVec3};
/// use oxijolt_bevy::{
///     Collider, FixedJoint, JointImpulse, JointImpulses, JoltPlugin, JoltSettings, RigidBody,
/// };
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
///     .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
/// let cube = Collider::cuboid(Vec3::splat(0.25))?;
/// let anchor = app
///     .world_mut()
///     .spawn((RigidBody::Static, cube.clone(), Transform::from_xyz(0.0, 3.0, 0.0)))
///     .id();
/// // A gap of 0.5 m: the weld alone holds the block against gravity.
/// let block = app
///     .world_mut()
///     .spawn((RigidBody::Dynamic, cube, Transform::from_xyz(0.0, 2.0, 0.0)))
///     .id();
/// let settings = FixedConstraintSettings::new(
///     RVec3::new(0.0, 2.5, 0.0),
///     JoltVec3::new(1.0, 0.0, 0.0),
///     JoltVec3::new(0.0, 1.0, 0.0),
/// );
/// let weld = app.world_mut().spawn(FixedJoint::new(anchor, block, settings)).id();
/// app.update(); // the first update only starts the clock
/// for _ in 0..30 {
///     app.update(); // one fixed tick, one step
/// }
///
/// let impulse = app
///     .world_mut()
///     .run_system_once(move |joints: JointImpulses| joints.get(weld))
///     .map_err(|err| err.to_string())?;
/// let Some(JointImpulse::Fixed { position, .. }) = impulse else {
///     return Err("no fixed readout".into());
/// };
/// // One collision step per fixed step: the force is the impulse over the timestep.
/// let dt = app.world().resource::<Time<Fixed>>().timestep().as_secs_f32();
/// let force = position.length() / dt;
/// assert!(force > 0.0);
/// # Ok(())
/// # }
/// ```
#[derive(SystemParam)]
pub struct JointImpulses<'w, 's> {
    world: Res<'w, JoltWorld>,
    handles: Query<'w, 's, &'static JointHandle>,
}

impl JointImpulses<'_, '_> {
    /// The readouts of the live joint of `entity`, or `None` (no joint yet, removal pending,
    /// orphaned, a dead or foreign entity).
    pub fn get(&self, entity: Entity) -> Option<JointImpulse> {
        let id = self.handles.get(entity).ok()?.0;
        let engine = self.world.engine();
        if engine.owner_of_joint(id) != Some(entity.to_bits()) {
            return None;
        }
        engine.joint_impulse(id).map(JointImpulse::from)
    }
}
