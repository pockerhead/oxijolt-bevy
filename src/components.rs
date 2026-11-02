//! The public components users author bodies with.

use std::fmt;
use std::sync::Arc;

use bevy::ecs::component::Component;
use bevy::math::Vec3;
use bevy::transform::components::Transform;
use oxijolt::{Shape, ShapeError};

use crate::compound_sync::CompoundMember;
use crate::ownership::{
    SpawnOrder, assign_spawn_seq_hook, collider_inserted, collider_removed, rigid_body_removed,
    stable_id_inserted,
};

/// Makes an entity a Jolt rigid body of the given motion type.
///
/// The plugin creates the native body in the next executed
/// [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare) once the entity has both a
/// `RigidBody` and a [`Collider`]. Creation reads, once, the motion type, the collider, the
/// `Transform` (translation in meters, rotation) and, for dynamic and kinematic bodies, the initial
/// [`LinearVelocity`] and [`AngularVelocity`].
///
/// Requirements, each rejected with a [`BodyCreationFailed`](crate::BodyCreationFailed) message and
/// no native body:
/// - the entity is a root (no `ChildOf`), else [`BodyCreationError::NotRoot`](crate::BodyCreationError::NotRoot);
/// - `Transform.scale` is exactly `Vec3::ONE`, else
///   [`BodyCreationError::UnsupportedScale`](crate::BodyCreationError::UnsupportedScale);
/// - the Transform, LinearVelocity and AngularVelocity are present, else [`BodyCreationError::MissingComponents`](crate::BodyCreationError::MissingComponents);
/// - the plugin was added before the entity got this component, else
///   [`BodyCreationError::MissingSpawnOrder`](crate::BodyCreationError::MissingSpawnOrder).
///
/// A rejected or failed creation is retried only after one of its creation inputs changes (or after
/// `RigidBody` or `Collider` is removed and added again), never every tick.
///
/// Changing the variant on an entity that already has a native body is not applied. Removing
/// `RigidBody` removes the native body at the next executed `Prepare`; adding it again creates a
/// new body with a new `BodyId`, not a revival of the old one.
///
/// Removing the `Transform` from an entity whose body is live is reported once as
/// [`BodyInputError::TransformRemoved`](crate::BodyInputError::TransformRemoved). The body keeps
/// simulating; the pose gets no input and no readback until a `Transform` is inserted again, which
/// is an ordinary write. Meanwhile a pending [`Teleport`] waits, and a kinematic body is stopped
/// where it is on every stepping tick.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((
///     RigidBody::Dynamic,
///     Collider::sphere(0.5)?,
///     Transform::from_xyz(0.0, 5.0, 0.0),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[require(Transform, LinearVelocity, AngularVelocity, SpawnOrder)]
#[component(on_add = assign_spawn_seq_hook, on_remove = rigid_body_removed)]
pub enum RigidBody {
    /// Never moves; other bodies collide with it.
    Static,
    /// Moved by the simulation: gravity, contacts, velocities, forces.
    Dynamic,
    /// Moved by the user; pushes dynamic bodies and is not pushed back.
    Kinematic,
}

/// The collision shape of a body, a primitive in meters.
///
/// The shape is read once, when the native body is created. Replacing or removing the `Collider` of
/// an entity that already has a native body is not applied to that body.
///
/// A `Collider` without a [`RigidBody`] whose `ChildOf` is a root body (a `RigidBody` without
/// `ChildOf`) is a child of that body's compound shape; deeper descendants are ignored. The
/// compound holds the body's own collider first (if any), then the children ordered by
/// [`StableId`], then by spawn order, each at its local `Transform` (a non-unit scale scales the
/// child; the body itself stays unit-scale). Adding, removing, moving or replacing a child
/// rebuilds the compound after
/// [`JoltSettings::compound_latency`](crate::JoltSettings::compound_latency) steps; a body whose
/// first geometry is a compound is created then too. A child that cannot be built refuses the
/// whole geometry with [`CompoundRebuildFailed`](crate::CompoundRebuildFailed), and the body keeps
/// its last one. Children take every property from the body. On a root with
/// [`FixedChildPoses`](crate::FixedChildPoses), moving a child in place does not rebuild.
///
/// The component is immutable: change it by inserting a new value.
///
/// ```
/// use bevy::math::Vec3;
/// use oxijolt_bevy::Collider;
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let ball = Collider::sphere(0.5)?;
/// let crate_box = Collider::cuboid(Vec3::new(0.5, 0.25, 1.0))?;
/// assert!(Collider::sphere(-1.0).is_err());
/// # let _ = (ball, crate_box);
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone)]
#[require(SpawnOrder, CompoundMember)]
#[component(
    immutable,
    on_add = assign_spawn_seq_hook,
    on_insert = collider_inserted,
    on_remove = collider_removed
)]
pub struct Collider {
    shape: Arc<Shape>,
    desc: ColliderDesc,
}

/// The primitive a collider was built from, kept for `Debug` and for comparing creation inputs.
#[derive(Clone, Copy, Debug, PartialEq)]
enum ColliderDesc {
    Sphere { radius: f32 },
    Cuboid { half_extents: Vec3 },
    Capsule { half_height: f32, radius: f32 },
    Cylinder { half_height: f32, radius: f32 },
}

impl ColliderDesc {
    /// A bit-exact key: the kind and the bits of each dimension.
    fn bits(self) -> [u32; 4] {
        match self {
            Self::Sphere { radius } => [0, radius.to_bits(), 0, 0],
            Self::Cuboid { half_extents } => [
                1,
                half_extents.x.to_bits(),
                half_extents.y.to_bits(),
                half_extents.z.to_bits(),
            ],
            Self::Capsule {
                half_height,
                radius,
            } => [2, half_height.to_bits(), radius.to_bits(), 0],
            Self::Cylinder {
                half_height,
                radius,
            } => [3, half_height.to_bits(), radius.to_bits(), 0],
        }
    }
}

impl Collider {
    /// A sphere of `radius` meters around the body's origin.
    ///
    /// # Errors
    ///
    /// The [`ShapeError`] of oxijolt's validation, for a radius that is not finite or not positive.
    pub fn sphere(radius: f32) -> Result<Self, ShapeError> {
        Ok(Self::new(
            Shape::new_sphere(radius)?,
            ColliderDesc::Sphere { radius },
        ))
    }

    /// A box with the given half extents in meters, centred on the body's origin.
    ///
    /// # Errors
    ///
    /// The [`ShapeError`] of oxijolt's validation, for half extents that are not finite or too small
    /// for Jolt's convex radius.
    pub fn cuboid(half_extents: Vec3) -> Result<Self, ShapeError> {
        let jolt = oxijolt::Vec3::new(half_extents.x, half_extents.y, half_extents.z);
        Ok(Self::new(
            Shape::new_box(jolt)?,
            ColliderDesc::Cuboid { half_extents },
        ))
    }

    /// A capsule along the local Y axis: a cylinder of half height `half_height` with hemispheres of
    /// `radius` at both ends, in meters.
    ///
    /// # Errors
    ///
    /// The [`ShapeError`] of oxijolt's validation, for a dimension that is not finite or not positive.
    pub fn capsule(half_height: f32, radius: f32) -> Result<Self, ShapeError> {
        Ok(Self::new(
            Shape::new_capsule(half_height, radius)?,
            ColliderDesc::Capsule {
                half_height,
                radius,
            },
        ))
    }

    /// A cylinder along the local Y axis with half height `half_height` and `radius`, in meters.
    ///
    /// # Errors
    ///
    /// The [`ShapeError`] of oxijolt's validation, for a dimension that is not finite, not positive,
    /// or too small for Jolt's convex radius.
    pub fn cylinder(half_height: f32, radius: f32) -> Result<Self, ShapeError> {
        Ok(Self::new(
            Shape::new_cylinder(half_height, radius)?,
            ColliderDesc::Cylinder {
                half_height,
                radius,
            },
        ))
    }

    fn new(shape: Shape, desc: ColliderDesc) -> Self {
        Self {
            shape: Arc::new(shape),
            desc,
        }
    }

    /// The native shape, shared with every body created from this collider.
    pub(crate) fn shape(&self) -> &Arc<Shape> {
        &self.shape
    }

    /// A bit-exact key of the primitive and its dimensions.
    pub(crate) fn desc_bits(&self) -> [u32; 4] {
        self.desc.bits()
    }
}

impl fmt::Debug for Collider {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Collider").field(&self.desc).finish()
    }
}

/// A user identity that fixes a body's creation order, so it gets the same native id in every run
/// whatever order it was spawned in.
///
/// Read once, at creation. Within one creation batch, bodies with a `StableId` are created first,
/// in ascending `StableId` order, then the others in spawn order. Bodies sharing a `StableId` in one
/// batch fall back to spawn order, which is no promise across runs, and are reported in
/// [`JoltDiagnostics::duplicate_stable_ids`](crate::JoltDiagnostics::duplicate_stable_ids).
/// Uniqueness across batches is not checked.
///
/// The component is immutable: change it by inserting a new value.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, RigidBody, StableId};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((RigidBody::Static, Collider::sphere(1.0)?, StableId(42)));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[component(immutable, on_insert = stable_id_inserted)]
pub struct StableId(pub u64);

impl From<StableId> for crate::engine::StableId {
    fn from(id: StableId) -> Self {
        Self(id.0)
    }
}

/// The linear velocity of a body in m/s, in world space.
///
/// Its value when the native body is created is the initial velocity of a dynamic body. A kinematic
/// body is created with it too, but the move toward its `Transform` replaces it before the body's
/// first step, so it does not move the body. After every executed step the plugin writes the native
/// velocity of each awake body (and of a body that just fell asleep) here. A value you write on a
/// dynamic body is set in Jolt at the next tick that steps; a value oxijolt rejects is reported once
/// as
/// [`BodyInputError::LinearVelocity`](crate::BodyInputError::LinearVelocity). On kinematic bodies
/// it is an output only (they move toward their `Transform`); on static bodies it is ignored.
///
/// Removing it from an entity whose body is live is reported once as
/// [`BodyInputError::LinearVelocityRemoved`](crate::BodyInputError::LinearVelocityRemoved). The
/// body keeps simulating; the component gets no input and no readback until it is inserted again,
/// which is an ordinary write.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, LinearVelocity, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((
///     RigidBody::Dynamic,
///     Collider::sphere(0.5)?,
///     LinearVelocity(Vec3::new(1.0, 0.0, 0.0)),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct LinearVelocity(pub Vec3);

/// The angular velocity of a body in rad/s, in world space (axis times rate).
///
/// Its value when the native body is created is the initial angular velocity of a dynamic body. A
/// kinematic body is created with it too, but the move toward its `Transform` replaces it before the
/// body's first step, so it does not turn the body. After every executed step the plugin writes the
/// native angular velocity of each awake body (and of a body that just fell asleep) here. A value you
/// write on a dynamic body is set in Jolt at the next tick that steps; a value oxijolt rejects is
/// reported once as
/// [`BodyInputError::AngularVelocity`](crate::BodyInputError::AngularVelocity). On kinematic bodies
/// it is an output only; on static bodies it is ignored.
///
/// Removing it from an entity whose body is live is reported once as
/// [`BodyInputError::AngularVelocityRemoved`](crate::BodyInputError::AngularVelocityRemoved). The
/// body keeps simulating; the component gets no input and no readback until it is inserted again,
/// which is an ordinary write.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{AngularVelocity, Collider, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((
///     RigidBody::Dynamic,
///     Collider::sphere(0.5)?,
///     AngularVelocity(Vec3::new(0.0, 1.0, 0.0)),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct AngularVelocity(pub Vec3);

/// A persistent force in N, in world space, at the centre of mass of a dynamic body.
///
/// Applied once in every executed step for as long as the component holds it; not applied on a
/// tick that does not step ([`PhysicsPaused`](crate::PhysicsPaused), a paused `Time<Virtual>`, or a
/// rejected timestep). A zero force, a missing component, and static or kinematic bodies make no
/// native call. A body under a nonzero force does not fall asleep. A force oxijolt rejects (not
/// finite, or an acceleration above its limit) is reported once per value as
/// [`BodyInputError::Force`](crate::BodyInputError::Force) and not retried until it changes.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, ExternalForce, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((
///     RigidBody::Dynamic,
///     Collider::sphere(0.5)?,
///     ExternalForce(Vec3::new(10.0, 0.0, 0.0)),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct ExternalForce(pub Vec3);

/// A persistent torque in N·m, in world space, on a dynamic body.
///
/// The same rules as [`ExternalForce`]: applied once per executed step, nothing on a tick that does
/// not step, no native call when zero or on a static or kinematic body, reported once per rejected
/// value as [`BodyInputError::Torque`](crate::BodyInputError::Torque).
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, ExternalTorque, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((
///     RigidBody::Dynamic,
///     Collider::sphere(0.5)?,
///     ExternalTorque(Vec3::new(0.0, 0.0, 1.0)),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct ExternalTorque(pub Vec3);

/// A one-shot impulse in N·s, in world space, at the centre of mass of a dynamic body.
///
/// Applied in the next executed step, which changes the body's velocity by `impulse / mass`; the
/// plugin then sets the component to `Vec3::ZERO`. Until a step runs it is kept unchanged: on
/// [`PhysicsPaused`](crate::PhysicsPaused) ticks, while `Time<Virtual>` is paused, in frames with
/// no fixed tick and on ticks with a rejected timestep. A value oxijolt rejects is kept, reported
/// once as [`BodyInputError::Impulse`](crate::BodyInputError::Impulse) and not retried until it
/// changes. On static and kinematic bodies it is left untouched.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{Collider, ExternalImpulse, RigidBody};
///
/// # fn main() -> Result<(), oxijolt_bevy::oxijolt::ShapeError> {
/// let mut world = World::new();
/// world.spawn((
///     RigidBody::Dynamic,
///     Collider::sphere(0.5)?,
///     ExternalImpulse(Vec3::new(0.0, 5.0, 0.0)),
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct ExternalImpulse(pub Vec3);

/// Makes the next [`PhysicsSystems::SyncToPhysics`](crate::PhysicsSystems::SyncToPhysics) write
/// the entity's `Transform` pose to its body as a teleport, then removes the marker.
///
/// Without it, a changed `Transform` already teleports a dynamic or static body, and is the
/// target a kinematic body is driven toward. The marker covers the two other cases: a kinematic
/// teleport (the body jumps to the pose and both velocities become zero, in Jolt and in
/// [`LinearVelocity`] / [`AngularVelocity`]) and a teleport to exactly the pose the plugin last
/// wrote (which wakes a sleeping dynamic body). Teleports also run on
/// [`PhysicsPaused`](crate::PhysicsPaused) ticks. A rejected pose (a rotation that is not a unit
/// quaternion, a position out of range) keeps the marker, is reported once as
/// [`BodyInputError::Pose`](crate::BodyInputError::Pose) and is retried once the `Transform`
/// changes.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::Teleport;
///
/// fn reset(mut commands: Commands, bodies: Query<Entity, With<Transform>>) {
///     for entity in &bodies {
///         commands
///             .entity(entity)
///             .insert((Transform::from_xyz(0.0, 1.0, 0.0), Teleport));
///     }
/// }
/// # use bevy::ecs::system::RunSystemOnce;
/// # let mut world = World::new();
/// # world.run_system_once(reset).unwrap();
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[component(storage = "SparseSet")]
pub struct Teleport;
