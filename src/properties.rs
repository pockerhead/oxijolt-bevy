//! Optional per-body property components, read at creation and applied live.
//!
//! Every component here is optional: a body without it gets oxijolt's default for the field. The
//! value is read when the body is created and passed to oxijolt's creation settings. A later
//! change, insert or removal is applied to the same native body (the [`BodyId`](oxijolt::BodyId)
//! stays) by oxijolt's setter for the field, in [`PhysicsSystems::SyncToPhysics`] of the next
//! fixed tick, also on a tick that does not step ([`PhysicsPaused`](crate::PhysicsPaused) or a
//! rejected timestep). A removal applies the default again. A value oxijolt refuses is reported
//! once as a [`BodyInputRejected`](crate::BodyInputRejected) message and changes nothing; at
//! creation it gives a [`BodyCreationFailed`](crate::BodyCreationFailed) instead.
//!
//! [`PhysicsSystems::SyncToPhysics`]: crate::PhysicsSystems::SyncToPhysics

use bevy::ecs::component::Component;
use oxijolt::ObjectLayer;

/// The friction coefficient of the body, `0..=`[`oxijolt::limits::MAX_FRICTION`]; absent means
/// 0.2, oxijolt's default (and this type's [`Default`]). Applies to every motion type.
///
/// Jolt combines the friction of a contact from both bodies in every step, so a live change acts
/// from the next step on. It wakes nothing: a sleeping body uses it once something wakes it.
///
/// A value out of range fails creation with
/// [`BodyCreationError::Native`](crate::BodyCreationError::Native) or, live,
/// is reported once as [`BodyInputError::Friction`](crate::BodyInputError::Friction), keeping the
/// previous value.
#[derive(Component, Clone, Copy, Debug, PartialEq)]
pub struct Friction(pub f32);

impl Default for Friction {
    fn default() -> Self {
        Self(0.2)
    }
}

/// The restitution (bounciness) of the body, `0..=1`; absent means 0, oxijolt's default (and this
/// type's [`Default`]). Applies to every motion type.
///
/// Combined per contact in every step like [`Friction`]; a live change acts from the next step on
/// and wakes nothing. A value out of range fails creation or, live, is reported once as
/// [`BodyInputError::Restitution`](crate::BodyInputError::Restitution), keeping the previous value.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq)]
pub struct Restitution(pub f32);

/// The object layer of the body, one of the layers of
/// [`JoltSettings::with_layers`](crate::JoltSettings::with_layers). Applies to every motion type.
///
/// Absent means [`ObjectLayer::NON_MOVING`] for a body created [`RigidBody::Static`] and
/// [`ObjectLayer::MOVING`] otherwise, oxijolt's defaults; this type's [`Default`] is
/// [`ObjectLayer::MOVING`]. Which layers collide is fixed by the layer table.
///
/// A live change acts from the next step in which one body of a pair is awake: a pair that no
/// longer collides ends its contact. It wakes the body (unless it is static) and, for every motion
/// type, every other non-static body within the speculative contact distance of it, so nothing
/// stays asleep resting on a body it no longer collides with. Writing the same layer again wakes
/// nothing. A layer not in the table fails creation with
/// [`BodyCreationError::Native`](crate::BodyCreationError::Native) or, live, is reported once as
/// [`BodyInputError::CollisionLayer`](crate::BodyInputError::CollisionLayer).
///
/// [`RigidBody::Static`]: crate::RigidBody::Static
#[derive(Component, Clone, Copy, Debug, PartialEq, Eq)]
pub struct CollisionLayer(pub ObjectLayer);

impl Default for CollisionLayer {
    fn default() -> Self {
        Self(ObjectLayer::MOVING)
    }
}

/// The multiplier for the world's gravity on the body, at most
/// [`oxijolt::limits::MAX_GRAVITY_FACTOR`] in absolute value; absent means 1, oxijolt's default
/// (and this type's [`Default`]).
///
/// Dynamic and kinematic bodies only (a kinematic body keeps it for when it becomes dynamic). On
/// a body created [`RigidBody::Static`](crate::RigidBody::Static) it is ignored, at creation and
/// live, whatever its value: a static body has no motion properties to store it in.
///
/// A live change acts from the next step on and wakes nothing. A value out of range fails
/// creation or, live, is reported once as
/// [`BodyInputError::GravityScale`](crate::BodyInputError::GravityScale).
#[derive(Component, Clone, Copy, Debug, PartialEq)]
pub struct GravityScale(pub f32);

impl Default for GravityScale {
    fn default() -> Self {
        Self(1.0)
    }
}

/// Makes the body a sensor: it detects overlapping bodies without a collision response. Absent
/// means a solid body. Applies to every motion type.
///
/// A sensor cannot use continuous collision detection: [`Sensor`] together with [`Ccd`] fails
/// creation, and live the later of the two changes is reported once
/// ([`BodyInputError::Sensor`](crate::BodyInputError::Sensor) or
/// [`BodyInputError::Ccd`](crate::BodyInputError::Ccd)) and applied once the other one changes.
/// The plugin does not pick one for you.
///
/// A live toggle collides the body's pairs afresh in the next step that simulates: a contact
/// whose shapes overlap continues with the new flag, a speculative contact (shapes apart or just
/// touching) ends when the body becomes a sensor. It wakes the body (unless it is static) and the
/// non-static bodies near it, like a [`CollisionLayer`] change. A toggle discards the body's
/// cached contacts, which a saved world state cannot put back, so it invalidates earlier
/// snapshots.
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[component(storage = "SparseSet")]
pub struct Sensor;

/// Gives the body continuous collision detection (oxijolt `MotionQuality::LinearCast`), so a fast
/// body does not pass through thin objects. Absent means discrete integration
/// (`MotionQuality::Discrete`).
///
/// Dynamic and kinematic bodies only; ignored on a body created
/// [`RigidBody::Static`](crate::RigidBody::Static). Not allowed on a [`Sensor`] (see there). A live
/// change acts from the next step on and wakes nothing; a refusal is reported once as
/// [`BodyInputError::Ccd`](crate::BodyInputError::Ccd).
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[component(storage = "SparseSet")]
pub struct Ccd;

/// Linear and angular damping of the body, in 1/s, each finite and at least 0: Jolt scales the
/// velocity by `max(0, 1 - c * dt)` every step. Absent means 0.05 for both, oxijolt's defaults
/// (and this type's [`Default`]); [`Damping::ZERO`] turns damping off.
///
/// Dynamic and kinematic bodies only; ignored on a body created
/// [`RigidBody::Static`](crate::RigidBody::Static). A live change acts from the next step on and
/// wakes nothing. The two fields are applied independently: a valid `linear` with an invalid
/// `angular` applies `linear` and reports
/// [`BodyInputError::AngularDamping`](crate::BodyInputError::AngularDamping) (and the other way
/// round with [`BodyInputError::LinearDamping`](crate::BodyInputError::LinearDamping)). At
/// creation either invalid field fails the creation.
#[derive(Component, Clone, Copy, Debug, PartialEq)]
pub struct Damping {
    /// Linear damping in 1/s.
    pub linear: f32,
    /// Angular damping in 1/s.
    pub angular: f32,
}

impl Damping {
    /// No damping at all.
    pub const ZERO: Self = Self {
        linear: 0.0,
        angular: 0.0,
    };
}

impl Default for Damping {
    fn default() -> Self {
        Self {
            linear: 0.05,
            angular: 0.05,
        }
    }
}

/// The collision group of the body, which the solver checks in addition to the object layer
/// (see [`oxijolt::CollisionGroup`] for Jolt's rules). Absent means no group: the body collides by
/// its object layer alone. Applies to every motion type. Scene queries ignore groups.
///
/// A live change, insert or removal acts from the next step in which one body of a pair is awake:
/// a pair the new group excludes ends its contact. It wakes the body (unless it is static) and
/// the non-static bodies near it, like a [`CollisionLayer`] change. The same group (the same
/// table, group id and sub group) wakes nothing. A refusal is reported once as
/// [`BodyInputError::CollisionGroup`](crate::BodyInputError::CollisionGroup).
///
/// Build a [`oxijolt::GroupFilterTable`] once and reuse it: tables compare by `Arc` pointer, so a
/// group with a new but identical table every tick is a change every tick and keeps the body awake.
#[derive(Component, Clone, Debug, PartialEq, Eq)]
pub struct CollisionGroup(pub oxijolt::CollisionGroup);

/// The mass of the body in kg, between [`oxijolt::limits::MIN_MASS`] and
/// [`oxijolt::limits::MAX_MASS`]; the inertia is computed from the shape and scaled to this mass.
/// Absent means the shape's own mass at a density of 1000 kg/m³ (oxijolt's default). No
/// [`Default`].
///
/// Dynamic and kinematic bodies (a kinematic body keeps it for when it becomes dynamic; oxijolt
/// reads no mass back for a kinematic body); ignored on a body created
/// [`RigidBody::Static`](crate::RigidBody::Static).
///
/// On a compound root it is the mass of the whole. A detach from a moving root rewrites it to the
/// share of the children the root keeps (unless the component was changed or removed while the
/// detach waited) and gives each detached body without its own `Mass` a `Mass` with its share
/// ([`DetachCollider`'s moving parents](crate::DetachCollider#moving-parents)).
///
/// A live change or removal gives the body the mass properties of a body created with its
/// creation-time [`Collider`](crate::Collider) and this mass (oxijolt `BodyMut::set_shape` with
/// the same shape): velocities and forces are kept, the body and the non-static bodies near it
/// wake, and earlier snapshots become unrestorable. oxijolt refuses the change, changing nothing,
/// for a body held by a constraint and for a body with forces or torques added since the last
/// step; both are reported once as [`BodyInputError::Mass`](crate::BodyInputError::Mass), and the
/// plugin tries again on every later fixed tick until the mass applies or the request changes.
#[derive(Component, Clone, Copy, Debug, PartialEq)]
pub struct Mass(pub f32);
