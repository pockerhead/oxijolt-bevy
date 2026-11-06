//! Bevy plugin for [oxijolt](https://github.com/pockerhead/oxijolt), safe Rust bindings to
//! [Jolt Physics](https://github.com/jrouwe/JoltPhysics).
//!
//! [`JoltPlugin`] owns one oxijolt [`PhysicsWorld`](oxijolt::PhysicsWorld) and exposes it read-only as
//! the [`JoltWorld`] resource. The world is created by [`JoltPlugin::new`], so invalid settings come back
//! as a typed [`JoltInitError`] before the app is built.
//!
//! ```
//! use bevy::prelude::*;
//! use oxijolt_bevy::{JoltPlugin, JoltSettings, JoltWorld};
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let mut app = App::new();
//! app.add_plugins(MinimalPlugins)
//!     .add_plugins(JoltPlugin::new(JoltSettings::default())?);
//! app.update();
//!
//! let gravity = app.world().resource::<JoltWorld>().gravity();
//! assert_eq!(gravity.y, -9.81);
//! # Ok(())
//! # }
//! ```
//!
//! The physics frame is Bevy's: Y-up, right-handed, meters and seconds. Gravity is Jolt's own, set
//! through [`JoltSettings`].
//!
//! An entity with a [`RigidBody`] and a [`Collider`] becomes a Jolt body at the next fixed tick (a
//! convex hull this world has not cooked yet first waits
//! [`JoltSettings::compound_latency`](crate::JoltSettings::compound_latency) steps, as does a
//! compound body's geometry, up to twice that under continuous edits, unless its root has
//! [`InlineCompoundBuilds`]) and then moves
//! under Jolt's simulation in `FixedPostUpdate` (see [`PhysicsSystems`]):
//!
//! ```
//! use bevy::prelude::*;
//! use bevy::time::TimeUpdateStrategy;
//! use oxijolt_bevy::{Collider, JoltPlugin, JoltSettings, RigidBody};
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let mut app = App::new();
//! app.add_plugins(MinimalPlugins)
//!     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
//!     .insert_resource(TimeUpdateStrategy::FixedTimesteps(4));
//! let ball = app
//!     .world_mut()
//!     .spawn((
//!         RigidBody::Dynamic,
//!         Collider::sphere(0.5)?,
//!         Transform::from_xyz(0.0, 5.0, 0.0),
//!     ))
//!     .id();
//! app.update(); // the first update only starts the clock
//! app.update(); // four fixed ticks
//!
//! let y = app.world().get::<Transform>(ball).ok_or("no Transform")?.translation.y;
//! assert!(y < 5.0);
//! # Ok(())
//! # }
//! ```
//!
//! # Bodies
//!
//! - A body is a root entity (no `ChildOf`). A leaf body takes its `Transform.scale` into its native
//!   shape; a compound body's scale is exactly `Vec3::ONE`. Anything else (a child entity, a scale
//!   oxijolt refuses, a scaled compound body) is reported as a [`BodyCreationFailed`] message and
//!   gets no native body.
//! - Removing the `Transform`, [`LinearVelocity`] or [`AngularVelocity`] before the body exists gives
//!   one [`BodyCreationFailed`] with `BodyCreationError::MissingComponents`; inserting them again
//!   retries.
//! - [`RigidBody`], [`Collider`], the `Transform` and the initial [`LinearVelocity`] and
//!   [`AngularVelocity`] are read once, when the body is created. Later changes to `RigidBody` or
//!   `Collider` are not applied; remove `RigidBody` and add it again for a new body.
//! - The optional property components ([`Friction`], [`Restitution`], [`CollisionLayer`],
//!   [`GravityScale`], [`Sensor`], [`Ccd`], [`Damping`], [`CollisionGroup`], [`Mass`]) are read at
//!   creation and applied live to the same native body: a change, insert or removal reaches Jolt
//!   at the next fixed tick and the `BodyId` stays. Collision layers come from
//!   [`JoltSettings::with_layers`].
//! - A despawned entity, or one that lost its `RigidBody`, stops mapping in [`JoltEntities`] at once.
//!   Its native body stays in the [`JoltWorld`] until the next executed
//!   [`PhysicsSystems::Prepare`], which removes it before creating new bodies.
//! - On kinematic bodies [`LinearVelocity`] and [`AngularVelocity`] are outputs, also at creation:
//!   the body is driven toward its `Transform` every stepping tick, and [`Teleport`] makes it jump
//!   there instead. A target oxijolt rejects (one too far to reach in one step, say) stops the body
//!   where it is and is reported once per target, however many ticks an update runs; the plugin
//!   keeps trying the move on every stepping tick. Writing the same rejected target again is not
//!   reported again, until a different target of yours is accepted.
//! - [`ExternalForce`] and [`ExternalTorque`] persist: they are applied once per executed step until
//!   the user sets them to zero. [`ExternalImpulse`] and [`Teleport`] are consumed: the impulse is
//!   applied in the next executed step and then zeroed, the marker is removed once its pose is written.
//! - Within one tick a dynamic body receives its inputs in this order: properties, teleport (a
//!   changed `Transform`), velocities, force and torque, impulse. Properties and teleports run on a
//!   tick that does not step ([`PhysicsPaused`] or a rejected timestep); the other inputs wait for
//!   a stepping tick.
//! - Removing the `Transform`, [`LinearVelocity`] or [`AngularVelocity`] from an entity whose body
//!   is live is reported once as a [`BodyInputRejected`] message. The body keeps simulating and
//!   only that component gets no input and no readback, until it is inserted again. Absence is
//!   seen at fixed ticks only: a removal undone before the next fixed tick is not observed.
//! - [`SleepBodies`] puts a given set of dynamic bodies to sleep in one call, at the start of
//!   [`PhysicsSystems::SyncToPhysics`] of the next stepping tick, with one [`SleepOutcome`] per
//!   request. Jolt sleeps islands whole, so pass whole islands; a contact with an awake body wakes
//!   them again.
//!
//! # Interpolation
//!
//! The fixed tick rate rarely matches the display rate, so a body's `Transform` moves in uneven
//! jumps. [`PhysicsInterpolation`] opts an entity in to eased rendering: after the fixed loop of a
//! frame its `Transform` holds the pose between its last two ticks, and before the next fixed loop
//! the authoritative pose is put back, so Jolt never sees an eased value. Translation and rotation
//! are eased, scale is untouched, and the render is one tick behind.
//!
//! # Joints
//!
//! Nine joint components connect two body entities: [`FixedJoint`], [`PointJoint`],
//! [`HingeJoint`], [`SliderJoint`], [`DistanceJoint`], [`SixDofJoint`] and [`PulleyJoint`], and the
//! couplings [`GearJoint`] (two hinges) and [`RackAndPinionJoint`] (a hinge and a slider), which
//! also name the entities of the joints they couple. Each wraps oxijolt's settings of its kind.
//!
//! - One entity holds one joint. The native joint is created in [`PhysicsSystems::Prepare`] once
//!   its bodies (and references) are live: bodies first, then the non-coupling joints, then the
//!   couplings, each in [`StableId`]-then-spawn order. Settings are read at creation only; a live
//!   edit is reported as [`JointLiveChangeUnsupported`] and changes nothing.
//! - A failed creation is one [`JointCreationFailed`] message per distinct inputs; it is retried
//!   once a body or reference appears or the component changes.
//! - Removing the component or despawning the entity removes the native joint at the next executed
//!   `Prepare`. Removing a body or a referenced joint takes the joints and couplings that depend on
//!   it along (couplings first); each of those entities gets [`JointDisabled`] and one
//!   [`JointOrphaned`] message once its native joint is gone.
//! - [`JointDisabled`] is also a live toggle: it disables the native constraint without removing it.
//! - [`JointImpulses`] reads the typed raw impulses ([`JointImpulse`]) of the last executed step;
//!   [`JoltEntities::joint_of`] and [`JoltEntities::entity_of_joint`] map joints to entities.
//! - [`JointSolverOverrides`] sets a joint's solver priority and velocity and position step
//!   overrides, at creation and live.
//!
//! # Breakable joints
//!
//! [`BreakableJoint`] makes a [`FixedJoint`] break when its force (N) or torque (N·m) stays over
//! the caller's limits for `confirm_steps` consecutive steps. Force and torque are the last
//! collision step's impulses divided by `dt / substeps`, for any substep count. A broken joint is
//! disabled natively, gets [`JointDisabled`] and one [`JointBroken`] message, written in
//! [`PhysicsSystems::Breakables`]; at most [`JoltSettings::max_breaks_per_step`] break per step, in
//! a deterministic order. An invalid value is reported as [`BreakableJointRejected`], one on
//! another joint kind as [`UnsupportedBreakable`].
//!
//! # Collision events
//!
//! Contacts of an entity with the [`CollisionEventsEnabled`] marker are reported as messages,
//! written in [`PhysicsSystems::Events`] of each executed step:
//!
//! - [`CollisionStart`] when a contact between two sub-shapes begins, with the contact point,
//!   normal, depth and, where Jolt computes one, an [`ImpactEstimate`];
//! - [`CollisionEnd`] once for every reported start, with [`CollisionSide::Removed`] for a side
//!   whose body was removed;
//! - [`StepEvents`] for every raw batch of oxijolt events, of every body, opted in or not.
//!
//! A contact persists while its bodies sleep. Messages live one fixed cycle: read them after
//! `PhysicsSystems::Events` in `FixedPostUpdate`, in the next `FixedUpdate`, or in `Update`. The
//! `collision_events` example reads a start's impulse estimate, finds its native record in
//! [`StepEvents`] and shows the start synthesized by a mid-contact opt-in.
//!
//! # Characters
//!
//! With the `character` feature, `CharacterController` makes an entity a virtual character
//! (Jolt's `CharacterVirtual`): a root entity with a primitive [`Collider`] and no [`RigidBody`],
//! moved by its `CharacterVelocity` with collision queries in [`PhysicsSystems::Characters`],
//! sliding along what it hits, stepping up stairs and sticking to the floor. The plugin adds no
//! gravity to it.
//!
//! - The native character is created and removed in [`PhysicsSystems::Prepare`]: removals after
//!   the body removals, creations after the bodies and detaches, in [`StableId`]-then-spawn order.
//!   Failures are `CharacterCreationFailed` messages, one per distinct inputs.
//! - `CharacterStatus` holds the ground and the contacts as entities, collider entities and
//!   object layers, decoded when the update found them. `CharacterFilter` chooses the object
//!   layers it collides with and the entities it passes through.
//! - A character pushes dynamic bodies with at most its `max_strength`; static and kinematic
//!   bodies block it. An optional kinematic `inner_body` lets bodies collide with it.
//! - Despawning the entity or removing `CharacterController` removes the native character at
//!   the next executed `Prepare`. A collider child with a controller is no compound member.
//! - On every tick that steps, each character is updated once with its `CharacterVelocity`, in
//!   [`StableId`]-then-spawn order, and the result is written to its `Transform`. On every tick,
//!   also a paused one, a changed translation or a [`Teleport`] teleports it, a changed rotation
//!   turns it, and a character without `Transform` or `Collider`, or with a parent, is held.
//!   After the step, the ground velocity of each updated character is read from its ground.
//! - Most `CharacterController` settings (mass, strength, slope, shape offset, contact limits,
//!   supporting volume) apply live, and a new primitive `Collider` replaces the shape once it fits
//!   at the character's pose (a crouch, a stand where there is room). The creation-only settings
//!   (contact distances, padding, tolerance, back faces, iterations, minimum time remaining,
//!   `inner_body`), a scale other than one and hull colliders changed live are reported as
//!   `CharacterLiveChangeUnsupported`; refused inputs and
//!   settings, and colliders that do not fit yet, as `CharacterInputRejected`, each once per
//!   value.
//! - [`PhysicsInterpolation`] eases characters too. The `character` example walks one over
//!   stairs, a rubble heap and debris.
//!
//! # Job systems
//!
//! [`JoltSettings::with_jobs`] chooses where Jolt runs its jobs. The default [`JobSystemChoice`] is
//! Jolt's own thread pool with one worker per core minus one; [`JobSystemChoice::BevyCompute`]
//! shares Bevy's `ComputeTaskPool` instead (add `TaskPoolPlugin`, part of `MinimalPlugins`, first).
//! Results are identical for every choice; the `job_systems` example compares them.
//!
//! # Features
//!
//! Each feature forwards the oxijolt feature of the same name:
//!
//! - `prebuilt` (default): use oxijolt's prebuilt Jolt library where one exists for the target
//!   instead of compiling Jolt from source.
//! - `double-precision`: world positions ([`oxijolt::Real`], [`oxijolt::RVec3`]) use `f64`.
//! - `cross-platform-deterministic`: Jolt's cross-platform deterministic floating point settings.
//!   Without it, results are deterministic only for the same binary and the same inputs; equal
//!   results across platforms come only with this feature.
//! - `debug-renderer`: collider wireframes as line data.
//!
//! One feature is the plugin's own: `character` adds the virtual characters (see
//! [Characters](#characters)).

mod engine;

mod breakables;
#[cfg(feature = "character")]
mod character;
mod components;
mod compound_sync;
mod compounds;
mod convert;
mod diagnostics;
mod diagnostics_budget;
mod entities;
mod error;
mod events;
mod hulls;
mod interpolation;
mod jobs;
mod joint_diagnostics;
mod joint_impulses;
mod joint_ownership;
mod joint_solver;
mod joints;
mod ownership;
mod plugin;
mod properties;
mod property_sync;
mod resource;
mod schedule;
mod sleep;
mod spatial_query;
mod systems;

/// Breakable fixed joints and their messages.
pub use breakables::{
    BreakableJoint, BreakableJointError, BreakableJointRejected, JointBroken, UnsupportedBreakable,
};
/// Virtual characters: the controller, its inputs and outputs, and their failures.
#[cfg(feature = "character")]
pub use character::components::{
    CharacterContact, CharacterController, CharacterFilter, CharacterGround, CharacterStatus,
    CharacterUpdateSettings, CharacterVelocity,
};
/// The typed failures of characters.
#[cfg(feature = "character")]
pub use character::errors::{
    CharacterChange, CharacterCreationError, CharacterCreationFailed, CharacterInputError,
    CharacterInputRejected, CharacterLiveChangeUnsupported,
};
/// The components bodies are authored and controlled with.
pub use components::{
    AngularVelocity, Collider, ExternalForce, ExternalImpulse, ExternalTorque, LinearVelocity,
    RigidBody, StableId, Teleport,
};
/// Compound colliders: the detach commands and the typed failures.
pub use compounds::{
    CompoundError, CompoundRebuildFailed, ConstraintBlocker, DetachCollider, DetachError,
    DetachFailed, DetachIsland, FixedChildPoses, InlineCompoundBuilds,
};
/// Diagnostics, failure messages and the ownership check.
pub use diagnostics::{
    BodyCreationError, BodyCreationFailed, BodyInputError, BodyInputRejected, BodyRemovalFailed,
    BodyRemovalFailure, JoltDiagnostics, OwnershipReport, ownership_report,
};
/// The map between native bodies and entities.
pub use entities::JoltEntities;
/// Why the plugin could not be created.
pub use error::JoltInitError;
/// Collision messages and raw event batches.
pub use events::{
    CollisionEnd, CollisionEventsEnabled, CollisionSide, CollisionStart, ImpactEstimate, StepEvents,
};
/// The typed errors of colliders: why a convex hull has no native shape.
pub use hulls::ColliderError;
/// Eased rendered poses between physics ticks.
pub use interpolation::PhysicsInterpolation;
/// The job system Jolt's jobs run on.
pub use jobs::JobSystemChoice;
/// Joint diagnostics: creation and removal failures, orphans and unsupported live edits.
pub use joint_diagnostics::{
    JointCreationError, JointCreationFailed, JointLiveChangeUnsupported, JointOrphaned,
    JointRemovalFailed, JointRemovalFailure,
};
/// Typed raw impulse readouts of live joints.
pub use joint_impulses::{JointImpulse, JointImpulses};
/// Per-joint solver overrides.
pub use joint_solver::JointSolverOverrides;
/// The joint components and the live toggle.
pub use joints::{
    DistanceJoint, FixedJoint, GearJoint, HingeJoint, JointDisabled, PointJoint, PulleyJoint,
    RackAndPinionJoint, SixDofJoint, SliderJoint,
};
/// The plugin and its settings.
pub use plugin::{JoltPlugin, JoltSettings};
/// Optional body properties, read at creation and applied live.
pub use properties::{
    Ccd, CollisionGroup, CollisionLayer, Damping, Friction, GravityScale, Mass, Restitution, Sensor,
};
/// Read-only access to the physics world.
pub use resource::JoltWorld;
/// The physics sets, the step counter and the pause switch.
pub use schedule::{PhysicsPaused, PhysicsStep, PhysicsSystems};
/// Sleep requests: put a given set of bodies to sleep in one call.
pub use sleep::{SleepBodies, SleepError, SleepOutcome, SleepRefusal, SleepRefused};
/// Ray casts, shape casts and overlaps over the committed physics state.
pub use spatial_query::{
    OverlapHit, RayHit, ShapeHit, SpatialQuery, SpatialQueryError, SpatialQueryFilter,
};

/// The oxijolt crate this plugin links, at exactly the version the plugin was built against, for
/// features the plugin does not wrap.
pub use oxijolt;
