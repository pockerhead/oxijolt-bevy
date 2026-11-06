//! What the plugin reports: the diagnostics resource, the failure messages and the ownership check.

use std::error::Error;
use std::fmt;
use std::time::Duration;

use bevy::ecs::change_detection::DetectChangesMut;
use bevy::ecs::entity::Entity;
use bevy::ecs::message::Message;
use bevy::ecs::resource::Resource;
use bevy::ecs::world::World;
use bevy::math::Vec3;
#[cfg(feature = "character")]
use oxijolt::CharacterId;
use oxijolt::{AnyConstraintId, BodyError, BodyId, ShapeError, StepError, StepReport};

use crate::components::StableId;
use crate::hulls::ColliderError;
use crate::joint_diagnostics::JointRemovalFailure;
use crate::joint_ownership::JointHandle;
use crate::ownership::BodyHandle;
use crate::resource::JoltWorld;

/// Runtime diagnostics of the physics plugin, read-only for users.
///
/// Nothing here is hidden behind logs: incomplete steps, rejected timesteps, failing removals and
/// duplicate stable identities are all readable. The plugin also logs a warning when one of them
/// first appears or changes, not every tick; a warning about incomplete steps repeats while they
/// go on (see [`incomplete_steps`](Self::incomplete_steps)).
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{JoltDiagnostics, JoltPlugin, JoltSettings};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?);
/// app.update();
/// let diagnostics = app.world().resource::<JoltDiagnostics>();
/// assert_eq!(diagnostics.incomplete_steps(), 0);
/// assert!(diagnostics.body_removal_failures().is_empty());
/// # Ok(())
/// # }
/// ```
#[derive(Resource, Debug, Default)]
pub struct JoltDiagnostics {
    pub(crate) last_step_report: Option<StepReport>,
    pub(crate) incomplete_steps: u64,
    pub(crate) incomplete_warned_at: u64,
    pub(crate) steps_this_frame: u32,
    pub(crate) last_step_duration: Duration,
    pub(crate) step_error: Option<StepError>,
    pub(crate) prepares: u64,
    pub(crate) body_removal_failures: Vec<BodyRemovalFailure>,
    pub(crate) duplicate_stable_ids: Vec<(StableId, Vec<Entity>)>,
    pub(crate) joint_removal_failures: Vec<JointRemovalFailure>,
    pub(crate) duplicate_joint_stable_ids: Vec<(StableId, Vec<Entity>)>,
    pub(crate) breakables_visited: usize,
    pub(crate) compound_rebuilds: u64,
    pub(crate) stale_compound_builds: u64,
    pub(crate) late_compound_builds: u64,
    pub(crate) inline_compound_builds: u64,
    pub(crate) last_inline_compound_build_duration: Duration,
    pub(crate) compound_children_scanned: usize,
    pub(crate) detach_fallback_commits: u64,
    pub(crate) detach_fallback_outputs: u64,
    pub(crate) hull_cooks: u64,
    pub(crate) late_hull_cooks: u64,
    pub(crate) broad_phase_optimizations: u64,
    pub(crate) deferred_body_creations: usize,
    #[cfg(feature = "character")]
    pub(crate) duplicate_character_stable_ids: Vec<(StableId, Vec<Entity>)>,
}

impl JoltDiagnostics {
    /// How many compound geometries were published since the plugin was built: rebuilds of a
    /// compound body's children and the remainders of detaches, at most one per body per tick.
    /// A detach batch of several commands publishes once and counts once.
    /// A compound body's first geometry, published with its creation, is not counted.
    pub fn compound_rebuilds(&self) -> u64 {
        self.compound_rebuilds
    }

    /// How many compound builds were dropped at their eligibility tick because the children (or
    /// the body) changed after the build was requested; a newer build replaces each. Under
    /// continuous edits a build is applied although a newer one was requested (see
    /// [`JoltSettings::with_compound_latency`](crate::JoltSettings::with_compound_latency)) and is
    /// not counted; such a detach batch build that no longer matches the current children, queued
    /// commands or member count is dropped (before its build runs, or after it for the member
    /// count) and is counted.
    pub fn stale_compound_builds(&self) -> u64 {
        self.stale_compound_builds
    }

    /// How many compound builds had not finished on the task pool at their eligibility tick and
    /// were completed in `Prepare` instead (see
    /// [`JoltSettings::with_compound_latency`](crate::JoltSettings::with_compound_latency)).
    pub fn late_compound_builds(&self) -> u64 {
        self.late_compound_builds
    }

    /// How many compound builds of roots with
    /// [`InlineCompoundBuilds`](crate::InlineCompoundBuilds) were applied in the `Prepare` that
    /// requested them since the plugin was built: one per applied request, whether it built or
    /// failed, and whether it was a rebuild, a root's first geometry or a detach batch. These are
    /// not counted in [`late_compound_builds`](Self::late_compound_builds). A diagnostic only:
    /// physics never reads it.
    pub fn inline_compound_builds(&self) -> u64 {
        self.inline_compound_builds
    }

    /// The summed wall time of the inline compound builds of the last executed `Prepare` (see
    /// [`InlineCompoundBuilds`](crate::InlineCompoundBuilds)): the builds themselves and the full
    /// rebuilds of a root whose detach batch failed. `Duration::ZERO` after a `Prepare` without
    /// any; unchanged on updates without a `Prepare`; with several fixed ticks in one update, the
    /// last `Prepare`'s value. The member scans, native shape commits and body creations are not
    /// included, so this is not the whole cost of `Prepare`. Wall-clock time, different on every
    /// run: physics never reads it.
    pub fn last_inline_compound_build_duration(&self) -> Duration {
        self.last_inline_compound_build_duration
    }

    /// How many compound children the last executed `Prepare` examined: children of roots
    /// rescanned this `Prepare` plus children whose in-place pose is watched. Children of roots
    /// with [`FixedChildPoses`](crate::FixedChildPoses) count only when their root is rescanned.
    /// Unchanged on updates without a `Prepare`.
    pub fn compound_children_scanned(&self) -> usize {
        self.compound_children_scanned
    }

    /// How many detach batches from a dynamic or kinematic parent went through the output-by-output
    /// fallback since the plugin was built: batches whose final remainder (the parent without
    /// every output that passed its settings check and fit) the parent refused. A fallback in
    /// which every output is refused counts too. Batches whose final remainder was accepted, and
    /// detaches from static parents, add nothing. See
    /// [`DetachError::RemainderRefused`](crate::DetachError::RemainderRefused).
    pub fn detach_fallback_commits(&self) -> u64 {
        self.detach_fallback_commits
    }

    /// How many detach commands those fallbacks examined since the plugin was built, one per
    /// command per fallback, refused and created ones alike (commands refused by their settings
    /// before the fallback are not examined). The fallback builds and checks up to one remainder
    /// per examined command, so this measures its cost.
    pub fn detach_fallback_outputs(&self) -> u64 {
        self.detach_fallback_outputs
    }

    /// How many convex hulls this world started waiting for since the plugin was built: one per
    /// hull source (a [`Collider`](crate::Collider) and all its clones) at its first use in this
    /// world, whether or not another world or [`Collider::cook`](crate::Collider::cook) already
    /// cooked it. Depends only on the ECS inputs, not on thread timing.
    pub fn hull_cooks(&self) -> u64 {
        self.hull_cooks
    }

    /// How many of those hulls had not been cooked yet when their wait ended and were cooked
    /// inside `Prepare` instead (see
    /// [`JoltSettings::with_compound_latency`](crate::JoltSettings::with_compound_latency)). This
    /// depends on thread timing; what is created and when does not.
    pub fn late_hull_cooks(&self) -> u64 {
        self.late_hull_cooks
    }

    /// How many breakable joints the last executed break pass evaluated: registered, enabled, and
    /// with an endpoint active before the step or put to sleep by it. Sleeping joints and joints
    /// woken by a collision inside the step are not counted. Unchanged on ticks without a step.
    pub fn breakables_visited(&self) -> usize {
        self.breakables_visited
    }

    /// The report of the last executed step, `None` before the first one. A report that is not
    /// [`is_complete`](StepReport::is_complete) means Jolt dropped contacts because a fixed-size
    /// buffer of the world settings was full.
    pub fn last_step_report(&self) -> Option<StepReport> {
        self.last_step_report
    }

    /// How many executed steps were incomplete (dropped contacts) since the plugin was built. Every
    /// incomplete step is counted, logged or not.
    ///
    /// The plugin logs a warning at the first incomplete step of an overflow and when another
    /// buffer overflows, then every 64th incomplete step while they go on, with the count since the
    /// last warning and this total.
    ///
    /// After an incomplete step, collision messages resynchronise with Jolt: a contact that Jolt
    /// reported ended but still holds gets a new [`CollisionStart`](crate::CollisionStart) in the
    /// next complete step (see [`ImpactEstimate::NotRecorded`](crate::ImpactEstimate::NotRecorded)),
    /// and no complete step reports an unexpected contact record for it; the
    /// [`CollisionStart`](crate::CollisionStart) docs state the one case that takes longer.
    pub fn incomplete_steps(&self) -> u64 {
        self.incomplete_steps
    }

    /// How many native steps ran in the current frame (reset in `First`). Several per frame means
    /// the fixed loop is catching up.
    pub fn steps_this_frame(&self) -> u32 {
        self.steps_this_frame
    }

    /// The wall-clock duration of the last executed native step.
    pub fn last_step_duration(&self) -> Duration {
        self.last_step_duration
    }

    /// Why the current tick did not step: [`StepError::InvalidDeltaTime`] for a `Time<Fixed>`
    /// timestep (seconds) or a collision step that oxijolt rejects. `None` when the tick stepped or
    /// was paused with valid settings.
    pub fn step_error(&self) -> Option<StepError> {
        self.step_error
    }

    /// How many times `Prepare` ran: once per fixed tick, paused or not.
    pub fn prepares(&self) -> u64 {
        self.prepares
    }

    /// The native body removals that are failing right now, retried at every `Prepare`. Empty again
    /// once they succeed.
    pub fn body_removal_failures(&self) -> &[BodyRemovalFailure] {
        &self.body_removal_failures
    }

    /// The stable identities shared by several bodies of the last creation batch, each with its
    /// entities in the spawn order they were created in.
    pub fn duplicate_stable_ids(&self) -> &[(StableId, Vec<Entity>)] {
        &self.duplicate_stable_ids
    }

    /// The native joint removals that are failing right now, retried at every `Prepare`, each
    /// reported once by a [`JointRemovalFailed`](crate::JointRemovalFailed) message when it first
    /// appears. Empty again once they succeed.
    pub fn joint_removal_failures(&self) -> &[JointRemovalFailure] {
        &self.joint_removal_failures
    }

    /// The stable identities shared by several joints of the last creation batch, each with its
    /// entities in the spawn order they were created in.
    pub fn duplicate_joint_stable_ids(&self) -> &[(StableId, Vec<Entity>)] {
        &self.duplicate_joint_stable_ids
    }

    /// The stable identities shared by several characters of the last creation batch, each with
    /// its entities in the spawn order they were created in.
    #[cfg(feature = "character")]
    pub fn duplicate_character_stable_ids(&self) -> &[(StableId, Vec<Entity>)] {
        &self.duplicate_character_stable_ids
    }
}

/// A native body removal that keeps failing. The body stays native (and hidden) and its removal is
/// retried at every `Prepare`.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{BodyRemovalFailed, JoltDiagnostics, JoltPlugin, JoltSettings};
///
/// fn watch_removals(
///     mut failed: MessageReader<BodyRemovalFailed>,
///     diagnostics: Res<JoltDiagnostics>,
/// ) {
///     for message in failed.read() {
///         warn!("body {:?} of {} stays native: {}", message.body, message.entity, message.error);
///     }
///     for failure in diagnostics.body_removal_failures() {
///         debug!("still retrying {:?}: {}", failure.body, failure.error);
///     }
/// }
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
///     .add_systems(Update, watch_removals);
/// app.update();
/// # Ok(())
/// # }
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct BodyRemovalFailure {
    /// The entity that owned the body.
    pub entity: Entity,
    /// The body that is still native.
    pub body: BodyId,
    /// oxijolt's error, for example [`BodyError::UsedByConstraint`] when a constraint the plugin does
    /// not own uses the body.
    pub error: BodyError,
}

/// A body could not be created. Written once per distinct set of creation inputs; the entity keeps
/// its components without a native body and is retried after an input changes.
///
/// ```
/// use bevy::ecs::message::Messages;
/// use bevy::prelude::*;
/// use bevy::time::TimeUpdateStrategy;
/// use oxijolt_bevy::{
///     BodyCreationError, BodyCreationFailed, Collider, JoltPlugin, JoltSettings, RigidBody,
/// };
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
///     .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
/// // A sphere scales only uniformly.
/// let stretched = Vec3::new(1.0, 2.0, 1.0);
/// let scaled = app
///     .world_mut()
///     .spawn((
///         RigidBody::Dynamic,
///         Collider::sphere(0.5)?,
///         Transform::from_scale(stretched),
///     ))
///     .id();
/// app.update(); // the first update only starts the clock
/// app.update(); // one fixed tick: creation is rejected
///
/// let messages = app.world().resource::<Messages<BodyCreationFailed>>();
/// let mut cursor = messages.get_cursor();
/// let failed: Vec<_> = cursor.read(messages).collect();
/// assert_eq!(failed.len(), 1);
/// assert_eq!(failed[0].entity, scaled);
/// assert!(matches!(
///     failed[0].error,
///     BodyCreationError::InvalidScale { scale, .. } if scale == stretched
/// ));
/// # Ok(())
/// # }
/// ```
#[derive(Message, Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct BodyCreationFailed {
    /// The entity whose body was not created.
    pub entity: Entity,
    /// Why.
    pub error: BodyCreationError,
}

/// Why a body could not be created.
///
/// ```
/// use oxijolt_bevy::BodyCreationError;
///
/// let error = BodyCreationError::NotRoot;
/// assert_eq!(error.to_string(), "a body must be a root entity (it has a ChildOf)");
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum BodyCreationError {
    /// oxijolt refused the body, for example [`BodyError::TooManyBodies`] at the world's
    /// `max_bodies`.
    Native(BodyError),
    /// The entity has a parent (`ChildOf`); bodies must be root entities.
    NotRoot,
    /// A compound body's `Transform.scale` is not exactly `Vec3::ONE` (compound bodies are
    /// unit-scale; their children may be scaled); the payload is the scale.
    UnsupportedScale(Vec3),
    /// oxijolt refused the leaf body's `Transform.scale` for its shape (`Shape::new_scaled`): a
    /// component that is not finite or below 1e-6 in absolute value, a non-uniform scale of a
    /// sphere or capsule, a scale non-uniform in X and Z of a cylinder, or scaled bounds or a
    /// scaled centre of mass beyond [`limits::MAX_SHAPE_EXTENT`](oxijolt::limits::MAX_SHAPE_EXTENT).
    InvalidScale {
        /// The scale.
        scale: Vec3,
        /// oxijolt's error.
        error: ShapeError,
    },
    /// The entity got its authoring components before the plugin was added, so it has no spawn
    /// order.
    MissingSpawnOrder,
    /// The entity lacks a creation input: a body is created from its `Transform`,
    /// [`LinearVelocity`](crate::LinearVelocity) and [`AngularVelocity`](crate::AngularVelocity).
    /// `RigidBody` requires them, so this means they were removed before the body was created.
    /// Each flag is `true` when that component is missing. Reported once per distinct inputs;
    /// inserting the components again retries the creation.
    MissingComponents {
        /// `Transform` is missing.
        transform: bool,
        /// `LinearVelocity` is missing.
        linear_velocity: bool,
        /// `AngularVelocity` is missing.
        angular_velocity: bool,
    },
    /// The [`Collider`](crate::Collider) has no native shape: its convex hull could not be built.
    /// Retried only after a creation input changes.
    Collider(ColliderError),
    /// The request was accepted while its convex hull cooked, or deferred by the creation budget
    /// ([`JoltSettings::with_creation_budget`](crate::JoltSettings::with_creation_budget)), and its
    /// entity was despawned, lost `RigidBody` or `Collider`, got another `Collider` (a clone of the
    /// same one included), got a new `RigidBody` or became a compound root before the body could
    /// be created. Ends that request; a new `Collider` or `RigidBody` makes
    /// a new one.
    RequestInvalidated,
}

impl fmt::Display for BodyCreationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Native(error) => write!(f, "oxijolt refused the body: {error}"),
            Self::NotRoot => write!(f, "a body must be a root entity (it has a ChildOf)"),
            Self::UnsupportedScale(scale) => {
                write!(
                    f,
                    "a compound body's Transform scale must be exactly ONE, got {scale}"
                )
            }
            Self::InvalidScale { scale, error } => {
                write!(
                    f,
                    "oxijolt refused the scale {scale} for the shape: {error}"
                )
            }
            Self::MissingSpawnOrder => write!(
                f,
                "the entity has no spawn order: add JoltPlugin before spawning bodies"
            ),
            Self::MissingComponents {
                transform,
                linear_velocity,
                angular_velocity,
            } => {
                let missing: Vec<&str> = [
                    (*transform, "Transform"),
                    (*linear_velocity, "LinearVelocity"),
                    (*angular_velocity, "AngularVelocity"),
                ]
                .into_iter()
                .filter_map(|(is_missing, name)| is_missing.then_some(name))
                .collect();
                write!(
                    f,
                    "a body is created from Transform, LinearVelocity and AngularVelocity; \
                     missing: {}",
                    missing.join(", ")
                )
            }
            Self::Collider(error) => write!(f, "the collider has no shape: {error}"),
            Self::RequestInvalidated => write!(
                f,
                "the body request ended while it waited (convex hull or creation budget): the \
                 entity changed"
            ),
        }
    }
}

impl Error for BodyCreationError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Native(error) => Some(error),
            Self::Collider(error) => Some(error),
            Self::InvalidScale { error, .. } => Some(error),
            _ => None,
        }
    }
}

/// A native body removal started failing. Written once when the failure first appears; while it
/// keeps failing it stays listed in [`JoltDiagnostics::body_removal_failures`].
///
/// Read it with a [`MessageReader`](bevy::ecs::message::MessageReader); the example on
/// [`BodyRemovalFailure`] shows one.
#[derive(Message, Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct BodyRemovalFailed {
    /// The entity that owned the body.
    pub entity: Entity,
    /// The body that is still native.
    pub body: BodyId,
    /// oxijolt's error.
    pub error: BodyError,
}

/// A user input to a live body was rejected. Written once per rejected value, and for a removed
/// `Transform`, [`LinearVelocity`](crate::LinearVelocity) or
/// [`AngularVelocity`](crate::AngularVelocity) once per observed missing period.
///
/// ```
/// use bevy::ecs::message::Messages;
/// use bevy::prelude::*;
/// use bevy::time::TimeUpdateStrategy;
/// use oxijolt_bevy::{
///     BodyInputError, BodyInputRejected, Collider, JoltPlugin, JoltSettings, LinearVelocity,
///     RigidBody,
/// };
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
///     .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
/// let ball = app
///     .world_mut()
///     .spawn((RigidBody::Dynamic, Collider::sphere(0.5)?))
///     .id();
/// app.update(); // the first update only starts the clock
/// app.update(); // one fixed tick: the body is created
///
/// // Faster than Jolt's 500 m/s limit.
/// app.world_mut().entity_mut(ball).insert(LinearVelocity(Vec3::new(1000.0, 0.0, 0.0)));
/// app.update();
///
/// let messages = app.world().resource::<Messages<BodyInputRejected>>();
/// let mut cursor = messages.get_cursor();
/// let rejected: Vec<_> = cursor.read(messages).collect();
/// assert_eq!(rejected.len(), 1);
/// assert_eq!(rejected[0].entity, ball);
/// assert!(matches!(rejected[0].error, BodyInputError::LinearVelocity(_)));
/// # Ok(())
/// # }
/// ```
#[derive(Message, Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct BodyInputRejected {
    /// The entity of the body.
    pub entity: Entity,
    /// The body.
    pub body: BodyId,
    /// Which input and why.
    pub error: BodyInputError,
}

/// Which input to a live body was rejected, with oxijolt's error.
///
/// ```
/// use bevy::math::Vec3;
/// use oxijolt_bevy::BodyInputError;
///
/// let error = BodyInputError::UnsupportedScale(Vec3::splat(2.0));
/// assert!(error.to_string().contains("scale"));
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum BodyInputError {
    /// The `Transform` pose (teleport).
    Pose(BodyError),
    /// The linear velocity (m/s).
    LinearVelocity(BodyError),
    /// The angular velocity (rad/s).
    AngularVelocity(BodyError),
    /// The kinematic target pose.
    KinematicTarget(BodyError),
    /// The persistent force (N).
    Force(BodyError),
    /// The persistent torque (N·m).
    Torque(BodyError),
    /// The impulse (N·s).
    Impulse(BodyError),
    /// A live `Transform.scale` other than the one the body was created with; the body keeps its
    /// creation shape and scale. Reported once per new value; returning to the creation scale is
    /// silent.
    UnsupportedScale(Vec3),
    /// The `Transform` was removed from an entity whose body is live.
    ///
    /// Reported once, by the first [`PhysicsSystems::SyncToPhysics`](crate::PhysicsSystems::SyncToPhysics) that
    /// sees it missing (on every fixed tick, also one that does not step), and again only after a
    /// tick saw it present and it was removed again. A remove-and-insert that falls entirely
    /// between two fixed ticks is never observed. Meanwhile the body keeps simulating, the pose
    /// gets no input and no readback, a pending [`Teleport`](crate::Teleport) waits, and a
    /// kinematic body is stopped where it is on every stepping tick. Insert a `Transform` again to
    /// recover: it is an ordinary input, compared with the bits the plugin last wrote or accepted.
    TransformRemoved,
    /// The [`LinearVelocity`](crate::LinearVelocity) was removed from an entity whose body is live.
    ///
    /// Reported once, by the first [`PhysicsSystems::SyncToPhysics`](crate::PhysicsSystems::SyncToPhysics) that
    /// sees it missing, and again only after a tick saw it present and it was removed again.
    /// Meanwhile the body keeps simulating and its linear velocity gets no input and no readback.
    /// Insert the component again to recover: it is an ordinary input, compared with the bits the
    /// plugin last wrote or accepted.
    ///
    /// ```
    /// use bevy::ecs::message::Messages;
    /// use bevy::prelude::*;
    /// use bevy::time::TimeUpdateStrategy;
    /// use oxijolt_bevy::{
    ///     BodyInputError, BodyInputRejected, Collider, JoltPlugin, JoltSettings, LinearVelocity,
    ///     RigidBody,
    /// };
    ///
    /// # fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// let mut app = App::new();
    /// app.add_plugins(MinimalPlugins)
    ///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
    ///     .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    /// let ball = app
    ///     .world_mut()
    ///     .spawn((RigidBody::Dynamic, Collider::sphere(0.5)?))
    ///     .id();
    /// app.update(); // the first update only starts the clock
    /// app.update(); // one fixed tick: the body is created
    ///
    /// app.world_mut().entity_mut(ball).remove::<LinearVelocity>();
    /// app.update();
    /// app.update(); // still missing: not reported again
    ///
    /// let messages = app.world().resource::<Messages<BodyInputRejected>>();
    /// let mut cursor = messages.get_cursor();
    /// let rejected: Vec<_> = cursor.read(messages).collect();
    /// assert_eq!(rejected.len(), 1);
    /// assert_eq!(rejected[0].error, BodyInputError::LinearVelocityRemoved);
    /// # Ok(())
    /// # }
    /// ```
    LinearVelocityRemoved,
    /// The [`AngularVelocity`](crate::AngularVelocity) was removed from an entity whose body is
    /// live.
    ///
    /// Reported once, by the first [`PhysicsSystems::SyncToPhysics`](crate::PhysicsSystems::SyncToPhysics) that
    /// sees it missing, and again only after a tick saw it present and it was removed again.
    /// Meanwhile the body keeps simulating and its angular velocity gets no input and no readback.
    /// Insert the component again to recover: it is an ordinary input, compared with the bits the
    /// plugin last wrote or accepted.
    AngularVelocityRemoved,
    /// The [`Friction`](crate::Friction) (out of range). The body keeps its previous friction; the
    /// same value is not tried or reported again until it changes.
    Friction(BodyError),
    /// The [`Restitution`](crate::Restitution) (out of `0..=1`). The body keeps its previous
    /// restitution; the same value is not tried or reported again until it changes.
    Restitution(BodyError),
    /// The [`CollisionLayer`](crate::CollisionLayer) (a layer not in the table of
    /// [`JoltSettings::with_layers`](crate::JoltSettings::with_layers)). The body keeps its layer;
    /// the same value is not tried or reported again until it changes.
    CollisionLayer(BodyError),
    /// The [`GravityScale`](crate::GravityScale) (out of range). The body keeps its previous
    /// factor; the same value is not tried or reported again until it changes.
    GravityScale(BodyError),
    /// The [`Sensor`](crate::Sensor) marker: oxijolt refuses a sensor with continuous collision
    /// detection ([`Ccd`](crate::Ccd)) with `InvalidValue`. The body keeps its flag; the request
    /// is tried again once the request or the `Ccd` request changes.
    Sensor(BodyError),
    /// The [`Ccd`](crate::Ccd) marker: oxijolt refuses continuous collision detection on a sensor
    /// with `InvalidValue`. The body keeps its motion quality; the request is tried again once the
    /// request or the [`Sensor`](crate::Sensor) request changes.
    Ccd(BodyError),
    /// The `linear` field of [`Damping`](crate::Damping) (negative or not finite). The body keeps
    /// its previous linear damping; the `angular` field is applied on its own.
    LinearDamping(BodyError),
    /// The `angular` field of [`Damping`](crate::Damping) (negative or not finite). The body keeps
    /// its previous angular damping; the `linear` field is applied on its own.
    AngularDamping(BodyError),
    /// The [`CollisionGroup`](crate::CollisionGroup). The body keeps its group; the same group is
    /// not tried or reported again until it changes.
    CollisionGroup(BodyError),
    /// A change or removal of [`Mass`](crate::Mass), refused with nothing changed:
    /// `UsedByConstraint` while a constraint holds the body, `InvalidValue` for a mass out of range
    /// or while forces or torques added since the last step are pending on the body.
    ///
    /// The plugin tries the mass again on every later fixed tick while the requested mass differs
    /// from the applied one, so it applies once the constraint is gone or the loads are consumed by
    /// a step. The same request with the same error is reported once.
    Mass(BodyError),
}

impl fmt::Display for BodyInputError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Pose(error) => write!(f, "pose rejected: {error}"),
            Self::LinearVelocity(error) => write!(f, "linear velocity rejected: {error}"),
            Self::AngularVelocity(error) => write!(f, "angular velocity rejected: {error}"),
            Self::KinematicTarget(error) => write!(f, "kinematic target rejected: {error}"),
            Self::Force(error) => write!(f, "force rejected: {error}"),
            Self::Torque(error) => write!(f, "torque rejected: {error}"),
            Self::Impulse(error) => write!(f, "impulse rejected: {error}"),
            Self::UnsupportedScale(scale) => {
                write!(
                    f,
                    "a body's Transform scale must stay its creation scale, got {scale}"
                )
            }
            Self::TransformRemoved => write!(f, "Transform removed from a live body"),
            Self::LinearVelocityRemoved => write!(f, "LinearVelocity removed from a live body"),
            Self::AngularVelocityRemoved => write!(f, "AngularVelocity removed from a live body"),
            Self::Friction(error) => write!(f, "friction rejected: {error}"),
            Self::Restitution(error) => write!(f, "restitution rejected: {error}"),
            Self::CollisionLayer(error) => write!(f, "collision layer rejected: {error}"),
            Self::GravityScale(error) => write!(f, "gravity scale rejected: {error}"),
            Self::Sensor(error) => write!(f, "sensor flag rejected: {error}"),
            Self::Ccd(error) => write!(f, "continuous collision detection rejected: {error}"),
            Self::LinearDamping(error) => write!(f, "linear damping rejected: {error}"),
            Self::AngularDamping(error) => write!(f, "angular damping rejected: {error}"),
            Self::CollisionGroup(error) => write!(f, "collision group rejected: {error}"),
            Self::Mass(error) => write!(f, "mass rejected: {error}"),
        }
    }
}

impl Error for BodyInputError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Pose(error)
            | Self::LinearVelocity(error)
            | Self::AngularVelocity(error)
            | Self::KinematicTarget(error)
            | Self::Force(error)
            | Self::Torque(error)
            | Self::Impulse(error)
            | Self::Friction(error)
            | Self::Restitution(error)
            | Self::CollisionLayer(error)
            | Self::GravityScale(error)
            | Self::Sensor(error)
            | Self::Ccd(error)
            | Self::LinearDamping(error)
            | Self::AngularDamping(error)
            | Self::CollisionGroup(error)
            | Self::Mass(error) => Some(error),
            Self::UnsupportedScale(_)
            | Self::TransformRemoved
            | Self::LinearVelocityRemoved
            | Self::AngularVelocityRemoved => None,
        }
    }
}

/// A snapshot of the plugin's ownership records compared with the native world and with the
/// entities, from [`ownership_report`]. Every list is sorted by native raw id, then entity bits.
///
/// ```
/// use bevy::prelude::*;
/// use bevy::time::TimeUpdateStrategy;
/// use oxijolt_bevy::{Collider, JoltPlugin, JoltSettings, RigidBody, ownership_report};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
///     .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
/// let ball = app
///     .world_mut()
///     .spawn((RigidBody::Dynamic, Collider::sphere(0.5)?))
///     .id();
/// app.update(); // the first update only starts the clock
/// app.update(); // one fixed tick: the body is created
///
/// app.world_mut().despawn(ball);
/// let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
/// assert!(report.is_consistent());
/// assert_eq!(report.pending_bodies.len(), 1); // removed at the next Prepare
/// assert!(!report.is_settled());
/// # Ok(())
/// # }
/// ```
#[derive(Clone, Debug, Default, PartialEq)]
#[non_exhaustive]
pub struct OwnershipReport {
    /// Native bodies the plugin has no record of.
    pub untracked_bodies: Vec<BodyId>,
    /// Native constraints the plugin has no record of.
    pub untracked_joints: Vec<AnyConstraintId>,
    /// Body records whose native body is gone.
    pub missing_bodies: Vec<(Entity, BodyId)>,
    /// Joint records whose native constraint is gone.
    pub missing_joints: Vec<(Entity, AnyConstraintId)>,
    /// Live body records whose entity is dead or does not hold the matching handle.
    pub live_without_handle: Vec<(Entity, BodyId)>,
    /// Entities holding a handle with no live record owned by them.
    pub handles_without_live_record: Vec<(Entity, BodyId)>,
    /// Body records waiting for removal whose entity still holds a handle.
    pub pending_with_handle: Vec<(Entity, BodyId)>,
    /// Body records waiting for removal at the next `Prepare` (informational).
    pub pending_bodies: Vec<(Entity, BodyId)>,
    /// Joint records waiting for removal at the next `Prepare` (informational).
    pub pending_joints: Vec<(Entity, AnyConstraintId)>,
    /// Owner keys of records that do not decode as an `Entity`.
    pub invalid_owners: Vec<u64>,
    /// Live joint records whose entity is dead or does not hold the matching handle.
    pub live_joints_without_handle: Vec<(Entity, AnyConstraintId)>,
    /// Entities holding a joint handle with no record of that id owned by them, or whose record
    /// waits for a removal that was asked for (component removed or entity despawned). A joint the
    /// removal closure took whose native removal is blocked keeps its handle by design and is not
    /// listed.
    pub invalid_joint_handles: Vec<(Entity, AnyConstraintId)>,
    /// Native characters the plugin has no record of.
    #[cfg(feature = "character")]
    pub untracked_characters: Vec<CharacterId>,
    /// Character records whose native character is gone.
    #[cfg(feature = "character")]
    pub missing_characters: Vec<(Entity, CharacterId)>,
    /// Live character records whose entity is dead or does not hold the matching handle.
    #[cfg(feature = "character")]
    pub live_characters_without_handle: Vec<(Entity, CharacterId)>,
    /// Entities holding a character handle with no live record owned by them.
    #[cfg(feature = "character")]
    pub character_handles_without_live_record: Vec<(Entity, CharacterId)>,
    /// Character records waiting for removal at the next `Prepare` (informational).
    #[cfg(feature = "character")]
    pub pending_characters: Vec<(Entity, CharacterId)>,
}

impl OwnershipReport {
    /// Every native object has exactly one record, every record its native object, every live
    /// record its entity and handle, no pending body record a handle, and every joint handle a
    /// record that allows it. The pending lists may be non-empty.
    pub fn is_consistent(&self) -> bool {
        self.untracked_bodies.is_empty()
            && self.untracked_joints.is_empty()
            && self.missing_bodies.is_empty()
            && self.missing_joints.is_empty()
            && self.live_without_handle.is_empty()
            && self.handles_without_live_record.is_empty()
            && self.pending_with_handle.is_empty()
            && self.invalid_owners.is_empty()
            && self.live_joints_without_handle.is_empty()
            && self.invalid_joint_handles.is_empty()
            && self.characters_consistent()
    }

    #[cfg(feature = "character")]
    fn characters_consistent(&self) -> bool {
        self.untracked_characters.is_empty()
            && self.missing_characters.is_empty()
            && self.live_characters_without_handle.is_empty()
            && self.character_handles_without_live_record.is_empty()
    }

    #[cfg(not(feature = "character"))]
    fn characters_consistent(&self) -> bool {
        true
    }

    #[cfg(feature = "character")]
    fn characters_settled(&self) -> bool {
        self.pending_characters.is_empty()
    }

    #[cfg(not(feature = "character"))]
    fn characters_settled(&self) -> bool {
        true
    }

    /// Consistent, and nothing is waiting for removal.
    pub fn is_settled(&self) -> bool {
        self.is_consistent()
            && self.pending_bodies.is_empty()
            && self.pending_joints.is_empty()
            && self.characters_settled()
    }
}

/// Checks the plugin's ownership records against the native world and the entities. `None` when the
/// world has no [`JoltWorld`].
///
/// Read-only in effect: it changes no component, record or native object. It takes `&mut World`
/// because listing native bodies needs `&mut PhysicsWorld` (oxijolt `body_ids`) and because it builds a
/// query.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{JoltPlugin, JoltSettings, ownership_report};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?);
/// app.update();
/// let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
/// assert!(report.is_settled());
/// # Ok(())
/// # }
/// ```
pub fn ownership_report(world: &mut World) -> Option<OwnershipReport> {
    // The resource borrow ends before any entity is read.
    let (orphans, records) = {
        let mut jolt = world.get_resource_mut::<JoltWorld>()?;
        let engine = jolt.bypass_change_detection().engine_mut();
        let records: Vec<(u64, BodyId, bool)> = engine.body_records().collect();
        let joint_records: Vec<(u64, AnyConstraintId, bool)> = engine
            .joint_records()
            .map(|(owner, id, live, _)| (owner, id, live))
            .collect();
        (engine.orphan_report(), (records, joint_records))
    };
    let (records, joint_records) = records;
    #[cfg(feature = "character")]
    let characters = crate::character::ownership::CharacterOrphans {
        untracked: orphans.untracked_characters,
        missing: orphans.missing_characters,
        pending: orphans.pending_characters,
    };

    let mut report = OwnershipReport {
        untracked_bodies: orphans.untracked_bodies,
        untracked_joints: orphans.untracked_joints,
        ..OwnershipReport::default()
    };
    let mut decode = |owner: u64| {
        let entity = Entity::try_from_bits(owner);
        if entity.is_none() {
            report.invalid_owners.push(owner);
        }
        entity
    };
    let missing_bodies: Vec<_> = decode_pairs(&mut decode, orphans.missing_bodies);
    let missing_joints: Vec<_> = decode_pairs(&mut decode, orphans.missing_joints);
    let pending_bodies: Vec<_> = decode_pairs(&mut decode, orphans.pending_bodies);
    let pending_joints: Vec<_> = decode_pairs(&mut decode, orphans.pending_joints);
    let records: Vec<(Entity, BodyId, bool)> = records
        .into_iter()
        .filter_map(|(owner, id, live)| decode(owner).map(|entity| (entity, id, live)))
        .collect();
    let joint_records: Vec<(Entity, AnyConstraintId, bool)> = joint_records
        .into_iter()
        .filter_map(|(owner, id, live)| decode(owner).map(|entity| (entity, id, live)))
        .collect();
    report.missing_bodies = missing_bodies;
    report.missing_joints = missing_joints;
    report.pending_bodies = pending_bodies;
    report.pending_joints = pending_joints;

    for (entity, id, live) in records {
        let handle = world
            .get_entity(entity)
            .ok()
            .and_then(|entity| entity.get::<BodyHandle>().map(|handle| handle.0));
        if live && handle != Some(id) {
            report.live_without_handle.push((entity, id));
        }
        if !live && handle.is_some() {
            report.pending_with_handle.push((entity, id));
        }
    }

    for (entity, id, live) in joint_records {
        let handle = world
            .get_entity(entity)
            .ok()
            .and_then(|entity| entity.get::<JointHandle>().map(|handle| handle.0));
        if live && handle != Some(id) {
            report.live_joints_without_handle.push((entity, id));
        }
    }

    #[cfg(feature = "character")]
    crate::character::ownership::check_characters(world, &mut report, characters);

    let mut handles = world.query::<(Entity, &BodyHandle)>();
    let mut joint_handles = world.query::<(Entity, &JointHandle)>();
    let world: &World = world;
    let engine = world.get_resource::<JoltWorld>()?.engine();
    for (entity, handle) in handles.iter(world) {
        if engine.body_of(entity.to_bits()) != Some(handle.0) {
            report.handles_without_live_record.push((entity, handle.0));
        }
    }
    for (entity, handle) in joint_handles.iter(world) {
        // Live, or taken by the removal closure without being asked for (its removal is blocked).
        let allowed = engine
            .joint_record(handle.0)
            .is_some_and(|(owner, live, requested)| {
                owner == entity.to_bits() && (live || !requested)
            });
        if !allowed {
            report.invalid_joint_handles.push((entity, handle.0));
        }
    }

    report.untracked_bodies.sort_by_key(|id| id.to_raw());
    report.untracked_joints.sort_by_key(|id| id.to_raw());
    for list in [
        &mut report.missing_bodies,
        &mut report.live_without_handle,
        &mut report.handles_without_live_record,
        &mut report.pending_with_handle,
        &mut report.pending_bodies,
    ] {
        list.sort_by_key(|(entity, id)| (id.to_raw(), entity.to_bits()));
    }
    for list in [
        &mut report.missing_joints,
        &mut report.pending_joints,
        &mut report.live_joints_without_handle,
        &mut report.invalid_joint_handles,
    ] {
        list.sort_by_key(|(entity, id)| (id.to_raw(), entity.to_bits()));
    }
    report.invalid_owners.sort_unstable();
    report.invalid_owners.dedup();
    Some(report)
}

/// Decodes the owner of each `(owner, id)` pair, dropping the ones that do not decode.
fn decode_pairs<T>(
    decode: &mut impl FnMut(u64) -> Option<Entity>,
    pairs: Vec<(u64, T)>,
) -> Vec<(Entity, T)> {
    pairs
        .into_iter()
        .filter_map(|(owner, id)| decode(owner).map(|entity| (entity, id)))
        .collect()
}
