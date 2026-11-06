//! The plugin and its settings.

use std::num::NonZeroU32;
use std::sync::{Mutex, PoisonError};

use bevy::app::{App, First, FixedPostUpdate, Plugin, RunFixedMainLoop, RunFixedMainLoopSystems};
use bevy::ecs::hierarchy::ChildOf;
use bevy::ecs::message::{message_update_system, signal_message_update_system};
use bevy::ecs::schedule::IntoScheduleConfigs;
use bevy::transform::components::Transform;
use oxijolt::{CollisionLayers, PhysicsWorld, WorldSettings};

use crate::breakables::{BreakableJointRejected, JointBroken, UnsupportedBreakable};
use crate::components::StableId;
use crate::compound_sync::{
    DirtyCompounds, member_input_removed, member_parent_inserted, rigid_body_inserted,
    root_parent_inserted, root_parent_removed,
};
use crate::compounds::{CompoundRebuildFailed, DetachFailed, DetachQueue};
use crate::diagnostics::{
    BodyCreationFailed, BodyInputRejected, BodyRemovalFailed, JoltDiagnostics,
};
use crate::engine::Engine;
use crate::error::JoltInitError;
use crate::events::{CollisionEnd, CollisionStart, StepEvents};
use crate::interpolation::{
    InterpolationClock, ease_interpolated, reconcile_interpolation, restore_interpolated,
};
use crate::jobs::JobSystemChoice;
use crate::joint_diagnostics::{
    JointCreationFailed, JointLiveChangeUnsupported, JointOrphaned, JointRemovalFailed,
};
use crate::ownership::SpawnCounter;
use crate::properties::{
    Ccd, CollisionGroup, CollisionLayer, Damping, Friction, GravityScale, Mass, Restitution, Sensor,
};
use crate::property_sync::property_removed;
use crate::resource::JoltWorld;
use crate::schedule::{
    PhysicsPaused, PhysicsStep, PhysicsSystems, StepConfig, TickPlan, step_executed, tick_steps,
};
use crate::sleep::{SleepOutcome, SleepQueue};
use crate::systems::sync_candidates::{SyncRecheck, body_enabled};
use crate::systems::{
    break_joints, prepare, publish_events, reset_frame_counters, sleep_bodies, step,
    sync_from_physics, sync_properties, sync_to_physics,
};

/// Configuration of [`JoltPlugin`].
///
/// The world settings are oxijolt's own [`WorldSettings`]: gravity (m/s², Y-up, default Jolt's
/// `(0, -9.81, 0)`), the body, pair and contact-constraint limits and the temporary allocator size.
/// The plugin applies gravity only through these settings and adds none of its own. The job system
/// comes from [`JoltSettings::with_jobs`], which replaces any job system set in `world`, and the
/// collision layer table from [`JoltSettings::with_layers`], which replaces any table set in
/// `world`. `JoltSettings::default()` uses `WorldSettings::default()`, one collision step per
/// physics step, [`JobSystemChoice::default`], [`CollisionLayers::default`], no cap on joint
/// breaks per step, a compound latency of one step, no creation budget, a broad-phase optimize
/// interval of one `Prepare` and no optimize threshold.
///
/// Every builder-set value reads back through a getter: [`jobs`](Self::jobs),
/// [`substeps`](Self::substeps), [`layers`](Self::layers),
/// [`max_breaks_per_step`](Self::max_breaks_per_step),
/// [`compound_latency`](Self::compound_latency), [`creation_budget`](Self::creation_budget),
/// [`broad_phase_optimize_interval`](Self::broad_phase_optimize_interval),
/// [`broad_phase_optimize_after_bodies`](Self::broad_phase_optimize_after_bodies) and
/// [`world`](Self::world).
///
/// ```
/// use oxijolt_bevy::oxijolt::CollisionLayers;
/// use oxijolt_bevy::{JobSystemChoice, JoltSettings};
///
/// let settings = JoltSettings::default()
///     .with_jobs(JobSystemChoice::SingleThreaded)
///     .with_substeps(2);
/// assert_eq!(settings.jobs(), JobSystemChoice::SingleThreaded);
/// assert_eq!(settings.substeps(), 2);
/// assert_eq!(settings.layers(), &CollisionLayers::default());
/// ```
#[derive(Clone, Debug)]
pub struct JoltSettings {
    world: WorldSettings,
    substeps: u32,
    jobs: JobSystemChoice,
    layers: CollisionLayers,
    max_breaks_per_step: u32,
    compound_latency: NonZeroU32,
    creation_budget: Option<NonZeroU32>,
    optimize_interval: NonZeroU32,
    optimize_after_bodies: Option<NonZeroU32>,
}

impl Default for JoltSettings {
    fn default() -> Self {
        Self::new(WorldSettings::default())
    }
}

impl JoltSettings {
    /// Settings that create the physics world from `world`, with one collision step per physics
    /// step. Nothing is validated here; validation happens in [`JoltPlugin::new`]. The job system set
    /// in `world` (if any) is replaced by [`with_jobs`](Self::with_jobs), and its collision layer
    /// table by [`with_layers`](Self::with_layers) ([`CollisionLayers::default`] unless set).
    pub fn new(world: WorldSettings) -> Self {
        Self {
            world,
            substeps: 1,
            jobs: JobSystemChoice::default(),
            layers: CollisionLayers::default(),
            max_breaks_per_step: u32::MAX,
            compound_latency: NonZeroU32::MIN,
            creation_budget: None,
            optimize_interval: NonZeroU32::MIN,
            optimize_after_bodies: None,
        }
    }

    /// The number of collision steps per physics step (default 1). Each physics step of
    /// `Time<Fixed>::timestep()` seconds is split into this many collision steps.
    ///
    /// [`JoltPlugin::new`] rejects a value outside `1..=4` with
    /// [`JoltInitError::InvalidSubsteps`]. A timestep whose collision steps would be shorter than
    /// [`PhysicsWorld::MIN_DELTA_TIME`] is checked every tick: the tick does not step and
    /// [`JoltDiagnostics::step_error`](crate::JoltDiagnostics::step_error) says why.
    ///
    /// ```
    /// use oxijolt_bevy::{JoltInitError, JoltPlugin, JoltSettings};
    ///
    /// assert!(JoltPlugin::new(JoltSettings::default().with_substeps(2)).is_ok());
    /// assert!(matches!(
    ///     JoltPlugin::new(JoltSettings::default().with_substeps(0)),
    ///     Err(JoltInitError::InvalidSubsteps(0))
    /// ));
    /// ```
    #[must_use]
    pub fn with_substeps(mut self, substeps: u32) -> Self {
        self.substeps = substeps;
        self
    }

    /// The job system the world runs Jolt's jobs on; default [`JobSystemChoice::default`].
    ///
    /// This is the source of truth: [`JoltPlugin::new`] applies it last, so it replaces any job
    /// system chosen in the `WorldSettings` given to [`new`](Self::new) (`worker_threads`,
    /// `single_threaded` or `job_system`). Errors are reported by [`JoltPlugin::new`]: an
    /// out-of-range `JoltPool { workers }` gives `JoltInitError::World(WorldError::InvalidValue(_))`,
    /// and `BevyCompute` without Bevy's `ComputeTaskPool` gives
    /// [`JoltInitError::NoComputeTaskPool`].
    ///
    /// ```
    /// use oxijolt_bevy::oxijolt::WorldError;
    /// use oxijolt_bevy::{JobSystemChoice, JoltInitError, JoltPlugin, JoltSettings};
    ///
    /// assert!(
    ///     JoltPlugin::new(JoltSettings::default().with_jobs(JobSystemChoice::SingleThreaded)).is_ok()
    /// );
    /// assert!(matches!(
    ///     JoltPlugin::new(
    ///         JoltSettings::default().with_jobs(JobSystemChoice::JoltPool { workers: 0 })
    ///     ),
    ///     Err(JoltInitError::World(WorldError::InvalidValue(_)))
    /// ));
    /// ```
    #[must_use]
    pub fn with_jobs(mut self, jobs: JobSystemChoice) -> Self {
        self.jobs = jobs;
        self
    }

    /// The collision layer table of the world: broad-phase layers, object layers and the pairs of
    /// object layers that collide; default [`CollisionLayers::default`].
    ///
    /// This is the source of truth, like [`with_jobs`](Self::with_jobs): [`JoltPlugin::new`]
    /// applies it last, so it replaces any table set on the `WorldSettings` given to
    /// [`new`](Self::new). Bodies choose their object layer with
    /// [`CollisionLayer`](crate::CollisionLayer). The table is fixed for the life of the world;
    /// there are no runtime masks. [`JoltPlugin::new`] validates it: a table without object or
    /// broad-phase layers, an object layer mapped to a broad-phase layer that does not exist, or a
    /// pair naming an object layer that does not exist gives
    /// `JoltInitError::World(WorldError::InvalidLayers(_))`.
    ///
    /// ```
    /// use oxijolt_bevy::oxijolt::{BroadPhaseLayer, CollisionLayers, WorldError};
    /// use oxijolt_bevy::{JoltInitError, JoltPlugin, JoltSettings};
    ///
    /// let mut layers = CollisionLayers::new(2);
    /// let ground = layers.add_object_layer(BroadPhaseLayer::new(0));
    /// let moving = layers.add_object_layer(BroadPhaseLayer::new(1));
    /// layers.enable_collision(ground, moving).enable_collision(moving, moving);
    /// assert!(JoltPlugin::new(JoltSettings::default().with_layers(layers)).is_ok());
    ///
    /// assert!(matches!(
    ///     JoltPlugin::new(JoltSettings::default().with_layers(CollisionLayers::new(1))),
    ///     Err(JoltInitError::World(WorldError::InvalidLayers(_)))
    /// ));
    /// ```
    #[must_use]
    pub fn with_layers(mut self, layers: CollisionLayers) -> Self {
        self.layers = layers;
        self
    }

    /// The most [`BreakableJoint`](crate::BreakableJoint)s that break in one physics step; default
    /// `u32::MAX` (no cap). When more joints are confirmed over their limits in a step, the ones
    /// with the highest `max(force / max_force, torque / max_torque)` break, ties by ascending
    /// native constraint id; the others break later only if they stay over their limits. 0 means
    /// nothing breaks, while sampling and confirmation still run.
    ///
    /// ```
    /// use oxijolt_bevy::JoltSettings;
    ///
    /// assert_eq!(JoltSettings::default().max_breaks_per_step(), u32::MAX);
    /// let settings = JoltSettings::default().with_max_breaks_per_step(16);
    /// assert_eq!(settings.max_breaks_per_step(), 16);
    /// ```
    #[must_use]
    pub fn with_max_breaks_per_step(mut self, max: u32) -> Self {
        self.max_breaks_per_step = max;
        self
    }

    /// How many physics steps pass between a compound geometry's build request and its
    /// publication; default 1.
    ///
    /// A compound body's geometry (its children, and the remainder and new body of a detach) is
    /// built on Bevy's `AsyncComputeTaskPool` from a snapshot of its children. The build requested
    /// at [`PhysicsStep`](crate::PhysicsStep) `n` is applied in the `Prepare` of the first tick at
    /// `n + latency` or later; a newer request made meanwhile replaces it, except under continuous
    /// edits (below). A build that has not finished by then is completed in that `Prepare`, so the
    /// result and the tick it lands on depend only on the inputs, never on thread timing. A longer
    /// latency gives the pool more time; with 1, a compound body appears, and an isolated edit
    /// reaches Jolt, one step after it was made. Without Bevy's `multi_threaded` feature the task
    /// pool runs a task inside `spawn`, so the build happens in the `Prepare` that requests it. A
    /// root with [`InlineCompoundBuilds`](crate::InlineCompoundBuilds) does not wait: each of its
    /// builds runs synchronously in the `Prepare` that requests it and is published there.
    ///
    /// Under continuous edits a newer request does not hold a build back forever: an edit reaches
    /// Jolt (or is reported as a failure) within `2 * latency` steps, except that each detach batch
    /// of the root that publishes no remainder adds up to `latency + 1` steps, and a root with a
    /// queued detach batch can publish nothing until its members stop changing every step (the
    /// detach's own children or, for a root without a collider of its own, its member count; a
    /// known limit). With edits less often than every `latency` steps, an edit lands after
    /// `latency` steps. Outside the exceptions, the published geometry can therefore lack the
    /// edits of up to `2 * latency` steps and still hold a despawned child that long. During such
    /// a run a geometry is applied about every second step at latency 1, and failures are reported
    /// per applied geometry: one
    /// [`CompoundRebuildFailed`](crate::CompoundRebuildFailed) per revision and error, and, for a
    /// root without a body whose creation is refused, one
    /// [`BodyCreationFailed`](crate::BodyCreationFailed) per applied revision (the geometry is a
    /// creation input; an unchanged one is not reported again).
    ///
    /// ```
    /// use std::num::NonZeroU32;
    /// use oxijolt_bevy::JoltSettings;
    ///
    /// assert_eq!(JoltSettings::default().compound_latency().get(), 1);
    /// let latency = NonZeroU32::new(3).ok_or("zero")?;
    /// let settings = JoltSettings::default().with_compound_latency(latency);
    /// assert_eq!(settings.compound_latency().get(), 3);
    /// # Ok::<(), &'static str>(())
    /// ```
    #[must_use]
    pub fn with_compound_latency(mut self, latency: NonZeroU32) -> Self {
        self.compound_latency = latency;
        self
    }

    /// The compound build latency in physics steps, set by
    /// [`with_compound_latency`](Self::with_compound_latency).
    pub fn compound_latency(&self) -> NonZeroU32 {
        self.compound_latency
    }

    /// The most leaf body requests `Prepare` turns into native bodies per `Prepare`; default no
    /// budget (every request is created in the `Prepare` that sees it).
    ///
    /// The unit is a count of leaf body requests (an entity with [`RigidBody`](crate::RigidBody)
    /// and [`Collider`](crate::Collider) that is no compound root), never time, so physics does not
    /// depend on wall time. Each `Prepare` admits the first `budget` requests in `(StableId, spawn
    /// order)` order, the order the bodies are created in; a request rejected before any native
    /// call does not use the budget. The others wait for a later `Prepare`, are read again from
    /// their current components there, and each ends with exactly one outcome: its body, one
    /// [`BodyCreationFailed`], or one
    /// [`BodyCreationError::RequestInvalidated`](crate::BodyCreationError::RequestInvalidated)
    /// when its inputs moved on while it waited. A waiting request reads `true` from
    /// [`JoltEntities::creation_deferred`](crate::JoltEntities::creation_deferred), and
    /// [`JoltDiagnostics::deferred_body_creations`] counts them. Compound root bodies, detach
    /// outputs, compound shape commits, characters, joints and removals are never budgeted.
    /// Fixed at construction; there is no error.
    ///
    /// ```
    /// use std::num::NonZeroU32;
    /// use oxijolt_bevy::JoltSettings;
    ///
    /// assert_eq!(JoltSettings::default().creation_budget(), None);
    /// let budget = NonZeroU32::new(500).ok_or("zero")?;
    /// let settings = JoltSettings::default().with_creation_budget(budget);
    /// assert_eq!(settings.creation_budget(), Some(budget));
    /// # Ok::<(), &'static str>(())
    /// ```
    #[must_use]
    pub fn with_creation_budget(mut self, budget: NonZeroU32) -> Self {
        self.creation_budget = Some(budget);
        self
    }

    /// The creation budget in leaf body requests per `Prepare`, set by
    /// [`with_creation_budget`](Self::with_creation_budget); `None` without a budget.
    pub fn creation_budget(&self) -> Option<NonZeroU32> {
        self.creation_budget
    }

    /// How many `Prepare`s pass at least between two broad-phase optimizations caused by static
    /// bodies; default 1 (every `Prepare` that created, removed or moved a static body optimizes).
    ///
    /// The unit is a count of `Prepare`s; paused ones count too. A `Prepare` optimizes the broad
    /// phase when a static body was created, removed or moved since the last optimization and at
    /// least `interval` `Prepare`s passed since that optimization; otherwise the change waits and
    /// a later `Prepare` catches up. Jolt's step rebuilds dirty broad-phase layers on its own, one
    /// layer per step. The cadence is part of the deterministic call history: with the same
    /// interval, equal inputs give equal results. A different interval may build a different
    /// broad-phase tree, and with a full contact-constraint buffer that can change which contacts
    /// are dropped. Fixed at construction; there is no error.
    ///
    /// ```
    /// use std::num::NonZeroU32;
    /// use oxijolt_bevy::JoltSettings;
    ///
    /// assert_eq!(JoltSettings::default().broad_phase_optimize_interval().get(), 1);
    /// let interval = NonZeroU32::new(4).ok_or("zero")?;
    /// let settings = JoltSettings::default().with_broad_phase_optimize_interval(interval);
    /// assert_eq!(settings.broad_phase_optimize_interval(), interval);
    /// # Ok::<(), &'static str>(())
    /// ```
    #[must_use]
    pub fn with_broad_phase_optimize_interval(mut self, interval: NonZeroU32) -> Self {
        self.optimize_interval = interval;
        self
    }

    /// The broad-phase optimize interval in `Prepare`s, set by
    /// [`with_broad_phase_optimize_interval`](Self::with_broad_phase_optimize_interval).
    pub fn broad_phase_optimize_interval(&self) -> NonZeroU32 {
        self.optimize_interval
    }

    /// Optimizes the broad phase at the end of every `Prepare` that created at least `bodies`
    /// native bodies; default off.
    ///
    /// The unit is a count of native bodies created in one `Prepare`, of any motion type: leaf and
    /// compound root bodies and detach outputs, including outputs a failed detach removed again.
    /// The optimization runs whatever
    /// [`with_broad_phase_optimize_interval`](Self::with_broad_phase_optimize_interval) says, and
    /// counts as the last optimization for it. Leaf and root bodies of one `Prepare` are added in
    /// one batch; in the body-budget bench (`docs/bench/body-budget.md`) the next step after such
    /// a burst was about as fast as after an optimization, so there this added the optimization's
    /// cost without making the step cheaper. Detach outputs are added one by one, which slows the next
    /// steps until the tree is rebuilt; this rebuilds it at once. Fixed at construction; there is
    /// no error.
    ///
    /// ```
    /// use std::num::NonZeroU32;
    /// use oxijolt_bevy::JoltSettings;
    ///
    /// assert_eq!(JoltSettings::default().broad_phase_optimize_after_bodies(), None);
    /// let bodies = NonZeroU32::new(1000).ok_or("zero")?;
    /// let settings = JoltSettings::default().with_broad_phase_optimize_after_bodies(bodies);
    /// assert_eq!(settings.broad_phase_optimize_after_bodies(), Some(bodies));
    /// # Ok::<(), &'static str>(())
    /// ```
    #[must_use]
    pub fn with_broad_phase_optimize_after_bodies(mut self, bodies: NonZeroU32) -> Self {
        self.optimize_after_bodies = Some(bodies);
        self
    }

    /// The optimize threshold in native bodies created per `Prepare`, set by
    /// [`with_broad_phase_optimize_after_bodies`](Self::with_broad_phase_optimize_after_bodies);
    /// `None` when off.
    pub fn broad_phase_optimize_after_bodies(&self) -> Option<NonZeroU32> {
        self.optimize_after_bodies
    }

    /// The job system the plugin applies, set by [`with_jobs`](Self::with_jobs).
    pub fn jobs(&self) -> JobSystemChoice {
        self.jobs
    }

    /// The number of collision steps per physics step, set by
    /// [`with_substeps`](Self::with_substeps). Not validated until [`JoltPlugin::new`].
    pub fn substeps(&self) -> u32 {
        self.substeps
    }

    /// The collision layer table the plugin applies, set by [`with_layers`](Self::with_layers).
    /// It replaces any table on [`world`](Self::world).
    pub fn layers(&self) -> &CollisionLayers {
        &self.layers
    }

    /// The cap on joint breaks per physics step, set by
    /// [`with_max_breaks_per_step`](Self::with_max_breaks_per_step).
    pub fn max_breaks_per_step(&self) -> u32 {
        self.max_breaks_per_step
    }

    /// The base world settings as given to [`new`](Self::new). The plugin replaces their job
    /// system with [`jobs`](Self::jobs) and their layer table with [`layers`](Self::layers).
    /// oxijolt does not expose the remaining values (gravity, limits, solver steps) for reading
    /// before the world exists; once the plugin is built, read them on the world through
    /// [`JoltWorld`](crate::JoltWorld) (for example `gravity()`).
    pub fn world(&self) -> &WorldSettings {
        &self.world
    }
}

/// The Bevy plugin that owns a Jolt physics world.
///
/// [`JoltPlugin::new`] creates the world up front, so configuration errors are returned to the caller:
///
/// ```no_run
/// # use bevy::prelude::*;
/// # use oxijolt_bevy::{JoltPlugin, JoltSettings};
/// # fn main() -> Result<(), oxijolt_bevy::JoltInitError> {
/// App::new()
///     .add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?);
/// # Ok(())
/// # }
/// ```
///
/// The plugin needs Bevy's `TimePlugin` (part of `MinimalPlugins` and `DefaultPlugins`): it steps on
/// the fixed clock, in the [`PhysicsSystems`] sets of `FixedPostUpdate`. For entities with
/// [`PhysicsInterpolation`](crate::PhysicsInterpolation) it also runs one system in
/// `RunFixedMainLoopSystems::BeforeFixedMainLoop` and one in `AfterFixedMainLoop`. Add it before spawning
/// entities with [`RigidBody`](crate::RigidBody) or [`Collider`](crate::Collider).
///
/// Add one `JoltPlugin` per `App`. Bevy treats plugins as unique by type ([`Plugin::is_unique`]), so
/// adding a second `JoltPlugin` to the same app panics in `App::add_plugins`.
///
/// Building the plugin moves the world into the [`JoltWorld`] resource. A plugin value holds one world,
/// so it can be built into one app only: if the same value is built again (by calling
/// [`Plugin::build`] by hand), the second build logs an error and leaves that app unchanged; the world
/// stays in the first app.
#[derive(Debug)]
pub struct JoltPlugin {
    world: Mutex<Option<PhysicsWorld>>,
    substeps: u32,
    max_breaks_per_step: u32,
    compound_latency: NonZeroU32,
    creation_budget: Option<NonZeroU32>,
    optimize_interval: NonZeroU32,
    optimize_after_bodies: Option<NonZeroU32>,
}

impl JoltPlugin {
    /// Validates `settings` and creates the physics world the plugin will own.
    ///
    /// # Errors
    ///
    /// [`JoltInitError::InvalidSubsteps`] when [`JoltSettings::substeps`] is outside `1..=4`;
    /// nothing is created then. [`JoltInitError::World`] when oxijolt cannot create the world. A
    /// setting or gravity out of range gives
    /// [`WorldError::InvalidValue`](oxijolt::WorldError::InvalidValue) whose payload names it (for
    /// example `max_bodies` of 0, or a non-finite gravity); inconsistent collision layers give
    /// [`WorldError::InvalidLayers`](oxijolt::WorldError::InvalidLayers); a failed Jolt
    /// initialisation or allocation gives the remaining variants; an out-of-range
    /// [`JobSystemChoice::JoltPool`] `workers` gives `WorldError::InvalidValue` naming
    /// `worker_threads`. [`JoltInitError::NoComputeTaskPool`] when [`JoltSettings::jobs`] is
    /// [`JobSystemChoice::BevyCompute`] and Bevy's `ComputeTaskPool` does not exist yet.
    pub fn new(settings: JoltSettings) -> Result<Self, JoltInitError> {
        if !(1..=PhysicsWorld::MAX_COLLISION_STEPS).contains(&settings.substeps) {
            return Err(JoltInitError::InvalidSubsteps(settings.substeps));
        }
        let world = settings
            .jobs
            .apply(settings.world.layers(settings.layers))?;
        let world = PhysicsWorld::new(world)?;
        Ok(Self {
            world: Mutex::new(Some(world)),
            substeps: settings.substeps,
            max_breaks_per_step: settings.max_breaks_per_step,
            compound_latency: settings.compound_latency,
            creation_budget: settings.creation_budget,
            optimize_interval: settings.optimize_interval,
            optimize_after_bodies: settings.optimize_after_bodies,
        })
    }
}

impl Plugin for JoltPlugin {
    fn build(&self, app: &mut App) {
        let world = self
            .world
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take();
        let Some(world) = world else {
            bevy::log::error!(
                "JoltPlugin was already built; its physics world moved to the first App"
            );
            return;
        };
        let mut engine = Engine::new(world);
        engine.configure_optimize(self.optimize_interval, self.optimize_after_bodies);
        app.insert_resource(JoltWorld::new(engine))
            .insert_resource(StepConfig {
                substeps: self.substeps,
                max_breaks_per_step: self.max_breaks_per_step,
                compound_latency: self.compound_latency,
                creation_budget: self.creation_budget,
            })
            .init_resource::<SpawnCounter>()
            .init_resource::<DetachQueue>()
            .init_resource::<DirtyCompounds>()
            .init_resource::<PhysicsStep>()
            .init_resource::<PhysicsPaused>()
            .init_resource::<JoltDiagnostics>()
            .init_resource::<TickPlan>()
            .init_resource::<InterpolationClock>()
            .init_resource::<SyncRecheck>()
            .init_resource::<SleepQueue>()
            .add_message::<BodyCreationFailed>()
            .add_message::<BodyRemovalFailed>()
            .add_message::<BodyInputRejected>()
            .add_message::<JointCreationFailed>()
            .add_message::<JointRemovalFailed>()
            .add_message::<JointOrphaned>()
            .add_message::<JointLiveChangeUnsupported>()
            .add_message::<UnsupportedBreakable>()
            .add_message::<BreakableJointRejected>()
            .add_message::<JointBroken>()
            .add_message::<CollisionStart>()
            .add_message::<CollisionEnd>()
            .add_message::<StepEvents>()
            .add_message::<CompoundRebuildFailed>()
            .add_message::<DetachFailed>()
            .add_message::<SleepOutcome>()
            .configure_sets(
                FixedPostUpdate,
                (
                    PhysicsSystems::Prepare,
                    PhysicsSystems::SyncToPhysics,
                    PhysicsSystems::Characters,
                    PhysicsSystems::Step,
                    PhysicsSystems::SyncFromPhysics,
                    PhysicsSystems::Events,
                    PhysicsSystems::Breakables,
                )
                    .chain(),
            )
            .add_systems(
                FixedPostUpdate,
                (
                    // `prepare` is exclusive, so it conflicts with bevy_time's
                    // `signal_message_update_system`, which only sets the `MessageRegistry` flag
                    // read by `First`'s message update in the next frame. `prepare` never touches
                    // the registry, so neither order changes anything observable.
                    prepare
                        .in_set(PhysicsSystems::Prepare)
                        .ambiguous_with(signal_message_update_system),
                    // First in `SyncToPhysics`: after `Prepare`'s removals have woken their
                    // neighbours, and before the inputs, so that this tick's inputs that wake a
                    // body win over the request.
                    sleep_bodies
                        .in_set(PhysicsSystems::SyncToPhysics)
                        .before(sync_properties),
                    // Before `sync_to_physics`: the forces it adds on stepping ticks would make
                    // a mass change fail.
                    sync_properties
                        .in_set(PhysicsSystems::SyncToPhysics)
                        .before(sync_to_physics),
                    sync_to_physics.in_set(PhysicsSystems::SyncToPhysics),
                    step.in_set(PhysicsSystems::Step).run_if(tick_steps),
                    sync_from_physics
                        .in_set(PhysicsSystems::SyncFromPhysics)
                        .run_if(step_executed),
                    // Every tick: a paused tick can still create a body or accept a pose.
                    reconcile_interpolation
                        .in_set(PhysicsSystems::SyncFromPhysics)
                        .after(sync_from_physics),
                    publish_events
                        .in_set(PhysicsSystems::Events)
                        .run_if(step_executed),
                    break_joints
                        .in_set(PhysicsSystems::Breakables)
                        .run_if(step_executed),
                ),
            )
            // Bevy's exclusive `message_update_system` only updates the registered `Messages<T>`
            // buffers and resets `MessageRegistry::should_update`; the frame counter lives in
            // `JoltDiagnostics`, which it never touches. Bevy's
            // own `time_system` is marked ambiguous with it for the same reason.
            .add_systems(
                First,
                reset_frame_counters.ambiguous_with(message_update_system),
            )
            .add_systems(
                RunFixedMainLoop,
                (
                    restore_interpolated.in_set(RunFixedMainLoopSystems::BeforeFixedMainLoop),
                    ease_interpolated.in_set(RunFixedMainLoopSystems::AfterFixedMainLoop),
                ),
            )
            .add_observer(member_input_removed::<ChildOf>)
            .add_observer(member_input_removed::<Transform>)
            .add_observer(member_input_removed::<StableId>)
            .add_observer(member_parent_inserted)
            .add_observer(rigid_body_inserted)
            .add_observer(root_parent_inserted)
            .add_observer(root_parent_removed)
            .add_observer(body_enabled)
            .add_observer(property_removed::<Friction>)
            .add_observer(property_removed::<Restitution>)
            .add_observer(property_removed::<CollisionLayer>)
            .add_observer(property_removed::<GravityScale>)
            .add_observer(property_removed::<Sensor>)
            .add_observer(property_removed::<Ccd>)
            .add_observer(property_removed::<Damping>)
            .add_observer(property_removed::<CollisionGroup>)
            .add_observer(property_removed::<Mass>);
        #[cfg(feature = "character")]
        {
            use crate::character::sync::{
                refresh_ground_velocities, sync_characters, update_characters,
            };
            app.add_message::<crate::CharacterCreationFailed>()
                .add_message::<crate::CharacterInputRejected>()
                .add_message::<crate::CharacterLiveChangeUnsupported>()
                .add_systems(
                    FixedPostUpdate,
                    (
                        // Every tick: holds, live changes and teleports also on a paused one.
                        sync_characters.in_set(PhysicsSystems::Characters),
                        update_characters
                            .in_set(PhysicsSystems::Characters)
                            .after(sync_characters)
                            .run_if(tick_steps),
                        // After the step: the ground velocity from the ground's new velocity.
                        refresh_ground_velocities
                            .in_set(PhysicsSystems::SyncFromPhysics)
                            .after(sync_from_physics)
                            .run_if(step_executed),
                    ),
                );
        }
    }
}
