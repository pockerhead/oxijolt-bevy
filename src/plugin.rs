//! The plugin and its settings.

use std::sync::{Mutex, PoisonError};

use bevy::app::{App, First, FixedPostUpdate, Plugin};
use bevy::ecs::message::{message_update_system, signal_message_update_system};
use bevy::ecs::schedule::IntoScheduleConfigs;
use oxijolt::{PhysicsWorld, WorldSettings};

use crate::diagnostics::{
    BodyCreationFailed, BodyInputRejected, BodyRemovalFailed, JoltDiagnostics,
};
use crate::engine::Engine;
use crate::error::JoltInitError;
use crate::events::{CollisionEnd, CollisionStart, StepEvents};
use crate::jobs::JobSystemChoice;
use crate::ownership::SpawnCounter;
use crate::resource::JoltWorld;
use crate::schedule::{
    PhysicsPaused, PhysicsStep, PhysicsSystems, StepConfig, TickPlan, step_executed, tick_steps,
};
use crate::systems::{
    prepare, publish_events, reset_frame_counters, step, sync_from_physics, sync_to_physics,
};

/// Configuration of [`JoltPlugin`].
///
/// The world settings are oxijolt's own [`WorldSettings`]: gravity (m/s², Y-up, default Jolt's
/// `(0, -9.81, 0)`), the body, pair and contact-constraint limits and the temporary allocator size.
/// The plugin applies gravity only through these settings and adds none of its own. The job system
/// comes from [`JoltSettings::jobs`], which replaces any job system set in `world`.
/// `JoltSettings::default()` uses `WorldSettings::default()`, one collision step per physics step
/// and [`JobSystemChoice::default`].
#[derive(Clone, Debug)]
pub struct JoltSettings {
    world: WorldSettings,
    substeps: u32,
    jobs: JobSystemChoice,
}

impl Default for JoltSettings {
    fn default() -> Self {
        Self::new(WorldSettings::default())
    }
}

impl JoltSettings {
    /// Settings that create the physics world from `world`, with one collision step per physics
    /// step. Nothing is validated here; validation happens in [`JoltPlugin::new`]. The job system set
    /// in `world` (if any) is replaced by [`jobs`](Self::jobs).
    pub fn new(world: WorldSettings) -> Self {
        Self {
            world,
            substeps: 1,
            jobs: JobSystemChoice::default(),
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
    /// assert!(JoltPlugin::new(JoltSettings::default().substeps(2)).is_ok());
    /// assert!(matches!(
    ///     JoltPlugin::new(JoltSettings::default().substeps(0)),
    ///     Err(JoltInitError::InvalidSubsteps(0))
    /// ));
    /// ```
    pub fn substeps(mut self, substeps: u32) -> Self {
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
    /// assert!(JoltPlugin::new(JoltSettings::default().jobs(JobSystemChoice::SingleThreaded)).is_ok());
    /// assert!(matches!(
    ///     JoltPlugin::new(JoltSettings::default().jobs(JobSystemChoice::JoltPool { workers: 0 })),
    ///     Err(JoltInitError::World(WorldError::InvalidValue(_)))
    /// ));
    /// ```
    pub fn jobs(mut self, jobs: JobSystemChoice) -> Self {
        self.jobs = jobs;
        self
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
/// the fixed clock, in the [`PhysicsSystems`] sets of `FixedPostUpdate`. Add it before spawning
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
        let world = settings.jobs.apply(settings.world)?;
        let world = PhysicsWorld::new(world)?;
        Ok(Self {
            world: Mutex::new(Some(world)),
            substeps: settings.substeps,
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
        app.insert_resource(JoltWorld::new(Engine::new(world)))
            .insert_resource(StepConfig {
                substeps: self.substeps,
            })
            .init_resource::<SpawnCounter>()
            .init_resource::<PhysicsStep>()
            .init_resource::<PhysicsPaused>()
            .init_resource::<JoltDiagnostics>()
            .init_resource::<TickPlan>()
            .add_message::<BodyCreationFailed>()
            .add_message::<BodyRemovalFailed>()
            .add_message::<BodyInputRejected>()
            .add_message::<CollisionStart>()
            .add_message::<CollisionEnd>()
            .add_message::<StepEvents>()
            .configure_sets(
                FixedPostUpdate,
                (
                    PhysicsSystems::Prepare,
                    PhysicsSystems::SyncToPhysics,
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
                    sync_to_physics.in_set(PhysicsSystems::SyncToPhysics),
                    step.in_set(PhysicsSystems::Step).run_if(tick_steps),
                    sync_from_physics
                        .in_set(PhysicsSystems::SyncFromPhysics)
                        .run_if(step_executed),
                    publish_events
                        .in_set(PhysicsSystems::Events)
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
            );
    }
}
