//! The plugin and its settings.

use std::sync::{Mutex, PoisonError};

use bevy::app::{App, First, FixedPostUpdate, Plugin};
use bevy::ecs::schedule::IntoScheduleConfigs;
use oxijolt::{PhysicsWorld, WorldSettings};

use crate::diagnostics::{
    BodyCreationFailed, BodyInputRejected, BodyRemovalFailed, JoltDiagnostics,
};
use crate::engine::Engine;
use crate::error::JoltInitError;
use crate::ownership::SpawnCounter;
use crate::resource::JoltWorld;
use crate::schedule::{
    PhysicsPaused, PhysicsStep, PhysicsSystems, StepConfig, TickPlan, step_executed, tick_steps,
};
use crate::systems::{
    drain_step_facts, prepare, reset_frame_counters, step, sync_from_physics, sync_to_physics,
};

/// Configuration of [`JoltPlugin`].
///
/// The world settings are oxijolt's own [`WorldSettings`]: gravity (m/s², Y-up, default Jolt's
/// `(0, -9.81, 0)`), the body, pair and contact-constraint limits, the temporary allocator size and the
/// job system. The plugin applies gravity only through these settings and adds none of its own.
/// `JoltSettings::default()` uses `WorldSettings::default()` and one collision step per physics
/// step.
#[derive(Clone, Debug)]
pub struct JoltSettings {
    world: WorldSettings,
    substeps: u32,
}

impl Default for JoltSettings {
    fn default() -> Self {
        Self::new(WorldSettings::default())
    }
}

impl JoltSettings {
    /// Settings that create the physics world from `world`, with one collision step per physics
    /// step. Nothing is validated here; validation happens in [`JoltPlugin::new`].
    pub fn new(world: WorldSettings) -> Self {
        Self { world, substeps: 1 }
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
    /// initialisation or allocation gives the remaining variants.
    pub fn new(settings: JoltSettings) -> Result<Self, JoltInitError> {
        if !(1..=PhysicsWorld::MAX_COLLISION_STEPS).contains(&settings.substeps) {
            return Err(JoltInitError::InvalidSubsteps(settings.substeps));
        }
        let world = PhysicsWorld::new(settings.world)?;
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
                    prepare.in_set(PhysicsSystems::Prepare),
                    sync_to_physics.in_set(PhysicsSystems::SyncToPhysics),
                    step.in_set(PhysicsSystems::Step).run_if(tick_steps),
                    sync_from_physics
                        .in_set(PhysicsSystems::SyncFromPhysics)
                        .run_if(step_executed),
                    drain_step_facts
                        .in_set(PhysicsSystems::Events)
                        .run_if(step_executed),
                ),
            )
            .add_systems(First, reset_frame_counters);
    }
}
