//! The physics system sets, the step counter, the pause switch and the per-tick plan.

use std::num::NonZeroU32;

use bevy::ecs::resource::Resource;
use bevy::ecs::schedule::SystemSet;
use bevy::ecs::system::Res;

/// The phases of one physics tick, chained in this order in `FixedPostUpdate`.
///
/// Order your own systems against these sets, never against the plugin's systems:
/// - `Prepare`: native removals (of despawned bodies and removed `RigidBody`s), then native
///   creations, then at most one broad-phase optimization (see
///   [`JoltSettings::with_broad_phase_optimize_interval`](crate::JoltSettings::with_broad_phase_optimize_interval)).
///   The only place native objects are created or removed. With
///   [`JoltSettings::with_creation_budget`](crate::JoltSettings::with_creation_budget) it creates
///   at most that many leaf bodies per run; the other leaf requests wait for a later `Prepare`.
/// - `SyncToPhysics`: first, the queued [`SleepBodies`](crate::SleepBodies) requests, on stepping
///   ticks; then user inputs written to Jolt.
/// - `Step`: one native step of `Time<Fixed>::timestep()` in
///   [`JoltSettings::substeps`](crate::JoltSettings::substeps) collision steps; the step report goes
///   to [`JoltDiagnostics`](crate::JoltDiagnostics).
/// - `SyncFromPhysics`: `Transform`, [`LinearVelocity`](crate::LinearVelocity) and
///   [`AngularVelocity`](crate::AngularVelocity) of every awake body and of every body the step put
///   to sleep, in `BodyId` order. On every tick, stepping or not, it also updates the history of
///   [`PhysicsInterpolation`](crate::PhysicsInterpolation).
/// - `Events`: writes [`CollisionStart`](crate::CollisionStart), [`CollisionEnd`](crate::CollisionEnd)
///   and [`StepEvents`](crate::StepEvents); order after it to react within the tick.
/// - `Breakables`: the break pass of [`BreakableJoint`](crate::BreakableJoint)s: evaluates the
///   joints the step made eligible in ascending native constraint id, disables at most
///   [`JoltSettings::max_breaks_per_step`](crate::JoltSettings::max_breaks_per_step) of the
///   confirmed over-limit ones and writes [`JointBroken`](crate::JointBroken); order after it to
///   react within the tick.
///
/// Gameplay in `FixedUpdate` reads the last tick's results and writes this tick's inputs.
///
/// Profiling: the plugin's systems open `info`-level tracing spans with these names (names to
/// filter a profile by, not a typed API): `Prepare` `oxijolt_bevy_prepare` (with
/// `oxijolt_bevy_compound_build` for every compound geometry built inline; an async build opens it
/// on its worker thread); `SyncToPhysics` `oxijolt_bevy_sleep_bodies`, then
/// `oxijolt_bevy_sync_properties`, then
/// `oxijolt_bevy_sync_to`; `Characters` `oxijolt_bevy_characters_sync`, then
/// `oxijolt_bevy_characters_update` (feature `character`); `Step` `oxijolt_bevy_step`;
/// `SyncFromPhysics` `oxijolt_bevy_sync_from`, then `oxijolt_bevy_interpolation_reconcile` and
/// `oxijolt_bevy_characters_ground_velocity` (feature `character`);
/// `Events` `oxijolt_bevy_events`; `Breakables` `oxijolt_bevy_breakables`. Around the fixed loop,
/// `oxijolt_bevy_interpolation_restore` runs before it and `oxijolt_bevy_interpolation_ease` after
/// it. A span covers the system's own work, not Bevy's parameter fetch.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::PhysicsSystems;
///
/// fn react_to_physics() {}
///
/// let mut app = App::new();
/// app.add_systems(FixedPostUpdate, react_to_physics.after(PhysicsSystems::Events));
/// ```
#[derive(SystemSet, Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PhysicsSystems {
    /// Native removals, then creations, then the broad-phase optimization.
    Prepare,
    /// User inputs to Jolt.
    SyncToPhysics,
    /// Moves characters before the step; on paused ticks only teleports and holds; empty without
    /// the `character` feature. A system that writes `CharacterVelocity` before it takes effect in
    /// the same tick.
    Characters,
    /// The native step.
    Step,
    /// Native state back to the components.
    SyncFromPhysics,
    /// Writes the collision messages and the raw event batches.
    Events,
    /// The break pass of breakable joints.
    Breakables,
}

/// How many native steps have run. It increments only when a step actually runs: not on a paused
/// tick ([`PhysicsPaused`] or a paused `Time<Virtual>`), not on a tick whose timestep was rejected.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{JoltPlugin, JoltSettings, PhysicsStep};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?);
/// app.update();
/// assert_eq!(app.world().resource::<PhysicsStep>().get(), 0);
/// # Ok(())
/// # }
/// ```
#[derive(Resource, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PhysicsStep(pub(crate) u64);

impl PhysicsStep {
    /// The number of executed native steps since the plugin was built.
    pub fn get(&self) -> u64 {
        self.0
    }
}

/// Pauses the simulation while the fixed clock keeps running.
///
/// While `PhysicsPaused(true)`: `Prepare` still runs (despawned bodies are removed natively, new ones
/// created) and pose writes still reach Jolt; the step, the output sync, the events and the
/// breakable pass skip; [`PhysicsStep`] does not advance; persistent forces are not applied and
/// queued impulses are kept until a step runs; [`SleepBodies`](crate::SleepBodies) requests wait
/// for a tick that steps. A paused `Time<Virtual>` instead runs no fixed tick
/// at all, so nothing physics runs. The plugin initialises it to `false` and keeps a value inserted
/// before it.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::PhysicsPaused;
///
/// fn toggle(mut paused: ResMut<PhysicsPaused>) {
///     paused.0 = !paused.0;
/// }
/// # use bevy::ecs::system::RunSystemOnce;
/// # let mut world = World::new();
/// # world.insert_resource(PhysicsPaused(false));
/// # world.run_system_once(toggle).unwrap();
/// # assert!(world.resource::<PhysicsPaused>().0);
/// ```
#[derive(Resource, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PhysicsPaused(pub bool);

/// The collision steps per physics step, the break cap, the compound build latency and the leaf
/// creation budget, from the plugin's settings.
#[derive(Resource, Debug)]
pub(crate) struct StepConfig {
    pub(crate) substeps: u32,
    pub(crate) max_breaks_per_step: u32,
    pub(crate) compound_latency: NonZeroU32,
    pub(crate) creation_budget: Option<NonZeroU32>,
}

/// What the current tick does, decided by `Prepare`.
#[derive(Resource, Debug, Default)]
pub(crate) struct TickPlan {
    /// The tick steps: not paused, and the timestep and substeps are valid.
    pub(crate) steps: bool,
    /// The native step of this tick ran.
    pub(crate) executed: bool,
    /// The timestep in seconds.
    pub(crate) dt: f32,
    /// The collision steps.
    pub(crate) substeps: u32,
}

/// Run condition: this tick steps.
pub(crate) fn tick_steps(plan: Res<TickPlan>) -> bool {
    plan.steps
}

/// Run condition: this tick's native step ran.
pub(crate) fn step_executed(plan: Res<TickPlan>) -> bool {
    plan.executed
}
