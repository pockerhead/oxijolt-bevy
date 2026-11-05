//! The law-4 corpus: what each scene spawns and drives, the labels it expects mapped after every
//! tick, and the power witnesses the parent checks after the equality verdict.

mod body_budget;
mod box_stack;
mod breakable_tower;
#[cfg(feature = "character")]
mod characters;
mod compounds;
mod deferred_colliders;
mod despawn_after_events;
mod forces_and_impulses;
mod hulls;
mod inline_compounds;
mod joints;
mod kinematic_and_teleport;
mod live_properties;
mod moving_compounds;
mod parallel_spawners;
mod queries;
mod sleep_set;
mod sleeper_inputs;

use std::num::NonZeroU32;

use bevy::prelude::*;
use oxijolt::CollisionLayers;
use oxijolt_bevy::{Collider, JoltSettings, RigidBody};

use super::record::Label;
use super::{Diag, Jobs, Report, Request, Scene};

/// The label of every scene's static ground.
pub const GROUND: u32 = 999;

/// Spawns the scene's entities and adds its systems.
pub fn install(app: &mut App, request: &Request) {
    match request.scene {
        Scene::BoxStack => box_stack::install(app, request.perturb),
        Scene::ParallelSpawners => parallel_spawners::install(app),
        Scene::DespawnAfterEvents => despawn_after_events::install(app),
        Scene::KinematicAndTeleport => kinematic_and_teleport::install(app),
        Scene::ForcesAndImpulses => forces_and_impulses::install(app),
        Scene::DeferredColliders => deferred_colliders::install(app),
        Scene::LiveProperties => live_properties::install(app),
        Scene::Joints => joints::install(app),
        Scene::BreakableTower => breakable_tower::install(app),
        Scene::Compounds => compounds::install(app, request),
        Scene::MovingCompounds => moving_compounds::install(app),
        Scene::Hulls => hulls::install(app, request),
        Scene::Queries => queries::install(app),
        Scene::InlineCompounds => inline_compounds::install(app, request),
        Scene::BodyBudget => body_budget::install(app, request),
        Scene::SleeperInputs => sleeper_inputs::install(app, request.perturb),
        Scene::SleepSet => sleep_set::install(app),
        #[cfg(feature = "character")]
        Scene::Characters => characters::install(app, request),
    }
}

/// The labels that must be mapped to a live body after `step`, sorted.
pub fn expected_labels(scene: Scene, step: u64) -> Vec<u32> {
    let mut labels = match scene {
        Scene::BoxStack => box_stack::expected(step),
        Scene::ParallelSpawners => parallel_spawners::expected(step),
        Scene::DespawnAfterEvents => despawn_after_events::expected(step),
        Scene::KinematicAndTeleport => kinematic_and_teleport::expected(step),
        Scene::ForcesAndImpulses => forces_and_impulses::expected(step),
        Scene::DeferredColliders => deferred_colliders::expected(step),
        Scene::LiveProperties => live_properties::expected(step),
        Scene::Joints => joints::expected(step),
        Scene::BreakableTower => breakable_tower::expected(step),
        Scene::Compounds => compounds::expected(step),
        Scene::MovingCompounds => moving_compounds::expected(step),
        Scene::Hulls => hulls::expected(step),
        Scene::Queries => queries::expected(step),
        Scene::InlineCompounds => inline_compounds::expected(step),
        Scene::BodyBudget => body_budget::expected(step),
        Scene::SleeperInputs => sleeper_inputs::expected(step),
        Scene::SleepSet => sleep_set::expected(step),
        #[cfg(feature = "character")]
        Scene::Characters => characters::expected(step),
    };
    labels.sort_unstable();
    labels
}

/// The labels that must be mapped to a live joint after `step`, sorted.
pub fn expected_joint_labels(scene: Scene, step: u64) -> Vec<u32> {
    match scene {
        Scene::Joints => joints::expected_joints(step),
        Scene::BreakableTower => breakable_tower::expected_joints(step),
        Scene::Compounds => compounds::expected_joints(step),
        _ => Vec::new(),
    }
}

/// The diagnostics a valid run of `scene` reports: none, except the orphans it scripts.
pub fn expected_diag(scene: Scene) -> Diag {
    Diag {
        joint_orphaned: if scene == Scene::Joints {
            joints::ORPHANS
        } else {
            0
        },
        ..Diag::default()
    }
}

/// The fixed ticks of a scene that do not step (`PhysicsPaused`).
pub fn paused_ticks(scene: Scene) -> u64 {
    match scene {
        Scene::SleeperInputs => sleeper_inputs::PAUSED_TICKS,
        Scene::SleepSet => sleep_set::PAUSED_TICKS,
        _ => 0,
    }
}

/// The layer table a scene sets through `JoltSettings::with_layers`, `None` for the default.
pub fn layers(scene: Scene) -> Option<CollisionLayers> {
    (scene == Scene::LiveProperties).then(live_properties::layers)
}

/// The break cap a scene sets through `JoltSettings::with_max_breaks_per_step`, `None` for the
/// default.
pub fn max_breaks_per_step(scene: Scene) -> Option<u32> {
    (scene == Scene::BreakableTower).then_some(breakable_tower::CAP)
}

/// The compound build latency a scene sets through `JoltSettings::with_compound_latency`, `None`
/// for the default.
pub fn compound_latency(scene: Scene) -> Option<NonZeroU32> {
    match scene {
        Scene::Compounds => Some(compounds::latency()),
        Scene::MovingCompounds => Some(moving_compounds::latency()),
        Scene::Hulls => Some(hulls::latency()),
        Scene::Queries => Some(queries::latency()),
        Scene::InlineCompounds => Some(inline_compounds::latency()),
        _ => None,
    }
}

/// The creation budget a scene sets through `JoltSettings::with_creation_budget`, `None` for the
/// default (no budget).
pub fn creation_budget(scene: Scene) -> Option<NonZeroU32> {
    (scene == Scene::BodyBudget).then(body_budget::budget)
}

/// The broad-phase optimize policy a scene sets: `settings` with the scene's interval and
/// threshold, unchanged for the default policy.
pub fn optimize_policy(scene: Scene, settings: JoltSettings) -> JoltSettings {
    if scene == Scene::BodyBudget {
        settings
            .with_broad_phase_optimize_interval(body_budget::interval())
            .with_broad_phase_optimize_after_bodies(body_budget::threshold())
    } else {
        settings
    }
}

/// The scene's power witnesses over the compared rows of one substeps group; `rows[0]` is the
/// reference.
pub fn witnesses(scene: Scene, rows: &[(Request, Report)]) -> Result<(), String> {
    let substeps = rows.first().ok_or("no rows")?.0.substeps;
    if let Some((request, _)) = rows.iter().find(|(r, _)| r.substeps != substeps) {
        return Err(format!(
            "GATE broken: mixed substeps groups ({} in a group of {substeps})",
            request.encode()
        ));
    }
    match scene {
        Scene::BoxStack => box_stack::witnesses(rows),
        Scene::ParallelSpawners => parallel_spawners::witnesses(rows),
        Scene::DespawnAfterEvents => despawn_after_events::witnesses(rows),
        Scene::KinematicAndTeleport => kinematic_and_teleport::witnesses(rows),
        Scene::ForcesAndImpulses => forces_and_impulses::witnesses(rows),
        Scene::DeferredColliders => deferred_colliders::witnesses(rows),
        Scene::LiveProperties => live_properties::witnesses(rows),
        Scene::Joints => joints::witnesses(rows),
        Scene::BreakableTower => breakable_tower::witnesses(rows),
        Scene::Compounds => compounds::witnesses(rows),
        Scene::MovingCompounds => moving_compounds::witnesses(rows),
        Scene::Hulls => hulls::witnesses(rows),
        Scene::Queries => queries::witnesses(rows),
        Scene::InlineCompounds => inline_compounds::witnesses(rows),
        Scene::BodyBudget => body_budget::witnesses(rows),
        Scene::SleeperInputs => sleeper_inputs::witnesses(rows),
        Scene::SleepSet => sleep_set::witnesses(rows),
        #[cfg(feature = "character")]
        Scene::Characters => characters::witnesses(rows),
    }
}

/// The public number count of a hit of query probe `probe`, `None` for a probe the query scene
/// does not run.
pub fn query_probe_arity(probe: u8) -> Option<usize> {
    queries::PROBES.get(usize::from(probe)).copied()
}

/// The report of the row with `jobs` and `chunk`, without interpolation.
fn row(rows: &[(Request, Report)], jobs: Jobs, chunk: u32) -> Result<&Report, String> {
    rows.iter()
        .find(|(request, _)| request.jobs == jobs && request.chunk == chunk && !request.interpolate)
        .map(|(_, report)| report)
        .ok_or_else(|| format!("no row {} chunk {chunk}", jobs.name()))
}

/// A static ground slab whose top face is at y = 0.
fn spawn_ground(world: &mut World) -> Entity {
    world
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(40.0, 0.5, 40.0)).expect("valid ground"),
            Transform::from_xyz(0.0, -0.5, 0.0),
            Label(GROUND),
        ))
        .id()
}

/// A cube of half extent 0.5 m.
fn cube() -> Collider {
    Collider::cuboid(Vec3::splat(0.5)).expect("valid cube")
}
