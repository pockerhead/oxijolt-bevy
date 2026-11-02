//! The solver-override half of `Prepare`: per-joint priority and step overrides, live.

use std::collections::BTreeMap;

use bevy::ecs::entity::Entity;
use bevy::ecs::query::{Or, QueryState, With, Without};
use bevy::ecs::world::World;
use bevy::log::error;
use oxijolt::AnyConstraintId;

use crate::engine::SolverValues;
use crate::joint_ownership::{JointHandle, JointSolverSync};
use crate::joint_solver::JointSolverOverrides;
use crate::resource::JoltWorld;

/// Live joints with overrides or with overrides applied before.
pub(crate) type SolverJoints = QueryState<
    (
        Entity,
        Option<&'static JointSolverOverrides>,
        Option<&'static JointSolverSync>,
        &'static JointHandle,
    ),
    Or<(With<JointSolverOverrides>, With<JointSolverSync>)>,
>;

/// Caches of entities that no longer hold a native joint.
pub(crate) type StaleSolverJoints =
    QueryState<Entity, (With<JointSolverSync>, Without<JointHandle>)>;

/// The values `overrides` asks for on top of `baseline`.
fn wanted(baseline: SolverValues, overrides: Option<&JointSolverOverrides>) -> SolverValues {
    let Some(overrides) = overrides else {
        return baseline;
    };
    SolverValues {
        priority: overrides.priority.unwrap_or(baseline.priority),
        velocity: overrides
            .velocity_steps_override
            .unwrap_or(baseline.velocity),
        position: overrides
            .position_steps_override
            .unwrap_or(baseline.position),
    }
}

/// Applies `JointSolverOverrides` to live owned joints, in ascending raw id order. The creation
/// values of a native joint are read before the plugin's first write to it, and are restored when
/// a field goes back to `None` or the component is removed. A failed native write keeps the old
/// cache, so it is tried again at the next `Prepare`.
pub(crate) fn sync_joint_solver(
    world: &mut World,
    joints: &mut SolverJoints,
    stale: &mut StaleSolverJoints,
) {
    let mut changes: Vec<(AnyConstraintId, SolverValues)> = Vec::new();
    // Per entity: its cache before the writes, and whether it is new.
    let mut caches: Vec<(Entity, JointSolverSync, bool)> = Vec::new();
    let gone: Vec<Entity>;
    {
        let world: &World = world;
        let engine = world.resource::<JoltWorld>().engine();
        for (entity, overrides, cache, handle) in joints.iter(world) {
            let id = handle.0;
            if engine.owner_of_joint(id) != Some(entity.to_bits()) {
                continue;
            }
            let (cache, fresh) = match cache.filter(|cache| cache.joint == id) {
                Some(cache) => (*cache, false),
                None => {
                    let Some(baseline) = engine.solver_values(id) else {
                        continue;
                    };
                    let cache = JointSolverSync {
                        joint: id,
                        baseline,
                        applied: baseline,
                    };
                    (cache, true)
                }
            };
            let target = wanted(cache.baseline, overrides);
            if target != cache.applied {
                changes.push((id, target));
            }
            caches.push((entity, cache, fresh));
        }
        gone = stale.iter(world).collect();
    }

    let results: BTreeMap<u32, _> = if changes.is_empty() {
        BTreeMap::new()
    } else {
        world
            .resource_mut::<JoltWorld>()
            .engine_mut()
            .apply_solver(changes)
            .into_iter()
            .map(|(id, result)| (id.to_raw(), result))
            .collect()
    };
    for (entity, mut cache, fresh) in caches {
        let written = results.get(&cache.joint.to_raw());
        match written {
            Some(Ok(now)) => cache.applied = *now,
            Some(Err(err)) => error!(
                "solver overrides of joint {:?} of {entity} failed: {err}",
                cache.joint
            ),
            None => {}
        }
        let Ok(mut entity_mut) = world.get_entity_mut(entity) else {
            continue;
        };
        if entity_mut.get::<JointSolverOverrides>().is_none() && cache.applied == cache.baseline {
            // Nothing asked for and nothing left to restore.
            entity_mut.remove::<JointSolverSync>();
        } else if fresh || matches!(written, Some(Ok(_))) {
            entity_mut.insert(cache);
        }
    }
    for entity in gone {
        if let Ok(mut entity) = world.get_entity_mut(entity) {
            entity.remove::<JointSolverSync>();
        }
    }
}
