//! `deferred_colliders`: five dynamic entities spawned without a collider on tick 1; at tick 20 their
//! colliders arrive in the order of a queue that every `Update` rotates. With 1 tick per update the
//! queue turned 19 times by then, with 7 ticks per update twice, so the arrival order (and the
//! archetype order the creation candidates are iterated in) differs between chunkings while the
//! creation order must not.

use bevy::prelude::*;
use oxijolt_bevy::{Collider, JoltEntities, PhysicsStep, PhysicsSystems, RigidBody, StableId};

use super::{GROUND, cube, row, spawn_ground};
use crate::determinism::record::{Label, Recording};
use crate::determinism::{Jobs, Report, Request};

const BODIES: u32 = 5;
const SPAWN_TICK: u64 = 1;
const COLLIDER_TICK: u64 = 20;

/// The creation order the plugin must give: `StableId(1)`, `StableId(2)`, then spawn order.
const CREATION_ORDER: [u32; 5] = [4, 3, 0, 1, 2];

/// Entities with both authoring components.
type Authored = (With<RigidBody>, With<Collider>);

/// The entities waiting for a collider, rotated left by one in every `Update`.
#[derive(Resource, Default)]
struct Queue(Vec<Entity>);

pub fn install(app: &mut App) {
    spawn_ground(app.world_mut());
    app.init_resource::<Queue>()
        .add_systems(Update, rotate)
        .add_systems(FixedUpdate, (spawn_bodies, insert_colliders))
        .add_systems(
            FixedPostUpdate,
            candidates_probe.before(PhysicsSystems::Prepare),
        );
}

fn rotate(mut queue: ResMut<Queue>) {
    if !queue.0.is_empty() {
        queue.0.rotate_left(1);
    }
}

fn spawn_bodies(mut commands: Commands, mut queue: ResMut<Queue>, step: Res<PhysicsStep>) {
    if step.get() + 1 != SPAWN_TICK {
        return;
    }
    for label in 0..BODIES {
        let mut entity = commands.spawn((
            RigidBody::Dynamic,
            Transform::from_xyz(2.0 * label as f32, 0.5, 0.0),
            Label(label),
        ));
        match label {
            3 => {
                entity.insert(StableId(2));
            }
            4 => {
                entity.insert(StableId(1));
            }
            _ => {}
        }
        queue.0.push(entity.id());
    }
}

fn insert_colliders(
    mut commands: Commands,
    queue: Res<Queue>,
    labels: Query<&Label>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    if step.get() + 1 != COLLIDER_TICK {
        return;
    }
    for &entity in &queue.0 {
        if let Ok(label) = labels.get(entity) {
            recording.meta.arrival.push(label.0);
        }
        commands.entity(entity).insert(cube());
    }
}

/// The bodies waiting for creation right before `Prepare`, in query iteration order.
fn candidates_probe(
    waiting: Query<(Entity, &Label), Authored>,
    bodies: JoltEntities,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let tick = step.get() + 1;
    if tick != COLLIDER_TICK {
        return;
    }
    let labels = waiting
        .iter()
        .filter(|&(entity, _)| bodies.body_of(entity).is_none())
        .map(|(_, label)| label.0)
        .collect();
    recording.meta.candidates.push((tick, labels));
}

pub fn expected(step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND];
    if step >= COLLIDER_TICK {
        labels.extend(0..BODIES);
    }
    labels
}

pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    let chunk1 = &row(rows, Jobs::Pool1, 1)?.meta;
    let chunk7 = &row(rows, Jobs::Pool1, 7)?.meta;
    if chunk1.arrival == chunk7.arrival {
        return Err(format!(
            "collider arrival {:?} is the same for both chunkings",
            chunk1.arrival
        ));
    }
    if chunk1.candidates == chunk7.candidates {
        return Err(format!(
            "candidates {:?} are the same for both chunkings",
            chunk1.candidates
        ));
    }
    let mut created: Vec<(u32, u32)> = chunk1
        .labels_at(COLLIDER_TICK)?
        .iter()
        .filter(|&&(label, _)| label != GROUND)
        .map(|&(label, raw)| (raw, label))
        .collect();
    created.sort_unstable();
    let order: Vec<u32> = created.into_iter().map(|(_, label)| label).collect();
    if order != CREATION_ORDER {
        return Err(format!(
            "creation order {order:?}, expected {CREATION_ORDER:?}"
        ));
    }
    Ok(())
}
