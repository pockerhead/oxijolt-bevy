//! `parallel_spawners`: two unordered `FixedUpdate` systems spawn three spheres each on ticks 1-5,
//! so `Entity` allocation interleaves across threads while creation order must not.

use bevy::prelude::*;
use oxijolt_bevy::{Collider, PhysicsStep, RigidBody};

use super::{GROUND, spawn_ground};
use crate::determinism::record::Label;
use crate::determinism::{Jobs, Report, Request};

const LAST_SPAWN_TICK: u64 = 5;
const PER_TICK: u32 = 3;

fn label(producer: u32, tick: u64, i: u32) -> u32 {
    100 * producer + 10 * tick as u32 + i
}

pub fn install(app: &mut App) {
    spawn_ground(app.world_mut());
    app.add_systems(FixedUpdate, (producer_a, producer_b));
}

fn produce(commands: &mut Commands, producer: u32, step: &PhysicsStep) {
    let tick = step.get() + 1;
    if tick > LAST_SPAWN_TICK {
        return;
    }
    for i in 0..PER_TICK {
        let l = label(producer, tick, i);
        let at = Vec3::new(
            1.2 * tick as f32,
            0.4 + 0.3 * i as f32,
            5.0 * (producer - 1) as f32 + 1.2 * i as f32,
        );
        commands.spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.4).expect("valid sphere"),
            Transform::from_translation(at),
            Label(l),
        ));
    }
}

fn producer_a(mut commands: Commands, step: Res<PhysicsStep>) {
    produce(&mut commands, 1, &step);
}

fn producer_b(mut commands: Commands, step: Res<PhysicsStep>) {
    produce(&mut commands, 2, &step);
}

pub fn expected(step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND];
    for tick in 1..=step.min(LAST_SPAWN_TICK) {
        for producer in [1, 2] {
            labels.extend((0..PER_TICK).map(|i| label(producer, tick, i)));
        }
    }
    labels
}

pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    for (request, report) in rows {
        // The producers interleave only on a pool of two threads or more; the `bevy1` rows have
        // one thread by design and are compared against rows that interleave.
        let minimum = if request.jobs == Jobs::Bevy1 { 1 } else { 2 };
        let threads = report.meta.pool_threads;
        if threads != request.jobs.compute_threads() || threads < minimum {
            return Err(format!(
                "{}: compute pool of {} threads",
                request.encode(),
                report.meta.pool_threads
            ));
        }
    }
    Ok(())
}
