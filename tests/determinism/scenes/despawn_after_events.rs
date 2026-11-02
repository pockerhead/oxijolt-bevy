//! `despawn_after_events`: a system after `PhysicsSystems::Events` despawns one sphere at tick `t`;
//! at `t + 1` a `FixedUpdate` system despawns another and spawns a replacement. With 7 ticks per
//! update both despawns fall in one frame, with 1 tick per update in two, so the native removals
//! must happen in `Prepare` for the replacement to get the same id in both. The spheres report
//! collisions, so each despawn ends a sphere's ground contact with a tombstone.

use bevy::prelude::*;
use oxijolt_bevy::{Collider, CollisionEventsEnabled, PhysicsStep, PhysicsSystems, RigidBody};

use super::{GROUND, row, spawn_ground};
use crate::determinism::events::END;
use crate::determinism::record::{Label, ScenePost};
use crate::determinism::{Jobs, Report, Request};

const SPHERES: u32 = 12;
const REPLACEMENT: u32 = 20;

/// `(t, high, low)`: `high` goes after `Events` at tick `t`, `low` at tick `t + 1`.
const PAIRS: [(u64, u32, u32); 4] = [(3, 11, 0), (10, 10, 1), (17, 9, 2), (24, 8, 3)];

/// Bits of a body's raw id that hold its index (oxijolt 1.4: 23 index bits).
const INDEX_MASK: u32 = 0x7F_FFFF;

fn sphere(label: u32, at: Vec3) -> impl Bundle {
    (
        RigidBody::Dynamic,
        Collider::sphere(0.4).expect("valid sphere"),
        Transform::from_translation(at),
        Label(label),
        CollisionEventsEnabled,
    )
}

pub fn install(app: &mut App) {
    spawn_ground(app.world_mut());
    app.add_systems(FixedUpdate, (spawn_spheres, despawn_low_and_replace))
        .add_systems(
            FixedPostUpdate,
            despawn_high.after(PhysicsSystems::Events).in_set(ScenePost),
        );
}

fn spawn_spheres(mut commands: Commands, step: Res<PhysicsStep>) {
    if step.get() + 1 == 1 {
        for label in 0..SPHERES {
            commands.spawn(sphere(label, Vec3::new(1.5 * label as f32 - 8.0, 0.4, 0.0)));
        }
    }
}

fn despawn_with_label(commands: &mut Commands, labelled: &Query<(Entity, &Label)>, label: u32) {
    for (entity, l) in labelled {
        if l.0 == label {
            commands.entity(entity).despawn();
        }
    }
}

fn despawn_high(mut commands: Commands, labelled: Query<(Entity, &Label)>, step: Res<PhysicsStep>) {
    let tick = step.get();
    for (t, high, _) in PAIRS {
        if tick == t {
            despawn_with_label(&mut commands, &labelled, high);
        }
    }
}

fn despawn_low_and_replace(
    mut commands: Commands,
    labelled: Query<(Entity, &Label)>,
    step: Res<PhysicsStep>,
) {
    let tick = step.get() + 1;
    for (k, (t, _, low)) in (0u32..).zip(PAIRS) {
        if tick == t + 1 {
            despawn_with_label(&mut commands, &labelled, low);
            let at = Vec3::new(1.5 * k as f32 - 8.0, 0.4, 3.0);
            commands.spawn(sphere(REPLACEMENT + k, at));
        }
    }
}

pub fn expected(step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND];
    for label in 0..SPHERES {
        let gone = PAIRS
            .iter()
            .any(|&(t, high, low)| (label == high && step >= t) || (label == low && step > t));
        if !gone {
            labels.push(label);
        }
    }
    for (k, (t, _, _)) in (0u32..).zip(PAIRS) {
        if step > t {
            labels.push(REPLACEMENT + k);
        }
    }
    labels
}

pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    for (request, report) in rows {
        for (t, _, _) in PAIRS {
            let same = report.meta.frame_of(t)? == report.meta.frame_of(t + 1)?;
            if same != (request.chunk == 7) {
                return Err(format!(
                    "{}: ticks {t} and {} in the same frame: {same}",
                    request.encode(),
                    t + 1
                ));
            }
        }
    }
    let reference = row(rows, Jobs::Pool1, 1)?;
    let meta = &reference.meta;
    for (k, (t, high, low)) in (0u32..).zip(PAIRS) {
        let high_raw = meta
            .raw_of(t - 1, high)?
            .ok_or_else(|| format!("label {high} unmapped at {}", t - 1))?;
        if meta.raw_of(t, high)?.is_some() {
            return Err(format!("label {high} still mapped at {t}"));
        }
        let low_raw = meta
            .raw_of(t, low)?
            .ok_or_else(|| format!("label {low} unmapped at {t}"))?;
        let replacement = meta
            .raw_of(t + 1, REPLACEMENT + k)?
            .ok_or_else(|| format!("replacement {k} unmapped at {}", t + 1))?;
        if replacement & INDEX_MASK != high_raw & INDEX_MASK {
            return Err(format!(
                "replacement {k} has raw {replacement:08x}, not the index of {high_raw:08x}"
            ));
        }
        if high_raw & INDEX_MASK <= low_raw & INDEX_MASK {
            return Err(format!(
                "high {high_raw:08x} is not above low {low_raw:08x}"
            ));
        }
    }
    tombstones(reference)
}

/// Each scripted despawn ends its sphere's ground contact once, in the next tick, stamped with the
/// despawn's last step, with the `Removed` side on the despawned body and its entity's label.
fn tombstones(reference: &Report) -> Result<(), String> {
    let mut expected = Vec::new();
    for (t, high, low) in PAIRS {
        let raw = |step: u64, label: u32| {
            reference
                .meta
                .raw_of(step, label)?
                .ok_or_else(|| format!("label {label} unmapped at {step}"))
        };
        expected.push((t + 1, high, raw(t - 1, high)?));
        expected.push((t + 1, low, raw(t, low)?));
    }
    let mut seen = Vec::new();
    for tick in &reference.ticks {
        let ends = tick.events.iter().filter(|event| event.tag == END);
        for (index, end) in (0u32..).zip(ends) {
            let sides = end.sides();
            let Some(removed) = sides.iter().position(|&side| side == 1) else {
                continue;
            };
            if sides == [1, 1] {
                return Err(format!("tick {}: both sides removed: {end:?}", tick.step));
            }
            if end.step() + 1 != tick.step {
                return Err(format!(
                    "tick {}: removal end stamped {}",
                    tick.step,
                    end.step()
                ));
            }
            let labels = reference.meta.probe(tick.step, index, "end_labels")?;
            seen.push((tick.step, labels[removed] as u32, end.bodies()[removed]));
        }
    }
    seen.sort_unstable();
    expected.sort_unstable();
    if seen != expected {
        return Err(format!(
            "removal ends (tick, label, raw) {seen:?}, expected {expected:?}"
        ));
    }
    Ok(())
}
