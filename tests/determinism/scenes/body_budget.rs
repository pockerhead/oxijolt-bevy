//! `body_budget`: the creation budget and the broad-phase optimize policy (budget 16, interval 2,
//! threshold 14). At tick 3, 60 dynamic boxes, dropped onto the ground, arrive on pre-spawned empty
//! entities handed out in a row-dependent order, half with a `StableId`: they drain 16/16/16/12,
//! the threshold optimizes on the first three drain ticks and not on the fourth. At ticks 20, 21
//! and 22 one static box each: the interval optimizes, skips (dirt kept) and optimizes. At tick 40,
//! 30 boxes are despawned and 24 new ones (12 with a `StableId`) arrive: 16, then 8. The deferred
//! count and the optimize counter are part of every tick's digest.

use std::collections::VecDeque;
use std::num::NonZeroU32;

use bevy::prelude::*;
use oxijolt_bevy::{PhysicsStep, RigidBody, StableId};

use super::{GROUND, cube, spawn_ground};
use crate::determinism::record::Label;
use crate::determinism::{Report, Request};

/// Leaf creations admitted per `Prepare`.
pub const BUDGET: u32 = 16;
/// `Prepare`s between optimizations of dirty statics.
pub const INTERVAL: u32 = 2;
/// Native creations in one `Prepare` that optimize.
pub const THRESHOLD: u32 = 14;

const BURST_A_TICK: u64 = 3;
const BURST_A: u32 = 60;
const STATIC_TICKS: [u64; 3] = [20, 21, 22];
const STATIC_LABEL: u32 = 200;
const BURST_B_TICK: u64 = 40;
const BURST_B_LABEL: u32 = 100;
const BURST_B: u32 = 24;
/// Burst A labels at and above this one are despawned at [`BURST_B_TICK`].
const DESPAWN_FROM: u32 = 30;
/// The height the burst boxes are dropped from onto the ground (top at y = 0), so they move.
const DROP_HEIGHT: f32 = 1.5;
/// Empty entities spawned before the slots of a reversed row.
const SLOT_GAP: u32 = 1000;

pub fn budget() -> NonZeroU32 {
    NonZeroU32::new(BUDGET).expect("nonzero")
}

pub fn interval() -> NonZeroU32 {
    NonZeroU32::new(INTERVAL).expect("nonzero")
}

pub fn threshold() -> NonZeroU32 {
    NonZeroU32::new(THRESHOLD).expect("nonzero")
}

/// The `StableId` of a burst label, if it has one: odd labels of burst A, even ones of burst B,
/// numbered against the label order.
fn stable(label: u32) -> Option<u64> {
    if label < BURST_A {
        (!label.is_multiple_of(2)).then(|| 1000 + u64::from(BURST_A - label))
    } else {
        let j = label - BURST_B_LABEL;
        j.is_multiple_of(2).then(|| 2000 + u64::from(BURST_B - j))
    }
}

/// The admission order of a burst: `StableId` labels by id, then the others in spawn (label)
/// order.
fn admission(labels: impl Iterator<Item = u32>) -> Vec<u32> {
    let mut keyed: Vec<(u8, u64, u32)> = labels
        .map(|label| match stable(label) {
            Some(id) => (0, id, label),
            None => (1, u64::from(label), label),
        })
        .collect();
    keyed.sort_unstable();
    keyed.into_iter().map(|(_, _, label)| label).collect()
}

/// The pre-spawned entities, in the order the bursts take them.
#[derive(Resource)]
struct Slots(VecDeque<Entity>);

pub fn install(app: &mut App, request: &Request) {
    let world = app.world_mut();
    spawn_ground(world);
    // A row-dependent hand-out: odd offsets take the slots in reverse, so the `Entity` order of the
    // bursts differs between rows while their spawn order does not. Their slots start after a gap
    // wider than the offset range, so no label has the same entity bits in two rows.
    let reverse = !request.offset.is_multiple_of(2);
    if reverse {
        for _ in 0..SLOT_GAP {
            world.spawn_empty();
        }
    }
    let mut slots: VecDeque<Entity> = (0..BURST_A + BURST_B)
        .map(|_| world.spawn_empty().id())
        .collect();
    if reverse {
        slots.make_contiguous().reverse();
    }
    app.insert_resource(Slots(slots))
        .add_systems(FixedUpdate, script);
}

fn burst_box(label: u32, at: Vec3) -> impl Bundle {
    (
        RigidBody::Dynamic,
        cube(),
        Transform::from_translation(at),
        Label(label),
    )
}

fn script(
    mut commands: Commands,
    mut slots: ResMut<Slots>,
    labelled: Query<(Entity, &Label)>,
    step: Res<PhysicsStep>,
) {
    let tick = step.get() + 1;
    let mut take = |commands: &mut Commands, label: u32, at: Vec3| {
        let entity = slots.0.pop_front().expect("GATE broken: out of slots");
        let mut entity = commands.entity(entity);
        entity.insert(burst_box(label, at));
        if let Some(id) = stable(label) {
            entity.insert(StableId(id));
        }
    };
    if tick == BURST_A_TICK {
        for i in 0..BURST_A {
            let at = Vec3::new(
                -14.0 + 4.0 * (i % 8) as f32,
                DROP_HEIGHT,
                -14.0 + 4.0 * (i / 8) as f32,
            );
            take(&mut commands, i, at);
        }
    }
    if let Some(k) = STATIC_TICKS.iter().position(|&t| t == tick) {
        commands.spawn((
            RigidBody::Static,
            cube(),
            Transform::from_xyz(-30.0, 0.5, -10.0 + 4.0 * k as f32),
            Label(STATIC_LABEL + k as u32),
        ));
    }
    if tick == BURST_B_TICK {
        for (entity, label) in &labelled {
            if (DESPAWN_FROM..BURST_A).contains(&label.0) {
                commands.entity(entity).despawn();
            }
        }
        for j in 0..BURST_B {
            let at = Vec3::new(
                -14.0 + 4.0 * (j % 8) as f32,
                DROP_HEIGHT,
                20.0 + 4.0 * (j / 8) as f32,
            );
            take(&mut commands, BURST_B_LABEL + j, at);
        }
    }
}

/// How many labels of a burst of `total`, [`BUDGET`] per `Prepare` from `start`, exist after `step`.
fn drained(step: u64, start: u64, total: u32) -> usize {
    if step < start {
        return 0;
    }
    let prepares = step - start + 1;
    usize::try_from((prepares * u64::from(BUDGET)).min(u64::from(total))).expect("small")
}

pub fn expected(step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND];
    let a = admission(0..BURST_A);
    labels.extend(
        a[..drained(step, BURST_A_TICK, BURST_A)]
            .iter()
            .filter(|&&label| step < BURST_B_TICK || label < DESPAWN_FROM),
    );
    let b = admission(BURST_B_LABEL..BURST_B_LABEL + BURST_B);
    labels.extend(&b[..drained(step, BURST_B_TICK, BURST_B)]);
    for (k, &at) in (0u32..).zip(&STATIC_TICKS) {
        if step >= at {
            labels.push(STATIC_LABEL + k);
        }
    }
    labels
}

/// The burst labels newly mapped after `step`, from the reference's label records.
fn created_at(report: &Report, step: u64) -> Result<usize, String> {
    let now = report.meta.labels_at(step)?;
    let before = report.meta.labels_at(step - 1)?;
    Ok(now
        .iter()
        .filter(|(label, _)| {
            *label < STATIC_LABEL && !before.iter().any(|(other, _)| other == label)
        })
        .count())
}

pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    let reference = &rows.first().ok_or("no rows")?.1;
    let tick = |step: u64| {
        usize::try_from(step - 1)
            .ok()
            .and_then(|i| reference.ticks.get(i))
            .ok_or_else(|| format!("no tick {step}"))
    };
    let optimized = |step: u64| -> Result<bool, String> {
        Ok(tick(step)?.optimizations > tick(step - 1)?.optimizations)
    };
    let waiting = reference.ticks.iter().filter(|t| t.deferred > 0).count();
    if waiting < 3 {
        return Err(format!("requests waited on {waiting} ticks"));
    }
    // (step, burst creations, optimized): the threshold on full drain ticks, not on the short
    // ones; the interval on the static ticks.
    let schedule = [
        (3, 16, true),
        (4, 16, true),
        (5, 16, true),
        (6, 12, false),
        (40, 16, true),
        (41, 8, false),
    ];
    for (step, count, optimizes) in schedule {
        let seen = (created_at(reference, step)?, optimized(step)?);
        if seen != (count, optimizes) {
            return Err(format!(
                "tick {step}: {seen:?} (creations, optimized), expected {:?}",
                (count, optimizes)
            ));
        }
    }
    let statics: Vec<bool> = STATIC_TICKS
        .iter()
        .map(|&step| optimized(step))
        .collect::<Result<_, _>>()?;
    if statics != [true, false, true] {
        return Err(format!("static ticks optimized {statics:?}"));
    }
    if tick(BURST_A_TICK)?.deferred != u64::from(BURST_A - BUDGET) {
        return Err(format!(
            "deferred after the burst: {}",
            tick(BURST_A_TICK)?.deferred
        ));
    }
    Ok(())
}
