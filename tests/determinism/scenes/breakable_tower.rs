//! `breakable_tower`: a 2 x 2 x 10 tower of 0.5 m blocks held only by breakable fixed welds (to
//! the ground, between floors and around each floor), with gaps above the speculative contact
//! distance so no block touches another. A heavy block falls onto its top; the impact breaks welds
//! and the tower collapses under the break cap. Limits come from stated static margins, as a game
//! computes them; the plugin only compares.
//!
//! Cost, measured on one machine, debug profile: the whole law-4 test took 13.6 s before this scene
//! and the substeps-2 group and 36.3 s after, so the 2 x 2 x 10 tower stays (no single-column
//! fallback).

use bevy::prelude::*;
use oxijolt::{FixedConstraintSettings, RVec3, Real};
use oxijolt_bevy::{BreakableJoint, Collider, FixedJoint, Mass, RigidBody};

use super::{GROUND, spawn_ground};
use crate::determinism::events::{ADDED, BROKEN};
use crate::determinism::record::Label;
use crate::determinism::{Report, Request};

const X: oxijolt::Vec3 = oxijolt::Vec3::new(1.0, 0.0, 0.0);
const Y: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 1.0, 0.0);

/// Floors of the tower.
const FLOORS: u32 = 10;
/// Columns per floor, in the order (x-, z-), (x+, z-), (x-, z+), (x+, z+).
const COLUMNS: u32 = 4;
/// Block labels: `column + COLUMNS * floor`, so `0..BLOCKS`.
const BLOCKS: u32 = FLOORS * COLUMNS;
/// The falling load's label.
const LOAD: u32 = 50;
/// Joint labels: `100..JOINTS_END`.
const JOINTS_END: u32 = 100 + COLUMNS * FLOORS * 2;

/// Half extent of a block, m.
const HALF: f32 = 0.25;
/// Mass of a block at Jolt's default density (1000 kg/m³), kg.
const BLOCK_MASS: f32 = 1000.0 * 0.5 * 0.5 * 0.5;
/// Gap between neighbouring blocks and between the ground and the first floor, m: above the
/// speculative contact distance (0.02 m), so every load goes through the welds.
const GAP: f32 = 0.05;
/// Distance between neighbouring block centres, m.
const PITCH: f32 = 2.0 * HALF + GAP;
/// Gravity, m/s².
const G: f32 = 9.81;
/// Each weld's force limit is this many times the static weight it carries; its torque limit is
/// that force times `LEVER`.
const MARGIN: f32 = 3.0;
/// Lever of the torque limits, m: half a block.
const LEVER: f32 = HALF;
/// Consecutive over-limit samples before a weld breaks.
const CONFIRM_STEPS: u16 = 2;
/// The scene's break cap per step.
pub const CAP: u32 = 4;

/// Half extent of the load cube, m, and its mass, kg.
const LOAD_HALF: f32 = 0.5;
const LOAD_MASS: f32 = 20_000.0;
/// Height of the load's centre at spawn, m: about 12 m above the tower's top.
const LOAD_HEIGHT: f32 = 18.0;

/// Measured first tick with a raw `Added` contact between the load and a block, at substeps 1 and
/// 2, debug profile (12 m of free fall: about 100 ticks at 64 Hz). Other profiles must land within
/// `LANDING_SLACK` ticks of it.
const LANDING_TICK_DEBUG: [u64; 2] = [102, 102];
const LANDING_SLACK: u64 = 2;
/// Stated minimum of breaks over the run: the impact breaks the top and the collapse goes on
/// (measured 79 / 69 of the 80 welds at substeps 1 / 2, debug profile, first break at tick 104).
const MIN_BREAKS: usize = 20;

fn p(v: Vec3) -> RVec3 {
    RVec3::new(v.x as Real, v.y as Real, v.z as Real)
}

/// The centre of the block of `column` on `floor`.
fn centre(column: u32, floor: u32) -> Vec3 {
    let side = |bit: u32| if column & bit == 0 { -0.5 } else { 0.5 } * PITCH;
    Vec3::new(side(1), GAP + HALF + floor as f32 * PITCH, side(2))
}

/// A breakable weld at `at` whose force limit is `MARGIN` times `carried` blocks' weight.
fn weld(world: &mut World, label: u32, a: Entity, b: Entity, at: Vec3, carried: u32) {
    let max_force = MARGIN * carried as f32 * BLOCK_MASS * G;
    let breakable = BreakableJoint {
        max_force,
        max_torque: max_force * LEVER,
        confirm_steps: CONFIRM_STEPS,
    };
    let settings = FixedConstraintSettings::new(p(at), X, Y);
    world.spawn((FixedJoint::new(a, b, settings), breakable, Label(label)));
}

pub fn install(app: &mut App) {
    let world = app.world_mut();
    let ground = spawn_ground(world);
    let mut blocks = Vec::new();
    for floor in 0..FLOORS {
        for column in 0..COLUMNS {
            let block = world
                .spawn((
                    RigidBody::Dynamic,
                    Collider::cuboid(Vec3::splat(HALF)).expect("valid block"),
                    Transform::from_translation(centre(column, floor)),
                    Label(column + COLUMNS * floor),
                ))
                .id();
            blocks.push(block);
        }
    }
    let mut label = 100;
    for floor in 0..FLOORS {
        let carried = FLOORS - floor;
        for column in 0..COLUMNS {
            let block = blocks[(column + COLUMNS * floor) as usize];
            let below_at = centre(column, floor) - Vec3::Y * (HALF + GAP / 2.0);
            let below = if floor == 0 {
                ground
            } else {
                blocks[(column + COLUMNS * (floor - 1)) as usize]
            };
            weld(world, label, below, block, below_at, carried);
            label += 1;
        }
        // The floor's ring: x- to x+ at both z, z- to z+ at both x.
        for (a, b) in [(0, 1), (2, 3), (0, 2), (1, 3)] {
            let at = (centre(a, floor) + centre(b, floor)) / 2.0;
            let (a, b) = (
                blocks[(a + COLUMNS * floor) as usize],
                blocks[(b + COLUMNS * floor) as usize],
            );
            weld(world, label, a, b, at, 1);
            label += 1;
        }
    }
    assert_eq!(label, JOINTS_END, "GATE broken: joint labels");
    world.spawn((
        RigidBody::Dynamic,
        Collider::cuboid(Vec3::splat(LOAD_HALF)).expect("valid load"),
        Mass(LOAD_MASS),
        Transform::from_xyz(0.0, LOAD_HEIGHT, 0.0),
        Label(LOAD),
    ));
}

pub fn expected(_step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND, LOAD];
    labels.extend(0..BLOCKS);
    labels
}

/// Every weld stays mapped: a broken weld is disabled, not removed.
pub fn expected_joints(_step: u64) -> Vec<u32> {
    (100..JOINTS_END).collect()
}

/// Witnesses over one substeps group: the load lands at the measured tick, nothing breaks before
/// it, at least `MIN_BREAKS` welds break after it, no step breaks more than `CAP` and some step
/// reaches it, and every broken weld reads as natively disabled from its break on.
pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    let (request, reference) = &rows[0];
    let substeps = request.substeps;
    let load_raw = reference
        .meta
        .raw_of(1, LOAD)?
        .ok_or("the load is not mapped at step 1")?;
    let landing = reference
        .ticks
        .iter()
        .find(|tick| {
            tick.events
                .iter()
                .any(|e| e.tag == ADDED && e.bodies().contains(&load_raw))
        })
        .map(|tick| tick.step)
        .ok_or("the load never lands")?;
    let expected_landing = LANDING_TICK_DEBUG[substeps as usize - 1];
    let slack = if cfg!(debug_assertions) {
        0
    } else {
        LANDING_SLACK
    };
    if landing.abs_diff(expected_landing) > slack {
        return Err(format!(
            "substeps {substeps}: the load lands at tick {landing}, measured {expected_landing}"
        ));
    }
    let mut total = 0;
    let mut at_cap = false;
    let mut broken_raws = Vec::new();
    for tick in &reference.ticks {
        let breaks: Vec<_> = tick.events.iter().filter(|e| e.tag == BROKEN).collect();
        if !breaks.is_empty() && tick.step < landing {
            return Err(format!(
                "substeps {substeps}: {} breaks at tick {} before the landing at {landing}",
                breaks.len(),
                tick.step
            ));
        }
        if breaks.len() > CAP as usize {
            return Err(format!(
                "substeps {substeps}: {} breaks at tick {}, cap {CAP}",
                breaks.len(),
                tick.step
            ));
        }
        at_cap |= breaks.len() == CAP as usize;
        for event in &breaks {
            let (step, force, torque) = event.broken();
            let unmapped = event.words[..3].contains(&u64::MAX);
            if unmapped || step != tick.step || !(force.is_finite() && torque.is_finite()) {
                return Err(format!(
                    "substeps {substeps}: break at tick {} reads {:x?}",
                    tick.step, event.words
                ));
            }
            broken_raws.push(event.words[0] as u32);
        }
        total += breaks.len();
        for joint in &tick.joints {
            if broken_raws.contains(&joint.raw) && joint.enabled {
                return Err(format!(
                    "substeps {substeps}: broken weld {:08x} enabled at tick {}",
                    joint.raw, tick.step
                ));
            }
        }
    }
    if total < MIN_BREAKS || !at_cap {
        return Err(format!(
            "substeps {substeps}: {total} breaks (minimum {MIN_BREAKS}), cap reached: {at_cap}"
        ));
    }
    Ok(())
}
