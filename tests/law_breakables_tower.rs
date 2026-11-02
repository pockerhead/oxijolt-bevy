//! Law 10, structure rows: a welded tower with limits from a stated static margin stands without a
//! break, and a beam on two welded supports breaks a surviving weld within a stated window once one
//! support is gone. Thresholds come from the test, as a game computes them; both rows run at
//! substeps 1 and 2 and record their measured numbers (debug profile).

mod breakables_support;
mod support;

use bevy::prelude::*;
use oxijolt::FixedConstraintSettings;
use oxijolt_bevy::{FixedJoint, JointOrphaned, JointSolverOverrides, RigidBody};

use breakables_support::{
    G, SUBSTEPS, X, Y, app as new_app, broken, cube, fixed_impulse, limits, point, tick,
};
use support::{DT, collected};

/// Half extent of every block, m: 0.5 m cubes.
const HALF: f32 = 0.25;
/// Mass of every block at Jolt's default density (1000 kg/m³), kg.
const BLOCK_MASS: f32 = 1000.0 * 0.5 * 0.5 * 0.5;
/// Gap between welded blocks, m: above the speculative contact distance (0.02 m), so the blocks
/// never touch and every load goes through the welds.
const GAP: f32 = 0.05;
/// Distance between the centres of neighbouring blocks, m.
const PITCH: f32 = 2.0 * HALF + GAP;
/// Static margin of the tower welds: each limit is this many times its static load.
const MARGIN: f32 = 3.0;
/// The window both rows watch: 5 s at 64 Hz.
const WINDOW: u32 = 320;
/// Load-bearing welds get more solver iterations.
const LOAD_BEARING: JointSolverOverrides = JointSolverOverrides {
    priority: Some(1),
    velocity_steps_override: Some(20),
    position_steps_override: Some(4),
};

/// Floors of the tower.
const FLOORS: usize = 12;
/// Measured peak `max(force / max_force, torque / max_torque)` of the standing tower over the
/// window, debug profile, at substeps 1 and 2.
const TOWER_PEAK_SEVERITY_DEBUG: [f32; 2] = [0.490, 0.466];
/// Measured largest displacement of any tower block over the window, m, debug profile.
const TOWER_MAX_DISPLACEMENT_DEBUG: [f32; 2] = [0.0094, 0.0022];
/// Stated bound on the standing tower's displacement, m (any profile).
const TOWER_MAX_DISPLACEMENT: f32 = 0.02;
/// Slack on a debug baseline's severity.
const SEVERITY_SLACK: f32 = 0.05;
/// Slack on a debug baseline's displacement, m.
const DISPLACEMENT_SLACK: f32 = 0.005;

/// A weld between `a` and `b` at the midpoint of their centres.
fn weld(app: &mut App, a: Entity, b: Entity, at: Vec3) -> Entity {
    let settings = FixedConstraintSettings::new(point(at), X, Y);
    app.world_mut().spawn(FixedJoint::new(a, b, settings)).id()
}

fn block(app: &mut App, motion: RigidBody, at: Vec3) -> Entity {
    app.world_mut()
        .spawn((motion, cube(HALF), Transform::from_translation(at)))
        .id()
}

/// `max(force / max_force, torque / max_torque)` of the weld's current readout.
fn severity(
    app: &mut App,
    weld: Entity,
    value: oxijolt_bevy::BreakableJoint,
    substeps: u32,
) -> f32 {
    let (position, rotation) = fixed_impulse(app, weld);
    let collision_dt = DT / substeps as f32;
    (position.length() / collision_dt / value.max_force)
        .max(rotation.length() / collision_dt / value.max_torque)
}

#[test]
fn a_welded_tower_with_a_static_margin_stands() {
    for (row, substeps) in SUBSTEPS.into_iter().enumerate() {
        let mut app = new_app(substeps);
        let ground = block(&mut app, RigidBody::Static, Vec3::ZERO);
        let mut below = ground;
        let mut blocks = Vec::new();
        let mut welds = Vec::new();
        for floor in 1..=FLOORS {
            let at = Vec3::new(0.0, floor as f32 * PITCH, 0.0);
            let b = block(&mut app, RigidBody::Dynamic, at);
            // The weld under floor k carries floors k..=FLOORS.
            let load = (FLOORS + 1 - floor) as f32 * BLOCK_MASS * G;
            let value = limits(MARGIN * load, MARGIN * load * HALF, 2);
            let w = weld(&mut app, below, b, at - Vec3::new(0.0, PITCH / 2.0, 0.0));
            app.world_mut().entity_mut(w).insert((value, LOAD_BEARING));
            blocks.push((b, at));
            welds.push((w, value));
            below = b;
        }
        let mut peak: f32 = 0.0;
        let mut displacement: f32 = 0.0;
        for _ in 0..WINDOW {
            tick(&mut app);
            for &(w, value) in &welds {
                peak = peak.max(severity(&mut app, w, value, substeps));
            }
            for &(b, start) in &blocks {
                let now = app
                    .world()
                    .get::<Transform>(b)
                    .expect("a block")
                    .translation;
                displacement = displacement.max(now.distance(start));
            }
        }
        assert!(
            broken(&app).is_empty(),
            "substeps {substeps}: the tower broke"
        );
        assert!(peak < 1.0, "substeps {substeps}: peak severity {peak}");
        assert!(
            displacement < TOWER_MAX_DISPLACEMENT,
            "substeps {substeps}: displacement {displacement} m"
        );
        if cfg!(debug_assertions) {
            assert!(
                (peak - TOWER_PEAK_SEVERITY_DEBUG[row]).abs() < SEVERITY_SLACK,
                "substeps {substeps}: peak {peak} vs the debug baseline"
            );
            assert!(
                (displacement - TOWER_MAX_DISPLACEMENT_DEBUG[row]).abs() < DISPLACEMENT_SLACK,
                "substeps {substeps}: displacement {displacement} m vs the debug baseline"
            );
        }
    }
}

/// Blocks of the beam between its two supports.
const BEAM_BLOCKS: usize = 5;
/// Force limit of every beam weld, N: above the shear at a support once the other is gone
/// (`BEAM_BLOCKS · m · g` ≈ 6.1 kN), so only torque breaks a beam weld.
const BEAM_MAX_FORCE: f32 = 10_000.0;
/// Torque limit of every beam weld, N·m: above the end moment with both supports
/// (`w·L²/12` ≈ 1.3 kN·m for a clamped beam) and below the moment at the remaining support once
/// one is gone (`W·L/2` ≈ 7.7 kN·m).
const BEAM_MAX_TORQUE: f32 = 3_000.0;
/// Measured peak severity of the beam with both supports over the window, debug profile, substeps
/// 1 and 2.
const BEAM_PEAK_SEVERITY_DEBUG: [f32; 2] = [0.496, 0.457];
/// Measured ticks from the support's removal to the first break, debug profile, substeps 1 and 2.
const BEAM_BREAK_TICKS_DEBUG: [u32; 2] = [7, 4];
/// Stated window for the first break after the support's removal, ticks (any profile): 0.25 s.
const BEAM_BREAK_WINDOW: u32 = 16;

#[test]
fn a_beam_breaks_a_surviving_weld_once_a_support_is_gone() {
    for (row, substeps) in SUBSTEPS.into_iter().enumerate() {
        let mut app = new_app(substeps);
        let height = 2.0;
        let left = block(&mut app, RigidBody::Static, Vec3::new(0.0, height, 0.0));
        let right_x = (BEAM_BLOCKS + 1) as f32 * PITCH;
        let right = block(&mut app, RigidBody::Static, Vec3::new(right_x, height, 0.0));
        let value = limits(BEAM_MAX_FORCE, BEAM_MAX_TORQUE, 2);
        let mut previous = left;
        let mut welds = Vec::new();
        for i in 1..=BEAM_BLOCKS {
            let at = Vec3::new(i as f32 * PITCH, height, 0.0);
            let b = block(&mut app, RigidBody::Dynamic, at);
            let w = weld(&mut app, previous, b, at - Vec3::new(PITCH / 2.0, 0.0, 0.0));
            welds.push(w);
            previous = b;
        }
        let last = weld(
            &mut app,
            previous,
            right,
            Vec3::new(right_x - PITCH / 2.0, height, 0.0),
        );
        welds.push(last);
        for &w in &welds {
            app.world_mut().entity_mut(w).insert((value, LOAD_BEARING));
        }

        let mut peak: f32 = 0.0;
        for _ in 0..WINDOW {
            tick(&mut app);
            for &w in &welds {
                peak = peak.max(severity(&mut app, w, value, substeps));
            }
        }
        assert!(
            broken(&app).is_empty(),
            "substeps {substeps}: the supported beam broke"
        );
        assert!(peak < 1.0, "substeps {substeps}: peak severity {peak}");
        if cfg!(debug_assertions) {
            assert!(
                (peak - BEAM_PEAK_SEVERITY_DEBUG[row]).abs() < SEVERITY_SLACK,
                "substeps {substeps}: peak {peak} vs the debug baseline"
            );
        }

        // The right support goes: its weld is orphaned, not broken.
        app.world_mut().entity_mut(right).despawn();
        let mut first_break = None;
        for n in 1..=WINDOW {
            tick(&mut app);
            if first_break.is_none() && !broken(&app).is_empty() {
                first_break = Some(n);
            }
        }
        let orphans: Vec<Entity> = collected::<JointOrphaned>(&app)
            .iter()
            .map(|m| m.entity)
            .collect();
        assert_eq!(orphans, vec![last], "substeps {substeps}: orphans");
        let first_break = first_break.expect("no surviving weld broke in the window");
        assert!(
            first_break <= BEAM_BREAK_WINDOW,
            "substeps {substeps}: first break after {first_break} ticks"
        );
        if cfg!(debug_assertions) {
            assert_eq!(
                first_break, BEAM_BREAK_TICKS_DEBUG[row],
                "substeps {substeps}: vs the debug baseline"
            );
        }
        assert!(
            broken(&app).iter().all(|m| m.joint != last),
            "the orphaned weld was reported as broken"
        );
    }
}
