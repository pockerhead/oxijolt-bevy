//! The breakable registry, the pre-step snapshot and the break pass, on a real `PhysicsWorld`, plus
//! the pure ranking and confirmation rules.

use oxijolt::{
    AnyConstraintId, BodySettings, ConstraintType, FixedConstraintSettings, RVec3, Vec3,
};

use super::support::{TestResult, body, cube, engine, hinge, key};
use crate::engine::Engine;
use crate::engine::breakables::{Candidate, Limits, RegisterError, confirm, select, severity};
use crate::engine::order::SpawnSeq;
use crate::engine::request::{JointDesc, JointRequest};

const DT: f32 = 1.0 / 60.0;
/// The hanging cube's mass in kg (1 m³ at Jolt's default density) and its weight in N.
const WEIGHT: f32 = 1000.0 * 9.81;

const ANCHOR: u64 = 1;
const CUBE: u64 = 2;
const WELD: u64 = 10;

fn limits(max_force: f32, max_torque: f32, confirm_steps: u16) -> Limits {
    Limits {
        max_force,
        max_torque,
        confirm_steps,
    }
}

fn fixed(owner: u64, bodies: [u64; 2]) -> JointRequest {
    JointRequest {
        owner,
        key: key(None, owner),
        spawn: SpawnSeq(owner),
        bodies,
        desc: JointDesc::Fixed(FixedConstraintSettings::default()),
    }
}

/// A static anchor at (0, 2, 0) and a dynamic unit cube at the origin hanging from it on a fixed
/// joint, with the anchor as body 1 (or body 2 when `reversed`).
fn hanging(
    engine: &mut Engine,
    reversed: bool,
) -> Result<AnyConstraintId, Box<dyn std::error::Error>> {
    let shape = cube()?;
    let anchor = BodySettings::new_static().position(RVec3::new(0.0, 2.0, 0.0));
    engine.queue_body(body(&shape, ANCHOR, None, ANCHOR, anchor));
    engine.queue_body(body(&shape, CUBE, None, CUBE, BodySettings::new_dynamic()));
    let bodies = if reversed {
        [CUBE, ANCHOR]
    } else {
        [ANCHOR, CUBE]
    };
    engine.queue_joint(fixed(WELD, bodies));
    let report = engine.prepare();
    assert_eq!(report.creation_failures, []);
    Ok(engine.joint_of(WELD).ok_or("weld missing")?)
}

#[test]
fn severity_turns_infinite_limits_off_and_overflow_into_max() {
    assert_eq!(severity(5.0, 2.0), 2.5);
    assert_eq!(severity(f32::MAX, f32::INFINITY), 0.0);
    assert_eq!(severity(f32::MAX, f32::MIN_POSITIVE), f32::MAX);
    assert_eq!(severity(f32::NAN, 1.0), f32::MAX);
    assert_eq!(severity(0.0, 1.0), 0.0);
}

#[test]
fn confirm_counts_consecutive_steps_and_restarts_after_a_gap() {
    assert_eq!(confirm(0, None, 1, true), 1);
    assert_eq!(confirm(1, Some(1), 2, true), 2);
    assert_eq!(confirm(2, Some(2), 3, false), 0);
    // A gap of one executed step restarts the count.
    assert_eq!(confirm(2, Some(2), 4, true), 1);
    // An equal step (a second pass for the same step) is not consecutive.
    assert_eq!(confirm(2, Some(4), 4, true), 1);
    assert_eq!(confirm(u16::MAX, Some(9), 10, true), u16::MAX);
    assert_eq!(confirm(3, None, 0, true), 1);
}

#[test]
fn select_ranks_by_severity_then_raw_id_and_caps() {
    let candidate = |raw, severity| Candidate {
        raw,
        severity,
        force: 0.0,
        torque: 0.0,
    };
    let mut all = vec![
        candidate(7, 2.0),
        candidate(3, 5.0),
        candidate(9, 2.0),
        candidate(1, 1.5),
        candidate(4, f32::MAX),
    ];
    let mut capped = all.clone();
    select(&mut all, u32::MAX);
    assert_eq!(
        all.iter().map(|c| c.raw).collect::<Vec<_>>(),
        [4, 3, 7, 9, 1]
    );
    select(&mut capped, 3);
    assert_eq!(capped.iter().map(|c| c.raw).collect::<Vec<_>>(), [4, 3, 7]);
    let mut none = all.clone();
    select(&mut none, 0);
    assert!(none.is_empty());
}

#[test]
fn register_takes_endpoints_from_the_native_joint_and_rejects_other_kinds() -> TestResult {
    let mut engine = engine()?;
    let weld = hanging(&mut engine, false)?;
    let shape = cube()?;
    engine.queue_body(body(
        &shape,
        3,
        None,
        3,
        BodySettings::new_dynamic().position(RVec3::new(5.0, 0.0, 0.0)),
    ));
    engine.queue_joint(hinge(11, None, 11, [ANCHOR, 3]));
    assert_eq!(engine.prepare().creation_failures, []);
    let hinge_id = engine.joint_of(11).ok_or("hinge missing")?;

    assert_eq!(
        engine.register_breakable(hinge_id, limits(1.0, 1.0, 1)),
        Err(RegisterError::NotFixed(ConstraintType::Hinge))
    );
    assert_eq!(engine.register_breakable(weld, limits(1.0, 1.0, 1)), Ok(()));
    assert_eq!(engine.breakable_state(weld), Some((0, None)));

    assert_eq!(engine.queue_joint_removal(weld), Ok(()));
    assert_eq!(
        engine.register_breakable(weld, limits(1.0, 1.0, 1)),
        Err(RegisterError::NotOwned)
    );
    Ok(())
}

/// The cube hangs with its full weight; at substeps 1 and 2 the force is the same weight.
#[test]
fn hanging_load_breaks_at_any_substep_count() -> TestResult {
    for substeps in [1, 2] {
        for reversed in [false, true] {
            let mut engine = engine()?;
            let weld = hanging(&mut engine, reversed)?;
            engine.register_breakable(weld, limits(WEIGHT * 0.75, f32::INFINITY, 2))?;
            let collision_dt = DT / substeps as f32;

            assert!(engine.step(DT, substeps, 1)?.is_complete());
            assert_eq!(engine.breakables_eligible(), [weld.to_raw()]);
            let first = engine.evaluate_breakables(1, collision_dt, u32::MAX);
            assert_eq!((first.visited, first.broken.len()), (1, 0));
            assert_eq!(engine.breakable_state(weld), Some((1, Some(1))));
            // The pass consumed the eligible set.
            assert_eq!(
                engine
                    .evaluate_breakables(1, collision_dt, u32::MAX)
                    .visited,
                0
            );

            assert!(engine.step(DT, substeps, 2)?.is_complete());
            let second = engine.evaluate_breakables(2, collision_dt, u32::MAX);
            assert_eq!((second.visited, second.broken.len()), (1, 1));
            let broken = second.broken[0];
            assert_eq!(broken.id, weld);
            let expected = if reversed {
                [CUBE, ANCHOR]
            } else {
                [ANCHOR, CUBE]
            };
            assert_eq!(broken.bodies, expected);
            assert!(
                (broken.force - WEIGHT).abs() < WEIGHT * 0.05,
                "substeps {substeps}: force {} N, weight {WEIGHT} N",
                broken.force
            );
            assert_eq!(engine.is_joint_enabled(weld), Some(false));
            assert_eq!(engine.breakable_state(weld), Some((0, None)));
            assert_eq!(engine.breakables.disables, 1);

            // Disabled: eligible (the cube is awake) but skipped, not visited.
            assert!(engine.step(DT, substeps, 3)?.is_complete());
            let third = engine.evaluate_breakables(3, collision_dt, u32::MAX);
            assert_eq!((third.visited, third.broken.len()), (0, 0));
        }
    }
    Ok(())
}

#[test]
fn equal_limits_keep_the_count_and_changed_limits_or_disabling_reset_it() -> TestResult {
    let mut engine = engine()?;
    let weld = hanging(&mut engine, false)?;
    let over = limits(WEIGHT * 0.5, f32::INFINITY, 10);
    engine.register_breakable(weld, over)?;
    for step in 1..=2 {
        assert!(engine.step(DT, 1, step)?.is_complete());
        engine.evaluate_breakables(step, DT, u32::MAX);
    }
    assert_eq!(engine.breakable_state(weld), Some((2, Some(2))));
    engine.register_breakable(weld, over)?;
    assert_eq!(engine.breakable_state(weld), Some((2, Some(2))));
    engine.register_breakable(weld, limits(WEIGHT * 0.5, f32::INFINITY, 9))?;
    assert_eq!(engine.breakable_state(weld), Some((0, None)));

    assert!(engine.step(DT, 1, 3)?.is_complete());
    engine.evaluate_breakables(3, DT, u32::MAX);
    assert_eq!(engine.breakable_state(weld), Some((1, Some(3))));
    let applied = engine.set_joints_enabled(vec![(weld, false)]);
    assert!(applied.iter().all(|(_, _, result)| result.is_ok()));
    assert_eq!(engine.breakable_state(weld), Some((0, None)));
    Ok(())
}

#[test]
fn native_removal_drops_the_registration() -> TestResult {
    let mut engine = engine()?;
    let weld = hanging(&mut engine, false)?;
    engine.register_breakable(weld, limits(1.0, 1.0, 1))?;
    assert_eq!(engine.queue_joint_removal(weld), Ok(()));
    engine.prepare();
    assert_eq!(engine.breakable_state(weld), None);
    assert!(engine.breakables.endpoints.is_empty());

    // An orphan (its body removed) goes the same way.
    let mut engine = super::support::engine()?;
    let weld = hanging(&mut engine, false)?;
    engine.register_breakable(weld, limits(1.0, 1.0, 1))?;
    let cube = engine.body_of(CUBE).ok_or("cube missing")?;
    assert_eq!(engine.queue_body_removal(cube), Ok(()));
    let report = engine.prepare();
    assert_eq!(report.orphaned_joints.len(), 1);
    assert_eq!(engine.breakable_state(weld), None);
    assert!(engine.breakables.endpoints.is_empty());
    Ok(())
}

/// One weld among 50 unrelated awake bodies: the snapshot polls only the weld's two endpoints.
#[test]
fn snapshot_polls_only_registered_endpoints() -> TestResult {
    let mut engine =
        super::support::engine_with(oxijolt::WorldSettings::default().gravity(Vec3::ZERO))?;
    let weld = hanging(&mut engine, false)?;
    let shape = cube()?;
    for owner in 100..150 {
        let at = RVec3::new(3.0 * (owner - 99) as oxijolt::Real, 10.0, 0.0);
        let settings = BodySettings::new_dynamic()
            .position(at)
            .linear_velocity(Vec3::new(0.0, 1.0, 0.0));
        engine.queue_body(body(&shape, owner, None, owner, settings));
    }
    assert_eq!(engine.prepare().creation_failures, []);
    engine.register_breakable(weld, limits(1.0, 1.0, 1))?;
    assert!(engine.step(DT, 1, 1)?.is_complete());
    assert!(engine.world().active_body_poses().len() > 50);
    assert_eq!(engine.breakables.polls, 2);
    Ok(())
}

#[test]
fn failed_native_disable_keeps_the_entry_and_reports_no_break() -> TestResult {
    let mut engine = engine()?;
    let weld = hanging(&mut engine, false)?;
    engine.register_breakable(weld, limits(WEIGHT * 0.5, f32::INFINITY, 1))?;
    engine.breakables.fail_disable = true;
    assert!(engine.step(DT, 1, 1)?.is_complete());
    let report = engine.evaluate_breakables(1, DT, u32::MAX);
    assert_eq!(report.broken, []);
    assert_eq!(report.failures.len(), 1);
    assert_eq!(report.failures[0].0, weld);
    assert_eq!(engine.breakable_state(weld), Some((1, Some(1))));
    assert_eq!(engine.is_joint_enabled(weld), Some(true));
    Ok(())
}

#[test]
fn a_failed_step_leaves_nothing_eligible() -> TestResult {
    let mut engine = engine()?;
    let weld = hanging(&mut engine, false)?;
    engine.register_breakable(weld, limits(1.0, 1.0, 1))?;
    assert!(engine.step(DT, 1, 1)?.is_complete());
    assert_eq!(engine.breakables_eligible(), [weld.to_raw()]);
    assert!(engine.step(f32::NAN, 1, 2).is_err());
    assert_eq!(engine.breakables_eligible(), []);
    Ok(())
}
