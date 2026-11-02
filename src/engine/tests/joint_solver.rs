//! Per-joint solver values on every kind: reads, writes, equal-value suppression and identity.

use std::collections::BTreeSet;

use oxijolt::{
    AnyConstraintId, BodySettings, ConstraintType, FixedConstraintSettings, RVec3, Vec3,
    WorldSettings,
};

use super::joints::nine_kinds;
use super::support::{TestResult, body, cube, engine, engine_with, key};
use crate::engine::SolverValues;
use crate::engine::order::SpawnSeq;
use crate::engine::request::{JointDesc, JointRequest};

#[test]
fn every_kind_reads_and_writes_its_solver_values() -> TestResult {
    let mut engine = engine()?;
    nine_kinds(&mut engine)?;
    let ids: Vec<AnyConstraintId> = engine.joint_records().map(|(_, id, _, _)| id).collect();
    let kinds: BTreeSet<String> = ids.iter().map(|id| format!("{:?}", id.kind())).collect();
    assert_eq!(kinds.len(), 9, "{kinds:?}");

    for id in &ids {
        assert_eq!(engine.solver_values(*id), Some(SolverValues::default()));
    }
    // Reversed input order: the writes still run in ascending raw id.
    let wanted = |raw: u32| SolverValues {
        priority: u32::MAX - raw,
        velocity: 255,
        position: u8::try_from(raw).unwrap_or(0),
    };
    let changes = ids
        .iter()
        .rev()
        .map(|&id| (id, wanted(id.to_raw())))
        .collect();
    let applied = engine.apply_solver(changes);
    let order: Vec<u32> = applied.iter().map(|(id, _)| id.to_raw()).collect();
    let mut sorted = order.clone();
    sorted.sort_unstable();
    assert_eq!(order, sorted);
    assert_eq!(applied.len(), ids.len());
    for (id, result) in applied {
        assert_eq!(result, Ok(wanted(id.to_raw())));
        assert_eq!(engine.solver_values(id), Some(wanted(id.to_raw())));
    }
    Ok(())
}

#[test]
fn creation_values_read_back_and_stale_ids_are_skipped() -> TestResult {
    let mut engine = engine()?;
    let shape = cube()?;
    engine.queue_body(body(&shape, 1, None, 1, BodySettings::new_static()));
    let settings = BodySettings::new_dynamic().position(RVec3::new(0.0, -2.0, 0.0));
    engine.queue_body(body(&shape, 2, None, 2, settings));
    let settings = FixedConstraintSettings::default()
        .constraint_priority(7)
        .velocity_steps_override(12)
        .position_steps_override(3);
    engine.queue_joint(JointRequest {
        owner: 10,
        key: key(None, 10),
        spawn: SpawnSeq(10),
        bodies: [1, 2],
        desc: JointDesc::Fixed(settings),
    });
    assert_eq!(engine.prepare().creation_failures, []);
    let weld = engine.joint_of(10).ok_or("weld missing")?;
    assert_eq!(weld.kind(), ConstraintType::Fixed);
    let created = SolverValues {
        priority: 7,
        velocity: 12,
        position: 3,
    };
    assert_eq!(engine.solver_values(weld), Some(created));

    assert_eq!(engine.queue_joint_removal(weld), Ok(()));
    assert_eq!(engine.solver_values(weld), None);
    assert_eq!(
        engine.apply_solver(vec![(weld, SolverValues::default())]),
        []
    );
    Ok(())
}

/// A sleeping pair stays asleep when the same values are written again, and wakes on a change.
#[test]
fn equal_values_wake_nothing() -> TestResult {
    let mut engine = engine_with(WorldSettings::default().gravity(Vec3::ZERO))?;
    let shape = cube()?;
    engine.queue_body(body(&shape, 1, None, 1, BodySettings::new_static()));
    let settings = BodySettings::new_dynamic().position(RVec3::new(0.0, -2.0, 0.0));
    engine.queue_body(body(&shape, 2, None, 2, settings));
    engine.queue_joint(JointRequest {
        owner: 10,
        key: key(None, 10),
        spawn: SpawnSeq(10),
        bodies: [1, 2],
        desc: JointDesc::Fixed(FixedConstraintSettings::default()),
    });
    assert_eq!(engine.prepare().creation_failures, []);
    let weld = engine.joint_of(10).ok_or("weld missing")?;
    let cube = engine.body_of(2).ok_or("cube missing")?;
    let mut asleep = false;
    for stamp in 1..=240 {
        assert!(engine.step(1.0 / 60.0, 1, stamp)?.is_complete());
        if !engine.world().body(cube)?.is_active() {
            asleep = true;
            break;
        }
    }
    assert!(asleep, "GATE broken: the cube never slept");

    let same = engine.solver_values(weld).ok_or("no values")?;
    assert_eq!(engine.apply_solver(vec![(weld, same)]), [(weld, Ok(same))]);
    assert!(!engine.world().body(cube)?.is_active());

    let more = SolverValues {
        velocity: 20,
        ..same
    };
    assert_eq!(engine.apply_solver(vec![(weld, more)]), [(weld, Ok(more))]);
    assert!(engine.world().body(cube)?.is_active());
    Ok(())
}
