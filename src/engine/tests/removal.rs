//! Law 2: the removal closure removes in tiers (couplings, other constraints, bodies), each ascending
//! by raw id, with zero native errors from the engine's own objects.

use std::collections::BTreeSet;
use std::error::Error;

use oxijolt::{
    AnyConstraintId, BodyError, BodyId, BodySettings, ConstraintError, GearConstraintSettings,
    HingeConstraint, HingeConstraintSettings, RVec3,
};

use super::support::{
    A, AB, AC, AD, B, C, COUPLING, D, Scene, TestResult, X, Z, body, cube, engine, hinge,
    permutations, raws, scene,
};
use crate::engine::Engine;
use crate::engine::report::{
    CreationError, CreationFailure, CreationObject, JointOrphaned, NativeObject, RemovalError,
    RemovalFailure,
};

fn orphan(owner: u64, joint: AnyConstraintId) -> JointOrphaned {
    JointOrphaned { owner, joint }
}

fn joint_failure(owner: u64, joint: AnyConstraintId, error: ConstraintError) -> RemovalFailure {
    RemovalFailure {
        owner,
        object: NativeObject::Joint(joint),
        error: RemovalError::Joint(error),
    }
}

fn body_failure(owner: u64, body: BodyId, error: BodyError) -> RemovalFailure {
    RemovalFailure {
        owner,
        object: NativeObject::Body(body),
        error: RemovalError::Body(error),
    }
}

/// Body and constraint counts of the native world.
fn counts(engine: &Engine) -> (u32, u32) {
    (
        engine.world().body_count(),
        engine.world().constraint_count(),
    )
}

/// A gear on (B, C) coupling A-B and A-C that the engine does not own.
fn foreign_gear(engine: &mut Engine, scene: &Scene) -> Result<AnyConstraintId, Box<dyn Error>> {
    let ab = scene
        .ab
        .downcast::<HingeConstraint>()
        .ok_or("A-B is no hinge")?;
    let ac = scene
        .ac
        .downcast::<HingeConstraint>()
        .ok_or("A-C is no hinge")?;
    let settings = GearConstraintSettings::new(Z, Z, 2.0).constraints(ab, ac);
    Ok(engine
        .world_mut()
        .create_constraint(scene.b, scene.c, &settings)?
        .into())
}

/// One member of the removal batch of the permutation test.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Target {
    JointAb,
    BodyC,
    BodyD,
    JointCoupling,
}

#[test]
fn every_permutation_of_a_removal_batch_gives_the_same_ids() -> TestResult {
    let shape = cube()?;
    let orders = permutations(&[
        Target::JointAb,
        Target::BodyC,
        Target::BodyD,
        Target::JointCoupling,
    ]);
    assert_eq!(orders.len(), 24);
    assert_eq!(orders.iter().collect::<BTreeSet<_>>().len(), 24);

    let mut first: Option<(Vec<u32>, Vec<u32>)> = None;
    for order in &orders {
        let mut engine = engine()?;
        let s = scene(&mut engine, false)?;
        for target in order {
            let queued = match target {
                Target::JointAb => engine.queue_joint_removal(s.ab),
                Target::BodyC => engine.queue_body_removal(s.c),
                Target::BodyD => engine.queue_body_removal(s.d),
                Target::JointCoupling => engine.queue_joint_removal(s.coupling),
            };
            assert_eq!(queued, Ok(()));
        }
        engine.queue_body(body(&shape, 100, None, 100, BodySettings::new_dynamic()));
        engine.queue_body(body(&shape, 101, None, 101, BodySettings::new_dynamic()));

        let report = engine.prepare();
        assert_eq!(report.removal_failures, [], "order {order:?}");
        assert_eq!(
            report.removed_joints,
            [(COUPLING, s.coupling), (AB, s.ab), (AC, s.ac), (AD, s.ad)]
        );
        assert_eq!(report.orphaned_joints, [orphan(AC, s.ac), orphan(AD, s.ad)]);
        assert_eq!(report.removed_bodies, [(C, s.c), (D, s.d)]);
        assert_eq!(report.creation_failures, []);
        let new_100 = engine.body_of(100).ok_or("body 100 missing")?;
        let new_101 = engine.body_of(101).ok_or("body 101 missing")?;
        assert_eq!((new_100.index(), new_101.index()), (3, 2));
        assert_eq!(engine.owner_of_body(s.a), Some(A));
        assert_eq!(engine.owner_of_body(s.b), Some(B));
        assert_eq!(counts(&engine), (4, 0));

        let ids = raws(&mut engine);
        match &first {
            Some(expected) => assert_eq!(&ids, expected, "order {order:?}"),
            None => first = Some(ids),
        }
        assert!(engine.orphan_report().is_settled());
    }
    Ok(())
}

#[test]
fn anchor_removal_takes_its_hinges_and_the_gear() -> TestResult {
    let mut engine = engine()?;
    let s = scene(&mut engine, false)?;
    assert_eq!(engine.queue_body_removal(s.a), Ok(()));

    let report = engine.prepare();
    assert_eq!(report.removal_failures, []);
    assert_eq!(
        report.removed_joints,
        [(COUPLING, s.coupling), (AB, s.ab), (AC, s.ac), (AD, s.ad)]
    );
    assert_eq!(report.removed_bodies, [(A, s.a)]);
    assert_eq!(
        report.orphaned_joints,
        [
            orphan(COUPLING, s.coupling),
            orphan(AB, s.ab),
            orphan(AC, s.ac),
            orphan(AD, s.ad),
        ]
    );
    for (owner, id) in [(B, s.b), (C, s.c), (D, s.d)] {
        assert_eq!(engine.owner_of_body(id), Some(owner));
    }
    assert_eq!(counts(&engine), (3, 0));
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

/// Removes only one reference of the scene's coupling: A-B (the first), or A-C (the second) when
/// `second`. The coupling goes first, then the reference; the other reference stays.
fn reference_only_removal(rack_and_pinion: bool, second: bool) -> TestResult {
    let mut engine = engine()?;
    let s = scene(&mut engine, rack_and_pinion)?;
    let (removed_owner, removed_id, kept_owner, kept_id) = if second {
        (AC, s.ac, AB, s.ab)
    } else {
        (AB, s.ab, AC, s.ac)
    };
    assert_eq!(engine.queue_joint_removal(removed_id), Ok(()));

    let report = engine.prepare();
    assert_eq!(report.removal_failures, []);
    assert_eq!(
        report.removed_joints,
        [(COUPLING, s.coupling), (removed_owner, removed_id)]
    );
    assert_eq!(report.removed_bodies, []);
    assert_eq!(report.orphaned_joints, [orphan(COUPLING, s.coupling)]);
    assert_eq!(engine.owner_of_joint(kept_id), Some(kept_owner));
    assert_eq!(engine.owner_of_joint(s.ad), Some(AD));
    for (owner, id) in [(A, s.a), (B, s.b), (C, s.c), (D, s.d)] {
        assert_eq!(engine.owner_of_body(id), Some(owner));
    }
    assert_eq!(counts(&engine), (4, 2));
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

#[test]
fn hinge_only_removal_under_a_gear() -> TestResult {
    reference_only_removal(false, false)
}

#[test]
fn hinge_only_removal_under_a_rack_and_pinion() -> TestResult {
    reference_only_removal(true, false)
}

#[test]
fn second_hinge_only_removal_under_a_gear() -> TestResult {
    reference_only_removal(false, true)
}

#[test]
fn slider_only_removal_under_a_rack_and_pinion() -> TestResult {
    reference_only_removal(true, true)
}

#[test]
fn removal_error_keeps_the_record() -> TestResult {
    let mut engine = engine()?;
    let s = scene(&mut engine, false)?;
    let foreign: AnyConstraintId = engine
        .world_mut()
        .create_constraint(s.a, s.b, &HingeConstraintSettings::new(RVec3::ZERO, Z, X))?
        .into();
    assert_eq!(engine.queue_body_removal(s.b), Ok(()));

    // B's owned joints go even though B itself is blocked by the foreign hinge.
    let report = engine.prepare();
    assert_eq!(report.removed_joints, [(COUPLING, s.coupling), (AB, s.ab)]);
    assert_eq!(
        report.orphaned_joints,
        [orphan(COUPLING, s.coupling), orphan(AB, s.ab)]
    );
    assert_eq!(
        report.removal_failures,
        [body_failure(B, s.b, BodyError::UsedByConstraint(s.b))]
    );
    assert!(report.pending_after);
    assert_eq!(engine.owner_of_body(s.b), None);
    assert!(engine.world().contains_body(s.b));
    assert!(engine.world().contains_constraint(foreign));
    let orphans = engine.orphan_report();
    assert_eq!(orphans.pending_bodies, [(B, s.b)]);
    assert_eq!(orphans.untracked_joints, [foreign]);

    // Retried at the next prepare, with the same typed failure.
    let report = engine.prepare();
    assert_eq!(
        report.removal_failures,
        [body_failure(B, s.b, BodyError::UsedByConstraint(s.b))]
    );
    assert_eq!(report.removed_joints, []);
    assert_eq!(report.orphaned_joints, []);
    assert!(report.pending_after);
    assert_eq!(engine.orphan_report().pending_bodies, [(B, s.b)]);

    engine.world_mut().remove_constraint(foreign)?;
    let report = engine.prepare();
    assert_eq!(report.removal_failures, []);
    assert_eq!(report.removed_bodies, [(B, s.b)]);
    assert!(!report.pending_after);
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

#[test]
fn blocked_joint_removal_is_retried() -> TestResult {
    let mut engine = engine()?;
    let s = scene(&mut engine, false)?;
    let foreign = foreign_gear(&mut engine, &s)?;
    assert_eq!(engine.queue_joint_removal(s.ab), Ok(()));

    let blocked = [joint_failure(
        AB,
        s.ab,
        ConstraintError::UsedByConstraint(foreign),
    )];
    let report = engine.prepare();
    assert_eq!(report.removal_failures, blocked);
    assert_eq!(report.removed_joints, [(COUPLING, s.coupling)]);
    assert_eq!(report.orphaned_joints, [orphan(COUPLING, s.coupling)]);
    assert!(report.pending_after);
    assert!(engine.world().contains_constraint(s.ab));
    assert_eq!(engine.owner_of_joint(s.ab), None);
    assert_eq!(engine.orphan_report().pending_joints, [(AB, s.ab)]);

    // The owner keeps its reservation while the old joint is pending.
    engine.queue_joint(hinge(AB, None, 30, [A, B]));
    let report = engine.prepare();
    assert_eq!(report.removal_failures, blocked);
    assert_eq!(report.removed_joints, []);
    assert_eq!(report.orphaned_joints, []);
    assert_eq!(report.created_joints, []);
    assert_eq!(
        report.creation_failures,
        [CreationFailure {
            owner: AB,
            object: CreationObject::Joint,
            error: CreationError::OwnerTaken,
        }]
    );

    // Unblocked, the re-add in the same prepare is created after the removal.
    engine.world_mut().remove_constraint(foreign)?;
    engine.queue_joint(hinge(AB, None, 31, [A, B]));
    let report = engine.prepare();
    assert_eq!(report.removal_failures, []);
    assert_eq!(report.removed_joints, [(AB, s.ab)]);
    assert_eq!(report.orphaned_joints, []);
    assert_eq!(report.creation_failures, []);
    let new_ab = engine.joint_of(AB).ok_or("re-added A-B missing")?;
    assert_eq!(report.created_joints, [(AB, new_ab)]);
    assert_eq!(counts(&engine), (4, 3));
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

#[test]
fn blocked_dependent_joint_stays_pending() -> TestResult {
    let mut engine = engine()?;
    let s = scene(&mut engine, false)?;
    let foreign = foreign_gear(&mut engine, &s)?;
    assert_eq!(engine.queue_body_removal(s.a), Ok(()));

    let blocked = [
        joint_failure(AB, s.ab, ConstraintError::UsedByConstraint(foreign)),
        joint_failure(AC, s.ac, ConstraintError::UsedByConstraint(foreign)),
        body_failure(A, s.a, BodyError::UsedByConstraint(s.a)),
    ];
    let report = engine.prepare();
    assert_eq!(report.removal_failures, blocked);
    assert_eq!(report.removed_joints, [(COUPLING, s.coupling), (AD, s.ad)]);
    assert_eq!(
        report.orphaned_joints,
        [orphan(COUPLING, s.coupling), orphan(AD, s.ad)]
    );
    // The pulled-in joints that failed are hidden and kept, and the owned gear's removal dropped
    // exactly its own reverse edges.
    assert_eq!(engine.owner_of_joint(s.ab), None);
    assert_eq!(engine.owner_of_joint(s.ac), None);
    assert_eq!(
        engine.orphan_report().pending_joints,
        [(AB, s.ab), (AC, s.ac)]
    );
    for id in [s.ab, s.ac] {
        assert!(engine.joints.get(id).is_some());
        assert_eq!(engine.joints.couplings_of(id.to_raw()).count(), 0);
    }

    let report = engine.prepare();
    assert_eq!(report.removal_failures, blocked);
    assert_eq!(report.removed_joints, []);
    assert_eq!(report.orphaned_joints, []);

    assert_eq!(engine.queue_joint_removal(s.ac), Ok(()));
    engine.world_mut().remove_constraint(foreign)?;
    let report = engine.prepare();
    assert_eq!(report.removal_failures, []);
    assert_eq!(report.removed_joints, [(AB, s.ab), (AC, s.ac)]);
    assert_eq!(report.removed_bodies, [(A, s.a)]);
    assert_eq!(report.orphaned_joints, [orphan(AB, s.ab)]);
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

#[test]
fn repeated_and_overlapping_requests_remove_once() -> TestResult {
    let mut engine = engine()?;
    let s = scene(&mut engine, false)?;
    assert_eq!(engine.queue_joint_removal(s.ab), Ok(()));
    assert_eq!(engine.queue_joint_removal(s.ab), Ok(()));
    assert_eq!(engine.queue_body_removal(s.b), Ok(()));
    assert_eq!(engine.queue_joint_removal(s.coupling), Ok(()));

    let report = engine.prepare();
    assert_eq!(report.removal_failures, []);
    assert_eq!(report.removed_joints, [(COUPLING, s.coupling), (AB, s.ab)]);
    assert_eq!(report.removed_bodies, [(B, s.b)]);
    assert_eq!(report.orphaned_joints, []);
    assert_eq!(counts(&engine), (3, 2));
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

#[test]
fn orphan_report_finds_untracked_and_missing_objects() -> TestResult {
    let shape = cube()?;
    let mut engine = engine()?;
    engine.queue_body(body(&shape, 1, None, 1, BodySettings::new_dynamic()));
    engine.queue_body(body(&shape, 2, None, 2, BodySettings::new_static()));
    engine.queue_body(body(&shape, 3, None, 3, BodySettings::new_dynamic()));
    engine.queue_joint(hinge(10, None, 10, [2, 3]));
    engine.prepare();
    let lone = engine.body_of(1).ok_or("body 1 missing")?;
    let (b2, b3) = (
        engine.body_of(2).ok_or("body 2 missing")?,
        engine.body_of(3).ok_or("body 3 missing")?,
    );
    let owned_hinge = engine.joint_of(10).ok_or("hinge missing")?;
    assert!(engine.orphan_report().is_settled());

    engine.world_mut().remove_body(lone)?;
    engine.world_mut().remove_constraint(owned_hinge)?;
    let foreign_body = engine
        .world_mut()
        .create_body(&shape, &BodySettings::new_dynamic())?;
    let foreign_joint: AnyConstraintId = engine
        .world_mut()
        .create_constraint(b2, b3, &HingeConstraintSettings::new(RVec3::ZERO, Z, X))?
        .into();
    // The foreign body reuses the freed index with a new sequence.
    assert_eq!(foreign_body.index(), lone.index());

    let report = engine.orphan_report();
    assert_eq!(report.untracked_bodies, [foreign_body]);
    assert_eq!(report.untracked_joints, [foreign_joint]);
    assert_eq!(report.missing_bodies, [(1, lone)]);
    assert_eq!(report.missing_joints, [(10, owned_hinge)]);
    assert_eq!(report.pending_bodies, []);
    assert_eq!(report.pending_joints, []);
    assert!(!report.is_consistent());
    assert!(!report.is_settled());
    Ok(())
}
