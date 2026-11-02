//! Law 1: the native ids of a prepare depend on the queued set, not on its arrival order.

use std::collections::{BTreeMap, BTreeSet};
use std::error::Error;

use oxijolt::{
    BodyError, BodySettings, ConstraintError, ConstraintType, HingeConstraintSettings, RVec3,
    WorldSettings,
};

use super::support::{
    AB, B, TestResult, X, Z, body, cube, engine, engine_with, gear, hinge, key, permutations,
    scene, slider,
};
use crate::engine::Engine;
use crate::engine::order::StableId;
use crate::engine::report::{
    CreationError, CreationFailure, CreationObject, DuplicateStableId, JointOrphaned, NativeObject,
    PrepareReport, QueueError, RemovalError, RemovalFailure,
};
use crate::engine::request::JointRequest;

/// Asserts that every permutation is distinct and that there are `n!` of them.
fn assert_all_orders<T: Clone + Ord>(orders: &[Vec<T>], expected: usize) {
    assert_eq!(orders.len(), expected);
    assert_eq!(orders.iter().collect::<BTreeSet<_>>().len(), expected);
}

/// The raw id Jolt gives the first body at `index`: sequence 1 in bits 23 and up.
fn fresh_raw(index: u32) -> u32 {
    (1 << 23) | index
}

/// The raw body id of each owner.
fn body_raws(engine: &Engine, owners: &[u64]) -> BTreeMap<u64, Option<u32>> {
    owners
        .iter()
        .map(|&owner| (owner, engine.body_of(owner).map(|id| id.to_raw())))
        .collect()
}

/// The raw constraint id of each owner.
fn joint_raws(engine: &Engine, owners: &[u64]) -> BTreeMap<u64, Option<u32>> {
    owners
        .iter()
        .map(|&owner| (owner, engine.joint_of(owner).map(|id| id.to_raw())))
        .collect()
}

#[test]
fn permuted_body_arrival_gives_same_ids() -> TestResult {
    let shape = cube()?;
    // (owner, stable, spawn)
    let requests = [
        (10, Some(7), 20),
        (11, Some(3), 21),
        (12, None, 4),
        (13, None, 1),
        (14, None, 9),
    ];
    let owners: Vec<u64> = requests.iter().map(|r| r.0).collect();
    let expected: BTreeMap<u64, Option<u32>> = [(11, 0), (10, 1), (13, 2), (12, 3), (14, 4)]
        .into_iter()
        .map(|(owner, index)| (owner, Some(fresh_raw(index))))
        .collect();

    let orders = permutations(&requests);
    assert_all_orders(&orders, 120);
    for order in &orders {
        let mut engine = engine()?;
        for &(owner, stable, spawn) in order {
            engine.queue_body(body(
                &shape,
                owner,
                stable,
                spawn,
                BodySettings::new_dynamic(),
            ));
        }
        assert_eq!(engine.world().body_count(), 0);
        assert!(owners.iter().all(|&owner| engine.body_of(owner).is_none()));

        let report = engine.prepare();
        assert_eq!(report.creation_failures, []);
        assert_eq!(report.duplicate_body_stable_ids, []);
        let created: Vec<u64> = report.created_bodies.iter().map(|c| c.0).collect();
        assert_eq!(created, [11, 10, 13, 12, 14], "arrival order {order:?}");
        assert_eq!(
            body_raws(&engine, &owners),
            expected,
            "arrival order {order:?}"
        );
        for &(owner, stable, spawn) in order {
            let id = engine.body_of(owner).ok_or("created body is missing")?;
            let slot = engine.bodies.get(id).ok_or("created body has no record")?;
            assert_eq!(slot.key, key(stable, spawn));
        }
    }
    Ok(())
}

#[test]
fn permuted_joint_arrival_gives_same_ids() -> TestResult {
    let shape = cube()?;
    let joints = [
        hinge(21, None, 5, [1, 2]),
        hinge(22, Some(9), 30, [1, 3]),
        hinge(23, Some(2), 31, [2, 3]),
    ];
    let owners = [21, 22, 23];
    let expected: BTreeMap<u64, Option<u32>> = [(23, Some(1)), (22, Some(2)), (21, Some(3))]
        .into_iter()
        .collect();

    let orders = permutations(&joints);
    let arrival: Vec<Vec<u64>> = orders
        .iter()
        .map(|order| order.iter().map(|j| j.owner).collect())
        .collect();
    assert_all_orders(&arrival, 6);
    for order in &orders {
        let mut engine = engine()?;
        engine.queue_body(body(&shape, 1, None, 1, BodySettings::new_static()));
        engine.queue_body(body(&shape, 2, None, 2, BodySettings::new_dynamic()));
        engine.queue_body(body(&shape, 3, None, 3, BodySettings::new_dynamic()));
        for request in order {
            engine.queue_joint(request.clone());
        }

        let report = engine.prepare();
        assert_eq!(report.creation_failures, []);
        assert_eq!(report.duplicate_joint_stable_ids, []);
        let created: Vec<u64> = report.created_joints.iter().map(|c| c.0).collect();
        assert_eq!(created, [23, 22, 21]);
        assert_eq!(joint_raws(&engine, &owners), expected);
        for request in order {
            let id = engine
                .joint_of(request.owner)
                .ok_or("created joint is missing")?;
            let slot = engine.joints.get(id).ok_or("created joint has no record")?;
            assert_eq!(slot.key, request.key);
        }
    }
    Ok(())
}

#[test]
fn stable_sorts_before_spawn() -> TestResult {
    let shape = cube()?;
    let mut engine = engine()?;
    engine.queue_body(body(&shape, 1, None, 0, BodySettings::new_dynamic()));
    engine.queue_body(body(
        &shape,
        2,
        Some(u64::MAX),
        1,
        BodySettings::new_dynamic(),
    ));

    let report = engine.prepare();
    assert_eq!(report.creation_failures, []);
    assert_eq!(engine.body_of(2).map(|id| id.index()), Some(0));
    assert_eq!(engine.body_of(1).map(|id| id.index()), Some(1));
    Ok(())
}

#[test]
fn duplicate_stable_id_falls_back_to_spawn_seq() -> TestResult {
    let shape = cube()?;
    // (owner, stable, spawn)
    let bodies = [(1, Some(5), 9), (2, Some(5), 3), (3, None, 1)];
    for order in permutations(&bodies) {
        let mut engine = engine()?;
        for (owner, stable, spawn) in order {
            engine.queue_body(body(
                &shape,
                owner,
                stable,
                spawn,
                BodySettings::new_dynamic(),
            ));
        }
        let report = engine.prepare();
        assert_eq!(
            report.duplicate_body_stable_ids,
            [DuplicateStableId {
                stable: StableId(5),
                owners: vec![2, 1],
            }]
        );
        assert_eq!(report.creation_failures, []);
        let expected = [(1, 1), (2, 0), (3, 2)]
            .into_iter()
            .map(|(owner, index)| (owner, Some(fresh_raw(index))))
            .collect();
        assert_eq!(body_raws(&engine, &[1, 2, 3]), expected);
    }

    let joints = [
        hinge(11, Some(5), 19, [1, 2]),
        hinge(12, Some(5), 14, [1, 3]),
        hinge(13, None, 15, [2, 3]),
    ];
    for order in permutations(&joints) {
        let mut engine = engine()?;
        engine.queue_body(body(&shape, 1, None, 1, BodySettings::new_static()));
        engine.queue_body(body(&shape, 2, None, 2, BodySettings::new_dynamic()));
        engine.queue_body(body(&shape, 3, None, 3, BodySettings::new_dynamic()));
        for request in order {
            engine.queue_joint(request);
        }
        let report = engine.prepare();
        assert_eq!(report.duplicate_body_stable_ids, []);
        assert_eq!(
            report.duplicate_joint_stable_ids,
            [DuplicateStableId {
                stable: StableId(5),
                owners: vec![12, 11],
            }]
        );
        assert_eq!(report.creation_failures, []);
        let expected = [(11, Some(2)), (12, Some(1)), (13, Some(3))]
            .into_iter()
            .collect();
        assert_eq!(joint_raws(&engine, &[11, 12, 13]), expected);
    }
    Ok(())
}

#[test]
fn index_reuse_is_caught_by_the_sequence_check() -> TestResult {
    let shape = cube()?;
    let mut engine = engine()?;
    for owner in [1, 2, 3] {
        engine.queue_body(body(
            &shape,
            owner,
            None,
            owner,
            BodySettings::new_dynamic(),
        ));
    }
    engine.prepare();
    let old_x = engine.body_of(1).ok_or("X missing")?;
    let old_z = engine.body_of(3).ok_or("Z missing")?;
    assert_eq!((old_x.index(), old_z.index()), (0, 2));

    assert_eq!(engine.queue_body_removal(old_z), Ok(()));
    assert_eq!(engine.queue_body_removal(old_x), Ok(()));
    engine.queue_body(body(&shape, 10, None, 10, BodySettings::new_dynamic()));
    engine.queue_body(body(&shape, 11, None, 11, BodySettings::new_dynamic()));
    // Queueing changes nothing natively but hides the queued bodies at once.
    assert_eq!(engine.world().body_count(), 3);
    assert_eq!(engine.owner_of_body(old_x), None);
    assert_eq!(engine.owner_of_body(old_z), None);
    assert_eq!(engine.body_of(1), None);

    let report = engine.prepare();
    assert_eq!(report.removal_failures, []);
    assert_eq!(report.removed_bodies, [(1, old_x), (3, old_z)]);
    let p = engine.body_of(10).ok_or("P missing")?;
    let q = engine.body_of(11).ok_or("Q missing")?;
    // Removal runs before creation, in ascending raw order; Jolt reuses the last freed index first.
    assert_eq!((p.index(), q.index()), (2, 0));
    assert_eq!(old_x.index(), q.index());
    assert_ne!(old_x.sequence(), q.sequence());
    assert_eq!(engine.owner_of_body(old_x), None);
    assert_eq!(engine.owner_of_body(q), Some(11));
    assert_eq!(
        engine.queue_body_removal(old_x),
        Err(QueueError::UnknownBody(old_x))
    );
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

#[test]
fn couplings_are_created_after_their_references() -> TestResult {
    let shape = cube()?;
    let joints = [
        hinge(11, None, 11, [1, 2]),
        hinge(12, None, 12, [1, 3]),
        gear(20, Some(0), 20, [2, 3], [11, 12]),
    ];
    for order in permutations(&joints) {
        let mut engine = engine()?;
        engine.queue_body(body(&shape, 1, None, 1, BodySettings::new_static()));
        engine.queue_body(body(&shape, 2, None, 2, BodySettings::new_dynamic()));
        engine.queue_body(body(&shape, 3, None, 3, BodySettings::new_dynamic()));
        for request in order {
            engine.queue_joint(request);
        }
        let report = engine.prepare();
        assert_eq!(report.creation_failures, []);
        let expected = [(11, Some(1)), (12, Some(2)), (20, Some(3))]
            .into_iter()
            .collect();
        assert_eq!(joint_raws(&engine, &[11, 12, 20]), expected);

        let ab = engine.joint_of(11).ok_or("hinge missing")?;
        let gear = engine.joint_of(20).ok_or("gear missing")?;
        assert_eq!(engine.queue_joint_removal(ab), Ok(()));
        let report = engine.prepare();
        assert_eq!(report.removal_failures, []);
        assert_eq!(report.removed_joints, [(20, gear), (11, ab)]);
        assert_eq!(
            report.orphaned_joints,
            [JointOrphaned {
                owner: 20,
                joint: gear
            }]
        );
        assert!(engine.orphan_report().is_settled());
    }
    Ok(())
}

#[test]
fn body_user_data_is_the_owner() -> TestResult {
    let shape = cube()?;
    let owners = [0xDEAD_BEEF_0000_0001, u64::MAX - 1];
    let mut engine = engine()?;
    for (spawn, owner) in (1..).zip(owners) {
        let settings = BodySettings::new_dynamic().user_data(7);
        engine.queue_body(body(&shape, owner, None, spawn, settings));
    }
    let report = engine.prepare();
    assert_eq!(report.creation_failures, []);
    for owner in owners {
        let id = engine.body_of(owner).ok_or("body missing")?;
        assert_eq!(engine.world().body(id)?.user_data(), owner);
    }
    Ok(())
}

/// Asserts that a failed creation left no native object, no record and no queued work.
fn assert_nothing_committed(engine: &mut Engine, counts: (u32, u32)) {
    let world = engine.world();
    assert_eq!((world.body_count(), world.constraint_count()), counts);
    assert!(engine.orphan_report().is_settled());
    assert_eq!(engine.prepare(), PrepareReport::default());
}

/// Bodies A (static), B and C (dynamic) under owners 1, 2 and 3, plus the given joints.
fn three_bodies_with(joints: Vec<JointRequest>) -> Result<(Engine, PrepareReport), Box<dyn Error>> {
    let shape = cube()?;
    let mut engine = engine()?;
    engine.queue_body(body(&shape, 1, None, 1, BodySettings::new_static()));
    engine.queue_body(body(&shape, 2, None, 2, BodySettings::new_dynamic()));
    engine.queue_body(body(&shape, 3, None, 3, BodySettings::new_dynamic()));
    for request in joints {
        engine.queue_joint(request);
    }
    let report = engine.prepare();
    Ok((engine, report))
}

#[test]
fn creation_failures_are_typed_and_commit_nothing() -> TestResult {
    let shape = cube()?;

    // The world is full.
    let mut engine = engine_with(WorldSettings::default().max_bodies(1))?;
    engine.queue_body(body(&shape, 1, None, 1, BodySettings::new_dynamic()));
    engine.queue_body(body(&shape, 2, None, 2, BodySettings::new_dynamic()));
    let report = engine.prepare();
    assert_eq!(
        report.creation_failures,
        [CreationFailure {
            owner: 2,
            object: CreationObject::Body,
            error: CreationError::Body(BodyError::TooManyBodies),
        }]
    );
    assert_eq!(report.created_bodies.len(), 1);
    assert_eq!(engine.body_of(2), None);
    assert_nothing_committed(&mut engine, (1, 0));

    // Native refuses a hinge from a body to itself.
    let (mut engine, report) = three_bodies_with(vec![hinge(10, None, 10, [2, 2])])?;
    assert_eq!(report.creation_failures.len(), 1);
    assert_eq!(report.creation_failures[0].owner, 10);
    assert!(matches!(
        report.creation_failures[0].error,
        CreationError::Joint(ConstraintError::InvalidValue(_))
    ));
    assert_eq!(engine.joint_of(10), None);
    assert_nothing_committed(&mut engine, (3, 0));

    // A body owner with no live body.
    let (mut engine, report) = three_bodies_with(vec![hinge(10, None, 10, [1, 99])])?;
    assert_eq!(
        report.creation_failures,
        [CreationFailure {
            owner: 10,
            object: CreationObject::Joint,
            error: CreationError::MissingBody { owner: 99 },
        }]
    );
    assert_nothing_committed(&mut engine, (3, 0));

    // A coupling whose reference owner has no live joint.
    let (mut engine, report) = three_bodies_with(vec![
        hinge(11, None, 11, [1, 2]),
        gear(20, None, 20, [2, 3], [11, 12]),
    ])?;
    assert_eq!(
        report.creation_failures,
        [CreationFailure {
            owner: 20,
            object: CreationObject::Joint,
            error: CreationError::MissingReference { owner: 12 },
        }]
    );
    let ab = engine.joint_of(11).ok_or("hinge missing")?;
    assert_eq!(engine.joints.couplings_of(ab.to_raw()).count(), 0);
    assert_nothing_committed(&mut engine, (3, 1));

    // A gear whose second reference is a slider.
    let (mut engine, report) = three_bodies_with(vec![
        hinge(11, None, 11, [1, 2]),
        slider(12, None, 12, [1, 3]),
        gear(20, None, 20, [2, 3], [11, 12]),
    ])?;
    assert_eq!(
        report.creation_failures,
        [CreationFailure {
            owner: 20,
            object: CreationObject::Joint,
            error: CreationError::WrongReferenceKind {
                owner: 12,
                kind: ConstraintType::Slider,
            },
        }]
    );
    let ab = engine.joint_of(11).ok_or("hinge missing")?;
    let ac = engine.joint_of(12).ok_or("slider missing")?;
    assert_eq!(engine.joints.couplings_of(ab.to_raw()).count(), 0);
    assert_eq!(engine.joints.couplings_of(ac.to_raw()).count(), 0);
    assert_nothing_committed(&mut engine, (3, 2));

    // Two bodies with one owner in one batch: the first by (key, spawn) wins.
    let mut engine = super::support::engine()?;
    let far = BodySettings::new_dynamic().position(RVec3::new(5.0, 0.0, 0.0));
    engine.queue_body(body(&shape, 1, None, 2, BodySettings::new_dynamic()));
    engine.queue_body(body(&shape, 1, None, 1, far));
    let report = engine.prepare();
    assert_eq!(
        report.creation_failures,
        [CreationFailure {
            owner: 1,
            object: CreationObject::Body,
            error: CreationError::OwnerTaken,
        }]
    );
    let id = engine.body_of(1).ok_or("body missing")?;
    assert_eq!(report.created_bodies, [(1, id)]);
    assert_eq!(engine.world().body(id)?.position().x, 5.0);
    assert_nothing_committed(&mut engine, (1, 0));

    // Two joints with one owner in one batch.
    let (mut engine, report) = three_bodies_with(vec![
        hinge(10, None, 15, [1, 2]),
        hinge(10, None, 14, [1, 3]),
    ])?;
    assert_eq!(
        report.creation_failures,
        [CreationFailure {
            owner: 10,
            object: CreationObject::Joint,
            error: CreationError::OwnerTaken,
        }]
    );
    let joint = engine.joint_of(10).ok_or("joint missing")?;
    let c = engine.body_of(3).ok_or("C missing")?;
    assert_eq!(
        engine.world().constraints_of_body(c).collect::<Vec<_>>(),
        [joint]
    );
    assert_nothing_committed(&mut engine, (3, 1));

    // An owner whose old body is blocked from removal keeps its reservation.
    let (mut engine, _) = three_bodies_with(Vec::new())?;
    let a = engine.body_of(1).ok_or("A missing")?;
    let b = engine.body_of(2).ok_or("B missing")?;
    let foreign = engine.world_mut().create_constraint(
        a,
        b,
        &HingeConstraintSettings::new(RVec3::ZERO, Z, X),
    )?;
    assert_eq!(engine.queue_body_removal(b), Ok(()));
    engine.queue_body(body(&shape, 2, None, 10, BodySettings::new_dynamic()));
    let report = engine.prepare();
    assert_eq!(
        report.removal_failures,
        [RemovalFailure {
            owner: 2,
            object: NativeObject::Body(b),
            error: RemovalError::Body(BodyError::UsedByConstraint(b)),
        }]
    );
    assert_eq!(
        report.creation_failures,
        [CreationFailure {
            owner: 2,
            object: CreationObject::Body,
            error: CreationError::OwnerTaken,
        }]
    );
    assert_eq!(engine.world().body_count(), 3);
    assert_eq!(engine.body_of(2), None);
    assert!(engine.world().contains_constraint(foreign));

    // Unblocked, the re-add in the same prepare is created after the removal.
    let (mut engine, _) = three_bodies_with(Vec::new())?;
    let b = engine.body_of(2).ok_or("B missing")?;
    assert_eq!(engine.queue_body_removal(b), Ok(()));
    engine.queue_body(body(&shape, 2, None, 10, BodySettings::new_dynamic()));
    let report = engine.prepare();
    assert_eq!(report.removal_failures, []);
    assert_eq!(report.creation_failures, []);
    assert_eq!(report.removed_bodies, [(2, b)]);
    let new_b = engine.body_of(2).ok_or("re-added B missing")?;
    assert_eq!(report.created_bodies, [(2, new_b)]);
    assert_ne!(new_b, b);
    assert_nothing_committed(&mut engine, (3, 0));
    Ok(())
}

#[test]
fn foreign_world_ids_are_rejected() -> TestResult {
    let mut engine1 = engine()?;
    let mut engine2 = engine()?;
    let scene1 = scene(&mut engine1, false)?;
    let scene2 = scene(&mut engine2, false)?;
    assert_eq!(scene1.b.to_raw(), scene2.b.to_raw());
    assert_eq!(scene1.ab.to_raw(), scene2.ab.to_raw());

    for id in [scene2.a, scene2.b, scene2.c, scene2.d] {
        assert_eq!(engine1.owner_of_body(id), None);
        assert_eq!(
            engine1.queue_body_removal(id),
            Err(QueueError::UnknownBody(id))
        );
    }
    for id in [scene2.ab, scene2.ac, scene2.ad, scene2.coupling] {
        assert_eq!(engine1.owner_of_joint(id), None);
        assert_eq!(
            engine1.queue_joint_removal(id),
            Err(QueueError::UnknownJoint(id))
        );
    }

    assert_eq!(engine1.prepare(), PrepareReport::default());
    for (engine, scene) in [(&mut engine1, scene1), (&mut engine2, scene2)] {
        let world = engine.world();
        assert_eq!((world.body_count(), world.constraint_count()), (4, 4));
        assert_eq!(engine.owner_of_body(scene.b), Some(B));
        assert_eq!(engine.owner_of_joint(scene.ab), Some(AB));
        assert!(engine.orphan_report().is_settled());
    }
    Ok(())
}
