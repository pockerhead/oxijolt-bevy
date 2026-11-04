//! Detach transactions of several outputs on the engine: creation in key order, one parent
//! publication, per-output failures without rollback, capacity, prechecks and the breach path,
//! proven on a real `PhysicsWorld`.
//!
//! Every test checks its native input first (`GATE broken: ...`), then the outcome.

use std::collections::BTreeSet;
use std::error::Error;
use std::sync::Arc;

use oxijolt::{
    BodyError, BodyId, BodySettings, MotionType, Quat, QueryFilter, RVec3, RayCast, Real, Shape,
    ShapeError, Vec3, WorldSettings,
};

use super::contacts::Sim;
use super::support::{TestResult, body, engine_with, hinge, key};
use crate::engine::compound_parts::CompoundPart;
use crate::engine::compounds::{
    Blocker, CompoundCommitError, CompoundRevision, DetachBatchOutcome, DetachOutput, DetachShape,
    DetachTxn,
};
use crate::engine::order::SpawnSeq;

/// The owner of the compound parent.
pub(super) const PARENT: u64 = 1;
/// The owner of a dynamic ball used as a neighbour or an owner that is already taken.
pub(super) const BALL: u64 = 2;
/// The owner of the first child; child `i` is owned by `CHILD + i`.
pub(super) const CHILD: u64 = 100;

/// The children of the test parent: six cubes of half extent 0.5 at local x = -5, -3, ..., 5.
pub(super) fn six_cubes() -> Result<Arc<[CompoundPart]>, Box<dyn Error>> {
    let shape = Arc::new(Shape::new_box(Vec3::new(0.5, 0.5, 0.5))?);
    let parts: Vec<CompoundPart> = (0..6u8)
        .map(|i| CompoundPart {
            owner: CHILD + u64::from(i),
            shape: Arc::clone(&shape),
            position: Vec3::new(-5.0 + 2.0 * f32::from(i), 0.0, 0.0),
            rotation: Quat::IDENTITY,
        })
        .collect();
    Ok(parts.into())
}

/// A sim without gravity (or with it) holding the compound parent of `parts` as revision 1, at
/// the origin, with `settings`.
pub(super) fn parent_sim(
    parts: &[CompoundPart],
    settings: BodySettings,
    world: WorldSettings,
) -> Result<Sim, Box<dyn Error>> {
    let mut sim = Sim {
        engine: engine_with(world)?,
        step: 0,
        substeps: 1,
    };
    let first = CompoundRevision::from_parts(parts, 1)?;
    let mut request = body(&first.shape, PARENT, None, PARENT, settings);
    request.compound = Some(first);
    sim.engine.queue_body(request);
    let report = sim.engine.prepare();
    assert_eq!(report.creation_failures, [], "GATE broken");
    Ok(sim)
}

/// A world without gravity.
pub(super) fn weightless() -> WorldSettings {
    WorldSettings::default().gravity(Vec3::ZERO)
}

/// A leaf output of child `index`, created at order `spawn`, with `settings`.
pub(super) fn leaf(
    parts: &[CompoundPart],
    index: usize,
    spawn: u64,
    settings: BodySettings,
) -> DetachOutput {
    let part = &parts[index];
    DetachOutput {
        owner: part.owner,
        key: (key(None, spawn), SpawnSeq(spawn)),
        parts: vec![index],
        shape: DetachShape::Leaf(Arc::clone(&part.shape)),
        settings,
        local: (part.position, part.rotation),
        is_static: false,
        inherit_mass: false,
    }
}

/// An island output of the children `indices` into the body of `owner`, created at order `spawn`.
pub(super) fn island(
    parts: &[CompoundPart],
    indices: &[usize],
    owner: u64,
    spawn: u64,
) -> Result<DetachOutput, Box<dyn Error>> {
    let revision = CompoundRevision::from_parts(indices.iter().map(|&i| &parts[i]), 1)?;
    Ok(DetachOutput {
        owner,
        key: (key(None, spawn), SpawnSeq(spawn)),
        parts: indices.to_vec(),
        shape: DetachShape::Island(revision),
        settings: BodySettings::new_dynamic(),
        local: (Vec3::ZERO, Quat::IDENTITY),
        is_static: false,
        inherit_mass: false,
    })
}

/// The transaction of `outputs` on the parent at revision 1, with the planned remainder (revision
/// 2) of every output's children.
pub(super) fn txn(
    parts: &Arc<[CompoundPart]>,
    outputs: Vec<DetachOutput>,
    certified: bool,
) -> Result<DetachTxn, Box<dyn Error>> {
    let taken: BTreeSet<usize> = outputs.iter().flat_map(|o| o.parts.clone()).collect();
    let planned = CompoundRevision::from_parts(
        parts
            .iter()
            .enumerate()
            .filter(|(i, _)| !taken.contains(i))
            .map(|(_, part)| part),
        2,
    )?;
    Ok(DetachTxn {
        parent: PARENT,
        order: (key(None, PARENT), SpawnSeq(PARENT)),
        base: Some(1),
        revision: 2,
        parts: Arc::clone(parts),
        planned,
        certified,
        whole_mass: None,
        outputs,
        publish_whole: false,
    })
}

/// A dynamic body that cannot be created: oxijolt refuses a zero mass.
pub(super) fn massless() -> BodySettings {
    BodySettings::new_dynamic().mass(0.0)
}

/// Runs one prepare with `txn` queued and returns its only batch outcome.
fn run(sim: &mut Sim, txn: DetachTxn) -> Result<DetachBatchOutcome, Box<dyn Error>> {
    sim.engine.queue_detach(txn);
    let mut report = sim.engine.prepare();
    assert_eq!(report.detach_batches.len(), 1, "one batch per transaction");
    Ok(report.detach_batches.remove(0))
}

/// The body and collider owner a vertical ray down through `(x, 0)` hits first.
fn hit_below(sim: &Sim, x: Real) -> Result<Option<(BodyId, u64)>, Box<dyn Error>> {
    let ray = RayCast::new(RVec3::new(x, 20.0, 0.0), Vec3::new(0.0, -40.0, 0.0));
    let hit = sim.engine.world().cast_ray(&ray, &QueryFilter::new())?;
    Ok(hit.and_then(|hit| {
        let collider = sim.engine.collider_of(hit.body, hit.sub_shape_id)?;
        Some((hit.body, collider))
    }))
}

/// The local x of child `index` of [`six_cubes`].
fn x_of(index: u8) -> Real {
    Real::from(-5.0 + 2.0 * f32::from(index))
}

/// The owners and results of `outcome`, in outcome order.
pub(super) fn results(
    outcome: &DetachBatchOutcome,
) -> Vec<(u64, Result<BodyId, CompoundCommitError>)> {
    outcome
        .outputs
        .iter()
        .map(|o| (o.owner, o.result.clone()))
        .collect()
}

/// The new body of the output of `owner` in `outcome`.
pub(super) fn created(outcome: &DetachBatchOutcome, owner: u64) -> Result<BodyId, Box<dyn Error>> {
    let output = outcome
        .outputs
        .iter()
        .find(|o| o.owner == owner)
        .ok_or("no outcome for the owner")?;
    output.result.clone().map_err(|e| format!("{e:?}").into())
}

#[test]
fn batch_creates_outputs_in_key_order_whatever_the_input_order() -> TestResult {
    let parts = six_cubes()?;
    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    let parent = sim.id(PARENT)?;
    for i in 0..6u8 {
        assert_eq!(
            hit_below(&sim, x_of(i))?,
            Some((parent, CHILD + u64::from(i))),
            "GATE broken"
        );
    }

    // Key order 102, 100, 101: neither the input order nor the owner order.
    let outputs = vec![
        leaf(&parts, 0, 20, BodySettings::new_dynamic()),
        leaf(&parts, 1, 30, BodySettings::new_dynamic()),
        leaf(&parts, 2, 10, BodySettings::new_dynamic()),
    ];
    let outcome = run(&mut sim, txn(&parts, outputs, true)?)?;
    let owners: Vec<u64> = outcome.outputs.iter().map(|o| o.owner).collect();
    assert_eq!(owners, [CHILD + 2, CHILD, CHILD + 1]);
    let ids = outcome
        .outputs
        .iter()
        .map(|o| o.result.clone())
        .collect::<Result<Vec<BodyId>, _>>()
        .map_err(|e| format!("{e:?}"))?;
    let raws: Vec<u32> = ids.iter().map(|id| id.to_raw()).collect();
    assert!(raws.is_sorted(), "creation follows the key order: {raws:?}");
    assert!(outcome.outputs.iter().all(|o| !o.breach));

    // One publication: the parent's revision 2 keeps 103..105, its slots name the right owners.
    let published = outcome.published.as_ref().ok_or("nothing published")?;
    assert_eq!(published.revision, 2);
    assert_eq!(published.slots, [CHILD + 3, CHILD + 4, CHILD + 5]);
    assert_eq!(sim.engine.compound_of(parent), Some(published));
    for i in 0..3u8 {
        let owner = CHILD + u64::from(i);
        assert_eq!(
            hit_below(&sim, x_of(i))?,
            Some((created(&outcome, owner)?, owner))
        );
        assert_eq!(sim.engine.body_of(owner), Some(created(&outcome, owner)?));
    }
    for i in 3..6u8 {
        assert_eq!(
            hit_below(&sim, x_of(i))?,
            Some((parent, CHILD + u64::from(i)))
        );
    }
    assert_eq!(sim.engine.world().body_count(), 4);
    Ok(())
}

#[test]
fn all_success_uses_the_planned_remainder() -> TestResult {
    let parts = six_cubes()?;
    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    let parent = sim.id(PARENT)?;
    let outputs = vec![
        leaf(&parts, 1, 10, BodySettings::new_dynamic()),
        leaf(&parts, 4, 11, BodySettings::new_dynamic()),
    ];
    let txn = txn(&parts, outputs, true)?;
    let planned = Arc::clone(&txn.planned);
    let outcome = run(&mut sim, txn)?;
    let published = outcome.published.as_ref().ok_or("nothing published")?;
    assert!(Arc::ptr_eq(published, &planned));
    let current = sim.engine.compound_of(parent).ok_or("no compound")?;
    assert!(Arc::ptr_eq(current, &planned));
    Ok(())
}

#[test]
fn one_failed_creation_keeps_its_children_in_the_parent() -> TestResult {
    let parts = six_cubes()?;
    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    let parent = sim.id(PARENT)?;
    let outputs = vec![
        leaf(&parts, 0, 10, BodySettings::new_dynamic()),
        leaf(&parts, 1, 11, massless()),
        leaf(&parts, 2, 12, BodySettings::new_dynamic()),
    ];
    let txn = txn(&parts, outputs, true)?;
    let planned = Arc::clone(&txn.planned);
    let outcome = run(&mut sim, txn)?;

    let results = results(&outcome);
    assert!(results[0].1.is_ok() && results[2].1.is_ok(), "{results:?}");
    assert!(
        matches!(
            results[1],
            (
                owner,
                Err(CompoundCommitError::Native(BodyError::InvalidValue(_)))
            ) if owner == CHILD + 1
        ),
        "{results:?}"
    );
    assert!(outcome.outputs.iter().all(|o| !o.breach));

    // The remainder of the created outputs: the failed child stays in the parent.
    let published = outcome.published.as_ref().ok_or("nothing published")?;
    assert!(!Arc::ptr_eq(published, &planned));
    assert_eq!(published.revision, 2);
    assert_eq!(
        published.slots,
        [CHILD + 1, CHILD + 3, CHILD + 4, CHILD + 5]
    );
    assert_eq!(hit_below(&sim, x_of(1))?, Some((parent, CHILD + 1)));
    assert_eq!(sim.engine.body_of(CHILD + 1), None);
    assert_eq!(
        hit_below(&sim, x_of(0))?,
        Some((created(&outcome, CHILD)?, CHILD))
    );
    assert_eq!(sim.engine.world().body_count(), 3);
    Ok(())
}

#[test]
fn failures_at_both_ends_and_all_failed() -> TestResult {
    // Both ends fail, the middle commits.
    let parts = six_cubes()?;
    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    let parent = sim.id(PARENT)?;
    let outputs = vec![
        leaf(&parts, 0, 10, massless()),
        leaf(&parts, 1, 11, BodySettings::new_dynamic()),
        leaf(&parts, 2, 12, massless()),
    ];
    let outcome = run(&mut sim, txn(&parts, outputs, true)?)?;
    let ok: Vec<bool> = outcome.outputs.iter().map(|o| o.result.is_ok()).collect();
    assert_eq!(ok, [false, true, false]);
    let published = outcome.published.as_ref().ok_or("nothing published")?;
    assert_eq!(
        published.slots,
        [CHILD, CHILD + 2, CHILD + 3, CHILD + 4, CHILD + 5]
    );
    assert_eq!(hit_below(&sim, x_of(0))?, Some((parent, CHILD)));
    assert_eq!(hit_below(&sim, x_of(2))?, Some((parent, CHILD + 2)));
    assert_eq!(sim.engine.world().body_count(), 2);

    // All fail: the parent is not touched and a sleeping neighbour on it stays asleep.
    let mut sim = parent_sim(&parts, BodySettings::new_static(), WorldSettings::default())?;
    let parent = sim.id(PARENT)?;
    sim.ball(BALL, 0.25, RVec3::new(5.0, 0.75, 0.0))?;
    sim.tick()?;
    sim.until_sleep(BALL)?;
    let ball = sim.id(BALL)?;
    assert!(!sim.engine.world().body(ball)?.is_active(), "GATE broken");
    let shape = Arc::clone(sim.engine.shape_of(parent).ok_or("no shape")?);
    let optimized = sim.engine.broad_phase_optimizations();
    let count = sim.engine.world().body_count();

    let outputs = vec![
        leaf(&parts, 3, 10, massless()),
        leaf(&parts, 4, 11, massless()),
        leaf(&parts, 5, 12, massless()),
    ];
    let outcome = run(&mut sim, txn(&parts, outputs, true)?)?;
    assert!(outcome.outputs.iter().all(|o| matches!(
        o.result,
        Err(CompoundCommitError::Native(BodyError::InvalidValue(_)))
    ) && !o.breach));
    assert_eq!(outcome.published, None);
    let now = sim.engine.shape_of(parent).ok_or("no shape")?;
    assert!(Arc::ptr_eq(now, &shape), "the parent's shape is unchanged");
    assert_eq!(sim.engine.compound_of(parent).map(|r| r.revision), Some(1));
    assert_eq!(sim.engine.world().body_count(), count);
    assert_eq!(sim.engine.broad_phase_optimizations(), optimized);
    assert!(!sim.engine.world().body(ball)?.is_active());
    sim.tick()?;
    assert!(!sim.engine.world().body(ball)?.is_active());
    Ok(())
}

#[test]
fn publish_whole_gives_a_static_parent_all_its_parts_when_nothing_was_created() -> TestResult {
    let parts = six_cubes()?;
    let all_failing = || {
        vec![
            leaf(&parts, 1, 10, massless()),
            leaf(&parts, 4, 11, massless()),
        ]
    };

    // Without the flag nothing is published.
    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    let parent = sim.id(PARENT)?;
    let outcome = run(&mut sim, txn(&parts, all_failing(), true)?)?;
    assert!(
        outcome.outputs.iter().all(|o| o.result.is_err()),
        "GATE broken"
    );
    assert_eq!(outcome.published, None);
    assert_eq!(sim.engine.compound_of(parent).map(|r| r.revision), Some(1));

    // With it the parent takes every part as the transaction's revision, the failed children
    // included, and each output still fails alone.
    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    let parent = sim.id(PARENT)?;
    let count = sim.engine.world().body_count();
    let mut whole = txn(&parts, all_failing(), true)?;
    whole.publish_whole = true;
    let outcome = run(&mut sim, whole)?;
    assert!(outcome.outputs.iter().all(|o| matches!(
        o.result,
        Err(CompoundCommitError::Native(BodyError::InvalidValue(_)))
    ) && !o.breach));
    let published = outcome.published.as_ref().ok_or("nothing published")?;
    assert_eq!(published.revision, 2);
    assert_eq!(
        published.slots,
        [CHILD, CHILD + 1, CHILD + 2, CHILD + 3, CHILD + 4, CHILD + 5]
    );
    assert_eq!(sim.engine.compound_of(parent), Some(published));
    for i in 0..6u8 {
        assert_eq!(
            hit_below(&sim, x_of(i))?,
            Some((parent, CHILD + u64::from(i)))
        );
    }
    assert_eq!(sim.engine.world().body_count(), count);

    // A moving parent is not covered: nothing is published.
    let mut sim = parent_sim(&parts, BodySettings::new_dynamic(), weightless())?;
    let parent = sim.id(PARENT)?;
    let mut whole = txn(&parts, all_failing(), true)?;
    whole.publish_whole = true;
    let outcome = run(&mut sim, whole)?;
    assert!(
        outcome.outputs.iter().all(|o| o.result.is_err()),
        "GATE broken"
    );
    assert_eq!(outcome.published, None);
    assert_eq!(sim.engine.compound_of(parent).map(|r| r.revision), Some(1));
    Ok(())
}

#[test]
fn capacity_commits_the_outputs_that_fit_in_order() -> TestResult {
    let parts = six_cubes()?;
    for room in [0u32, 1, 3] {
        let world = weightless().max_bodies(1 + room);
        let mut sim = parent_sim(&parts, BodySettings::new_static(), world)?;
        assert_eq!(sim.engine.world().body_count(), 1, "GATE broken");
        // Key order is the reverse of the child order.
        let outputs = (0..5)
            .map(|i| leaf(&parts, i, 50 - i as u64, BodySettings::new_dynamic()))
            .collect();
        let outcome = run(&mut sim, txn(&parts, outputs, true)?)?;
        let owners: Vec<u64> = outcome.outputs.iter().map(|o| o.owner).collect();
        assert_eq!(owners, [CHILD + 4, CHILD + 3, CHILD + 2, CHILD + 1, CHILD]);
        for (n, output) in outcome.outputs.iter().enumerate() {
            if n < room as usize {
                assert!(output.result.is_ok(), "room {room}: {output:?}");
            } else {
                assert_eq!(
                    output.result,
                    Err(CompoundCommitError::Native(BodyError::TooManyBodies)),
                    "room {room}"
                );
            }
            assert!(!output.breach);
        }
        assert_eq!(sim.engine.world().body_count(), 1 + room);
        assert_eq!(outcome.published.is_some(), room > 0);
        // The parent keeps every child whose output did not fit.
        let slots = sim
            .engine
            .compound_of(sim.id(PARENT)?)
            .map(|r| r.slots.clone())
            .ok_or("no compound")?;
        let kept: Vec<u64> = (0..6)
            .map(|i| CHILD + i)
            .filter(|&owner| owner == CHILD + 5 || owner < CHILD + 5 - u64::from(room))
            .collect();
        assert_eq!(slots, kept, "room {room}");
    }
    Ok(())
}

#[test]
fn prechecks_fail_or_retry_the_whole_batch() -> TestResult {
    let parts = six_cubes()?;
    let two = |parts: &Arc<[CompoundPart]>| {
        txn(
            parts,
            vec![
                leaf(parts, 0, 10, BodySettings::new_dynamic()),
                leaf(parts, 1, 11, BodySettings::new_dynamic()),
            ],
            true,
        )
    };
    let every = |outcome: &DetachBatchOutcome, error: &CompoundCommitError| {
        assert_eq!(outcome.outputs.len(), 2);
        assert_eq!(outcome.published, None);
        for output in &outcome.outputs {
            assert_eq!(&output.result, &Err(error.clone()));
            assert!(!output.breach);
        }
    };

    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    let mut missing = two(&parts)?;
    missing.parent = 99;
    every(&run(&mut sim, missing)?, &CompoundCommitError::MissingBody);
    let mut stale = two(&parts)?;
    stale.base = Some(7);
    every(
        &run(&mut sim, stale)?,
        &CompoundCommitError::Stale { current: Some(1) },
    );
    assert_eq!(sim.engine.world().body_count(), 1);

    for (settings, motion) in [
        (BodySettings::new_dynamic(), MotionType::Dynamic),
        (BodySettings::new_kinematic(), MotionType::Kinematic),
    ] {
        let mut moving = parent_sim(&parts, settings, weightless())?;
        let outcome = run(&mut moving, two(&parts)?)?;
        assert!(
            outcome.outputs.iter().all(|output| output.result.is_ok()),
            "{motion:?}: {outcome:?}"
        );
        assert_eq!(moving.engine.world().body_count(), 3);
    }

    // At the hinge point, between children 2 and 3.
    sim.ball(BALL, 0.25, RVec3::ZERO)?;
    sim.engine.queue_joint(hinge(7, None, 7, [PARENT, BALL]));
    let report = sim.engine.prepare();
    let (_, joint) = *report
        .created_joints
        .first()
        .ok_or_else(|| format!("GATE broken: no joint: {:?}", report.creation_failures))?;
    every(
        &run(&mut sim, two(&parts)?)?,
        &CompoundCommitError::UsedByConstraint(vec![Blocker {
            id: joint,
            owner: Some(7),
        }]),
    );
    assert_eq!(sim.engine.world().body_count(), 2);
    assert_eq!(
        sim.engine.compound_of(sim.id(PARENT)?).map(|r| r.revision),
        Some(1)
    );
    Ok(())
}

#[test]
fn owner_taken_retries_only_that_output() -> TestResult {
    let parts = six_cubes()?;
    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    let parent = sim.id(PARENT)?;
    // The owner of child 1 already holds a body.
    sim.ball(CHILD + 1, 0.25, RVec3::new(0.0, 5.0, 0.0))?;
    sim.engine.prepare();
    let ball = sim.id(CHILD + 1)?;
    // Child 3's output names the owner of child 2's output too.
    let mut twin = leaf(&parts, 3, 13, BodySettings::new_dynamic());
    twin.owner = CHILD + 2;
    let outputs = vec![
        leaf(&parts, 0, 10, BodySettings::new_dynamic()),
        leaf(&parts, 1, 11, BodySettings::new_dynamic()),
        leaf(&parts, 2, 12, BodySettings::new_dynamic()),
        twin,
    ];
    let outcome = run(&mut sim, txn(&parts, outputs, true)?)?;
    let results = results(&outcome);
    assert!(results[0].1.is_ok() && results[2].1.is_ok(), "{results:?}");
    assert_eq!(results[1].1, Err(CompoundCommitError::OwnerTaken));
    assert_eq!(results[3].1, Err(CompoundCommitError::OwnerTaken));
    assert_eq!(sim.engine.body_of(CHILD + 1), Some(ball));
    let published = outcome.published.as_ref().ok_or("nothing published")?;
    assert_eq!(
        published.slots,
        [CHILD + 1, CHILD + 3, CHILD + 4, CHILD + 5]
    );
    assert_eq!(hit_below(&sim, x_of(3))?, Some((parent, CHILD + 3)));
    Ok(())
}

#[test]
fn motion_types_and_island_outputs() -> TestResult {
    let parts = six_cubes()?;
    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    let parent = sim.id(PARENT)?;
    let optimized = sim.engine.broad_phase_optimizations();
    let island = island(&parts, &[3, 4], 50, 13)?;
    let DetachShape::Island(revision) = &island.shape else {
        return Err("GATE broken: not an island".into());
    };
    let revision = Arc::clone(revision);
    let outputs = vec![
        leaf(&parts, 0, 10, BodySettings::new_static()),
        leaf(&parts, 1, 11, BodySettings::new_kinematic()),
        leaf(&parts, 2, 12, BodySettings::new_dynamic()),
        island,
    ];
    let outcome = run(&mut sim, txn(&parts, outputs, true)?)?;
    for (owner, motion) in [
        (CHILD, MotionType::Static),
        (CHILD + 1, MotionType::Kinematic),
        (CHILD + 2, MotionType::Dynamic),
        (50, MotionType::Dynamic),
    ] {
        let id = created(&outcome, owner)?;
        assert_eq!(sim.engine.world().body(id)?.motion_type(), motion);
        assert_eq!(sim.engine.world().body(id)?.user_data(), owner);
    }
    let id = created(&outcome, 50)?;
    // The island keeps its own revision record; the parent keeps child 5 only.
    assert_eq!(sim.engine.compound_of(id), Some(&revision));
    assert_eq!(hit_below(&sim, x_of(3))?, Some((id, CHILD + 3)));
    assert_eq!(hit_below(&sim, x_of(4))?, Some((id, CHILD + 4)));
    assert_eq!(hit_below(&sim, x_of(5))?, Some((parent, CHILD + 5)));
    assert_eq!(sim.engine.broad_phase_optimizations(), optimized + 1);
    Ok(())
}

/// The near-limit counterexample: two large spheres 3 km apart and a tiny one beside the second.
/// The whole builds, and without the second large sphere the centre of mass moves so far that the
/// tiny one leaves the extent limit.
fn three_spheres() -> Result<Arc<[CompoundPart]>, ShapeError> {
    let large = Arc::new(Shape::new_sphere(0.5)?);
    let tiny = Arc::new(Shape::new_sphere(0.005)?);
    let part = |shape: &Arc<Shape>, x: f32, owner: u64| CompoundPart {
        owner,
        shape: Arc::clone(shape),
        position: Vec3::new(x, 0.0, 0.0),
        rotation: Quat::IDENTITY,
    };
    Ok(vec![
        part(&large, -1500.0, CHILD),
        part(&large, 1500.0, CHILD + 1),
        part(&tiny, 1501.0, CHILD + 2),
    ]
    .into())
}

#[test]
fn forged_certificate_reaches_the_breach_path() -> TestResult {
    let parts = three_spheres()?;
    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    let parent = sim.id(PARENT)?;
    let shape = Arc::clone(sim.engine.shape_of(parent).ok_or("no shape")?);
    let without = |taken: &[usize]| {
        CompoundRevision::from_parts(
            parts
                .iter()
                .enumerate()
                .filter(|(i, _)| !taken.contains(i))
                .map(|(_, part)| part),
            2,
        )
    };
    assert!(
        without(&[1, 2]).is_ok(),
        "GATE broken: the planned remainder"
    );
    assert!(without(&[1]).is_err(), "GATE broken: the partial remainder");

    // The large sphere is created, the tiny one is below the minimum mass: `R(S)` cannot build.
    let outputs = vec![
        leaf(&parts, 1, 10, BodySettings::new_dynamic()),
        leaf(&parts, 2, 11, BodySettings::new_dynamic()),
    ];
    let outcome = run(&mut sim, txn(&parts, outputs, true)?)?;
    assert!(outcome.outputs.iter().all(|o| o.breach), "{outcome:?}");
    assert!(
        matches!(
            outcome.outputs[0].result,
            Err(CompoundCommitError::Remainder(ShapeError::InvalidValue(_)))
        ),
        "{outcome:?}"
    );
    assert!(
        matches!(
            outcome.outputs[1].result,
            Err(CompoundCommitError::Native(BodyError::InvalidValue(_)))
        ),
        "{outcome:?}"
    );
    assert_eq!(outcome.published, None);
    assert_eq!(sim.engine.world().body_count(), 1);
    assert_eq!(sim.engine.body_of(CHILD + 1), None);
    let now = sim.engine.shape_of(parent).ok_or("no shape")?;
    assert!(Arc::ptr_eq(now, &shape));
    assert!(sim.engine.orphan_report().is_settled());
    Ok(())
}

/// Two outputs of an uncertified transaction: refused whole as a breach, nothing created.
fn uncertified_batch() -> TestResult {
    let parts = six_cubes()?;
    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    let outputs = vec![
        leaf(&parts, 0, 10, BodySettings::new_dynamic()),
        leaf(&parts, 1, 11, BodySettings::new_dynamic()),
    ];
    let outcome = run(&mut sim, txn(&parts, outputs, false)?)?;
    for output in &outcome.outputs {
        assert!(output.breach);
        assert!(matches!(
            output.result,
            Err(CompoundCommitError::Remainder(ShapeError::InvalidValue(_)))
        ));
    }
    assert_eq!(outcome.published, None);
    assert_eq!(sim.engine.world().body_count(), 1);
    Ok(())
}

/// The engine contract: a transaction of several outputs must be certified. Debug builds stop at
/// the `debug_assert!`; release builds refuse the whole transaction through the breach path. The
/// panic is caught here rather than with `should_panic`, so the test reports a plain pass to the
/// exact-name CI gate.
#[test]
fn uncertified_transaction_with_two_outputs_is_refused_by_the_engine_contract() -> TestResult {
    let run = std::panic::catch_unwind(uncertified_batch);
    if cfg!(debug_assertions) {
        let payload = run.err().ok_or("the debug assertion did not fire")?;
        let message = payload
            .downcast_ref::<String>()
            .map(String::as_str)
            .or_else(|| payload.downcast_ref::<&str>().copied())
            .unwrap_or_default();
        if !message.contains("extent-certified") {
            return Err(format!("unexpected panic: {message}").into());
        }
        Ok(())
    } else {
        run.map_err(|_| "the release build panicked")?
    }
}
