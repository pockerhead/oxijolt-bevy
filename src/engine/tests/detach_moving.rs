//! Detach transactions of moving (dynamic and kinematic) parents on the engine: point velocities,
//! the settings check per output, the one final remainder check, the output-by-output fallback,
//! capacity, mass shares, constraints and pending loads, proven on a real `PhysicsWorld`.
//!
//! Every test checks its native input first (`GATE broken: ...`), then the outcome. A native
//! allocation failure after the checks (`BodyError::AllocationFailed`) cannot be produced here
//! without fault injection; its containment is covered by reading only.

use std::error::Error;
use std::sync::Arc;

use oxijolt::{
    BodyError, BodyId, BodySettings, MotionType, Quat, RVec3, Shape, Vec3, WorldSettings,
};

use super::contacts::Sim;
use super::detach_batch::{
    BALL, CHILD, PARENT, created, leaf, massless, parent_sim, results, six_cubes, txn, weightless,
};
use super::support::{TestResult, hinge};
use crate::engine::compound_parts::CompoundPart;
use crate::engine::compounds::{
    Blocker, CompoundCommitError, DetachBatchOutcome, DetachProfile, DetachShape, DetachTxn,
};
use crate::engine::detach_motion::share;

/// Runs one prepare with `txn` queued and returns its only batch outcome and the profile.
fn run(
    sim: &mut Sim,
    txn: DetachTxn,
) -> Result<(DetachBatchOutcome, DetachProfile), Box<dyn Error>> {
    sim.engine.queue_detach(txn);
    let mut report = sim.engine.prepare();
    assert_eq!(report.detach_batches.len(), 1, "one batch per transaction");
    Ok((report.detach_batches.remove(0), report.detach_profile))
}

/// The parent's centre of mass, velocity and angular velocity, natively.
fn motion_of(sim: &Sim, id: BodyId) -> Result<(RVec3, Vec3, Vec3), Box<dyn Error>> {
    let body = sim.engine.world().body(id)?;
    Ok((
        body.center_of_mass_position(),
        body.linear_velocity(),
        body.angular_velocity(),
    ))
}

/// `a − b` in `f64`.
#[allow(
    clippy::unnecessary_cast,
    reason = "`Real` is `f32` unless `double-precision` makes it `f64`"
)]
fn minus(a: RVec3, b: RVec3) -> [f64; 3] {
    [(a.x - b.x) as f64, (a.y - b.y) as f64, (a.z - b.z) as f64]
}

/// `v + ω × (c − c0)` in `f64`.
fn point_velocity((c0, v, w): (RVec3, Vec3, Vec3), c: RVec3) -> [f64; 3] {
    let d = minus(c, c0);
    let [vx, vy, vz] = [v.x, v.y, v.z].map(f64::from);
    let [wx, wy, wz] = [w.x, w.y, w.z].map(f64::from);
    [
        vx + wy * d[2] - wz * d[1],
        vy + wz * d[0] - wx * d[2],
        vz + wx * d[1] - wy * d[0],
    ]
}

/// The largest component difference between `a` and `b`.
fn off(a: Vec3, b: [f64; 3]) -> f64 {
    [a.x, a.y, a.z]
        .map(f64::from)
        .iter()
        .zip(b)
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max)
}

fn bits(v: Vec3) -> [u32; 3] {
    [v.x, v.y, v.z].map(f32::to_bits)
}

/// A child of shape `shape` at `position` with `rotation`, owned by `owner`.
fn part(shape: &Arc<Shape>, position: Vec3, rotation: Quat, owner: u64) -> CompoundPart {
    CompoundPart {
        owner,
        shape: Arc::clone(shape),
        position,
        rotation,
    }
}

/// The asymmetric parent of the velocity test: a large cube at local x = -1.5, a smaller turned
/// cube at (1.2, 0.3, 0), a third at (0, 0, 1.4) and a small one at (0, 1.5, 0); the centre of mass
/// is far from the origin.
fn asymmetric() -> Result<Arc<[CompoundPart]>, Box<dyn Error>> {
    let large = Arc::new(Shape::new_box(Vec3::new(0.5, 0.5, 0.5))?);
    let small = Arc::new(Shape::new_box(Vec3::new(0.25, 0.25, 0.25))?);
    let flat = Arc::new(Shape::new_box(Vec3::new(0.35, 0.1, 0.2))?);
    let turned = Quat::from_xyzw(0.0, 0.0, 0.258_819_04, 0.965_925_8);
    Ok(vec![
        part(&large, Vec3::new(-1.5, 0.0, 0.0), Quat::IDENTITY, CHILD),
        part(&small, Vec3::new(1.2, 0.3, 0.0), turned, CHILD + 1),
        part(&flat, Vec3::new(0.0, 0.0, 1.4), Quat::IDENTITY, CHILD + 2),
        part(&small, Vec3::new(0.0, 1.5, 0.0), Quat::IDENTITY, CHILD + 3),
    ]
    .into())
}

/// The settings of a moving parent of motion `motion` away from the origin, turned, at v = (3, 1,
/// 0) m/s and ω = (0, 2, 1) rad/s.
fn moving(motion: MotionType) -> BodySettings {
    let settings = match motion {
        MotionType::Kinematic => BodySettings::new_kinematic(),
        _ => BodySettings::new_dynamic(),
    };
    settings
        .position(RVec3::new(1.0, 2.0, 3.0))
        .rotation(Quat::from_xyzw(0.0, 0.382_683_43, 0.0, 0.923_879_5))
        .linear_velocity(Vec3::new(3.0, 1.0, 0.0))
        .angular_velocity(Vec3::new(0.0, 2.0, 1.0))
}

#[test]
fn detach_from_a_moving_parent_gives_point_velocities() -> TestResult {
    let parts = asymmetric()?;
    for motion in [MotionType::Dynamic, MotionType::Kinematic] {
        let mut sim = parent_sim(&parts, moving(motion), weightless())?;
        let parent = sim.id(PARENT)?;
        let before = motion_of(&sim, parent)?;
        let origin = sim.engine.world().body(parent)?.position();
        let gap = minus(before.0, origin);
        assert!(
            gap.iter().map(|x| x.abs()).fold(0.0, f64::max) > 0.3,
            "GATE broken: the centre of mass is at the origin: {gap:?}"
        );
        let mut kinematic = leaf(&parts, 2, 12, BodySettings::new_kinematic());
        kinematic.is_static = false;
        let mut fixed = leaf(&parts, 0, 10, BodySettings::new_static());
        fixed.is_static = true;
        let outputs = vec![
            fixed,
            leaf(&parts, 1, 11, BodySettings::new_dynamic()),
            kinematic,
        ];
        let (outcome, _) = run(&mut sim, txn(&parts, outputs, true)?)?;
        let what = format!("{motion:?} parent");

        for owner in [CHILD + 1, CHILD + 2] {
            let id = created(&outcome, owner)?;
            let body = sim.engine.world().body(id)?;
            let expected = point_velocity(before, body.center_of_mass_position());
            let linear = body.linear_velocity();
            assert!(
                off(linear, expected) <= 1e-5,
                "{what}: {linear:?} vs {expected:?}"
            );
            assert_eq!(bits(body.angular_velocity()), bits(before.2), "{what}");
        }
        let fixed = sim.engine.world().body(created(&outcome, CHILD)?)?;
        assert_eq!(fixed.motion_type(), MotionType::Static, "GATE broken");
        assert_eq!(bits(fixed.linear_velocity()), [0; 3], "{what}: exact +0.0");
        assert_eq!(bits(fixed.angular_velocity()), [0; 3], "{what}: exact +0.0");

        let body = sim.engine.world().body(parent)?;
        assert_eq!(body.motion_type(), motion, "{what}");
        assert_eq!(bits(body.angular_velocity()), bits(before.2), "{what}");
        if motion == MotionType::Dynamic {
            let expected = point_velocity(before, body.center_of_mass_position());
            let linear = body.linear_velocity();
            assert!(
                off(linear, expected) <= 1e-5,
                "{what}: remainder {linear:?}"
            );
            // Without the correction it would keep the old centre's velocity.
            assert!(
                off(before.1, expected) > 0.1,
                "GATE broken: no correction to see"
            );
        } else {
            assert_eq!(bits(body.linear_velocity()), bits(before.1), "{what}");
        }
        assert_eq!(
            sim.engine.compound_of(parent).map(|r| r.slots.clone()),
            Some(vec![CHILD + 3])
        );
    }
    Ok(())
}

#[test]
fn a_batch_whose_final_remainder_is_accepted_checks_it_once() -> TestResult {
    let parts = six_cubes()?;
    let mut sim = parent_sim(&parts, moving(MotionType::Dynamic), weightless())?;
    let outputs = (0..4)
        .map(|i| leaf(&parts, i, 10 + i as u64, BodySettings::new_dynamic()))
        .collect();
    let (outcome, profile) = run(&mut sim, txn(&parts, outputs, true)?)?;
    assert!(
        outcome
            .outputs
            .iter()
            .all(|o| o.result.is_ok() && !o.breach)
    );
    assert_eq!((profile.checks, profile.body_checks), (1, 4));
    assert_eq!((profile.fallback_commits, profile.fallback_outputs), (0, 0));
    let published = outcome.published.as_ref().ok_or("nothing published")?;
    assert_eq!(published.slots, [CHILD + 4, CHILD + 5]);
    assert_eq!(sim.engine.world().body_count(), 5);
    Ok(())
}

#[test]
fn a_body_check_refusal_fails_only_its_output() -> TestResult {
    let parts = six_cubes()?;
    for motion in [MotionType::Dynamic, MotionType::Kinematic] {
        let mut sim = parent_sim(&parts, moving(motion), weightless())?;
        let outputs = vec![
            leaf(&parts, 0, 10, BodySettings::new_dynamic()),
            leaf(&parts, 1, 11, massless()),
            leaf(&parts, 2, 12, BodySettings::new_dynamic()),
        ];
        let (outcome, profile) = run(&mut sim, txn(&parts, outputs, true)?)?;
        let results = results(&outcome);
        assert!(results[0].1.is_ok() && results[2].1.is_ok(), "{results:?}");
        assert!(
            matches!(
                results[1].1,
                Err(CompoundCommitError::Native(BodyError::InvalidValue(_)))
            ),
            "{results:?}"
        );
        assert!(outcome.outputs.iter().all(|o| !o.breach));
        assert_eq!((profile.checks, profile.body_checks), (1, 3));
        assert_eq!(profile.fallback_commits, 0);
        // The refused output's child stays; nothing was created and removed.
        let published = outcome.published.as_ref().ok_or("nothing published")?;
        assert_eq!(
            published.slots,
            [CHILD + 1, CHILD + 3, CHILD + 4, CHILD + 5]
        );
        assert_eq!(sim.engine.world().body_count(), 3);
        assert_eq!(sim.engine.body_of(CHILD + 1), None);
    }
    Ok(())
}

/// The fixture parent of the fallback tests: a cube of half 0.25 (A, owner `CHILD`) at the
/// origin, a cube of half 0.004 (T, 5.1e-4 kg, `CHILD + 1`) at x = 1 and, with `with_d`, a cube
/// of half 0.003 (D, `CHILD + 2`) at x = -1. Every remainder without A weighs less than
/// `MIN_MASS`, so a dynamic parent refuses it.
pub(super) fn tiny_parts(with_d: bool) -> Result<Arc<[CompoundPart]>, Box<dyn Error>> {
    let a = Arc::new(Shape::new_box(Vec3::new(0.25, 0.25, 0.25))?);
    let t = Arc::new(Shape::new_box(Vec3::new(0.004, 0.004, 0.004))?);
    let d = Arc::new(Shape::new_box(Vec3::new(0.003, 0.003, 0.003))?);
    let mut parts = vec![
        part(&a, Vec3::ZERO, Quat::IDENTITY, CHILD),
        part(&t, Vec3::new(1.0, 0.0, 0.0), Quat::IDENTITY, CHILD + 1),
    ];
    if with_d {
        parts.push(part(
            &d,
            Vec3::new(-1.0, 0.0, 0.0),
            Quat::IDENTITY,
            CHILD + 2,
        ));
    }
    Ok(parts.into())
}

/// The native verdicts the fallback fixtures rest on, checked on `sim`'s parent.
pub(super) fn check_tiny_fixture(sim: &mut Sim, parts: &[CompoundPart]) -> TestResult {
    let parent = sim.id(PARENT)?;
    let without = |taken: &[usize]| {
        crate::engine::compounds::CompoundRevision::from_parts(
            parts
                .iter()
                .enumerate()
                .filter(|(i, _)| !taken.contains(i))
                .map(|(_, part)| part),
            9,
        )
    };
    let refused = without(&[0])?;
    let verdict = sim
        .engine
        .world_mut()
        .body_mut(parent)?
        .check_shape(&refused.shape, None);
    assert!(
        matches!(verdict, Err(BodyError::InvalidValue(_))),
        "GATE broken: the remainder without A is accepted: {verdict:?}"
    );
    if parts.len() == 3 {
        let accepted = without(&[2])?;
        let verdict = sim
            .engine
            .world_mut()
            .body_mut(parent)?
            .check_shape(&accepted.shape, None);
        assert_eq!(verdict, Ok(()), "GATE broken: the remainder {{A, T}}");
    }
    Ok(())
}

#[test]
fn a_refused_remainder_creates_nothing() -> TestResult {
    let parts = tiny_parts(false)?;
    for resting in [true, false] {
        let settings = if resting {
            BodySettings::new_dynamic()
        } else {
            moving(MotionType::Dynamic)
        };
        let world = if resting {
            WorldSettings::default().gravity(Vec3::ZERO)
        } else {
            weightless()
        };
        let mut sim = parent_sim(&parts, settings, world)?;
        check_tiny_fixture(&mut sim, &parts)?;
        let parent = sim.id(PARENT)?;
        if resting {
            // A ball resting on A: asleep with the parent, and woken by any shape change.
            sim.ball(BALL, 0.25, RVec3::new(0.0, 0.5, 0.0))?;
            sim.tick()?;
            sim.until_sleep(BALL)?;
            let ball = sim.id(BALL)?;
            assert!(!sim.engine.world().body(ball)?.is_active(), "GATE broken");
        }
        let shape = Arc::clone(sim.engine.shape_of(parent).ok_or("no shape")?);
        let count = sim.engine.world().body_count();
        let state = sim.engine.world().save_state();
        let (mass, linear, angular) = {
            let body = sim.engine.world().body(parent)?;
            let mass = body.mass().map(f32::to_bits);
            (
                mass,
                bits(body.linear_velocity()),
                bits(body.angular_velocity()),
            )
        };

        let outputs = vec![leaf(&parts, 0, 10, BodySettings::new_dynamic())];
        let (outcome, profile) = run(&mut sim, txn(&parts, outputs, true)?)?;
        let what = format!("resting {resting}");
        assert!(
            matches!(
                outcome.outputs[0].result,
                Err(CompoundCommitError::RemainderRefused(
                    BodyError::InvalidValue(_)
                ))
            ),
            "{what}: {outcome:?}"
        );
        assert!(!outcome.outputs[0].breach);
        assert_eq!(outcome.published, None);
        // The final verdict is reused by the fallback's only candidate.
        assert_eq!((profile.checks, profile.body_checks), (1, 1), "{what}");
        assert_eq!((profile.fallback_commits, profile.fallback_outputs), (1, 1));
        assert_eq!(sim.engine.world().body_count(), count, "{what}");
        assert_eq!(sim.engine.compound_of(parent).map(|r| r.revision), Some(1));
        let now = sim.engine.shape_of(parent).ok_or("no shape")?;
        assert!(
            Arc::ptr_eq(now, &shape),
            "{what}: the parent's shape is unchanged"
        );
        let body = sim.engine.world().body(parent)?;
        assert_eq!(body.mass().map(f32::to_bits), mass, "{what}");
        assert_eq!(bits(body.linear_velocity()), linear, "{what}");
        assert_eq!(bits(body.angular_velocity()), angular, "{what}");
        if resting {
            let ball = sim.id(BALL)?;
            assert!(!sim.engine.world().body(ball)?.is_active(), "{what}");
            assert!(!sim.engine.world().body(parent)?.is_active(), "{what}");
        }
        sim.engine.world_mut().restore_state(&state)?;
    }
    Ok(())
}

#[test]
fn a_refused_output_lets_later_outputs_commit() -> TestResult {
    let parts = tiny_parts(true)?;
    let mut sim = parent_sim(&parts, BodySettings::new_dynamic(), weightless())?;
    check_tiny_fixture(&mut sim, &parts)?;
    let parent = sim.id(PARENT)?;
    // A, then D with its own mass: the final remainder {T} is refused.
    let outputs = vec![
        leaf(&parts, 0, 10, BodySettings::new_dynamic()),
        leaf(&parts, 2, 11, BodySettings::new_dynamic().mass(1.0)),
    ];
    let (outcome, profile) = run(&mut sim, txn(&parts, outputs, true)?)?;
    let results = results(&outcome);
    assert!(
        matches!(
            results[0],
            (owner, Err(CompoundCommitError::RemainderRefused(_))) if owner == CHILD
        ),
        "{results:?}"
    );
    let d = created(&outcome, CHILD + 2)?;
    assert!(outcome.outputs.iter().all(|o| !o.breach));
    // The final {T}, A's {T, D} and D's {A, T}.
    assert_eq!(profile.checks, 3);
    assert_eq!((profile.fallback_commits, profile.fallback_outputs), (1, 2));
    let published = outcome.published.as_ref().ok_or("nothing published")?;
    assert_eq!(published.slots, [CHILD, CHILD + 1]);
    assert_eq!(sim.engine.compound_of(parent), Some(published));
    assert_eq!(sim.engine.body_of(CHILD + 2), Some(d));
    assert_eq!(sim.engine.world().body_count(), 2);
    Ok(())
}

#[test]
fn one_free_slot_lets_the_fallback_reconsider_an_excluded_output() -> TestResult {
    let parts = tiny_parts(true)?;
    let mut sim = parent_sim(
        &parts,
        BodySettings::new_dynamic(),
        weightless().max_bodies(2),
    )?;
    check_tiny_fixture(&mut sim, &parts)?;
    assert_eq!(
        sim.engine.world().body_count(),
        1,
        "GATE broken: one free slot"
    );
    // The speculative selection takes A (and its slot) and excludes D; its remainder {T, D} is
    // refused, so the fallback refuses A and still has the slot for D.
    let outputs = vec![
        leaf(&parts, 0, 10, BodySettings::new_dynamic()),
        leaf(&parts, 2, 11, BodySettings::new_dynamic().mass(1.0)),
    ];
    let (outcome, profile) = run(&mut sim, txn(&parts, outputs, true)?)?;
    let results = results(&outcome);
    assert!(
        matches!(results[0].1, Err(CompoundCommitError::RemainderRefused(_))),
        "{results:?}"
    );
    assert!(results[1].1.is_ok(), "{results:?}");
    assert!(outcome.outputs.iter().all(|o| !o.breach));
    // The final {T, D}, its refusal reused for A, and D's {A, T}.
    assert_eq!(profile.checks, 2);
    assert_eq!((profile.fallback_commits, profile.fallback_outputs), (1, 2));
    assert_eq!(sim.engine.world().body_count(), 2);
    Ok(())
}

#[test]
fn an_owner_refused_in_the_fallback_is_free_for_a_later_output() -> TestResult {
    let parts = tiny_parts(true)?;
    let mut sim = parent_sim(&parts, BodySettings::new_dynamic(), weightless())?;
    check_tiny_fixture(&mut sim, &parts)?;
    // A and D name one owner: the selection excludes D for the owner, the fallback refuses A.
    let mut twin = leaf(&parts, 2, 11, BodySettings::new_dynamic().mass(1.0));
    twin.owner = CHILD;
    let outputs = vec![leaf(&parts, 0, 10, BodySettings::new_dynamic()), twin];
    let (outcome, _) = run(&mut sim, txn(&parts, outputs, true)?)?;
    assert!(
        matches!(
            outcome.outputs[0].result,
            Err(CompoundCommitError::RemainderRefused(_))
        ),
        "{outcome:?}"
    );
    let id = outcome.outputs[1]
        .result
        .clone()
        .map_err(|e| format!("{e:?}"))?;
    assert_eq!(sim.engine.body_of(CHILD), Some(id));
    assert!(outcome.outputs.iter().all(|o| !o.breach));
    Ok(())
}

#[test]
fn a_full_world_fails_the_outputs_past_its_room() -> TestResult {
    let parts = six_cubes()?;
    for room in [0u32, 2, 4, 10] {
        let world = weightless().max_bodies(1 + room);
        let mut sim = parent_sim(&parts, moving(MotionType::Dynamic), world)?;
        assert_eq!(sim.engine.world().body_count(), 1, "GATE broken");
        // Key order is the reverse of the child order.
        let outputs = (0..4)
            .map(|i| leaf(&parts, i, 50 - i as u64, BodySettings::new_dynamic()))
            .collect();
        let (outcome, profile) = run(&mut sim, txn(&parts, outputs, true)?)?;
        let owners: Vec<u64> = outcome.outputs.iter().map(|o| o.owner).collect();
        assert_eq!(owners, [CHILD + 3, CHILD + 2, CHILD + 1, CHILD]);
        let fits = room.min(4) as usize;
        for (n, output) in outcome.outputs.iter().enumerate() {
            if n < fits {
                assert!(output.result.is_ok(), "room {room}: {output:?}");
            } else {
                assert_eq!(
                    output.result,
                    Err(CompoundCommitError::Native(BodyError::TooManyBodies)),
                    "room {room}"
                );
            }
            assert!(!output.breach, "room {room}");
        }
        assert_eq!(profile.checks, u32::from(room > 0), "room {room}");
        assert_eq!(profile.fallback_commits, 0, "room {room}");
        assert_eq!(sim.engine.world().body_count(), 1 + fits as u32);
        assert_eq!(outcome.published.is_some(), room > 0);
    }
    Ok(())
}

#[test]
fn a_parent_with_no_shape_mass_gives_mass_share_unknown() -> TestResult {
    let speck = Arc::new(Shape::new_sphere(1.0e-20)?);
    let parts: Arc<[CompoundPart]> = vec![
        part(&speck, Vec3::new(0.5, 0.0, 0.0), Quat::IDENTITY, CHILD),
        part(&speck, Vec3::new(-0.5, 0.0, 0.0), Quat::IDENTITY, CHILD + 1),
    ]
    .into();
    let mut sim = parent_sim(&parts, BodySettings::new_dynamic().mass(1.0), weightless())?;
    let parent = sim.id(PARENT)?;
    let total = sim
        .engine
        .shape_of(parent)
        .ok_or("no shape")?
        .mass_properties()
        .mass;
    assert_eq!(total, 0.0, "GATE broken: the parent's shape has a mass");
    let mut output = leaf(&parts, 0, 10, BodySettings::new_dynamic());
    output.inherit_mass = true;
    let mut txn = txn(&parts, vec![output], true)?;
    txn.whole_mass = Some(1.0);
    let (outcome, profile) = run(&mut sim, txn)?;
    assert_eq!(
        outcome.outputs[0].result,
        Err(CompoundCommitError::MassShareUnknown)
    );
    assert_eq!(outcome.published, None);
    assert_eq!((profile.checks, profile.body_checks), (0, 0));
    assert_eq!(sim.engine.world().body_count(), 1);
    assert_eq!(sim.engine.compound_of(parent).map(|r| r.revision), Some(1));
    Ok(())
}

#[test]
fn a_constrained_moving_parent_is_refused() -> TestResult {
    let parts = six_cubes()?;
    for motion in [MotionType::Dynamic, MotionType::Kinematic] {
        // At the origin, so the hinge point (the origin) is between children 2 and 3.
        let settings = match motion {
            MotionType::Kinematic => BodySettings::new_kinematic(),
            _ => BodySettings::new_dynamic(),
        };
        let settings = settings.angular_velocity(Vec3::new(0.0, 2.0, 1.0));
        let mut sim = parent_sim(&parts, settings, weightless())?;
        sim.ball(BALL, 0.25, RVec3::ZERO)?;
        sim.engine.queue_joint(hinge(7, None, 7, [PARENT, BALL]));
        let report = sim.engine.prepare();
        let (_, joint) = *report
            .created_joints
            .first()
            .ok_or_else(|| format!("GATE broken: no joint: {:?}", report.creation_failures))?;
        let outputs = vec![
            leaf(&parts, 0, 10, BodySettings::new_dynamic()),
            leaf(&parts, 1, 11, BodySettings::new_dynamic()),
        ];
        let (outcome, _) = run(&mut sim, txn(&parts, outputs, true)?)?;
        for output in &outcome.outputs {
            assert_eq!(
                output.result,
                Err(CompoundCommitError::UsedByConstraint(vec![Blocker {
                    id: joint,
                    owner: Some(7),
                }])),
                "{motion:?}"
            );
        }
        assert_eq!(outcome.published, None);
        assert_eq!(sim.engine.world().body_count(), 2);
    }
    Ok(())
}

#[test]
fn pending_loads_on_the_parent_refuse_its_remainder() -> TestResult {
    let parts = six_cubes()?;
    for torque in [false, true] {
        let mut sim = parent_sim(&parts, BodySettings::new_dynamic(), weightless())?;
        let parent = sim.id(PARENT)?;
        let mut body = sim.engine.world_mut().body_mut(parent)?;
        if torque {
            body.add_torque(Vec3::new(0.0, 5.0, 0.0))?;
        } else {
            body.add_force(Vec3::new(5.0, 0.0, 0.0))?;
        }
        let outputs = vec![leaf(&parts, 0, 10, BodySettings::new_dynamic())];
        let (outcome, profile) = run(&mut sim, txn(&parts, outputs, true)?)?;
        assert!(
            matches!(
                outcome.outputs[0].result,
                Err(CompoundCommitError::RemainderRefused(_))
            ),
            "torque {torque}: {outcome:?}"
        );
        assert_eq!(outcome.published, None);
        assert_eq!(profile.fallback_commits, 1);
        assert_eq!(sim.engine.world().body_count(), 1);
    }
    Ok(())
}

/// A cube of half 6 m weighs 1.728e6 kg at Jolt's density, more than `MAX_MASS`.
fn heavy_parts() -> Result<Arc<[CompoundPart]>, Box<dyn Error>> {
    let block = Arc::new(Shape::new_box(Vec3::new(6.0, 6.0, 6.0))?);
    Ok((0..4u8)
        .map(|i| {
            let x = 13.0 * f32::from(i);
            part(
                &block,
                Vec3::new(x, 0.0, 0.0),
                Quat::IDENTITY,
                CHILD + u64::from(i),
            )
        })
        .collect::<Vec<_>>()
        .into())
}

#[test]
fn moving_batch_shares_mass() -> TestResult {
    let parts = heavy_parts()?;
    assert!(
        parts[0].shape.mass_properties().mass > oxijolt::limits::MAX_MASS,
        "GATE broken: the blocks are light"
    );
    let whole = 1.0e6;
    let mut sim = parent_sim(
        &parts,
        BodySettings::new_dynamic().mass(whole),
        weightless(),
    )?;
    let parent = sim.id(PARENT)?;
    let total = sim
        .engine
        .shape_of(parent)
        .ok_or("no shape")?
        .mass_properties()
        .mass;
    let mut outputs = vec![
        leaf(&parts, 0, 10, BodySettings::new_dynamic()),
        super::detach_batch::island(&parts, &[1, 2], 50, 11)?,
    ];
    for output in &mut outputs {
        output.inherit_mass = true;
    }
    let mut txn = txn(&parts, outputs, true)?;
    txn.whole_mass = Some(whole);
    let planned = txn.planned.shape.mass_properties().mass;
    let (outcome, _) = run(&mut sim, txn)?;
    let expected = |subset: f32| share(whole, subset, total).ok_or("undefined share");
    let leaf_share = expected(parts[0].shape.mass_properties().mass)?;
    let island = outcome
        .outputs
        .iter()
        .find(|o| o.owner == 50)
        .ok_or("no island")?;
    let island_shape = match &super::detach_batch::island(&parts, &[1, 2], 50, 11)?.shape {
        DetachShape::Island(revision) => revision.shape.mass_properties().mass,
        DetachShape::Leaf(_) => return Err("GATE broken: not an island".into()),
    };
    // The share is `M · s / S` in f64, a quarter and a half of the whole here.
    let quarter =
        f64::from(whole) * f64::from(parts[0].shape.mass_properties().mass) / f64::from(total);
    assert!(
        (quarter / 2.5e5 - 1.0).abs() < 1e-5,
        "GATE broken: {quarter}"
    );
    assert_eq!(
        outcome.outputs[0].mass.map(f32::to_bits),
        Some(leaf_share.to_bits())
    );
    assert_eq!(
        island.mass.map(f32::to_bits),
        Some(expected(island_shape)?.to_bits())
    );
    assert_eq!(
        outcome.remainder_mass.map(f32::to_bits),
        Some(expected(planned)?.to_bits())
    );
    for (id, share) in [
        (created(&outcome, CHILD)?, leaf_share),
        (created(&outcome, 50)?, expected(island_shape)?),
        (parent, expected(planned)?),
    ] {
        let mass = sim.engine.world().body(id)?.mass().ok_or("no mass")?;
        assert!((mass / share - 1.0).abs() < 1e-6, "{mass} vs {share}");
    }
    // Ten later steps keep the masses.
    for _ in 0..10 {
        sim.tick()?;
    }
    let mass = sim.engine.world().body(parent)?.mass().ok_or("no mass")?;
    assert!((mass / expected(planned)? - 1.0).abs() < 1e-6);
    Ok(())
}
