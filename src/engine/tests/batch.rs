//! Batched adds and removals: the bodies one prepare creates are created detached and added in one
//! batch, and the bodies it removes go in one batch. Outcomes per request are those of one-by-one
//! creation and removal; the raw activation order is the documented batch order.

use std::sync::Arc;

use oxijolt::{
    ActivationEvent, BodyError, BodyId, BodySettings, RVec3, Real, Vec3, WorldError, WorldSettings,
};

use super::support::{TestResult, body, cube, engine, engine_with, key};
use crate::engine::Engine;
use crate::engine::prepare::Detached;
use crate::engine::report::{
    CreationError, CreationFailure, CreationObject, NativeObject, PrepareReport, RemovalError,
    RemovalFailure,
};

/// An engine over a fresh world without gravity, so nothing moves unless pushed.
fn weightless_engine() -> Result<Engine, WorldError> {
    engine_with(WorldSettings::default().gravity(Vec3::ZERO))
}

fn dynamic_at(x: Real, y: Real) -> BodySettings {
    BodySettings::new_dynamic().position(RVec3::new(x, y, 0.0))
}

fn static_at(x: Real, y: Real) -> BodySettings {
    BodySettings::new_static().position(RVec3::new(x, y, 0.0))
}

/// Takes the activations recorded since the last take, in the order they happened.
fn activations(engine: &mut Engine) -> Vec<ActivationEvent> {
    engine.drain_maintenance(0);
    engine
        .take_facts()
        .into_iter()
        .flat_map(|facts| facts.events.activations)
        .collect()
}

/// Puts a body to sleep without stepping.
fn sleep(engine: &mut Engine, id: BodyId) -> TestResult {
    engine.world_mut().body_mut(id)?.deactivate()?;
    assert!(
        !engine.world().body(id)?.is_active(),
        "GATE broken: {id:?} is awake"
    );
    Ok(())
}

/// Queues dynamic and static bodies `(owner, settings)` in the given order and prepares them.
fn create(engine: &mut Engine, bodies: &[(u64, BodySettings)]) -> Result<Vec<BodyId>, String> {
    let shape = cube().map_err(|e| e.to_string())?;
    for (owner, settings) in bodies {
        engine.queue_body(body(&shape, *owner, None, *owner, settings.clone()));
    }
    let report = engine.prepare();
    assert_eq!(report.creation_failures, [], "GATE broken");
    bodies
        .iter()
        .map(|(owner, _)| {
            engine
                .body_of(*owner)
                .ok_or(format!("body {owner} missing"))
        })
        .collect()
}

fn queue_removals(engine: &mut Engine, ids: &[BodyId]) {
    for &id in ids {
        assert_eq!(engine.queue_body_removal(id), Ok(()), "GATE broken");
    }
}

fn sequence(id: BodyId) -> u32 {
    id.to_raw() >> 23
}

#[test]
fn creations_of_one_prepare_activate_in_body_id_order() -> TestResult {
    let mut engine = weightless_engine()?;
    let old = create(
        &mut engine,
        &[(1, dynamic_at(0.0, 0.0)), (2, dynamic_at(10.0, 0.0))],
    )?;
    activations(&mut engine);

    queue_removals(&mut engine, &old);
    let shape = cube()?;
    engine.queue_body(body(&shape, 3, None, 3, dynamic_at(40.0, 0.0)));
    engine.queue_body(body(&shape, 4, None, 4, dynamic_at(60.0, 0.0)));
    let report = engine.prepare();
    assert_eq!(
        report.removed_bodies,
        [(1, old[0]), (2, old[1])],
        "GATE broken"
    );
    let first = engine.body_of(3).ok_or("body 3 missing")?;
    let second = engine.body_of(4).ok_or("body 4 missing")?;
    // The most recently freed index is reused first, so creation order is not id order.
    assert_eq!((first.index(), second.index()), (1, 0), "GATE broken");
    assert!(second.to_raw() < first.to_raw(), "GATE broken");

    assert_eq!(report.created_bodies, [(3, first), (4, second)]);
    assert_eq!(
        activations(&mut engine),
        [
            ActivationEvent::Deactivated(old[0]),
            ActivationEvent::Deactivated(old[1]),
            ActivationEvent::Activated(second),
            ActivationEvent::Activated(first),
        ]
    );
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

#[test]
fn mixed_reused_and_fresh_creations_activate_in_body_id_order() -> TestResult {
    let mut engine = weightless_engine()?;
    let old = create(
        &mut engine,
        &[(1, dynamic_at(0.0, 0.0)), (2, dynamic_at(10.0, 0.0))],
    )?;
    activations(&mut engine);

    queue_removals(&mut engine, &old[..1]);
    let shape = cube()?;
    engine.queue_body(body(&shape, 3, None, 3, dynamic_at(40.0, 0.0)));
    engine.queue_body(body(&shape, 4, None, 4, dynamic_at(60.0, 0.0)));
    let report = engine.prepare();
    let first = engine.body_of(3).ok_or("body 3 missing")?;
    let second = engine.body_of(4).ok_or("body 4 missing")?;
    // The first takes the freed index with a higher sequence, the second a fresh index.
    assert_eq!((first.index(), sequence(first)), (0, 2), "GATE broken");
    assert_eq!((second.index(), sequence(second)), (2, 1), "GATE broken");
    assert!(second.to_raw() < first.to_raw(), "GATE broken");

    assert_eq!(report.created_bodies, [(3, first), (4, second)]);
    assert_eq!(
        activations(&mut engine),
        [
            ActivationEvent::Deactivated(old[0]),
            ActivationEvent::Activated(second),
            ActivationEvent::Activated(first),
        ]
    );
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

#[test]
fn a_failed_add_destroys_the_batch_and_fails_each_request() -> TestResult {
    let mut engine = weightless_engine()?;
    create(&mut engine, &[(1, dynamic_at(0.0, 0.0))])?;
    let before = engine.world().body_count();
    let created_before = engine.created_this_prepare;

    let shape = cube()?;
    let mut detached = Vec::new();
    for owner in [2, 3] {
        let settings = dynamic_at(5.0 * owner as Real, 0.0).user_data(owner);
        let id = engine.world_mut().create_body_detached(&shape, &settings)?;
        detached.push(Detached {
            owner,
            key: key(None, owner),
            id,
            shape: Arc::clone(&shape),
            compound: None,
        });
    }
    let first = detached[0].id;
    assert_eq!(engine.world().body_count(), before + 2, "GATE broken");

    let mut report = PrepareReport::default();
    let error = BodyError::DuplicateId(first);
    engine.contain_failed_add(detached, error, &mut report);
    assert_eq!(engine.world().body_count(), before);
    let failure = |owner| CreationFailure {
        owner,
        object: CreationObject::Body,
        error: CreationError::Body(error),
    };
    assert_eq!(report.creation_failures, [failure(2), failure(3)]);
    assert_eq!(report.created_bodies, []);
    assert_eq!(engine.created_this_prepare, created_before);
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

#[test]
fn a_full_world_fails_the_same_requests_as_before() -> TestResult {
    let mut engine = engine_with(WorldSettings::default().max_bodies(3))?;
    create(&mut engine, &[(1, dynamic_at(0.0, 0.0))])?;

    let shape = cube()?;
    for owner in [2, 3, 4] {
        let settings = dynamic_at(5.0 * owner as Real, 0.0);
        engine.queue_body(body(&shape, owner, None, owner, settings));
    }
    let report = engine.prepare();
    let second = engine.body_of(2).ok_or("body 2 missing")?;
    let third = engine.body_of(3).ok_or("body 3 missing")?;
    assert_eq!(report.created_bodies, [(2, second), (3, third)]);
    assert_eq!(
        report.creation_failures,
        [CreationFailure {
            owner: 4,
            object: CreationObject::Body,
            error: CreationError::Body(BodyError::TooManyBodies),
        }]
    );
    assert!(engine.world().contains_body(second));
    assert!(engine.world().contains_body(third));
    assert_eq!(engine.world().body_count(), 3);
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

#[test]
fn batched_records_carry_the_native_motion() -> TestResult {
    let mut engine = engine()?;
    let shape = cube()?;
    engine.queue_body(body(&shape, 1, None, 1, static_at(0.0, 0.0)));
    let kinematic = BodySettings::new_kinematic().position(RVec3::new(10.0, 0.0, 0.0));
    engine.queue_body(body(&shape, 2, None, 2, kinematic));
    engine.queue_body(body(&shape, 3, None, 3, dynamic_at(20.0, 0.0)));
    let report = engine.prepare();
    assert_eq!(report.creation_failures, []);
    let fixed = engine.body_of(1).ok_or("static missing")?;
    let moved = engine.body_of(2).ok_or("kinematic missing")?;
    let free = engine.body_of(3).ok_or("dynamic missing")?;

    let is_static = |id| engine.bodies.get(id).map(|slot| slot.is_static);
    assert_eq!(
        [is_static(fixed), is_static(moved), is_static(free)],
        [Some(true), Some(false), Some(false)]
    );
    assert_eq!(engine.live_kinematic().collect::<Vec<_>>(), [(2, moved)]);
    assert!(report.body_profile.optimized, "a created static optimizes");
    for id in [fixed, moved, free] {
        assert!(engine.world().contains_body(id));
    }
    assert!(!engine.world().body(fixed)?.is_active());
    assert!(engine.world().body(moved)?.is_active());
    assert!(engine.world().body(free)?.is_active());
    assert!(moved.to_raw() < free.to_raw(), "GATE broken");
    assert_eq!(
        activations(&mut engine),
        [
            ActivationEvent::Activated(moved),
            ActivationEvent::Activated(free)
        ]
    );
    Ok(())
}

#[test]
fn a_refused_body_fails_alone_and_the_rest_go() -> TestResult {
    let mut engine = weightless_engine()?;
    let ids = create(
        &mut engine,
        &[
            (1, dynamic_at(0.0, 0.0)),
            (2, dynamic_at(10.0, 0.0)),
            (3, dynamic_at(20.0, 0.0)),
        ],
    )?;
    let (a, b, c) = (ids[0], ids[1], ids[2]);
    let shape = cube()?;
    let anchor = engine
        .world_mut()
        .create_body(&shape, &static_at(10.0, 5.0))?;
    let settings = oxijolt::HingeConstraintSettings::new(
        RVec3::new(10.0, 2.5, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
        Vec3::new(1.0, 0.0, 0.0),
    );
    let foreign = engine.world_mut().create_constraint(anchor, b, &settings)?;

    queue_removals(&mut engine, &ids);
    let report = engine.prepare();
    assert_eq!(report.removed_bodies, [(1, a), (3, c)]);
    assert_eq!(
        report.removal_failures,
        [RemovalFailure {
            owner: 2,
            object: NativeObject::Body(b),
            error: RemovalError::Body(BodyError::UsedByConstraint(b)),
        }]
    );
    assert!(report.pending_after);
    assert!(!engine.world().contains_body(a));
    assert!(engine.world().contains_body(b));
    assert!(!engine.world().contains_body(c));
    assert_eq!(engine.orphan_report().pending_bodies, [(2, b)]);

    engine.world_mut().remove_constraint(foreign)?;
    let report = engine.prepare();
    assert_eq!(report.removal_failures, []);
    assert_eq!(report.removed_bodies, [(2, b)]);
    assert!(!report.pending_after);
    engine.world_mut().remove_body(anchor)?;
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

#[test]
fn a_refused_batch_removes_one_by_one_in_the_old_order() -> TestResult {
    let mut engine = weightless_engine()?;
    // N touches A; B is far from both; H is held by a constraint the plugin does not own.
    let ids = create(
        &mut engine,
        &[
            (1, dynamic_at(0.0, 0.0)),
            (2, dynamic_at(1.0, 0.0)),
            (3, dynamic_at(20.0, 0.0)),
            (4, dynamic_at(40.0, 0.0)),
        ],
    )?;
    let (a, neighbour, b, held) = (ids[0], ids[1], ids[2], ids[3]);
    assert!(
        a.to_raw() < b.to_raw() && b.to_raw() < held.to_raw(),
        "GATE broken"
    );
    let shape = cube()?;
    let anchor = engine
        .world_mut()
        .create_body(&shape, &static_at(40.0, 5.0))?;
    let settings = oxijolt::HingeConstraintSettings::new(
        RVec3::new(40.0, 2.5, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
        Vec3::new(1.0, 0.0, 0.0),
    );
    let foreign = engine
        .world_mut()
        .create_constraint(anchor, held, &settings)?;
    sleep(&mut engine, neighbour)?;
    activations(&mut engine);

    queue_removals(&mut engine, &[a, b, held]);
    let report = engine.prepare();
    assert_eq!(report.removed_bodies, [(1, a), (3, b)], "GATE broken");
    assert_eq!(report.removal_failures.len(), 1, "GATE broken");
    // One by one: A's removal wakes N before B goes; a batch would report both removals first.
    assert_eq!(
        activations(&mut engine),
        [
            ActivationEvent::Deactivated(a),
            ActivationEvent::Activated(neighbour),
            ActivationEvent::Deactivated(b),
        ]
    );

    engine.world_mut().remove_constraint(foreign)?;
    engine.prepare();
    engine.world_mut().remove_body(anchor)?;
    Ok(())
}

#[test]
fn a_batch_removal_reports_nothing_for_a_removed_sleeper() -> TestResult {
    let mut engine = weightless_engine()?;
    // S rests on the platform P; N touches S's side and is clear of P.
    let ids = create(
        &mut engine,
        &[
            (1, static_at(0.0, 0.0)),
            (2, dynamic_at(0.0, 1.0)),
            (3, dynamic_at(1.0, 1.5)),
        ],
    )?;
    let (platform, sleeper, neighbour) = (ids[0], ids[1], ids[2]);
    assert!(platform.to_raw() < sleeper.to_raw(), "GATE broken");
    sleep(&mut engine, sleeper)?;
    sleep(&mut engine, neighbour)?;
    activations(&mut engine);

    queue_removals(&mut engine, &[platform, sleeper]);
    let report = engine.prepare();
    assert_eq!(
        report.removed_bodies,
        [(1, platform), (2, sleeper)],
        "GATE broken"
    );
    assert_eq!(
        activations(&mut engine),
        [ActivationEvent::Activated(neighbour)]
    );
    assert!(engine.world().body(neighbour)?.is_active());
    Ok(())
}

#[test]
fn removed_awake_bodies_report_deactivated_before_the_neighbours_activated() -> TestResult {
    let mut engine = weightless_engine()?;
    let ids = create(
        &mut engine,
        &[
            (1, dynamic_at(0.0, 0.0)),
            (2, dynamic_at(20.0, 0.0)),
            (3, dynamic_at(1.0, 0.0)),
        ],
    )?;
    let (first, second, neighbour) = (ids[0], ids[1], ids[2]);
    sleep(&mut engine, neighbour)?;
    activations(&mut engine);

    queue_removals(&mut engine, &[first, second]);
    engine.prepare();
    assert_eq!(
        activations(&mut engine),
        [
            ActivationEvent::Deactivated(first),
            ActivationEvent::Deactivated(second),
            ActivationEvent::Activated(neighbour),
        ]
    );
    Ok(())
}

#[test]
fn removal_wakes_the_neighbour_union_in_body_id_order() -> TestResult {
    let mut engine = weightless_engine()?;
    let statics = create(
        &mut engine,
        &[(1, static_at(0.0, 0.0)), (2, static_at(20.0, 0.0))],
    )?;
    // The neighbour of the second static is created first, so it has the lower id.
    let neighbours = create(
        &mut engine,
        &[(3, dynamic_at(20.0, 1.0)), (4, dynamic_at(0.0, 1.0))],
    )?;
    let (near_second, near_first) = (neighbours[0], neighbours[1]);
    assert!(near_second.to_raw() < near_first.to_raw(), "GATE broken");
    sleep(&mut engine, near_second)?;
    sleep(&mut engine, near_first)?;
    activations(&mut engine);

    queue_removals(&mut engine, &statics);
    engine.prepare();
    assert_eq!(
        activations(&mut engine),
        [
            ActivationEvent::Activated(near_second),
            ActivationEvent::Activated(near_first),
        ]
    );
    Ok(())
}

#[test]
fn a_single_removal_reports_as_before() -> TestResult {
    let mut engine = weightless_engine()?;
    let ids = create(
        &mut engine,
        &[(1, dynamic_at(0.0, 0.0)), (2, dynamic_at(1.0, 0.0))],
    )?;
    let (removed, neighbour) = (ids[0], ids[1]);
    sleep(&mut engine, neighbour)?;
    activations(&mut engine);

    queue_removals(&mut engine, &[removed]);
    engine.prepare();
    assert_eq!(
        activations(&mut engine),
        [
            ActivationEvent::Deactivated(removed),
            ActivationEvent::Activated(neighbour),
        ]
    );
    Ok(())
}
