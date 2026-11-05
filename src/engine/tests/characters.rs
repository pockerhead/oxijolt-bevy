//! Characters on the engine: creation and removal order inside `prepare` (id-state), the ownership
//! check of characters and inner bodies, the collision filter, and the readback that names what a
//! character touches through the current compound revision, proven on a real `PhysicsWorld`.
//!
//! Every test checks its native input first (`GATE broken: ...`), then the outcome.

use std::collections::BTreeMap;
use std::error::Error;
use std::sync::Arc;

use oxijolt::{
    BodySettings, CharacterError, CharacterSettings, ExtendedUpdateSettings, GroundState,
    InnerBody, ObjectLayer, Quat, QueryError, RVec3, Real, Shape, Vec3,
};

use super::detach_batch::{CHILD, PARENT, leaf, parent_sim, six_cubes, txn, weightless};
use super::support::{TestResult, body, cube, engine, key, permutations};
use crate::engine::Engine;
use crate::engine::characters::{
    CharacterInput, CharacterReadback, CharacterRequest, CharacterScope, CharacterSpec,
};
use crate::engine::compounds::{CompoundRevision, ShapeCommit};
use crate::engine::order::SpawnSeq;
use crate::engine::report::PrepareReport;

/// The fixed timestep of the updates, seconds.
pub(super) const DT: f32 = 1.0 / 60.0;
/// Capsule half height and radius; the shape offset puts the character's position at its feet.
pub(super) const HALF_HEIGHT: f32 = 0.5;
pub(super) const RADIUS: f32 = 0.3;

pub(super) fn at(x: Real, y: Real, z: Real) -> RVec3 {
    RVec3::new(x, y, z)
}

pub(super) fn capsule() -> Result<Arc<Shape>, Box<dyn Error>> {
    Ok(Arc::new(Shape::new_capsule(HALF_HEIGHT, RADIUS)?))
}

pub(super) fn spec(inner_body: Option<ObjectLayer>) -> CharacterSpec {
    CharacterSpec {
        shape_offset: Vec3::new(0.0, HALF_HEIGHT + RADIUS, 0.0),
        inner_body,
        ..CharacterSpec::default()
    }
}

/// A character request of `owner` created in `spawn` order at `position`.
pub(super) fn character(
    owner: u64,
    spawn: u64,
    position: RVec3,
    inner_body: Option<ObjectLayer>,
) -> Result<CharacterRequest, Box<dyn Error>> {
    Ok(CharacterRequest {
        owner,
        key: key(None, spawn),
        spawn: SpawnSeq(spawn),
        shape: capsule()?,
        spec: spec(inner_body),
        position,
        rotation: Quat::IDENTITY,
        scope: CharacterScope::default(),
    })
}

/// A static ground slab whose top is at y = 0, owned by `owner`.
pub(super) fn ground(engine: &mut Engine, owner: u64) -> Result<(), Box<dyn Error>> {
    let slab = Arc::new(Shape::new_box(Vec3::new(20.0, 0.5, 20.0))?);
    let settings = BodySettings::new_static().position(at(0.0, -0.5, 0.0));
    engine.queue_body(body(&slab, owner, None, owner, settings));
    Ok(())
}

/// A static unit cube of `owner` standing on the ground at `x`.
fn wall(engine: &mut Engine, owner: u64, x: Real) -> Result<(), Box<dyn Error>> {
    let settings = BodySettings::new_static().position(at(x, 0.5, 0.0));
    engine.queue_body(body(&cube()?, owner, None, owner, settings));
    Ok(())
}

/// Runs a prepare that must create everything queued.
pub(super) fn prepare(engine: &mut Engine) -> Result<PrepareReport, Box<dyn Error>> {
    let report = engine.prepare();
    if !report.creation_failures.is_empty() || !report.character_failures.is_empty() {
        return Err(format!(
            "GATE broken: {:?} {:?}",
            report.creation_failures, report.character_failures
        )
        .into());
    }
    Ok(report)
}

/// Moves `owner` with `velocity` for `ticks` updates against `scope`; returns the last readback.
pub(super) fn walk(
    engine: &mut Engine,
    owner: u64,
    velocity: Vec3,
    ticks: usize,
    scope: &CharacterScope,
) -> Result<CharacterReadback, Box<dyn Error>> {
    let input = CharacterInput {
        velocity,
        settings: ExtendedUpdateSettings::default(),
        scope: scope.clone(),
    };
    let inputs = BTreeMap::from([(owner, input)]);
    let mut last = None;
    for _ in 0..ticks {
        let mut results = engine.update_characters(DT, &inputs);
        let (moved, result) = results.pop().ok_or("GATE broken: no update")?;
        assert_eq!(moved, owner, "GATE broken");
        last = Some(result.map_err(|e| format!("GATE broken: {e:?}"))?);
    }
    last.ok_or_else(|| "GATE broken: no tick".into())
}

/// 3 m along +X: past a wall at x = 2, or stopped in front of it (its face is at 1.5).
fn walk_to_wall(
    engine: &mut Engine,
    owner: u64,
    scope: &CharacterScope,
) -> Result<f64, Box<dyn Error>> {
    let readback = walk(engine, owner, Vec3::new(2.0, 0.0, 0.0), 90, scope)?;
    #[allow(
        clippy::useless_conversion,
        reason = "Real is f32 or f64 depending on the precision feature"
    )]
    Ok(f64::from(readback.position.x))
}

const BLOCKED: f64 = 1.3;
const PASSED: f64 = 2.5;

#[test]
fn creation_order_is_key_order_whatever_the_queue_order() -> TestResult {
    let mut expected: Option<Vec<(u64, u32, u32)>> = None;
    for order in permutations(&[1u64, 2, 3]) {
        let mut engine = engine()?;
        ground(&mut engine, 100)?;
        prepare(&mut engine)?;
        for &owner in &order {
            // Spawn order 30, 20, 10 for owners 1, 2, 3: neither queue nor owner order.
            let spawn = 40 - 10 * owner;
            let request = character(
                owner,
                spawn,
                at(3.0 * owner as Real, 0.0, 0.0),
                Some(ObjectLayer::MOVING),
            )?;
            engine.queue_character(request);
        }
        let report = prepare(&mut engine)?;
        let ids: Vec<(u64, u32, u32)> = report
            .created_characters
            .iter()
            .map(|created| {
                let inner = engine
                    .world()
                    .character(created.id)
                    .ok()
                    .and_then(|c| c.inner_body())
                    .map_or(u32::MAX, |id| id.to_raw());
                (created.owner, created.id.to_raw(), inner)
            })
            .collect();
        assert_eq!(
            ids.iter().map(|&(owner, ..)| owner).collect::<Vec<_>>(),
            [3, 2, 1],
            "created in (key, spawn) order"
        );
        match &expected {
            None => expected = Some(ids),
            Some(first) => assert_eq!(&ids, first, "queue order {order:?}"),
        }
    }
    Ok(())
}

#[test]
fn removal_then_creation_in_one_prepare_reuses_body_indices_in_a_fixed_order() -> TestResult {
    let mut engine = engine()?;
    ground(&mut engine, 100)?;
    engine.queue_character(character(
        1,
        1,
        at(0.0, 0.0, 0.0),
        Some(ObjectLayer::MOVING),
    )?);
    prepare(&mut engine)?;
    let old = engine.character_of(1).ok_or("GATE broken: no character")?;
    let old_inner = engine
        .world()
        .character(old)?
        .inner_body()
        .ok_or("GATE broken: no inner body")?;

    assert_eq!(engine.queue_character_removal(old), Ok(()));
    assert_eq!(engine.character_of(1), None, "hidden at once");
    engine.queue_character(character(
        2,
        2,
        at(3.0, 0.0, 0.0),
        Some(ObjectLayer::MOVING),
    )?);
    let report = prepare(&mut engine)?;
    assert_eq!(report.removed_characters, [(1, old)]);
    let new = engine.character_of(2).ok_or("no new character")?;
    assert!(
        new.to_raw() > old.to_raw(),
        "character ids are never reused"
    );
    let new_inner = engine
        .world()
        .character(new)?
        .inner_body()
        .ok_or("no inner")?;
    assert_eq!(
        new_inner.index(),
        old_inner.index(),
        "the removal ran before the creation and freed the index"
    );
    assert!(!engine.world().contains_body(old_inner));
    assert!(engine.orphan_report().is_settled());
    Ok(())
}

#[test]
fn inner_bodies_are_tracked_and_unrecorded_characters_are_reported() -> TestResult {
    let mut engine = engine()?;
    ground(&mut engine, 100)?;
    engine.queue_character(character(
        7,
        1,
        at(0.0, 0.0, 0.0),
        Some(ObjectLayer::MOVING),
    )?);
    prepare(&mut engine)?;
    let id = engine.character_of(7).ok_or("GATE broken: no character")?;
    let inner = engine
        .world()
        .character(id)?
        .inner_body()
        .ok_or("no inner body")?;
    assert!(engine.world().is_inner_body(inner), "GATE broken");

    assert_eq!(
        engine.world().body(inner)?.user_data(),
        7,
        "inner body user data is the owner"
    );
    let report = engine.orphan_report();
    assert!(report.is_settled(), "{report:?}");

    // A native character behind the engine's back: it and its inner body are untracked.
    let shape = capsule()?;
    let settings = CharacterSettings::new(&shape).inner_body(Some(InnerBody {
        shape: &shape,
        object_layer: ObjectLayer::MOVING,
    }));
    let foreign =
        engine
            .world_mut()
            .create_character(&settings, at(5.0, 1.0, 0.0), Quat::IDENTITY)?;
    let foreign_inner = engine
        .world()
        .character(foreign)?
        .inner_body()
        .ok_or("no inner")?;
    let report = engine.orphan_report();
    assert_eq!(report.untracked_characters, [foreign]);
    assert_eq!(report.untracked_bodies, [foreign_inner]);
    assert!(!report.is_consistent());

    // A record whose native character is gone.
    engine.world_mut().remove_character(foreign)?;
    engine.world_mut().remove_character(id)?;
    let report = engine.orphan_report();
    assert_eq!(report.missing_characters, [(7, id)]);
    assert!(report.untracked_bodies.is_empty());
    assert!(!report.is_consistent());
    Ok(())
}

#[test]
fn creation_readback_stands_on_the_ground() -> TestResult {
    let mut engine = engine()?;
    ground(&mut engine, 100)?;
    engine.queue_character(character(1, 1, at(0.0, 0.0, 0.0), None)?);
    let report = prepare(&mut engine)?;
    let created = report.created_characters.first().ok_or("GATE broken")?;
    assert_eq!(created.refresh_error, None);
    assert_eq!(created.readback.ground_state, GroundState::OnGround);
    let ground = created.readback.ground.ok_or("no ground")?;
    assert_eq!((ground.owner, ground.collider), (Some(100), Some(100)));
    assert_eq!(ground.layer, Some(ObjectLayer::NON_MOVING));
    Ok(())
}

#[test]
fn readback_names_the_current_revision_child() -> TestResult {
    let mut engine = engine()?;
    let child = |x: f32, owner: u64| -> Result<_, Box<dyn Error>> { Ok((x, owner)) };
    let revision = |number: u64, children: &[(f32, u64)]| -> Result<_, Box<dyn Error>> {
        let shape = cube()?;
        let parts: Vec<_> = children
            .iter()
            .map(|&(x, owner)| crate::engine::CompoundPart {
                owner,
                shape: Arc::clone(&shape),
                position: Vec3::new(x, 0.0, 0.0),
                rotation: Quat::IDENTITY,
            })
            .collect();
        Ok(CompoundRevision::from_parts(&parts, number)?)
    };
    let first = revision(1, &[child(-1.0, 101)?, child(1.0, 102)?])?;
    let mut request = body(&first.shape, 1, None, 1, BodySettings::new_static());
    request.compound = Some(first);
    engine.queue_body(request);
    // On the child at x = 1, whose top is at y = 0.5.
    engine.queue_character(character(9, 9, at(1.0, 0.5, 0.0), None)?);
    let report = prepare(&mut engine)?;
    let created = report.created_characters.first().ok_or("GATE broken")?;
    let ground = created.readback.ground.ok_or("GATE broken: no ground")?;
    assert_eq!((ground.owner, ground.collider), (Some(1), Some(102)));

    engine.queue_shape_commit(ShapeCommit {
        owner: 1,
        order: (key(None, 1), SpawnSeq(1)),
        revision: revision(2, &[child(-1.0, 101)?, child(1.0, 103)?])?,
        mass: None,
    });
    let report = engine.prepare();
    if report.shape_commits.iter().any(|o| o.result.is_err()) {
        return Err(format!("GATE broken: {:?}", report.shape_commits).into());
    }
    let readback = walk(&mut engine, 9, Vec3::ZERO, 1, &CharacterScope::default())?;
    let ground = readback.ground.ok_or("no ground")?;
    assert_eq!(
        (ground.owner, ground.collider),
        (Some(1), Some(103)),
        "decoded through the revision published before the update"
    );
    let contact_colliders: Vec<_> = readback.contacts.iter().map(|c| c.word.collider).collect();
    assert!(
        contact_colliders.contains(&Some(103)),
        "{contact_colliders:?}"
    );
    assert!(
        !contact_colliders.contains(&Some(102)),
        "{contact_colliders:?}"
    );
    Ok(())
}

#[test]
fn walls_block_and_the_filter_lets_through_what_it_drops() -> TestResult {
    // (wall removal pending, excluded owners, layers, passes)
    type Row = (bool, &'static [u64], Option<Vec<ObjectLayer>>, bool);
    let rows: [Row; 5] = [
        (false, &[], None, false),
        (true, &[], None, true),
        (false, &[2], None, true),
        (false, &[], Some(vec![ObjectLayer::NON_MOVING]), false),
        (false, &[], Some(vec![ObjectLayer::MOVING]), true),
    ];
    for (pending, excluded, layers, passes) in rows {
        let mut engine = engine()?;
        ground(&mut engine, 100)?;
        wall(&mut engine, 2, 2.0)?;
        engine.queue_character(character(1, 1, at(0.0, 0.0, 0.0), None)?);
        prepare(&mut engine)?;
        if pending {
            let wall = engine.body_of(2).ok_or("GATE broken: no wall")?;
            assert_eq!(engine.queue_body_removal(wall), Ok(()), "GATE broken");
            assert!(
                engine.world().contains_body(wall),
                "GATE broken: still native"
            );
        }
        let scope = CharacterScope {
            layers: layers.clone(),
            excluded_owners: excluded.to_vec(),
        };
        let x = walk_to_wall(&mut engine, 1, &scope)?;
        let row = (pending, excluded, &layers);
        if passes {
            assert!(x > PASSED, "{row:?}: stopped at {x}");
        } else {
            assert!(x < BLOCKED, "{row:?}: went to {x}");
        }
    }
    Ok(())
}

#[test]
fn another_characters_inner_body_blocks_and_is_named() -> TestResult {
    for (inner, excluded, blocked) in [
        (Some(ObjectLayer::MOVING), vec![], true),
        (Some(ObjectLayer::MOVING), vec![2], false),
        (None, vec![], false),
    ] {
        let mut engine = engine()?;
        ground(&mut engine, 100)?;
        engine.queue_character(character(1, 1, at(0.0, 0.0, 0.0), None)?);
        engine.queue_character(character(2, 2, at(2.0, 0.0, 0.0), inner)?);
        prepare(&mut engine)?;
        let scope = CharacterScope {
            layers: None,
            excluded_owners: excluded.clone(),
        };
        let readback = walk(&mut engine, 1, Vec3::new(2.0, 0.0, 0.0), 90, &scope)?;
        #[allow(
            clippy::useless_conversion,
            reason = "Real is f32 or f64 depending on the precision feature"
        )]
        let x = f64::from(readback.position.x);
        let row = (inner, &excluded);
        if blocked {
            assert!(x < 1.6, "{row:?}: went to {x}");
            let named: Vec<_> = readback
                .contacts
                .iter()
                .filter(|c| c.word.inner_body_of == Some(2))
                .collect();
            assert!(!named.is_empty(), "{row:?}: {:?}", readback.contacts);
            assert!(
                named
                    .iter()
                    .all(|c| c.word.owner.is_none() && c.word.collider.is_none())
            );
        } else {
            assert!(x > PASSED, "{row:?}: stopped at {x}");
        }
    }
    Ok(())
}

#[test]
fn a_refresh_failure_at_creation_keeps_the_character() -> TestResult {
    let mut engine = engine()?;
    ground(&mut engine, 100)?;
    let mut request = character(1, 1, at(0.0, 0.0, 0.0), None)?;
    request.scope.layers = Some(vec![ObjectLayer::new(7)]);
    engine.queue_character(request);
    let report = prepare(&mut engine)?;
    let created = report.created_characters.first().ok_or("not created")?;
    assert_eq!(
        created.refresh_error,
        Some(CharacterError::Query(QueryError::UnknownObjectLayer(
            ObjectLayer::new(7)
        )))
    );
    assert_eq!(engine.character_of(1), Some(created.id));
    assert_eq!(created.readback.ground_state, GroundState::InAir);
    Ok(())
}

#[test]
fn a_teleport_refused_by_its_filter_leaves_the_pose_as_it_was() -> TestResult {
    let mut engine = engine()?;
    ground(&mut engine, 100)?;
    engine.queue_character(character(1, 1, at(0.0, 0.0, 0.0), None)?);
    let id = prepare(&mut engine)?
        .created_characters
        .first()
        .ok_or("GATE broken: not created")?
        .id;
    let pose_of = |engine: &Engine| -> Result<_, CharacterError> {
        let character = engine.world().character(id)?;
        Ok((character.position(), character.rotation()))
    };
    let before = pose_of(&engine)?;
    let (target, turn) = (at(2.0, 0.0, 1.0), Quat::from_xyzw(0.0, 0.6, 0.0, 0.8));
    assert!(
        before.0 != target && before.1 != turn,
        "GATE broken: the target pose is the current one"
    );
    let refused = CharacterScope {
        layers: Some(vec![ObjectLayer::new(7)]),
        ..CharacterScope::default()
    };
    assert_eq!(
        engine
            .teleport_character(1, target, turn, &refused)
            .ok_or("GATE broken: no character")?
            .err(),
        Some(CharacterError::Query(QueryError::UnknownObjectLayer(
            ObjectLayer::new(7)
        )))
    );
    assert_eq!(
        pose_of(&engine)?,
        before,
        "a refused teleport moved the character"
    );
    // The same teleport against a valid filter lands, so the pose was not refused for itself.
    engine
        .teleport_character(1, target, turn, &CharacterScope::default())
        .ok_or("GATE broken: no character")??;
    assert_eq!(pose_of(&engine)?, (target, turn));
    Ok(())
}

#[test]
fn native_failures_and_taken_owners_create_nothing() -> TestResult {
    let mut engine = engine()?;
    let mut bad = character(1, 1, at(0.0, 0.0, 0.0), None)?;
    bad.spec.mass = -1.0;
    engine.queue_character(bad);
    engine.queue_character(character(2, 2, at(0.0, 0.0, 0.0), None)?);
    let report = engine.prepare();
    assert!(matches!(
        report.character_failures.as_slice(),
        [(
            1,
            crate::engine::CharacterFailure::Native(CharacterError::InvalidValue(_))
        )]
    ));
    assert_eq!(report.created_characters.len(), 1);

    engine.queue_character(character(2, 3, at(0.0, 0.0, 0.0), None)?);
    let report = engine.prepare();
    assert_eq!(
        report.character_failures,
        [(2, crate::engine::CharacterFailure::OwnerTaken)]
    );
    assert_eq!(engine.world().character_count(), 1);
    Ok(())
}

#[test]
fn characters_are_created_after_the_detach_transactions() -> TestResult {
    let parts = six_cubes()?;
    let mut sim = parent_sim(&parts, BodySettings::new_static(), weightless())?;
    sim.engine.queue_detach(txn(
        &parts,
        vec![leaf(&parts, 0, 10, BodySettings::new_dynamic())],
        true,
    )?);
    // Spawn order 5 is before the detach output's 10: only the position in `prepare` decides.
    sim.engine.queue_character(character(
        1,
        5,
        at(20.0, 5.0, 0.0),
        Some(ObjectLayer::MOVING),
    )?);
    let report = sim.engine.prepare();
    let detached = sim
        .engine
        .body_of(CHILD)
        .ok_or("GATE broken: no detach output")?;
    assert_eq!(report.created_characters.len(), 1, "GATE broken");
    let id = report.created_characters[0].id;
    let inner = sim
        .engine
        .world()
        .character(id)?
        .inner_body()
        .ok_or("no inner")?;
    assert!(
        detached.to_raw() < inner.to_raw(),
        "detach output {detached:?} before inner body {inner:?}"
    );
    assert!(sim.engine.body_of(PARENT).is_some());
    Ok(())
}

#[test]
fn debris_on_an_inner_body_and_the_removal_raise_no_contact_issue() -> TestResult {
    use super::contacts::{BALL, FLOOR, Sim};
    const HERO: u64 = 50;
    let mut sim = Sim::new(true)?;
    sim.floor()?;
    sim.ball(BALL, 0.2, at(0.0, 3.0, 0.0))?;
    sim.engine.queue_character(character(
        HERO,
        10,
        at(0.0, 0.0, 0.0),
        Some(ObjectLayer::MOVING),
    )?);
    let mut published = Vec::new();
    for _ in 0..120 {
        published.push(sim.tick()?);
    }
    let resting = sim.engine.world().body(sim.id(BALL)?)?.position().y;
    // The capsule top is at 2 (half height + radius) * 2 above the feet: 1.6 m.
    assert!(
        resting > 1.7,
        "GATE broken: the ball is not on the inner body: {resting}"
    );
    let id = sim
        .engine
        .character_of(HERO)
        .ok_or("GATE broken: no character")?;
    let inner = sim
        .engine
        .world()
        .character(id)?
        .inner_body()
        .ok_or("GATE broken: no inner body")?
        .to_raw();
    let names_inner = |sim: &Sim| {
        sim.engine
            .contacts
            .pairs
            .keys()
            .any(|key| key[0] == inner || key[2] == inner)
    };
    assert!(
        names_inner(&sim),
        "GATE broken: no active pair names the inner body"
    );
    sim.engine.queue_character_removal(id)?;
    let report = sim.engine.prepare();
    assert_eq!(report.removed_characters, [(HERO, id)], "GATE broken");
    // The removal journals the inner body like a removed body, so its pairs end with the removal
    // (stamped with the step before it) and the native Removed that follows is the removal's own.
    assert!(
        sim.engine
            .contacts
            .removals
            .iter()
            .any(|(body, _)| body.to_raw() == inner),
        "the removed inner body is not in the removal journal"
    );
    for _ in 0..120 {
        published.push(sim.tick()?);
    }
    assert!(
        !names_inner(&sim),
        "an active pair names the removed inner body"
    );
    assert!(
        sim.engine.contacts.removals.is_empty(),
        "journal not drained"
    );
    let fallen = sim.engine.world().body(sim.id(BALL)?)?.position().y;
    assert!(
        fallen < 0.3,
        "the ball falls once the inner body is gone: {fallen}"
    );
    let issues: Vec<_> = published.iter().flat_map(|p| p.issues.clone()).collect();
    assert_eq!(issues, []);
    // Only the floor and the ball are ever named: the inner body has no owner.
    for start in published.iter().flat_map(|p| p.starts.iter()) {
        assert_eq!(start.owners, [FLOOR, BALL], "{start:?}");
    }
    for end in published.iter().flat_map(|p| p.ends.iter()) {
        assert_eq!(end.owners, [FLOOR, BALL], "{end:?}");
    }
    Ok(())
}
