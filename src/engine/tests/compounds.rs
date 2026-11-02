//! Compound bodies on the engine: collider identity of contacts, shape commits and the detach
//! transaction, proven on a real `PhysicsWorld`.
//!
//! Every test checks its native input first (`GATE broken: ...`), then the outcome.

use std::error::Error;
use std::sync::Arc;

use oxijolt::{
    Activation, BodyId, BodySettings, CompoundChild, MotionType, Quat, QueryFilter, RVec3, RayCast,
    Real, Shape, SubShapeIdPair, Vec3,
};

use super::contacts::{Sim, raw_key};
use super::support::{TestResult, body, hinge, key};
use crate::engine::compounds::{
    Blocker, CompoundCommitError, CompoundRevision, DetachOutput, DetachShape, DetachTxn,
    ShapeCommit,
};
use crate::engine::contacts::Published;
use crate::engine::order::SpawnSeq;

/// The owner of the compound body.
const PARENT: u64 = 1;
/// The owner of the ball.
const BALL: u64 = 2;

/// One child of a test compound: a shape at a pose, owned by `owner`.
struct Child {
    shape: Arc<Shape>,
    position: Vec3,
    rotation: Quat,
    owner: u64,
}

/// A cube of half extent 0.5 at `(x, y, z)` with no rotation.
fn cube_at(x: f32, y: f32, z: f32, owner: u64) -> Result<Child, Box<dyn Error>> {
    Ok(Child {
        shape: Arc::new(Shape::new_box(Vec3::new(0.5, 0.5, 0.5))?),
        position: Vec3::new(x, y, z),
        rotation: Quat::IDENTITY,
        owner,
    })
}

/// The compound of `children`, child `i` with `user_data == i`, as revision `revision`.
fn revision(revision: u64, children: &[Child]) -> Result<Arc<CompoundRevision>, Box<dyn Error>> {
    let parts: Vec<CompoundChild<'_>> = children
        .iter()
        .enumerate()
        .map(|(index, child)| {
            Ok(CompoundChild {
                shape: &child.shape,
                position: child.position,
                rotation: child.rotation,
                user_data: u32::try_from(index)?,
            })
        })
        .collect::<Result<_, Box<dyn Error>>>()?;
    Ok(Arc::new(CompoundRevision {
        revision,
        shape: Arc::new(Shape::new_compound(&parts)?),
        slots: children.iter().map(|child| child.owner).collect(),
    }))
}

/// Queues the compound body of `owner` (also its spawn order) with its first revision.
fn add_compound(sim: &mut Sim, owner: u64, first: &Arc<CompoundRevision>, settings: BodySettings) {
    let mut request = body(&first.shape, owner, None, owner, settings);
    request.compound = Some(Arc::clone(first));
    sim.engine.queue_body(request);
}

/// A shape commit of `owner`.
fn commit(owner: u64, revision: &Arc<CompoundRevision>) -> ShapeCommit {
    ShapeCommit {
        owner,
        order: (key(None, owner), SpawnSeq(owner)),
        revision: Arc::clone(revision),
        mass: None,
    }
}

/// The body and collider owner a vertical ray down through `(x, z)` hits first.
fn hit_below(sim: &Sim, x: Real, z: Real) -> Result<Option<(BodyId, u64)>, Box<dyn Error>> {
    let ray = RayCast::new(RVec3::new(x, 20.0, z), Vec3::new(0.0, -40.0, 0.0));
    let hit = sim.engine.world().cast_ray(&ray, &QueryFilter::new())?;
    Ok(hit.and_then(|hit| {
        let collider = sim.engine.collider_of(hit.body, hit.sub_shape_id)?;
        Some((hit.body, collider))
    }))
}

/// The pair of the first start of `published` that names `id`.
fn start_of(published: &Published, id: BodyId) -> Option<(SubShapeIdPair, [u64; 2])> {
    published
        .starts
        .iter()
        .find(|start| start.pair.body1 == id || start.pair.body2 == id)
        .map(|start| (start.pair, start.colliders))
}

#[test]
fn contacts_name_the_child_on_either_body_side() -> TestResult {
    let mut sides = Vec::new();
    // Owner 1 spawns before the ball (lower body id), owner 20 after it.
    for parent in [1, 20] {
        let mut sim = Sim::new(true)?;
        let first = revision(
            1,
            &[
                cube_at(-1.5, 0.0, 0.0, 100)?,
                cube_at(0.0, 0.0, 0.0, 101)?,
                cube_at(1.5, 0.0, 0.0, 102)?,
            ],
        )?;
        add_compound(&mut sim, parent, &first, BodySettings::new_static());
        sim.ball(BALL, 0.25, RVec3::new(1.5, 1.0, 0.0))?;
        sim.tick()?;
        let compound = sim.id(parent)?;
        let ball = sim.id(BALL)?;
        assert_eq!(hit_below(&sim, -1.5, 0.0)?, Some((compound, 100)));
        assert_eq!(hit_below(&sim, 0.0, 0.0)?, Some((compound, 101)));

        let mut start = None;
        for _ in 0..64 {
            start = start_of(&sim.tick()?, ball);
            if start.is_some() {
                break;
            }
        }
        let (pair, colliders) = start.ok_or("GATE broken: the ball never landed")?;
        let side = usize::from(pair.body2 == compound);
        assert_eq!([pair.body1, pair.body2][side], compound);
        assert_eq!(colliders[side], 102);
        assert_eq!(colliders[1 - side], BALL);
        sides.push(side);

        // Its end names the same colliders.
        sim.teleport(BALL, RVec3::new(30.0, 5.0, 0.0))?;
        let published = sim.tick()?;
        let end = published
            .ends
            .iter()
            .find(|end| raw_key(&end.pair) == raw_key(&pair))
            .ok_or("no end after the ball left")?;
        assert_eq!(end.colliders, colliders);
    }
    // Both halves of the pair were covered.
    assert_eq!(sides, [0, 1]);
    Ok(())
}

#[test]
fn a_republish_ends_the_old_child_and_starts_the_new_at_an_equal_key() -> TestResult {
    let mut sim = Sim::new(true)?;
    let first = revision(
        1,
        &[cube_at(0.0, 0.0, 0.0, 100)?, cube_at(3.0, 0.0, 0.0, 101)?],
    )?;
    add_compound(&mut sim, PARENT, &first, BodySettings::new_static());
    sim.ball(BALL, 0.25, RVec3::new(0.0, 0.8, 0.0))?;
    let mut start = None;
    for _ in 0..32 {
        start = start_of(&sim.tick()?, sim.id(BALL)?);
        if start.is_some() {
            break;
        }
    }
    let (pair, colliders) = start.ok_or("GATE broken: the ball never landed")?;
    let compound = sim.id(PARENT)?;
    let side = usize::from(pair.body2 == compound);
    assert_eq!(colliders[side], 100, "GATE broken");

    // The same geometry, child 0 now owned by another collider.
    let second = revision(
        2,
        &[cube_at(0.0, 0.0, 0.0, 200)?, cube_at(3.0, 0.0, 0.0, 101)?],
    )?;
    sim.engine.queue_shape_commit(commit(PARENT, &second));
    let published = sim.tick()?;
    let ends: Vec<[u64; 2]> = published
        .ends
        .iter()
        .filter(|end| raw_key(&end.pair) == raw_key(&pair))
        .map(|end| end.colliders)
        .collect();
    let starts: Vec<[u64; 2]> = published
        .starts
        .iter()
        .filter(|start| raw_key(&start.pair) == raw_key(&pair))
        .map(|start| start.colliders)
        .collect();
    // Jolt keeps the contact without a record: the key is unchanged.
    assert_eq!(
        super::contacts::records(&published, raw_key(&pair)),
        (0, 0),
        "GATE broken"
    );
    assert_eq!(ends.len(), 1, "the old contact ends once");
    assert_eq!(starts.len(), 1, "the new contact starts once");
    assert_eq!(ends[0][side], 100);
    assert_eq!(starts[0][side], 200);

    // The batch decodes the pair against both geometries.
    let batch = published
        .batches
        .iter()
        .find(|batch| !batch.maintenance)
        .ok_or("no step batch")?;
    let record = batch
        .revisions
        .iter()
        .find(|revision| revision.id == compound)
        .ok_or("the compound is not named by the batch")?;
    let sub_shape = [pair.sub_shape1, pair.sub_shape2][side];
    assert_eq!(record.collider(sub_shape), Some(200));
    assert_eq!(record.collider_before_rebuild(sub_shape), Some(100));

    // The previous geometry is reported for one step only.
    let published = sim.tick()?;
    for batch in &published.batches {
        for record in &batch.revisions {
            assert_eq!(record.previous, None);
        }
    }
    Ok(())
}

#[test]
fn a_shape_commit_refuses_stale_unknown_and_constrained_bodies() -> TestResult {
    let mut sim = Sim::new(false)?;
    let two = [cube_at(-1.0, 0.0, 0.0, 100)?, cube_at(1.0, 0.0, 0.0, 101)?];
    add_compound(
        &mut sim,
        PARENT,
        &revision(1, &two)?,
        BodySettings::new_dynamic(),
    );
    sim.tick()?;
    let id = sim.id(PARENT)?;
    let mass = |sim: &Sim| sim.engine.world().body(id).ok().and_then(|b| b.mass());
    let expect_mass = |actual: Option<f32>, expected: f32| -> TestResult {
        let actual = actual.ok_or("no mass")?;
        assert!(
            (actual - expected).abs() <= expected * 1e-5,
            "{actual} vs {expected}"
        );
        Ok(())
    };
    expect_mass(mass(&sim), 2000.0)?;

    let three = [
        cube_at(-1.0, 0.0, 0.0, 100)?,
        cube_at(1.0, 0.0, 0.0, 101)?,
        cube_at(0.0, 1.0, 0.0, 102)?,
    ];
    let second = revision(2, &three)?;
    sim.engine.queue_shape_commit(commit(PARENT, &second));
    let report = sim.engine.prepare();
    assert_eq!(report.shape_commits.len(), 1);
    assert_eq!(report.shape_commits[0].result, Ok(id));
    assert_eq!(report.shape_commits[0].revision, 2);
    expect_mass(mass(&sim), 3000.0)?;
    assert_eq!(sim.engine.compound_of(id).map(|r| r.revision), Some(2));

    // A live mass change reinstalls the current compound, not the creation shape.
    sim.engine.set_mass(id, None, Activation::DontActivate)?;
    expect_mass(mass(&sim), 3000.0)?;

    // An equal revision is stale; an owner without a body is missing.
    sim.engine.queue_shape_commit(commit(PARENT, &second));
    sim.engine.queue_shape_commit(commit(99, &second));
    let report = sim.engine.prepare();
    let results: Vec<_> = report.shape_commits.iter().map(|c| &c.result).collect();
    assert_eq!(
        results,
        [
            &Err(CompoundCommitError::Stale { current: Some(2) }),
            &Err(CompoundCommitError::MissingBody),
        ]
    );

    // Two commits of one owner in one prepare publish once, the newer one.
    let third = revision(3, &two)?;
    let fourth = revision(4, &three)?;
    sim.engine.queue_shape_commit(commit(PARENT, &fourth));
    sim.engine.queue_shape_commit(commit(PARENT, &third));
    let report = sim.engine.prepare();
    assert_eq!(report.shape_commits.len(), 1);
    assert_eq!(report.shape_commits[0].revision, 4);
    assert_eq!(sim.engine.compound_of(id).map(|r| r.revision), Some(4));

    // A constraint on the body blocks the commit and is named.
    // Close enough for the hinge at the origin to pass oxijolt's lever-arm check.
    sim.ball(5, 0.25, RVec3::new(0.0, 0.0, 1.5))?;
    sim.engine.queue_joint(hinge(7, None, 7, [PARENT, 5]));
    let report = sim.engine.prepare();
    let (_, joint) = *report
        .created_joints
        .first()
        .ok_or_else(|| format!("GATE broken: no joint: {:?}", report.creation_failures))?;
    sim.engine
        .queue_shape_commit(commit(PARENT, &revision(5, &two)?));
    let report = sim.engine.prepare();
    assert_eq!(
        report.shape_commits[0].result,
        Err(CompoundCommitError::UsedByConstraint(vec![Blocker {
            id: joint,
            owner: Some(7),
        }]))
    );
    assert_eq!(sim.engine.compound_of(id).map(|r| r.revision), Some(4));
    expect_mass(mass(&sim), 3000.0)?;
    Ok(())
}

/// The static parent of the detach tests: at `(1, 2, 3)`, turned 90 degrees about Y, with cubes at
/// local x = -1.5 (owner 100), 0 (101) and 1.5 (102, turned 30 degrees about Z).
fn detach_scene(sim: &mut Sim, settings: BodySettings) -> Result<Vec<Child>, Box<dyn Error>> {
    let half = std::f32::consts::FRAC_PI_4;
    let parent = settings
        .position(RVec3::new(1.0, 2.0, 3.0))
        .rotation(Quat::from_xyzw(0.0, half.sin(), 0.0, half.cos()));
    let mut turned = cube_at(1.5, 0.0, 0.0, 102)?;
    let sixth = std::f32::consts::PI / 12.0;
    turned.rotation = Quat::from_xyzw(0.0, 0.0, sixth.sin(), sixth.cos());
    let children = vec![
        cube_at(-1.5, 0.0, 0.0, 100)?,
        cube_at(0.0, 0.0, 0.0, 101)?,
        turned,
    ];
    add_compound(sim, PARENT, &revision(1, &children)?, parent);
    let report = sim.engine.prepare();
    assert_eq!(report.creation_failures, [], "GATE broken");
    Ok(children)
}

/// A detach of child `index` of `children` into a leaf body of `settings`.
fn detach_leaf(
    children: &[Child],
    index: usize,
    shape: Arc<Shape>,
    settings: BodySettings,
) -> Result<DetachTxn, Box<dyn Error>> {
    let remaining: Vec<Child> = children
        .iter()
        .enumerate()
        .filter(|(i, _)| *i != index)
        .map(|(_, child)| Child {
            shape: Arc::clone(&child.shape),
            position: child.position,
            rotation: child.rotation,
            owner: child.owner,
        })
        .collect();
    let child = &children[index];
    Ok(DetachTxn {
        parent: PARENT,
        order: (key(None, PARENT), SpawnSeq(PARENT)),
        base: Some(1),
        revision: 2,
        parts: Arc::from(Vec::new()),
        planned: revision(2, &remaining)?,
        certified: false,
        outputs: vec![DetachOutput {
            owner: child.owner,
            key: (key(None, child.owner), SpawnSeq(child.owner)),
            parts: Vec::new(),
            shape: DetachShape::Leaf(shape),
            settings,
            local: (child.position, child.rotation),
        }],
    })
}

/// `v` rotated by the unit quaternion `q`, through its rotation matrix in `f64`.
fn rotate(q: Quat, v: [f64; 3]) -> [f64; 3] {
    let [x, y, z, w] = [q.x, q.y, q.z, q.w].map(f64::from);
    let m = [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
        ],
        [
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
        ],
        [
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ];
    m.map(|row| row[0] * v[0] + row[1] * v[1] + row[2] * v[2])
}

#[test]
fn detach_creates_the_child_at_its_world_pose_then_shrinks_the_parent() -> TestResult {
    let mut sim = Sim::new(false)?;
    let children = detach_scene(&mut sim, BodySettings::new_static())?;
    let parent = sim.id(PARENT)?;
    // Child 102 sits at world (1 + 0, 2, 3 - 1.5): a 90 degree turn about Y maps +X to -Z.
    assert_eq!(
        hit_below(&sim, 1.0, 1.5)?,
        Some((parent, 102)),
        "GATE broken"
    );
    let optimized = sim.engine.broad_phase_optimizations();

    let txn = detach_leaf(
        &children,
        2,
        Arc::clone(&children[2].shape),
        BodySettings::new_dynamic(),
    )?;
    sim.engine.queue_detach(txn);
    let report = sim.engine.prepare();
    assert_eq!(report.detach_batches.len(), 1);
    assert_eq!(report.detach_batches[0].outputs.len(), 1);
    let outcome = &report.detach_batches[0].outputs[0];
    assert_eq!(
        (outcome.parent, outcome.owner, outcome.breach),
        (PARENT, 102, false)
    );
    let id = outcome.result.clone().map_err(|e| format!("{e:?}"))?;

    // The pose: parent * local, checked against an independent rotation matrix.
    let body = sim.engine.world().body(id)?;
    let position = body.position();
    let expected = [1.0, 2.0, 1.5];
    for (actual, expected) in [position.x, position.y, position.z]
        .map(f64::from)
        .into_iter()
        .zip(expected)
    {
        assert!((actual - expected).abs() <= 1e-5, "{actual} vs {expected}");
    }
    let axis = rotate(body.rotation(), [1.0, 0.0, 0.0]);
    let (sin, cos) = (30f64.to_radians().sin(), 30f64.to_radians().cos());
    for (actual, expected) in axis.into_iter().zip([0.0, sin, -cos]) {
        assert!((actual - expected).abs() <= 1e-5, "{actual} vs {expected}");
    }
    assert_eq!(body.linear_velocity(), Vec3::ZERO);
    assert_eq!(body.angular_velocity(), Vec3::ZERO);
    assert_eq!(body.motion_type(), MotionType::Dynamic);
    assert_eq!(body.user_data(), 102);
    let mass = body.mass().ok_or("no mass")?;
    assert!((mass - 1000.0).abs() <= 1000.0 * 1e-5, "{mass}");

    // The child's place now belongs to the new body; the parent keeps the other two.
    assert_eq!(hit_below(&sim, 1.0, 1.5)?, Some((id, 102)));
    assert_eq!(hit_below(&sim, 1.0, 4.5)?, Some((parent, 100)));
    assert_eq!(hit_below(&sim, 1.0, 3.0)?, Some((parent, 101)));
    assert_eq!(sim.engine.compound_of(parent).map(|r| r.revision), Some(2));
    assert_eq!(sim.engine.body_of(102), Some(id));
    assert_eq!(sim.engine.world().body_count(), 2);
    assert_eq!(sim.engine.broad_phase_optimizations(), optimized + 1);
    Ok(())
}

#[test]
fn a_failed_detach_changes_nothing() -> TestResult {
    let mut sim = Sim::new(false)?;
    let children = detach_scene(&mut sim, BodySettings::new_static())?;
    let parent = sim.id(PARENT)?;
    let optimized = sim.engine.broad_phase_optimizations();

    // A sphere of radius 5 mm weighs 5.2e-4 kg at density 1000, below oxijolt's minimum mass.
    let tiny = Arc::new(Shape::new_sphere(0.005)?);
    let txn = detach_leaf(&children, 2, tiny, BodySettings::new_dynamic())?;
    sim.engine.queue_detach(txn);
    let report = sim.engine.prepare();
    let outcome = &report.detach_batches[0].outputs[0];
    assert!(
        matches!(
            outcome.result,
            Err(CompoundCommitError::Native(
                oxijolt::BodyError::InvalidValue(_)
            ))
        ),
        "{outcome:?}"
    );
    assert!(!outcome.breach);
    assert_eq!(sim.engine.compound_of(parent).map(|r| r.revision), Some(1));
    assert_eq!(hit_below(&sim, 1.0, 1.5)?, Some((parent, 102)));
    assert_eq!(sim.engine.world().body_count(), 1);
    assert_eq!(sim.engine.body_of(102), None);
    assert_eq!(sim.engine.broad_phase_optimizations(), optimized);

    // The same detach with a valid shape then succeeds.
    let txn = detach_leaf(
        &children,
        2,
        Arc::clone(&children[2].shape),
        BodySettings::new_dynamic(),
    )?;
    sim.engine.queue_detach(txn);
    let report = sim.engine.prepare();
    assert!(report.detach_batches[0].outputs[0].result.is_ok());
    assert_eq!(sim.engine.world().body_count(), 2);
    Ok(())
}

#[test]
fn detach_refuses_moving_parents_per_motion_type() -> TestResult {
    for (settings, motion) in [
        (BodySettings::new_dynamic(), MotionType::Dynamic),
        (BodySettings::new_kinematic(), MotionType::Kinematic),
    ] {
        let mut sim = Sim::new(false)?;
        let children = detach_scene(&mut sim, settings)?;
        let txn = detach_leaf(
            &children,
            2,
            Arc::clone(&children[2].shape),
            BodySettings::new_dynamic(),
        )?;
        sim.engine.queue_detach(txn);
        let report = sim.engine.prepare();
        assert_eq!(
            report.detach_batches[0].outputs[0].result,
            Err(CompoundCommitError::MovingParent(motion))
        );
        assert_eq!(sim.engine.world().body_count(), 1);
        let parent = sim.id(PARENT)?;
        assert_eq!(sim.engine.compound_of(parent).map(|r| r.revision), Some(1));
    }
    Ok(())
}

#[test]
fn detach_refuses_stale_empty_taken_missing_and_constrained_parents() -> TestResult {
    let mut sim = Sim::new(false)?;
    let children = detach_scene(&mut sim, BodySettings::new_static())?;
    let parent = sim.id(PARENT)?;
    let shape = Arc::clone(&children[2].shape);
    let leaf = |children: &[Child]| {
        detach_leaf(children, 2, Arc::clone(&shape), BodySettings::new_dynamic())
    };

    let mut stale = leaf(&children)?;
    stale.base = Some(7);
    let mut missing = leaf(&children)?;
    missing.parent = 99;
    for txn in [stale, missing] {
        sim.engine.queue_detach(txn);
    }
    let report = sim.engine.prepare();
    let results: Vec<_> = report
        .detach_batches
        .iter()
        .flat_map(|batch| &batch.outputs)
        .map(|d| d.result.clone())
        .collect();
    // The two share one order key, so they run in arrival order. An empty parent is refused by the
    // pure build, before any transaction.
    assert_eq!(
        results,
        [
            Err(CompoundCommitError::Stale { current: Some(1) }),
            Err(CompoundCommitError::MissingBody),
        ]
    );

    // The new body's owner already holds a body.
    // At the hinge point, clear of the parent's children.
    sim.ball(BALL, 0.25, RVec3::ZERO)?;
    sim.engine.prepare();
    let mut taken = leaf(&children)?;
    taken.outputs[0].owner = BALL;
    sim.engine.queue_detach(taken);
    let report = sim.engine.prepare();
    assert_eq!(
        report.detach_batches[0].outputs[0].result,
        Err(CompoundCommitError::OwnerTaken)
    );

    // A constraint on the parent blocks it.
    sim.engine.queue_joint(hinge(7, None, 7, [PARENT, BALL]));
    let report = sim.engine.prepare();
    let (_, joint) = *report
        .created_joints
        .first()
        .ok_or_else(|| format!("GATE broken: no joint: {:?}", report.creation_failures))?;
    sim.engine.queue_detach(leaf(&children)?);
    let report = sim.engine.prepare();
    assert_eq!(
        report.detach_batches[0].outputs[0].result,
        Err(CompoundCommitError::UsedByConstraint(vec![Blocker {
            id: joint,
            owner: Some(7),
        }]))
    );
    assert_eq!(sim.engine.world().body_count(), 2);
    assert_eq!(sim.engine.compound_of(parent).map(|r| r.revision), Some(1));
    Ok(())
}

#[test]
fn an_island_is_one_compound_body_at_the_parent_pose() -> TestResult {
    let mut sim = Sim::new(false)?;
    let children = detach_scene(&mut sim, BodySettings::new_static())?;
    let parent = sim.id(PARENT)?;
    let copy = |child: &Child| Child {
        shape: Arc::clone(&child.shape),
        position: child.position,
        rotation: child.rotation,
        owner: child.owner,
    };
    let island = revision(1, &[copy(&children[1]), copy(&children[2])])?;
    let txn = DetachTxn {
        parent: PARENT,
        order: (key(None, PARENT), SpawnSeq(PARENT)),
        base: Some(1),
        revision: 2,
        parts: Arc::from(Vec::new()),
        planned: revision(2, &[copy(&children[0])])?,
        certified: false,
        outputs: vec![DetachOutput {
            owner: 50,
            key: (key(None, 50), SpawnSeq(50)),
            parts: Vec::new(),
            shape: DetachShape::Island(Arc::clone(&island)),
            settings: BodySettings::new_static(),
            local: (Vec3::ZERO, Quat::IDENTITY),
        }],
    };
    sim.engine.queue_detach(txn);
    let report = sim.engine.prepare();
    let id = report.detach_batches[0].outputs[0]
        .result
        .clone()
        .map_err(|e| format!("{e:?}"))?;
    let (body, parent_body) = (
        sim.engine.world().body(id)?,
        sim.engine.world().body(parent)?,
    );
    // Jolt stores the centre of mass, so the origin reads back within rounding.
    let (a, b) = (body.position(), parent_body.position());
    for (a, b) in [(a.x, b.x), (a.y, b.y), (a.z, b.z)] {
        assert!((a - b).abs() <= 1e-5, "{a} vs {b}");
    }
    assert_eq!(body.rotation(), parent_body.rotation());
    assert_eq!(sim.engine.compound_of(id), Some(&island));
    assert_eq!(hit_below(&sim, 1.0, 1.5)?, Some((id, 102)));
    assert_eq!(hit_below(&sim, 1.0, 3.0)?, Some((id, 101)));
    assert_eq!(hit_below(&sim, 1.0, 4.5)?, Some((parent, 100)));
    Ok(())
}

#[test]
fn a_detach_after_a_commit_of_its_parent_in_one_prepare_is_stale() -> TestResult {
    let mut sim = Sim::new(false)?;
    let children = detach_scene(&mut sim, BodySettings::new_static())?;
    let parent = sim.id(PARENT)?;
    let copy = |child: &Child| Child {
        shape: Arc::clone(&child.shape),
        position: child.position,
        rotation: child.rotation,
        owner: child.owner,
    };
    let republished = revision(2, &[copy(&children[0]), copy(&children[1])])?;
    sim.engine.queue_shape_commit(commit(PARENT, &republished));
    let mut txn = detach_leaf(
        &children,
        2,
        Arc::clone(&children[2].shape),
        BodySettings::new_dynamic(),
    )?;
    txn.planned = revision(3, &[copy(&children[0]), copy(&children[1])])?;
    txn.revision = 3;
    sim.engine.queue_detach(txn);
    let report = sim.engine.prepare();
    assert_eq!(report.shape_commits[0].result, Ok(parent));
    assert_eq!(
        report.detach_batches[0].outputs[0].result,
        Err(CompoundCommitError::Stale { current: Some(2) })
    );
    assert_eq!(sim.engine.world().body_count(), 1);
    Ok(())
}
