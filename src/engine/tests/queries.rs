//! The engine part of the queries law (law 7): the live-body filter, exclusion and layers on every
//! operation, attribution through the current compound revision, the per-collider reductions and
//! their order, proven on a real `PhysicsWorld`.
//!
//! Every test checks its native input first (`GATE broken: ...`); witnesses that read the code
//! under test run only after the verdict.

use std::collections::BTreeSet;
use std::error::Error;
use std::sync::Arc;

use oxijolt::{
    BodyId, BodySettings, CollideShape, CollideShapeHit, CompoundChild, HeightFieldSettings,
    ObjectLayer, Quat, QueryError, QueryFilter, RVec3, RayCast, RayCastHit, Real, Shape, ShapeCast,
    Vec3,
};

use super::support::{TestResult, body, cube, engine, key, permutations};
use crate::engine::Engine;
use crate::engine::compounds::{CompoundRevision, ShapeCommit};
use crate::engine::order::SpawnSeq;
use crate::engine::query::{Attributed, QueryScope, dedupe_overlaps, dedupe_rays};

/// A scope that selects everything.
const ALL: QueryScope<'static> = QueryScope {
    layers: None,
    excluded_owners: &[],
};

fn at(x: Real, y: Real, z: Real) -> RVec3 {
    RVec3::new(x, y, z)
}

/// Queues a static cube of half extent 0.5 for `owner` at `position`; `owner` is also its spawn
/// order, which decides the creation order within a prepare.
fn static_cube(engine: &mut Engine, owner: u64, position: RVec3) -> TestResult {
    static_cube_spawned(engine, owner, owner, position)
}

/// As [`static_cube`], created in `spawn` order.
fn static_cube_spawned(engine: &mut Engine, owner: u64, spawn: u64, position: RVec3) -> TestResult {
    let settings = BodySettings::new_static().position(position);
    engine.queue_body(body(&cube()?, owner, None, spawn, settings));
    Ok(())
}

/// Runs a prepare that must create everything queued.
fn prepare(engine: &mut Engine) -> TestResult {
    let report = engine.prepare();
    if !report.creation_failures.is_empty() {
        return Err(format!("GATE broken: {:?}", report.creation_failures).into());
    }
    Ok(())
}

fn id(engine: &Engine, owner: u64) -> Result<BodyId, Box<dyn Error>> {
    engine
        .body_of(owner)
        .ok_or_else(|| format!("GATE broken: owner {owner} has no body").into())
}

/// A ray along +X at height `y` and depth `z`, from x = -5 over 20 m.
fn ray_x(y: Real, z: Real) -> RayCast {
    RayCast::new(at(-5.0, y, z), Vec3::new(20.0, 0.0, 0.0))
}

fn owners<H>(hits: &[Attributed<H>]) -> Vec<u64> {
    hits.iter().map(|(_, a)| a.owner).collect()
}

fn colliders<H>(hits: &[Attributed<H>]) -> Vec<u64> {
    hits.iter().map(|(_, a)| a.collider).collect()
}

/// The compound of `children` (shape, position, owner), child `i` with `user_data == i`.
fn revision(
    revision: u64,
    children: &[(Arc<Shape>, Vec3, u64)],
) -> Result<Arc<CompoundRevision>, Box<dyn Error>> {
    let parts: Vec<CompoundChild<'_>> = children
        .iter()
        .enumerate()
        .map(|(index, (shape, position, _))| {
            Ok(CompoundChild {
                shape,
                position: *position,
                rotation: Quat::IDENTITY,
                user_data: u32::try_from(index)?,
            })
        })
        .collect::<Result<_, Box<dyn Error>>>()?;
    Ok(Arc::new(CompoundRevision {
        revision,
        shape: Arc::new(Shape::new_compound(&parts)?),
        slots: children.iter().map(|(_, _, owner)| *owner).collect(),
    }))
}

/// Queues the static compound body of `owner` at the origin with its first revision.
fn static_compound(engine: &mut Engine, owner: u64, first: &Arc<CompoundRevision>) {
    let mut request = body(&first.shape, owner, None, owner, BodySettings::new_static());
    request.compound = Some(Arc::clone(first));
    engine.queue_body(request);
}

/// A 4 x 4 heightfield over x, z in [0, 3] with a ridge along Z: heights 0, 2, 2, 0 along X.
fn ridge() -> Result<Arc<Shape>, Box<dyn Error>> {
    let samples: Vec<f32> = (0..4).flat_map(|_| [0.0, 2.0, 2.0, 0.0]).collect();
    Ok(Arc::new(Shape::new_height_field(
        4,
        &samples,
        &HeightFieldSettings::default(),
    )?))
}

/// A ray at height 1 across the ridge (it enters at x = 0.5 and leaves at x = 2.5), off the
/// cell diagonals.
fn across_ridge() -> RayCast {
    RayCast::new(at(-1.0, 1.0, 1.25), Vec3::new(10.0, 0.0, 0.0))
}

#[test]
fn law7_pending_removal_bodies_are_invisible() -> TestResult {
    let mut engine = engine()?;
    for (owner, x) in [(1, 0.0), (2, 2.0), (3, 4.0)] {
        static_cube(&mut engine, owner, at(x, 0.0, 0.0))?;
    }
    prepare(&mut engine)?;
    for owner in [1, 2] {
        assert_eq!(engine.queue_body_removal(id(&engine, owner)?), Ok(()));
    }
    let ray = ray_x(0.0, 0.0);
    let sphere = Shape::new_sphere(0.25)?;
    let cast = ShapeCast::new(
        &sphere,
        at(-5.0, 0.0, 0.0),
        Quat::IDENTITY,
        Vec3::new(20.0, 0.0, 0.0),
    );
    let slab = Shape::new_box(Vec3::new(3.0, 0.25, 0.25))?;
    let overlap = CollideShape::new(&slab, at(2.0, 0.0, 0.0), Quat::IDENTITY);

    assert_eq!(owners(&engine.ray_all(&ray, &ALL)?), [3]);
    let hit = engine
        .shape_cast(&cast, &ALL)?
        .ok_or("the cast hit nothing")?;
    assert_eq!(hit.1.owner, 3);
    assert_eq!(owners(&engine.overlap(&overlap, &ALL)?), [3]);

    // Witness: the pending bodies are still native and in front of the target.
    let native = engine.world().cast_ray_all(&ray, &QueryFilter::new())?;
    assert_eq!(
        native.len(),
        3,
        "GATE broken: the pending bodies are no longer native"
    );
    Ok(())
}

#[test]
fn law7_excluded_owners_and_layers_apply_to_every_operation() -> TestResult {
    let mut engine = engine()?;
    static_cube(&mut engine, 1, at(0.0, 0.0, 0.0))?;
    let moving = BodySettings::new_kinematic().position(at(2.0, 0.0, 0.0));
    engine.queue_body(body(&cube()?, 2, None, 2, moving));
    static_cube(&mut engine, 3, at(4.0, 0.0, 0.0))?;
    prepare(&mut engine)?;
    let ray = ray_x(0.0, 0.0);
    let sphere = Shape::new_sphere(0.25)?;
    let cast = ShapeCast::new(
        &sphere,
        at(-5.0, 0.0, 0.0),
        Quat::IDENTITY,
        Vec3::new(20.0, 0.0, 0.0),
    );
    let slab = Shape::new_box(Vec3::new(3.0, 0.25, 0.25))?;
    let overlap = CollideShape::new(&slab, at(2.0, 0.0, 0.0), Quat::IDENTITY);
    let sorted = |mut owners: Vec<u64>| {
        owners.sort_unstable();
        owners
    };

    let excluding = QueryScope {
        layers: None,
        excluded_owners: &[1],
    };
    assert_eq!(
        owners(&engine.ray_all(&ray, &excluding)?),
        [2, 3],
        "ray, excluded"
    );
    let hit = engine
        .shape_cast(&cast, &excluding)?
        .ok_or("cast, excluded")?;
    assert_eq!(hit.1.owner, 2, "cast, excluded");
    assert_eq!(
        sorted(owners(&engine.overlap(&overlap, &excluding)?)),
        [2, 3]
    );

    let two_excluded = QueryScope {
        layers: None,
        excluded_owners: &[2, 1],
    };
    assert_eq!(owners(&engine.ray_all(&ray, &two_excluded)?), [3]);
    let hit = engine
        .shape_cast(&cast, &two_excluded)?
        .ok_or("cast, two excluded")?;
    assert_eq!(hit.1.owner, 3);
    assert_eq!(owners(&engine.overlap(&overlap, &two_excluded)?), [3]);

    let moving_only = [ObjectLayer::MOVING];
    let layered = QueryScope {
        layers: Some(&moving_only),
        excluded_owners: &[],
    };
    assert_eq!(owners(&engine.ray_all(&ray, &layered)?), [2], "ray, layer");
    let hit = engine.shape_cast(&cast, &layered)?.ok_or("cast, layer")?;
    assert_eq!(hit.1.owner, 2, "cast, layer");
    assert_eq!(
        owners(&engine.overlap(&overlap, &layered)?),
        [2],
        "overlap, layer"
    );

    let nothing = QueryScope {
        layers: Some(&[]),
        excluded_owners: &[],
    };
    assert!(engine.ray_all(&ray, &nothing)?.is_empty());
    assert!(engine.shape_cast(&cast, &nothing)?.is_none());
    assert!(engine.overlap(&overlap, &nothing)?.is_empty());

    let unknown_layer = [ObjectLayer::new(99)];
    let unknown = QueryScope {
        layers: Some(&unknown_layer),
        excluded_owners: &[],
    };
    let refused = Err(QueryError::UnknownObjectLayer(ObjectLayer::new(99)));
    assert_eq!(engine.ray_all(&ray, &unknown).map(|_| ()), refused);
    assert_eq!(engine.shape_cast(&cast, &unknown).map(|_| ()), refused);
    assert_eq!(engine.overlap(&overlap, &unknown).map(|_| ()), refused);
    Ok(())
}

#[test]
fn law7_multi_hits_are_sorted_by_body_and_sub_shape() -> TestResult {
    let mut engine = engine()?;
    // A temporary body takes index 0, so the near body created later reuses it with sequence 2:
    // index order and raw order then disagree.
    static_cube(&mut engine, 0, at(0.0, 20.0, 0.0))?;
    static_cube(&mut engine, 1, at(5.0, 0.0, 0.0))?;
    prepare(&mut engine)?;
    assert_eq!(engine.queue_body_removal(id(&engine, 0)?), Ok(()));
    prepare(&mut engine)?;
    static_cube(&mut engine, 2, at(0.0, 0.0, 0.0))?;
    prepare(&mut engine)?;
    let (far, near) = (id(&engine, 1)?, id(&engine, 2)?);
    if !(near.index() < far.index() && near.to_raw() > far.to_raw()) {
        return Err(format!("GATE broken: near {near:?} and far {far:?} share an order").into());
    }

    let all = engine.ray_all(&ray_x(0.0, 0.0), &ALL)?;
    assert_eq!(owners(&all), [2, 1], "nearest first");
    let reduced = dedupe_rays(all);
    assert_eq!(
        owners(&reduced),
        [1, 2],
        "body raw order, the far body first"
    );
    Ok(())
}

#[test]
fn law7_equal_fraction_ray_ties_go_to_the_lowest_body_then_sub_shape() -> TestResult {
    for first in [1, 2] {
        let mut engine = engine()?;
        let z = |owner| if owner == 1 { 0.0 } else { 0.2 };
        let second = 3 - first;
        static_cube_spawned(&mut engine, first, 1, at(0.0, 0.0, z(first)))?;
        static_cube_spawned(&mut engine, second, 2, at(0.0, 0.0, z(second)))?;
        prepare(&mut engine)?;
        let all = engine.ray_all(&ray_x(0.0, 0.1), &ALL)?;
        if all.len() != 2 || all[0].0.fraction.to_bits() != all[1].0.fraction.to_bits() {
            return Err(format!("GATE broken: first {first}: no exact tie in {all:?}").into());
        }
        let lowest = [id(&engine, 1)?, id(&engine, 2)?]
            .into_iter()
            .min_by_key(|id| id.to_raw())
            .ok_or("no body")?;
        assert_eq!(
            all[0].0.body, lowest,
            "first {first}: the lowest body wins the tie"
        );
        assert_eq!(
            all[0].1.owner, first,
            "first {first}: created first, lowest raw"
        );
        assert_eq!(owners(&dedupe_rays(all)), [first, second], "first {first}");
    }

    let mut engine = engine()?;
    let child = |z: f32, owner| -> Result<_, Box<dyn Error>> {
        Ok((cube()?, Vec3::new(0.0, 0.0, z), owner))
    };
    let first = revision(1, &[child(0.2, 101)?, child(0.0, 100)?])?;
    static_compound(&mut engine, 1, &first);
    prepare(&mut engine)?;
    let all = engine.ray_all(&ray_x(0.0, 0.1), &ALL)?;
    if all.len() != 2 || all[0].0.fraction.to_bits() != all[1].0.fraction.to_bits() {
        return Err(format!("GATE broken: no exact child tie in {all:?}").into());
    }
    assert!(
        all[0].0.sub_shape_id.to_raw() < all[1].0.sub_shape_id.to_raw(),
        "the lowest sub-shape wins the tie"
    );
    let reduced = dedupe_rays(all.clone());
    assert_eq!(
        colliders(&reduced),
        colliders(&all),
        "two colliders, sub-shape order"
    );
    assert_eq!(colliders(&reduced), [101, 100], "child index order");
    Ok(())
}

#[test]
fn law7_children_of_one_compound_are_separate_colliders() -> TestResult {
    let mut engine = engine()?;
    let children = [(-1.5, 100), (0.0, 101), (1.5, 102)]
        .map(|(x, owner)| cube().map(|shape| (shape, Vec3::new(x, 0.0, 0.0), owner)));
    let children: Vec<_> = children.into_iter().collect::<Result<_, _>>()?;
    static_compound(&mut engine, 1, &revision(1, &children)?);
    prepare(&mut engine)?;

    let rays = dedupe_rays(engine.ray_all(&ray_x(0.0, 0.0), &ALL)?);
    assert_eq!(owners(&rays), [1, 1, 1]);
    assert_eq!(colliders(&rays), [100, 101, 102]);
    let children: Vec<_> = rays.iter().map(|(_, a)| a.child).collect();
    assert_eq!(children, [Some(0), Some(1), Some(2)]);

    let slab = Shape::new_box(Vec3::new(3.0, 0.25, 0.25))?;
    let query = CollideShape::new(&slab, at(0.0, 0.0, 0.0), Quat::IDENTITY);
    let overlaps = dedupe_overlaps(engine.overlap(&query, &ALL)?);
    assert_eq!(colliders(&overlaps), [100, 101, 102]);
    Ok(())
}

#[test]
fn law7_rebuilt_revision_names_the_new_children() -> TestResult {
    let mut engine = engine()?;
    let child = |x: f32, owner| -> Result<_, Box<dyn Error>> {
        Ok((cube()?, Vec3::new(x, 0.0, 0.0), owner))
    };
    static_compound(
        &mut engine,
        1,
        &revision(1, &[child(0.0, 100)?, child(1.5, 101)?])?,
    );
    prepare(&mut engine)?;
    let ray = ray_x(0.0, 0.0);
    let named = |engine: &Engine| -> Result<BTreeSet<u64>, Box<dyn Error>> {
        Ok(colliders(&engine.ray_all(&ray, &ALL)?)
            .into_iter()
            .collect())
    };
    assert_eq!(named(&engine)?, BTreeSet::from([100, 101]));

    engine.queue_shape_commit(ShapeCommit {
        owner: 1,
        order: (key(None, 1), SpawnSeq(1)),
        revision: revision(2, &[child(0.0, 100)?, child(1.5, 103)?])?,
        mass: None,
    });
    assert_eq!(
        named(&engine)?,
        BTreeSet::from([100, 101]),
        "a queued revision is not committed"
    );
    let report = engine.prepare();
    if report
        .shape_commits
        .iter()
        .any(|outcome| outcome.result.is_err())
    {
        return Err(format!("GATE broken: {:?}", report.shape_commits).into());
    }
    assert_eq!(named(&engine)?, BTreeSet::from([100, 103]));
    Ok(())
}

#[test]
fn law7_heightfield_hits_are_deduplicated_per_body() -> TestResult {
    let mut engine = engine()?;
    engine.queue_body(body(&ridge()?, 1, None, 1, BodySettings::new_static()));
    prepare(&mut engine)?;

    let all = engine.ray_all(&across_ridge(), &ALL)?;
    let reduced = dedupe_rays(all.clone());
    assert_eq!(reduced.len(), 1, "one representative per body");
    let nearest = all
        .iter()
        .min_by(|a, b| a.0.fraction.total_cmp(&b.0.fraction))
        .ok_or("no hit")?;
    assert_eq!(reduced[0].0, nearest.0, "the nearest crossing");

    let sphere = Shape::new_sphere(0.5)?;
    let query = CollideShape::new(&sphere, at(1.2, 2.3, 1.25), Quat::IDENTITY);
    let overlaps = engine.overlap(&query, &ALL)?;
    let deepest = dedupe_overlaps(overlaps.clone());
    assert_eq!(deepest.len(), 1, "one representative per body");
    let max = overlaps
        .iter()
        .map(|(hit, _)| hit.penetration_depth)
        .max_by(f32::total_cmp)
        .ok_or("no overlap")?;
    assert_eq!(
        deepest[0].0.penetration_depth.to_bits(),
        max.to_bits(),
        "the deepest"
    );

    // Witnesses: the ray crossed two triangles, and the overlap touched triangles of unequal depth.
    assert!(
        all.len() >= 2,
        "GATE broken: the ray crossed {} triangles",
        all.len()
    );
    let depths: BTreeSet<u32> = overlaps
        .iter()
        .map(|(h, _)| h.penetration_depth.to_bits())
        .collect();
    assert!(depths.len() >= 2, "GATE broken: overlap depths {depths:?}");
    Ok(())
}

#[test]
fn law7_heightfield_child_and_convex_child_stay_distinct() -> TestResult {
    let mut engine = engine()?;
    let children = [
        (ridge()?, Vec3::ZERO, 100),
        (cube()?, Vec3::new(4.5, 1.0, 1.25), 101),
    ];
    static_compound(&mut engine, 1, &revision(1, &children)?);
    prepare(&mut engine)?;

    let all = engine.ray_all(&across_ridge(), &ALL)?;
    let reduced = dedupe_rays(all.clone());
    let mut expected: Vec<(u32, u64)> = reduced
        .iter()
        .map(|(hit, a)| (hit.sub_shape_id.to_raw(), a.collider))
        .collect();
    expected.sort_unstable();
    let order: Vec<(u32, u64)> = reduced
        .iter()
        .map(|(hit, a)| (hit.sub_shape_id.to_raw(), a.collider))
        .collect();
    assert_eq!(order, expected, "sub-shape order");
    let named: BTreeSet<u64> = colliders(&reduced).into_iter().collect();
    assert_eq!(named, BTreeSet::from([100, 101]));
    assert_eq!(reduced.len(), 2, "one representative per child");
    let ridge_hits: Vec<&Attributed<RayCastHit>> =
        all.iter().filter(|(_, a)| a.collider == 100).collect();
    let representative = reduced
        .iter()
        .find(|(_, a)| a.collider == 100)
        .ok_or("no ridge")?;
    assert_eq!(
        representative.0, ridge_hits[0].0,
        "the nearest ridge crossing"
    );

    // Witness: the ridge child was crossed twice.
    assert!(
        ridge_hits.len() >= 2,
        "GATE broken: {} ridge crossings",
        ridge_hits.len()
    );
    Ok(())
}

#[test]
fn law7_reductions_ignore_input_order() -> TestResult {
    let mut engine = engine()?;
    engine.queue_body(body(&ridge()?, 1, None, 1, BodySettings::new_static()));
    // Two boxes tied at the same entry fraction, and one behind them.
    static_cube(&mut engine, 2, at(4.5, 1.0, 1.25))?;
    static_cube(&mut engine, 3, at(4.5, 1.0, 1.45))?;
    static_cube(&mut engine, 4, at(7.0, 1.0, 1.25))?;
    prepare(&mut engine)?;

    let rays = engine.ray_all(&across_ridge(), &ALL)?;
    if rays.len() != 5 || rays[2].0.fraction.to_bits() != rays[3].0.fraction.to_bits() {
        return Err(format!("GATE broken: the ray fixture is {rays:?}").into());
    }
    let expected = dedupe_rays(rays.clone());
    for order in permutations(&rays) {
        assert_eq!(dedupe_rays(order), expected);
    }

    let slab = Shape::new_box(Vec3::new(3.75, 0.6, 0.25))?;
    let query = CollideShape::new(&slab, at(3.75, 1.5, 1.25), Quat::IDENTITY);
    let mut overlaps = engine.overlap(&query, &ALL)?;
    overlaps.sort_by_key(|(hit, _)| (hit.body.to_raw(), hit.sub_shape_id.to_raw()));
    overlaps.truncate(7);
    if overlaps.len() < 5 {
        return Err(format!("GATE broken: {} overlaps", overlaps.len()).into());
    }
    let expected: Vec<Attributed<CollideShapeHit>> = dedupe_overlaps(overlaps.clone());
    for order in permutations(&overlaps) {
        assert_eq!(dedupe_overlaps(order), expected);
    }
    Ok(())
}

#[test]
fn law7_equal_fraction_crossings_of_one_collider_keep_the_lowest_sub_shape() -> TestResult {
    let mut engine = engine()?;
    // Two overlapping coplanar triangles at z = 0; a ray along -Z crosses both at one point.
    let vertices = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(0.0, 4.0, 0.0),
        Vec3::new(4.0, 4.0, 0.0),
    ];
    let (mesh, dropped) = Shape::new_mesh(&vertices, &[[0, 1, 2], [0, 1, 3]])?;
    if !dropped.indices().is_empty() {
        return Err("GATE broken: a triangle was dropped".into());
    }
    engine.queue_body(body(
        &Arc::new(mesh),
        1,
        None,
        1,
        BodySettings::new_static(),
    ));
    prepare(&mut engine)?;
    let ray = RayCast::new(at(2.0, 0.5, 5.0), Vec3::new(0.0, 0.0, -10.0));
    let all = engine.ray_all(&ray, &ALL)?;
    let [a, b] = &all[..] else {
        return Err(format!("GATE broken: {} crossings", all.len()).into());
    };
    if a.0.fraction.to_bits() != b.0.fraction.to_bits() || a.0.sub_shape_id == b.0.sub_shape_id {
        return Err(format!("GATE broken: no exact tie: {all:?}").into());
    }
    let lowest = a.0.sub_shape_id.to_raw().min(b.0.sub_shape_id.to_raw());
    let reduced = dedupe_rays(all.clone());
    assert_eq!(reduced.len(), 1, "one collider");
    assert_eq!(
        reduced[0].0.sub_shape_id.to_raw(),
        lowest,
        "the lowest sub-shape"
    );
    Ok(())
}

#[test]
fn law7_overlap_reduction_groups_interleaved_colliders() -> TestResult {
    let mut engine = engine()?;
    engine.queue_body(body(&ridge()?, 1, None, 1, BodySettings::new_static()));
    engine.queue_body(body(
        &ridge()?,
        2,
        None,
        2,
        BodySettings::new_static().position(at(3.0, 0.0, 0.0)),
    ));
    prepare(&mut engine)?;
    // A sphere in the valley between the two ridges, nearer the second.
    let sphere = Shape::new_sphere(0.6)?;
    let query = CollideShape::new(&sphere, at(3.05, 0.5, 1.4), Quat::IDENTITY);
    let overlaps = engine.overlap(&query, &ALL)?;
    let reduced = dedupe_overlaps(overlaps.clone());
    assert_eq!(owners(&reduced), [1, 2], "one representative per body");
    for (hit, attribution) in &reduced {
        let max = overlaps
            .iter()
            .filter(|(_, a)| a.owner == attribution.owner)
            .map(|(h, _)| h.penetration_depth)
            .max_by(f32::total_cmp)
            .ok_or("no overlap")?;
        assert_eq!(
            hit.penetration_depth.to_bits(),
            max.to_bits(),
            "the deepest"
        );
    }
    // Witness: in depth order the two bodies' hits interleave.
    let mut by_depth = overlaps.clone();
    by_depth.sort_by(|a, b| b.0.penetration_depth.total_cmp(&a.0.penetration_depth));
    let owners_by_depth = owners(&by_depth);
    let runs = owners_by_depth.windows(2).filter(|w| w[0] != w[1]).count();
    assert!(
        runs >= 2,
        "GATE broken: no interleaving in {owners_by_depth:?}"
    );
    Ok(())
}

#[test]
fn law7_multi_hit_output_follows_sub_shape_not_child_order() -> TestResult {
    let mut engine = engine()?;
    // A cube child first and the ridge child second: the ridge's sub-shape ids carry triangle
    // bits, so they sort before the cube's although its child index is higher.
    let children = [
        (cube()?, Vec3::new(1.5, 2.6, 1.25), 100),
        (ridge()?, Vec3::ZERO, 101),
    ];
    static_compound(&mut engine, 1, &revision(1, &children)?);
    prepare(&mut engine)?;
    // A sphere between the ridge's flat top (y = 2) and the cube resting above it (y = 2.1),
    // and a ray down through both.
    let sphere = Shape::new_sphere(0.5)?;
    let query = CollideShape::new(&sphere, at(1.5, 2.2, 1.25), Quat::IDENTITY);
    let overlaps = dedupe_overlaps(engine.overlap(&query, &ALL)?);
    let down = RayCast::new(at(1.5, 5.0, 1.25), Vec3::new(0.0, -10.0, 0.0));
    let rays = dedupe_rays(engine.ray_all(&down, &ALL)?);
    for (what, raws, named) in [
        ("overlaps", sub_shapes(&overlaps), colliders(&overlaps)),
        ("rays", sub_shapes(&rays), colliders(&rays)),
    ] {
        let mut sorted = raws.clone();
        sorted.sort_unstable();
        assert_eq!(raws, sorted, "{what}: sub-shape order");
        // Witness: that order is not the child order.
        assert_eq!(named, [101, 100], "GATE broken: {what} names {named:?}");
    }
    Ok(())
}

fn sub_shapes<H: HitSubShape>(hits: &[Attributed<H>]) -> Vec<u32> {
    hits.iter().map(|(hit, _)| hit.sub_shape_raw()).collect()
}

trait HitSubShape {
    fn sub_shape_raw(&self) -> u32;
}

impl HitSubShape for RayCastHit {
    fn sub_shape_raw(&self) -> u32 {
        self.sub_shape_id.to_raw()
    }
}

impl HitSubShape for CollideShapeHit {
    fn sub_shape_raw(&self) -> u32 {
        self.sub_shape_id.to_raw()
    }
}
