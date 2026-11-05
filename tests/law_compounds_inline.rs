//! Law 8, inline builds: a compound root with `InlineCompoundBuilds` publishes every build in the
//! `Prepare` that requests it. A swap "remove a body, add the same shape as a child of a marked
//! static root" in one flush leaves no tick in which neither exists, in both forms (the same
//! entity, or a despawn and a new entity), at 1 and 2 collision steps; a latency-3 unmarked
//! control shows the gap. Several swaps give one build and one publication; a marked root's first
//! body is created in the same `Prepare`. Inline detach batches commit with a swap of the same
//! flush on static, kinematic and dynamic roots. A failing detach plus an independent edit still
//! publishes the edit on a marked static root, once, with one outcome per command and no duplicate
//! failure, also when the edit was built earlier and its commit refused by a joint removed in the
//! update of the detach; unmarked roots keep their timing. The whole-root publication of a batch
//! whose every detach fails wakes the sleepers near the root and no others, as a rebuild does, at
//! 1 and 2 collision steps. The two diagnostics count and time inline builds.
//!
//! Waiting inputs, pauses, refusals and hulls on marked roots are in
//! `law_compounds_inline_lifecycle.rs`.

mod compounds_support;
mod support;

use bevy::prelude::*;
use oxijolt::{BodyError, BodyId, FixedConstraintSettings};
use oxijolt_bevy::{
    Collider, ColliderError, CompoundError, CompoundRebuildFailed, DetachCollider, DetachError,
    DetachFailed, DetachIsland, FixedJoint, InlineCompoundBuilds, Mass, RigidBody,
};

use compounds_support::{
    app_with, body_count, cube, diagnostics, ray, rebuilds, rotate, tick, ticks, until_body,
};

/// The unmarked control's build latency, steps.
const LATENCY: u32 = 3;

const SUBSTEPS: [u32; 2] = [1, 2];

fn failures(app: &App) -> Vec<DetachFailed> {
    support::collected::<DetachFailed>(app).to_vec()
}

fn rebuild_failures(app: &App) -> Vec<CompoundRebuildFailed> {
    support::collected::<CompoundRebuildFailed>(app).to_vec()
}

fn at(x: f32, y: f32, z: f32) -> Transform {
    Transform::from_xyz(x, y, z)
}

fn detach(app: &mut App, child: Entity, motion: RigidBody) {
    app.world_mut()
        .commands()
        .entity(child)
        .queue(DetachCollider { motion });
}

fn detach_island(app: &mut App, destination: Entity, children: Vec<Entity>, motion: RigidBody) {
    app.world_mut()
        .commands()
        .entity(destination)
        .queue(DetachIsland { children, motion });
}

/// The counters a swap changes: inline builds, late builds, publications, bodies.
fn counters(app: &App) -> [u64; 4] {
    let d = diagnostics(app);
    [
        d.inline_compound_builds(),
        d.late_compound_builds(),
        d.compound_rebuilds(),
        u64::from(body_count(app)),
    ]
}

/// The resting scene of the acceptance row: a static slab with its top at y = 0, a dynamic cube
/// `block` (half extent 0.5) on it at x = 2, a small dynamic cube `rider` (half extent 0.1) on the
/// block, and a static root at the origin (marked when `marked`) with one far member. Settled.
struct Resting {
    root: Entity,
    block: Entity,
    rider: Entity,
}

fn resting(app: &mut App, marked: bool) -> Resting {
    let world = app.world_mut();
    world.spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(4.0, 0.5, 4.0)).expect("valid slab"),
        at(0.0, -0.5, 0.0),
    ));
    let root = world.spawn((RigidBody::Static, Transform::IDENTITY)).id();
    if marked {
        world.entity_mut(root).insert(InlineCompoundBuilds);
    }
    world.spawn((cube(0.5), at(-10.0, 5.0, 0.0), ChildOf(root)));
    let block = world
        .spawn((RigidBody::Dynamic, cube(0.5), at(2.0, 0.5, 0.0)))
        .id();
    let rider = world
        .spawn((RigidBody::Dynamic, cube(0.1), at(2.0, 1.1, 0.0)))
        .id();
    until_body(app, root, 2 * LATENCY + 2);
    ticks(app, 40);
    Resting { root, block, rider }
}

/// The x of the probe ray: over the block, clear of the rider.
const PROBE_X: f64 = 2.3;

/// The distance from `origin` straight down to the top face plane of a cube of half extent 0.5
/// at `pose`, in `f64`.
fn top_distance(pose: &Transform, origin: [f64; 3]) -> f64 {
    let n = rotate(pose.rotation, [0.0, 1.0, 0.0]);
    let c = rotate(pose.rotation, [0.0, 0.5, 0.0]);
    let t = pose.translation;
    let p = [
        f64::from(t.x) + c[0],
        f64::from(t.y) + c[1],
        f64::from(t.z) + c[2],
    ];
    ((0..3).map(|i| (origin[i] - p[i]) * n[i]).sum::<f64>()) / n[1]
}

/// A probe hit: the body's entity, the collider and the distance.
type ProbeHit = (Option<Entity>, Option<Entity>, f64);

/// The probe: a downward segment from 1 m above the block's top face that ends 0.25 m above the
/// slab. Returns its hit and its origin.
fn probe(app: &mut App, top: f64) -> (Option<ProbeHit>, [f64; 3]) {
    let origin = [PROBE_X, top + 1.0, 0.0];
    let length = (top + 1.0 - 0.25) as f32;
    let hit = ray(app, origin, Vec3::new(0.0, -length, 0.0))
        .map(|h| (h.entity, h.collider, f64::from(h.distance)));
    (hit, origin)
}

/// How the block becomes a child of the root.
#[derive(Clone, Copy, Debug)]
enum Swap {
    /// `RigidBody` removed and `ChildOf(root)` inserted on the block itself.
    SameEntity,
    /// The block despawned and a new child spawned at its pose.
    Respawn,
}

/// Swaps `block` into `root` in one flush; returns the child entity and the pose it has.
fn swap(app: &mut App, root: Entity, block: Entity, form: Swap) -> (Entity, Transform) {
    let pose = *app
        .world()
        .get::<Transform>(block)
        .expect("GATE broken: the block has a Transform");
    let child = match form {
        Swap::SameEntity => {
            app.world_mut()
                .entity_mut(block)
                .remove::<RigidBody>()
                .insert(ChildOf(root));
            block
        }
        Swap::Respawn => {
            app.world_mut().despawn(block);
            app.world_mut().spawn((cube(0.5), pose, ChildOf(root))).id()
        }
    };
    (child, pose)
}

/// The rider's native height.
fn rider_y(app: &mut App, rider: Entity) -> f64 {
    let id = support::body_of(app, rider).expect("GATE broken: the rider has a body");
    let state = support::native(app, id).expect("GATE broken: the rider is native");
    #[allow(
        clippy::useless_conversion,
        reason = "`Real` is `f64` with double-precision"
    )]
    let y = f64::from(state.position.y);
    y
}

#[test]
fn law_8_inline_a_swap_leaves_no_tick_without_geometry() {
    let mut samples = Vec::new();
    for substeps in SUBSTEPS {
        for form in [Swap::SameEntity, Swap::Respawn] {
            for marked in [true, false] {
                let what = format!("substeps {substeps}, {form:?}, marked {marked}");
                let mut app = app_with(LATENCY, true, substeps);
                tick(&mut app);
                let scene = resting(&mut app, marked);
                let root_body = support::body_of(&mut app, scene.root).expect("a root body");
                let block_body = support::body_of(&mut app, scene.block).expect("a block body");
                let before = counters(&app);
                let rider_before = rider_y(&mut app, scene.rider);
                let (child, pose) = swap(&mut app, scene.root, scene.block, form);
                let top = f64::from(pose.translation.y) + 0.5;
                tick(&mut app);
                let dy = rider_y(&mut app, scene.rider) - rider_before;
                samples.push((what.clone(), dy));
                let (hit, origin) = probe(&mut app, top);
                if !marked {
                    assert_eq!(hit, None, "{what}: the control shows the gap");
                    assert!(dy < -1e-4, "{what}: the rider falls in the control: {dy}");
                    continue;
                }
                let expected = top_distance(&pose, origin);
                for later in 0..5 {
                    let (hit, _) = probe(&mut app, top);
                    let (entity, collider, distance) =
                        hit.unwrap_or_else(|| panic!("{what}: no hit {later} ticks after"));
                    assert_eq!(
                        (entity, collider),
                        (Some(scene.root), Some(child)),
                        "{what}, +{later}"
                    );
                    assert!(
                        (distance - expected).abs() < 1e-5,
                        "{what}, +{later}: {distance} vs {expected}"
                    );
                    tick(&mut app);
                }
                assert!(
                    !support::is_native(&app, block_body),
                    "{what}: the old body is gone"
                );
                assert_eq!(
                    support::body_of(&mut app, scene.root),
                    Some(root_body),
                    "{what}"
                );
                let after = counters(&app);
                assert_eq!(after[0] - before[0], 1, "{what}: one inline build");
                assert_eq!(after[1] - before[1], 0, "{what}: no late build");
                assert_eq!(after[2] - before[2], 1, "{what}: one publication");
                assert_eq!(after[3] + 1, before[3], "{what}: one body fewer");
                assert!(
                    dy.abs() < 1e-4,
                    "{what}: the rider stays on the swapped geometry: {dy}"
                );
            }
        }
    }
    for (what, dy) in &samples {
        println!("rider dy over the swap tick: {what}: {dy:e}");
    }
}

#[test]
fn law_8_inline_several_swaps_give_one_build_and_a_first_body_is_created_at_once() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let world = app.world_mut();
        let root = world
            .spawn((RigidBody::Static, Transform::IDENTITY, InlineCompoundBuilds))
            .id();
        world.spawn((cube(0.25), at(-4.0, 0.0, 0.0), ChildOf(root)));
        let before = counters(&app);
        tick(&mut app);
        let after = counters(&app);
        assert!(
            support::body_of(&mut app, root).is_some(),
            "{what}: the body is created in the first Prepare"
        );
        assert_eq!(after[0] - before[0], 1, "{what}: one inline build");
        assert_eq!(after[2] - before[2], 0, "{what}: creation is no rebuild");

        let bodies: Vec<Entity> = (0..3)
            .map(|k| {
                app.world_mut()
                    .spawn((RigidBody::Dynamic, cube(0.25), at(2.0 * k as f32, 0.0, 0.0)))
                    .id()
            })
            .collect();
        ticks(&mut app, 2);
        let before = counters(&app);
        for &body in &bodies {
            swap(&mut app, root, body, Swap::SameEntity);
        }
        tick(&mut app);
        let after = counters(&app);
        assert_eq!(after[0] - before[0], 1, "{what}: one inline build");
        assert_eq!(after[2] - before[2], 1, "{what}: one publication");
        assert_eq!(after[3] + 3, before[3], "{what}");
        for (k, &body) in bodies.iter().enumerate() {
            let hit = ray(&mut app, [2.0 * k as f64, 5.0, 0.0], Vec3::NEG_Y * 10.0)
                .expect("the swapped child is hit");
            assert_eq!(
                (hit.entity, hit.collider),
                (Some(root), Some(body)),
                "{what}"
            );
        }
    }
}

/// A root of motion `motion` with members at x = 0, 2, 4, 6 and a dynamic body at x = 8, all at
/// rest without gravity.
fn detach_scene(app: &mut App, motion: RigidBody) -> (Entity, Vec<Entity>, Entity) {
    let world = app.world_mut();
    let root = world
        .spawn((motion, Transform::IDENTITY, InlineCompoundBuilds))
        .id();
    let members = (0..4)
        .map(|k| {
            world
                .spawn((cube(0.25), at(2.0 * k as f32, 0.0, 0.0), ChildOf(root)))
                .id()
        })
        .collect();
    let body = world
        .spawn((RigidBody::Dynamic, cube(0.25), at(8.0, 0.0, 0.0)))
        .id();
    until_body(app, root, 2);
    ticks(app, 2);
    (root, members, body)
}

#[test]
fn law_8_inline_detach_batches_commit_with_a_swap_of_the_same_flush() {
    for substeps in SUBSTEPS {
        for motion in [RigidBody::Static, RigidBody::Kinematic, RigidBody::Dynamic] {
            let what = format!("substeps {substeps}, {motion:?}");
            let mut app = app_with(LATENCY, false, substeps);
            tick(&mut app);
            let (root, m, body) = detach_scene(&mut app, motion);
            let root_body = support::body_of(&mut app, root);
            let destination = app.world_mut().spawn_empty().id();
            let before = counters(&app);
            swap(&mut app, root, body, Swap::SameEntity);
            detach(&mut app, m[1], RigidBody::Dynamic);
            detach_island(&mut app, destination, vec![m[2], m[3]], RigidBody::Dynamic);
            tick(&mut app);
            assert!(failures(&app).is_empty(), "{what}: {:?}", failures(&app));
            let after = counters(&app);
            assert_eq!(after[0] - before[0], 1, "{what}: one inline build");
            assert_eq!(after[1] - before[1], 0, "{what}: no late build");
            assert_eq!(after[2] - before[2], 1, "{what}: one publication");
            // Two outputs created, the swapped body gone.
            assert_eq!(after[3], before[3] + 1, "{what}");
            assert!(support::body_of(&mut app, m[1]).is_some(), "{what}");
            let island = support::body_of(&mut app, destination).expect("the island body");
            assert!(
                app.world()
                    .get::<InlineCompoundBuilds>(destination)
                    .is_none(),
                "{what}: the island does not inherit the marker"
            );
            for child in [m[2], m[3]] {
                assert_eq!(
                    app.world().get::<ChildOf>(child).map(ChildOf::parent),
                    Some(destination),
                    "{what}"
                );
            }
            assert_eq!(support::body_of(&mut app, root), root_body, "{what}");
            for (x, collider, owner) in [
                (0.0, m[0], Some(root)),
                (8.0, body, Some(root)),
                (2.0, m[1], Some(m[1])),
                (4.0, m[2], Some(destination)),
                (6.0, m[3], Some(destination)),
            ] {
                let hit = ray(&mut app, [x, 5.0, 0.0], Vec3::NEG_Y * 10.0)
                    .unwrap_or_else(|| panic!("{what}: no hit at {x}"));
                assert_eq!(
                    (hit.entity, hit.collider),
                    (owner, Some(collider)),
                    "{what}: {x}"
                );
            }
            let island_hit = ray(&mut app, [4.0, 5.0, 0.0], Vec3::NEG_Y * 10.0).map(|h| h.body);
            assert_eq!(island_hit, Some(island), "{what}");
        }
    }
}

/// A marked (or unmarked) static root at the origin with a leaf collider and members at x = -3
/// and -6, and a dynamic cube at x = 3. Settled.
fn failing_scene(app: &mut App, marked: bool, leaf: bool) -> (Entity, [Entity; 2], Entity) {
    let world = app.world_mut();
    let root = world.spawn((RigidBody::Static, Transform::IDENTITY)).id();
    if marked {
        world.entity_mut(root).insert(InlineCompoundBuilds);
    }
    if leaf {
        world.entity_mut(root).insert(cube(0.5));
    }
    let members = [-3.0, -6.0].map(|x| {
        world
            .spawn((cube(0.5), at(x, 0.0, 0.0), ChildOf(root)))
            .id()
    });
    let body = world
        .spawn((RigidBody::Dynamic, cube(0.5), at(3.0, 0.0, 0.0)))
        .id();
    until_body(app, root, 2 * LATENCY + 2);
    ticks(app, LATENCY + 2);
    (root, members, body)
}

/// The body entity and collider hit straight down at `x`.
fn hit_at(app: &mut App, x: f64) -> Option<(Option<Entity>, Option<Entity>)> {
    ray(app, [x, 5.0, 0.0], Vec3::NEG_Y * 10.0).map(|h| (h.entity, h.collider))
}

/// The publications of the next `n` ticks.
fn publications_over(app: &mut App, n: u32) -> u64 {
    let before = rebuilds(app);
    ticks(app, n);
    rebuilds(app) - before
}

#[test]
fn law_8_inline_a_failing_native_detach_still_publishes_the_swap() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m, body) = failing_scene(&mut app, true, true);
        let r0 = rebuilds(&app);
        app.world_mut().entity_mut(m[0]).insert(Mass(0.0));
        swap(&mut app, root, body, Swap::SameEntity);
        detach(&mut app, m[0], RigidBody::Dynamic);
        tick(&mut app);
        assert_eq!(
            hit_at(&mut app, 3.0),
            Some((Some(root), Some(body))),
            "{what}: the swap"
        );
        assert_eq!(
            hit_at(&mut app, -3.0),
            Some((Some(root), Some(m[0]))),
            "{what}: kept"
        );
        assert_eq!(
            app.world().get::<ChildOf>(m[0]).map(ChildOf::parent),
            Some(root),
            "{what}: still a member"
        );
        let failed = failures(&app);
        assert_eq!(failed.len(), 1, "{what}: {failed:?}");
        assert_eq!((failed[0].target, failed[0].parent), (m[0], Some(root)));
        assert!(
            matches!(
                failed[0].error,
                DetachError::Native(BodyError::InvalidValue(_))
            ),
            "{what}: {:?}",
            failed[0].error
        );
        assert_eq!(rebuilds(&app) - r0, 1, "{what}: one publication");
        assert_eq!(publications_over(&mut app, 5), 0, "{what}: nothing again");
        assert_eq!(failures(&app).len(), 1, "{what}");
        assert!(rebuild_failures(&app).is_empty(), "{what}");
    }
}

#[test]
fn law_8_inline_a_build_refused_island_still_publishes_the_swap() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m, body) = failing_scene(&mut app, true, false);
        let r0 = rebuilds(&app);
        let destination = app.world_mut().spawn_empty().id();
        swap(&mut app, root, body, Swap::SameEntity);
        detach_island(
            &mut app,
            destination,
            vec![m[0], m[1], body],
            RigidBody::Dynamic,
        );
        tick(&mut app);
        assert_eq!(
            hit_at(&mut app, 3.0),
            Some((Some(root), Some(body))),
            "{what}: the swap"
        );
        let failed = failures(&app);
        assert_eq!(failed.len(), 1, "{what}: {failed:?}");
        assert_eq!(
            (failed[0].target, &failed[0].error),
            (destination, &DetachError::EmptyParent),
            "{what}"
        );
        assert_eq!(rebuilds(&app) - r0, 1, "{what}: one publication");
        assert_eq!(publications_over(&mut app, 5), 0, "{what}: nothing again");
        assert!(rebuild_failures(&app).is_empty(), "{what}");
    }
}

#[test]
fn law_8_inline_a_partial_batch_publishes_one_remainder_with_the_swap() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m, body) = failing_scene(&mut app, true, true);
        let r0 = rebuilds(&app);
        app.world_mut().entity_mut(m[0]).insert(Mass(0.0));
        swap(&mut app, root, body, Swap::SameEntity);
        detach(&mut app, m[0], RigidBody::Dynamic);
        detach(&mut app, m[1], RigidBody::Dynamic);
        tick(&mut app);
        assert_eq!(
            hit_at(&mut app, 3.0),
            Some((Some(root), Some(body))),
            "{what}"
        );
        assert_eq!(
            hit_at(&mut app, -3.0),
            Some((Some(root), Some(m[0]))),
            "{what}"
        );
        assert_eq!(
            hit_at(&mut app, -6.0),
            Some((Some(m[1]), Some(m[1]))),
            "{what}"
        );
        assert_eq!(failures(&app).len(), 1, "{what}: {:?}", failures(&app));
        assert_eq!(rebuilds(&app) - r0, 1, "{what}: one remainder");
        assert_eq!(publications_over(&mut app, 5), 0, "{what}: nothing again");
    }
}

#[test]
fn law_8_inline_a_failing_detach_without_an_edit_publishes_nothing() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m, _) = failing_scene(&mut app, true, true);
        let r0 = rebuilds(&app);
        app.world_mut().entity_mut(m[0]).insert(Mass(0.0));
        detach(&mut app, m[0], RigidBody::Dynamic);
        tick(&mut app);
        assert_eq!(failures(&app).len(), 1, "{what}: {:?}", failures(&app));
        assert_eq!(
            hit_at(&mut app, -3.0),
            Some((Some(root), Some(m[0]))),
            "{what}"
        );
        assert_eq!(publications_over(&mut app, 5), 0, "{what}");
        assert_eq!(rebuilds(&app), r0, "{what}: no publication");
    }
}

/// The height of the surface hit straight down at `x`, and its collider.
fn top_at(app: &mut App, x: f64) -> Option<(Option<Entity>, f64)> {
    ray(app, [x, 5.0, 0.0], Vec3::NEG_Y * 10.0).map(|h| (h.collider, 5.0 - f64::from(h.distance)))
}

#[test]
fn law_8_inline_a_refused_edit_publishes_with_a_failing_detach_once_its_blocker_is_gone() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m, body) = failing_scene(&mut app, true, true);
        let weld = FixedConstraintSettings::new(
            oxijolt::RVec3::new(3.0, 0.0, 0.0),
            oxijolt::Vec3::new(1.0, 0.0, 0.0),
            oxijolt::Vec3::new(0.0, 1.0, 0.0),
        );
        let joint = app
            .world_mut()
            .spawn(FixedJoint::new(root, body, weld))
            .id();
        ticks(&mut app, 2);
        assert!(
            support::joint_of(&mut app, joint).is_some(),
            "GATE broken: {what}: no joint"
        );
        let r0 = rebuilds(&app);

        // The edit builds inline; the joint refuses its shape commit.
        app.world_mut()
            .get_mut::<Transform>(m[1])
            .expect("GATE broken: the member has a Transform")
            .translation
            .y = 1.0;
        tick(&mut app);
        let refused = rebuild_failures(&app);
        assert_eq!(refused.len(), 1, "GATE broken: {what}: {refused:?}");
        assert!(
            matches!(refused[0].error, CompoundError::UsedByConstraint(_)),
            "GATE broken: {what}: {refused:?}"
        );
        assert_eq!(
            top_at(&mut app, -6.0),
            Some((Some(m[1]), 0.5)),
            "GATE broken: {what}: published"
        );

        // The joint removed and a failing detach queued in one update: the edit publishes in that
        // `Prepare`, once.
        app.world_mut().despawn(joint);
        app.world_mut().entity_mut(m[0]).insert(Mass(0.0));
        detach(&mut app, m[0], RigidBody::Dynamic);
        tick(&mut app);
        assert_eq!(
            top_at(&mut app, -6.0),
            Some((Some(m[1]), 1.5)),
            "{what}: the edit"
        );
        assert_eq!(
            hit_at(&mut app, -3.0),
            Some((Some(root), Some(m[0]))),
            "{what}: kept"
        );
        let failed = failures(&app);
        assert_eq!(failed.len(), 1, "{what}: {failed:?}");
        assert_eq!((failed[0].target, failed[0].parent), (m[0], Some(root)));
        assert!(
            matches!(
                failed[0].error,
                DetachError::Native(BodyError::InvalidValue(_))
            ),
            "{what}: {:?}",
            failed[0].error
        );
        assert_eq!(rebuilds(&app) - r0, 1, "{what}: one publication");
        assert_eq!(publications_over(&mut app, 5), 0, "{what}: nothing again");
        assert_eq!(failures(&app).len(), 1, "{what}: one outcome");
        assert_eq!(rebuild_failures(&app).len(), 1, "{what}: no new report");
    }
}

#[test]
fn law_8_inline_an_invalid_swapped_child_with_a_failing_detach_is_reported_once() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m, body) = failing_scene(&mut app, true, true);
        let r0 = rebuilds(&app);
        app.world_mut().entity_mut(m[0]).insert(Mass(0.0));
        app.world_mut().despawn(body);
        let invalid = app
            .world_mut()
            .spawn((
                cube(0.5),
                at(3.0, 0.0, 0.0).with_scale(Vec3::ZERO),
                ChildOf(root),
            ))
            .id();
        detach(&mut app, m[0], RigidBody::Dynamic);
        tick(&mut app);
        assert_eq!(failures(&app).len(), 1, "{what}: {:?}", failures(&app));
        ticks(&mut app, 5);
        assert_eq!(failures(&app).len(), 1, "{what}: one detach outcome");
        let failed = rebuild_failures(&app);
        assert_eq!(failed.len(), 1, "{what}: one report: {failed:?}");
        assert_eq!(failed[0].parent, root);
        assert!(
            matches!(
                failed[0].error,
                CompoundError::Child { child, error: ColliderError::Shape(_) } if child == invalid
            ),
            "{what}: {:?}",
            failed[0].error
        );
        assert_eq!(rebuilds(&app), r0, "{what}: nothing published");
        assert_eq!(
            hit_at(&mut app, -3.0),
            Some((Some(root), Some(m[0]))),
            "{what}: kept"
        );
    }
}

#[test]
fn law_8_inline_the_failing_detach_fallback_is_for_marked_roots_only() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m, body) = failing_scene(&mut app, false, true);
        app.world_mut().entity_mut(m[0]).insert(Mass(0.0));
        swap(&mut app, root, body, Swap::SameEntity);
        detach(&mut app, m[0], RigidBody::Dynamic);
        let request = compounds_support::step(&app);
        tick(&mut app);
        assert_eq!(
            hit_at(&mut app, 3.0),
            None,
            "{what}: the unmarked swap waits"
        );
        // The batch fails at request + latency, and the retried rebuild publishes one latency
        // after that.
        let mut published = None;
        for _ in 0..4 * LATENCY {
            let now = compounds_support::step(&app);
            tick(&mut app);
            if hit_at(&mut app, 3.0).is_some() {
                published = Some(now);
                break;
            }
            assert!(
                failures(&app).len() <= 1,
                "{what}: one outcome: {:?}",
                failures(&app)
            );
        }
        assert_eq!(
            published,
            Some(request + 2 * u64::from(LATENCY) + 1),
            "{what}: unchanged unmarked timing"
        );
        assert_eq!(failures(&app).len(), 1, "{what}");
        assert_eq!(
            hit_at(&mut app, 3.0),
            Some((Some(root), Some(body))),
            "{what}"
        );
    }
}

/// A static root at `x` with `n` members on a 0.6 m grid.
fn wide_root(app: &mut App, x: f32, n: usize, marked: bool) -> (Entity, BodyId) {
    let world = app.world_mut();
    let root = world.spawn((RigidBody::Static, at(x, 0.0, 0.0))).id();
    if marked {
        world.entity_mut(root).insert(InlineCompoundBuilds);
    }
    for k in 0..n {
        world.spawn((
            cube(0.25),
            at(0.6 * (k % 16) as f32, 0.0, 0.6 * (k / 16) as f32),
            ChildOf(root),
        ));
    }
    let id = until_body(app, root, 2 * LATENCY + 2);
    (root, id)
}

#[test]
fn law_8_inline_diagnostics_count_every_inline_build_and_time_the_last_prepare() {
    let mut app = app_with(LATENCY, false, 1);
    tick(&mut app);
    let (a, _) = wide_root(&mut app, 0.0, 256, true);
    let (b, _) = wide_root(&mut app, 100.0, 4, true);
    let (c, _) = wide_root(&mut app, 200.0, 4, false);
    ticks(&mut app, LATENCY + 2);
    let d = |app: &App| {
        let d = diagnostics(app);
        (
            d.inline_compound_builds(),
            d.last_inline_compound_build_duration(),
        )
    };
    // Two marked roots edited in one flush: two inline builds in one Prepare.
    let (count, _) = d(&app);
    for root in [a, b, c] {
        app.world_mut()
            .spawn((cube(0.25), at(0.0, 3.0, 0.0), ChildOf(root)));
    }
    tick(&mut app);
    let (after, duration) = d(&app);
    assert_eq!(after - count, 2, "two inline roots in one Prepare");
    assert!(
        duration > std::time::Duration::ZERO,
        "GATE broken: 256 children built in no time"
    );
    // A zero-tick update runs no Prepare: unchanged.
    support::update(&mut app, 0, 0);
    assert_eq!(d(&app), (after, duration), "no Prepare, no change");
    // The next Prepare builds nothing inline: zero.
    tick(&mut app);
    assert_eq!(d(&app), (after, std::time::Duration::ZERO));
    // A failed inline build counts.
    let failed = rebuild_failures(&app).len();
    app.world_mut().spawn((
        cube(0.25),
        at(0.0, 3.0, 0.0).with_scale(Vec3::ZERO),
        ChildOf(b),
    ));
    tick(&mut app);
    assert_eq!(rebuild_failures(&app).len(), failed + 1, "the build failed");
    assert_eq!(d(&app).0, after + 1, "a failed inline build counts");
    assert_eq!(diagnostics(&app).late_compound_builds(), 0);
}

/// A dynamic cube (half extent 0.25) resting on a static support at `(x, 0.75)`, its body created.
fn sleeper(app: &mut App, x: f32) -> BodyId {
    let cube = app
        .world_mut()
        .spawn((RigidBody::Dynamic, cube(0.25), at(x, 0.75, 0.0)))
        .id();
    until_body(app, cube, 2 * LATENCY + 2)
}

/// Whether `id` is active natively.
fn awake(app: &App, id: BodyId) -> bool {
    support::native(app, id)
        .expect("GATE broken: the sleeper is native")
        .active
}

#[test]
fn law_8_inline_the_failing_detach_fallback_wakes_like_a_rebuild() {
    for substeps in SUBSTEPS {
        for fallback in [false, true] {
            let what = format!("substeps {substeps}, fallback {fallback}");
            let mut app = app_with(LATENCY, true, substeps);
            tick(&mut app);
            // A marked static root with members at x = 0 and -3, and a far slab at x = 20.
            let world = app.world_mut();
            let root = world
                .spawn((RigidBody::Static, Transform::IDENTITY, InlineCompoundBuilds))
                .id();
            let m = [0.0, -3.0].map(|x| {
                world
                    .spawn((cube(0.5), at(x, 0.0, 0.0), ChildOf(root)))
                    .id()
            });
            world.spawn((RigidBody::Static, cube(0.5), at(20.0, 0.0, 0.0)));
            until_body(&mut app, root, 2 * LATENCY + 2);
            let near = sleeper(&mut app, 0.0);
            let far = sleeper(&mut app, 20.0);
            let mut asleep = false;
            for _ in 0..600 {
                tick(&mut app);
                if !awake(&app, near) && !awake(&app, far) {
                    asleep = true;
                    break;
                }
            }
            assert!(
                asleep,
                "GATE broken: {what}: the sleepers never fell asleep"
            );
            let (r0, f0) = (rebuilds(&app), failures(&app).len());

            // The edit: a new member at x = -6. With `fallback`, the batch's only detach fails
            // too, so the root is published whole instead of rebuilt.
            let added = app
                .world_mut()
                .spawn((cube(0.5), at(-6.0, 0.0, 0.0), ChildOf(root)))
                .id();
            if fallback {
                app.world_mut().entity_mut(m[1]).insert(Mass(0.0));
                detach(&mut app, m[1], RigidBody::Dynamic);
            }
            tick(&mut app);
            assert_eq!(rebuilds(&app) - r0, 1, "{what}: one publication");
            assert_eq!(
                hit_at(&mut app, -6.0),
                Some((Some(root), Some(added))),
                "{what}: the edit is published"
            );
            assert_eq!(
                failures(&app).len() - f0,
                usize::from(fallback),
                "{what}: {:?}",
                failures(&app)
            );
            assert!(awake(&app, near), "{what}: the sleeper on the root wakes");
            assert!(!awake(&app, far), "{what}: the far sleeper stays asleep");
        }
    }
}
