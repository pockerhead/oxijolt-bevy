//! Law 8 at scale: `Prepare` finds compound edits from push signals instead of a scan of every
//! child. Every authoring signal (`Collider`, `StableId`, `ChildOf`, `RigidBody`, `Transform`,
//! spawn, despawn, clone, the `FixedChildPoses` marker) ends in exactly one publication at the
//! request tick plus the build latency, on roots with and without `FixedChildPoses`, also when the
//! edit is made while `Time<Virtual>` is paused, while updates run no fixed tick, or under
//! `PhysicsPaused`. Roots with `InlineCompoundBuilds` publish the same edits at the request tick
//! (inside the paused ticks under `PhysicsPaused`); a reparent from a marked to an unmarked root
//! publishes at both ticks. `JoltDiagnostics::compound_children_scanned` is zero for a settled
//! world of fixed roots. A body that loses its `ChildOf` becomes a compound root of its children.

mod compounds_support;
mod support;

use bevy::prelude::*;
use oxijolt::BodyId;
use oxijolt_bevy::{
    Collider, CompoundError, CompoundRebuildFailed, DetachCollider, DetachIsland, FixedChildPoses,
    InlineCompoundBuilds, PhysicsPaused, RigidBody, StableId,
};

use compounds_support::{
    app, body_count, collider_below, cube, diagnostics, ray, rebuilds, spawn_compound, step, tick,
    ticks, until_body,
};

/// The build latencies the timing rows run at, steps.
const LATENCIES: [u32; 2] = [1, 3];

fn at(x: f32, y: f32, z: f32) -> Transform {
    Transform::from_xyz(x, y, z)
}

fn scanned(app: &App) -> usize {
    diagnostics(app).compound_children_scanned()
}

fn mode(fixed: bool) -> &'static str {
    if fixed { "fixed" } else { "watched" }
}

/// A static root at `(0, 0, z)` with cubes of half extent 0.25 at local x = 2z + 0, 2, 4 (so a
/// child reparented between two scenes lands on a free column), with `FixedChildPoses` when
/// `fixed`, and its body. Ticks until its geometry settled.
fn scene(app: &mut App, z: f32, fixed: bool) -> (Entity, Vec<Entity>) {
    let (root, children) = spawn_compound(
        app,
        RigidBody::Static,
        at(0.0, 0.0, z),
        [0.0, 2.0, 4.0]
            .map(|x| (cube(0.25), at(2.0 * z + x, 0.0, 0.0)))
            .to_vec(),
    );
    if fixed {
        app.world_mut().entity_mut(root).insert(FixedChildPoses);
    }
    until_body(app, root, 12);
    ticks(app, 8);
    (root, children)
}

/// The collider hit by a vertical ray at `(x, z)` and the height of the surface it hit.
fn top(app: &mut App, x: f64, z: f64) -> Option<(Entity, f64)> {
    let hit = ray(app, [x, 10.0, z], Vec3::new(0.0, -20.0, 0.0))?;
    Some((hit.collider?, 10.0 - f64::from(hit.distance)))
}

/// Whether the top at `(x, z)` is `collider` at height `height`.
fn is_top(app: &mut App, x: f64, z: f64, collider: Entity, height: f64) -> bool {
    top(app, x, z).is_some_and(|(hit, h)| hit == collider && (h - height).abs() < 1e-5)
}

/// The compound child index of the collider above `(x, z)`.
fn index_below(app: &mut App, x: f64, z: f64) -> Option<u32> {
    ray(app, [x, 10.0, z], Vec3::new(0.0, -20.0, 0.0)).and_then(|hit| hit.index)
}

/// Runs `n` ticks and returns `(step, count)` for every tick that published geometry, `step` the
/// step its `Prepare` ran at.
fn publications(app: &mut App, n: u32) -> Vec<(u64, u64)> {
    let mut seen = Vec::new();
    for _ in 0..n {
        let (at_step, before) = (step(app), rebuilds(app));
        tick(app);
        let count = rebuilds(app) - before;
        if count > 0 {
            seen.push((at_step, count));
        }
    }
    seen
}

/// Asserts that the next ticks publish `count` geometries in exactly one tick, the one whose
/// `Prepare` runs `latency` steps after the next `Prepare`.
fn expect_publication(app: &mut App, latency: u32, count: u64, what: &str) {
    let request = step(app);
    let seen = publications(app, latency + 4);
    assert_eq!(
        seen,
        [(request + u64::from(latency), count)],
        "{what}: one publication at the request step plus the latency"
    );
}

/// Asserts that the next `n` ticks publish nothing.
fn expect_none(app: &mut App, n: u32, what: &str) {
    assert_eq!(publications(app, n), [], "{what}: no publication");
}

fn failures(app: &App) -> Vec<(Entity, CompoundError)> {
    support::collected::<CompoundRebuildFailed>(app)
        .iter()
        .map(|f| (f.parent, f.error.clone()))
        .collect()
}

fn move_in_place(app: &mut App, child: Entity, y: f32) {
    app.world_mut()
        .get_mut::<Transform>(child)
        .expect("GATE broken: the child has a Transform")
        .translation
        .y = y;
}

fn body(app: &mut App, entity: Entity) -> Option<BodyId> {
    support::body_of(app, entity)
}

#[test]
fn scale_counter_is_zero_for_a_settled_world_of_fixed_roots() {
    let mut app = app(1, false);
    scene(&mut app, 0.0, true);
    scene(&mut app, 10.0, true);
    for _ in 0..20 {
        let before = diagnostics(&app).prepares();
        tick(&mut app);
        assert_eq!(diagnostics(&app).prepares(), before + 1, "a Prepare ran");
        assert_eq!(scanned(&app), 0, "no child is examined");
    }
}

#[test]
fn scale_counter_counts_the_watched_members_of_a_default_world() {
    let mut app = app(1, false);
    scene(&mut app, 0.0, false);
    scene(&mut app, 10.0, false);
    for _ in 0..20 {
        let before = diagnostics(&app).prepares();
        tick(&mut app);
        assert_eq!(diagnostics(&app).prepares(), before + 1, "a Prepare ran");
        assert_eq!(scanned(&app), 6, "every watched member is a candidate");
    }
}

#[test]
fn scale_counter_of_a_mixed_world_counts_only_the_watched_roots() {
    let mut app = app(1, false);
    let (fixed_root, _) = scene(&mut app, 0.0, true);
    scene(&mut app, 10.0, false);
    for _ in 0..20 {
        tick(&mut app);
        assert_eq!(scanned(&app), 3, "the unmarked root's members");
    }
    // A rescan of the fixed root counts its children for that `Prepare` only.
    app.world_mut()
        .entity_mut(fixed_root)
        .insert(FixedChildPoses);
    tick(&mut app);
    assert_eq!(scanned(&app), 6, "the rescanned root's three children too");
    tick(&mut app);
    assert_eq!(scanned(&app), 3);
    // Unchanged on updates without a `Prepare`.
    app.world_mut().resource_mut::<Time<Virtual>>().pause();
    app.world_mut()
        .entity_mut(fixed_root)
        .insert(FixedChildPoses);
    support::update(&mut app, 1, 0);
    assert_eq!(scanned(&app), 3, "no Prepare ran");
    app.world_mut().resource_mut::<Time<Virtual>>().unpause();
    tick(&mut app);
    assert_eq!(scanned(&app), 6, "the edit made while paused is scanned");
    // A child of the fixed root without a `Transform`: its root is rescanned once (four
    // children), then it is watched but not a candidate of the pose detector until it has a pose.
    let bare = app
        .world_mut()
        .spawn((cube(0.25), ChildOf(fixed_root)))
        .id();
    tick(&mut app);
    assert_eq!(scanned(&app), 7);
    ticks(&mut app, 4);
    assert_eq!(
        scanned(&app),
        3,
        "a child without a pose is not a pose candidate"
    );
    app.world_mut().entity_mut(bare).insert(at(6.0, 0.0, 0.0));
    tick(&mut app);
    assert_eq!(
        scanned(&app),
        8,
        "four pose candidates, and the fixed root rescanned for the new pose"
    );
    ticks(&mut app, 4);
    assert_eq!(scanned(&app), 3, "posed, it is fixed again");
}

/// Every authoring signal on one root and its neighbour, each ending in exactly one rebuild.
fn signals(fixed: bool, root_first: bool) {
    let what = |edit: &str| format!("{} ({}): {edit}", mode(fixed), root_first);
    let mut app = app(1, false);
    let (root, children, other) = if root_first {
        let (root, children) = scene(&mut app, 0.0, fixed);
        let (other, _) = scene(&mut app, 10.0, fixed);
        (root, children, other)
    } else {
        let (other, _) = scene(&mut app, 10.0, fixed);
        let (root, children) = scene(&mut app, 0.0, fixed);
        (root, children, other)
    };
    let [c0, c1, c2] = [children[0], children[1], children[2]];

    app.world_mut().entity_mut(c1).insert(cube(0.5));
    expect_publication(&mut app, 1, 1, &what("Collider replaced"));
    assert!(is_top(&mut app, 2.0, 0.0, c1, 0.5), "{}", what("replaced"));
    app.world_mut().entity_mut(c1).remove::<Collider>();
    expect_publication(&mut app, 1, 1, &what("Collider removed"));
    assert_eq!(collider_below(&mut app, 2.0, 0.0), None);
    app.world_mut().entity_mut(c1).insert(cube(0.25));
    expect_publication(&mut app, 1, 1, &what("Collider added again"));
    assert!(is_top(&mut app, 2.0, 0.0, c1, 0.25));

    app.world_mut().entity_mut(c2).insert(StableId(2));
    expect_publication(&mut app, 1, 1, &what("StableId added"));
    assert_eq!(index_below(&mut app, 4.0, 0.0), Some(0), "labelled first");
    app.world_mut().entity_mut(c1).insert(StableId(1));
    expect_publication(&mut app, 1, 1, &what("second StableId"));
    assert_eq!(index_below(&mut app, 2.0, 0.0), Some(0));
    app.world_mut().entity_mut(c1).insert(StableId(3));
    expect_publication(&mut app, 1, 1, &what("StableId replaced"));
    assert_eq!(index_below(&mut app, 4.0, 0.0), Some(0), "order changed");
    assert_eq!(index_below(&mut app, 2.0, 0.0), Some(1));
    app.world_mut().entity_mut(c1).remove::<StableId>();
    expect_publication(&mut app, 1, 1, &what("StableId removed"));
    assert_eq!(
        index_below(&mut app, 2.0, 0.0),
        Some(2),
        "back in spawn order"
    );
    app.world_mut().entity_mut(c1).insert(StableId(1));
    expect_publication(&mut app, 1, 1, &what("StableId added again"));
    assert_eq!(index_below(&mut app, 2.0, 0.0), Some(0));

    // A collider entity that was never a member gets its first parent.
    let loose = app.world_mut().spawn((cube(0.25), at(6.0, 0.0, 0.0))).id();
    expect_none(&mut app, 4, &what("loose collider"));
    app.world_mut().entity_mut(loose).insert(ChildOf(root));
    expect_publication(&mut app, 1, 1, &what("first parent"));
    assert!(is_top(&mut app, 6.0, 0.0, loose, 0.25));

    app.world_mut().entity_mut(c0).insert(ChildOf(other));
    expect_publication(&mut app, 1, 2, &what("reparented A to B"));
    assert_eq!(collider_below(&mut app, 0.0, 0.0), None);
    assert!(is_top(&mut app, 0.0, 10.0, c0, 0.25));
    app.world_mut().entity_mut(c0).insert(ChildOf(root));
    expect_publication(&mut app, 1, 2, &what("reparented B to A"));
    assert!(is_top(&mut app, 0.0, 0.0, c0, 0.25));
    let others: Vec<Entity> = app
        .world()
        .get::<Children>(other)
        .map_or_else(Vec::new, |c| c.to_vec());
    assert!(!others.contains(&c0), "{}", what("left B"));

    app.world_mut().entity_mut(loose).remove::<ChildOf>();
    expect_publication(&mut app, 1, 1, &what("ChildOf removed"));
    assert_eq!(collider_below(&mut app, 6.0, 0.0), None);

    app.world_mut().entity_mut(c2).insert(RigidBody::Static);
    expect_publication(&mut app, 1, 1, &what("RigidBody on a child"));
    assert_eq!(collider_below(&mut app, 4.0, 0.0), None);
    app.world_mut().entity_mut(c2).remove::<RigidBody>();
    expect_publication(&mut app, 1, 1, &what("RigidBody removed from a child"));
    assert!(is_top(&mut app, 4.0, 0.0, c2, 0.25));

    let spawned = app
        .world_mut()
        .spawn((cube(0.25), at(8.0, 0.0, 0.0), ChildOf(root)))
        .id();
    expect_publication(&mut app, 1, 1, &what("child spawned"));
    assert!(is_top(&mut app, 8.0, 0.0, spawned, 0.25));
    let clone = app.world_mut().entity_mut(spawned).clone_and_spawn();
    app.world_mut().entity_mut(clone).insert(at(10.0, 0.0, 0.0));
    expect_publication(&mut app, 1, 1, &what("child cloned"));
    assert!(is_top(&mut app, 10.0, 0.0, clone, 0.25));
    assert!(is_top(&mut app, 8.0, 0.0, spawned, 0.25));
    app.world_mut().despawn(spawned);
    expect_publication(&mut app, 1, 1, &what("child despawned"));
    assert_eq!(collider_below(&mut app, 8.0, 0.0), None);

    move_in_place(&mut app, c1, 1.0);
    if fixed {
        expect_none(&mut app, 10, &what("in-place move of a fixed child"));
        assert!(is_top(&mut app, 2.0, 0.0, c1, 0.25));
    } else {
        expect_publication(&mut app, 1, 1, &what("in-place move"));
        assert!(is_top(&mut app, 2.0, 0.0, c1, 1.25));
    }
    assert!(failures(&app).is_empty(), "{:?}", failures(&app));
}

#[test]
fn scale_every_signal_rebuilds_a_fixed_root_once() {
    signals(true, true);
    signals(true, false);
}

#[test]
fn scale_every_signal_rebuilds_a_watched_root_once() {
    signals(false, true);
    signals(false, false);
}

#[test]
fn scale_fixed_child_poses_are_reread_on_a_rescan_or_a_reinsert() {
    for latency in LATENCIES {
        let mut app = app(latency, false);
        let (root, children) = scene(&mut app, 0.0, true);
        let c1 = children[1];
        move_in_place(&mut app, c1, 1.0);
        expect_none(&mut app, 10, "a fixed in-place move");
        assert!(is_top(&mut app, 2.0, 0.0, c1, 0.25));

        let added = app
            .world_mut()
            .spawn((cube(0.25), at(6.0, 0.0, 0.0), ChildOf(root)))
            .id();
        expect_publication(&mut app, latency, 1, "a child added");
        assert!(
            is_top(&mut app, 2.0, 0.0, c1, 1.25),
            "the moved pose is read"
        );
        assert!(is_top(&mut app, 6.0, 0.0, added, 0.25));

        move_in_place(&mut app, c1, 0.5);
        expect_none(&mut app, latency + 4, "another fixed move");
        app.world_mut().entity_mut(root).insert(FixedChildPoses);
        expect_publication(&mut app, latency, 1, "the marker inserted again");
        assert!(is_top(&mut app, 2.0, 0.0, c1, 0.75));

        for _ in 0..3 {
            app.world_mut().entity_mut(root).insert(FixedChildPoses);
            expect_none(&mut app, latency + 2, "an identical re-insert");
        }

        app.world_mut().entity_mut(root).remove::<FixedChildPoses>();
        expect_none(&mut app, latency + 2, "the marker removed, poses unchanged");
        move_in_place(&mut app, c1, 0.0);
        expect_publication(&mut app, latency, 1, "a move after the marker went");
        assert!(is_top(&mut app, 2.0, 0.0, c1, 0.25));

        app.world_mut().entity_mut(root).insert(FixedChildPoses);
        expect_none(
            &mut app,
            latency + 2,
            "the marker inserted, poses unchanged",
        );
        move_in_place(&mut app, c1, 1.0);
        expect_none(&mut app, 10, "a move after the marker came back");
        assert!(is_top(&mut app, 2.0, 0.0, c1, 0.25));
        assert!(failures(&app).is_empty(), "{:?}", failures(&app));
    }
}

#[test]
fn scale_a_fixed_child_without_a_transform_is_watched_until_it_gets_one() {
    for fixed in [true, false] {
        // At creation: the root's geometry is refused once, then built when the pose comes.
        let mut app = app(1, false);
        let root = app
            .world_mut()
            .spawn((RigidBody::Static, at(0.0, 0.0, 0.0)))
            .id();
        if fixed {
            app.world_mut().entity_mut(root).insert(FixedChildPoses);
        }
        let posed = app
            .world_mut()
            .spawn((cube(0.25), at(0.0, 0.0, 0.0), ChildOf(root)))
            .id();
        let bare = app.world_mut().spawn((cube(0.25), ChildOf(root))).id();
        ticks(&mut app, 6);
        assert_eq!(
            failures(&app),
            [(root, CompoundError::MissingTransform(bare))],
            "{}",
            mode(fixed)
        );
        app.world_mut().entity_mut(bare).insert(at(2.0, 0.0, 0.0));
        ticks(&mut app, 4);
        assert!(is_top(&mut app, 2.0, 0.0, bare, 0.25), "{}", mode(fixed));
        assert!(is_top(&mut app, 0.0, 0.0, posed, 0.25), "{}", mode(fixed));
        assert_eq!(failures(&app).len(), 1, "{}: no duplicate", mode(fixed));

        // A live child added without a pose, then given one.
        let late = app.world_mut().spawn((cube(0.25), ChildOf(root))).id();
        ticks(&mut app, 4);
        assert_eq!(failures(&app).len(), 2, "{}", mode(fixed));
        assert_eq!(
            failures(&app)[1],
            (root, CompoundError::MissingTransform(late))
        );
        assert!(
            is_top(&mut app, 2.0, 0.0, bare, 0.25),
            "the old geometry is kept"
        );
        app.world_mut().entity_mut(late).insert(at(4.0, 0.0, 0.0));
        expect_publication(
            &mut app,
            1,
            1,
            &format!("{}: pose of a live child", mode(fixed)),
        );
        assert!(is_top(&mut app, 4.0, 0.0, late, 0.25));

        // A live member loses its `Transform`, keeps its geometry, and gets it back.
        app.world_mut().entity_mut(posed).remove::<Transform>();
        expect_none(&mut app, 4, mode(fixed));
        assert_eq!(failures(&app).len(), 3, "{}", mode(fixed));
        assert_eq!(
            failures(&app)[2],
            (root, CompoundError::MissingTransform(posed))
        );
        assert!(
            is_top(&mut app, 0.0, 0.0, posed, 0.25),
            "the old geometry is kept"
        );
        app.world_mut().entity_mut(posed).insert(at(0.0, 0.5, 0.0));
        expect_publication(&mut app, 1, 1, &format!("{}: Transform back", mode(fixed)));
        assert!(is_top(&mut app, 0.0, 0.0, posed, 0.75));
        assert_eq!(failures(&app).len(), 3, "{}: no duplicate", mode(fixed));
    }
}

#[test]
fn scale_a_body_that_loses_its_parent_becomes_a_compound_root() {
    for fixed in [true, false] {
        // (a) A static body spawned under another entity, with two collider children.
        let mut app = app(1, false);
        let other = app.world_mut().spawn(at(50.0, 0.0, 0.0)).id();
        let parent = app
            .world_mut()
            .spawn((RigidBody::Static, at(0.0, 0.0, 0.0), ChildOf(other)))
            .id();
        if fixed {
            app.world_mut().entity_mut(parent).insert(FixedChildPoses);
        }
        let a = app
            .world_mut()
            .spawn((cube(0.25), at(2.0, 0.0, 0.0), ChildOf(parent)))
            .id();
        let b = app
            .world_mut()
            .spawn((cube(0.25), at(4.0, 0.0, 0.0), ChildOf(parent)))
            .id();
        ticks(&mut app, 4);
        assert_eq!(
            body(&mut app, parent),
            None,
            "{}: no body under a parent",
            mode(fixed)
        );
        app.world_mut().entity_mut(parent).remove::<ChildOf>();
        ticks(&mut app, 3);
        assert!(is_top(&mut app, 2.0, 0.0, a, 0.25), "{}", mode(fixed));
        assert!(is_top(&mut app, 4.0, 0.0, b, 0.25), "{}", mode(fixed));

        // (b) An unbodied root with its own collider gains and loses a parent before its
        // creation: it is created as a compound of its own collider and its children.
        let mut app = compounds_support::app(3, false);
        let other = app.world_mut().spawn(at(50.0, 0.0, 0.0)).id();
        let (root, children) = spawn_compound(
            &mut app,
            RigidBody::Static,
            at(0.0, 0.0, 0.0),
            vec![
                (cube(0.25), at(2.0, 0.0, 0.0)),
                (cube(0.25), at(4.0, 0.0, 0.0)),
            ],
        );
        app.world_mut().entity_mut(root).insert(cube(0.25));
        if fixed {
            app.world_mut().entity_mut(root).insert(FixedChildPoses);
        }
        tick(&mut app);
        app.world_mut().entity_mut(root).insert(ChildOf(other));
        tick(&mut app);
        app.world_mut().entity_mut(root).remove::<ChildOf>();
        until_body(&mut app, root, 10);
        ticks(&mut app, 5);
        assert!(
            is_top(&mut app, 0.0, 0.0, root, 0.25),
            "{}: own collider",
            mode(fixed)
        );
        assert!(
            is_top(&mut app, 2.0, 0.0, children[0], 0.25),
            "{}",
            mode(fixed)
        );
        assert!(
            is_top(&mut app, 4.0, 0.0, children[1], 0.25),
            "{}",
            mode(fixed)
        );
    }
}

#[test]
fn scale_detach_from_a_fixed_or_watched_root_keeps_the_counter_and_watches_the_island() {
    for fixed in [true, false] {
        let mut app = app(1, false);
        let (root, children) = scene(&mut app, 0.0, fixed);
        let extra = app
            .world_mut()
            .spawn((cube(0.25), at(6.0, 0.0, 0.0), ChildOf(root)))
            .id();
        ticks(&mut app, 4);
        let before = if fixed { 0 } else { 4 };
        assert_eq!(scanned(&app), before, "{}", mode(fixed));
        app.world_mut()
            .commands()
            .entity(extra)
            .queue(DetachCollider {
                motion: RigidBody::Static,
            });
        ticks(&mut app, 4);
        assert!(body(&mut app, extra).is_some(), "{}: detached", mode(fixed));
        tick(&mut app);
        assert_eq!(
            scanned(&app),
            if fixed { 0 } else { 3 },
            "{}: the detached body is not counted",
            mode(fixed)
        );

        // An island of two children: its members are watched, the parent stays as it was.
        let destination = app.world_mut().spawn_empty().id();
        app.world_mut()
            .commands()
            .entity(destination)
            .queue(DetachIsland {
                children: vec![children[1], children[2]],
                motion: RigidBody::Static,
            });
        let mut committed = false;
        for _ in 0..4 {
            tick(&mut app);
            if body(&mut app, destination).is_some() {
                committed = true;
                break;
            }
        }
        assert!(committed, "{}: the island is committed", mode(fixed));
        expect_none(
            &mut app,
            4,
            &format!("{}: after the island commit", mode(fixed)),
        );
        assert_eq!(
            scanned(&app),
            if fixed { 2 } else { 3 },
            "{}: the island's members are watched",
            mode(fixed)
        );
        move_in_place(&mut app, children[1], 1.0);
        expect_publication(&mut app, 1, 1, &format!("{}: island move", mode(fixed)));
        assert!(
            is_top(&mut app, 2.0, 0.0, children[1], 1.25),
            "{}",
            mode(fixed)
        );
        let hit = ray(&mut app, [2.0, 10.0, 0.0], Vec3::NEG_Y * 20.0).expect("hit");
        assert_eq!(support::entity_of(&mut app, hit.body), Some(destination));
        assert!(failures(&app).is_empty(), "{:?}", failures(&app));
    }
}

#[test]
fn scale_a_held_fixed_root_is_rebuilt_from_its_current_children_on_release() {
    let mut app = app(1, false);
    let (root, children) = scene(&mut app, 0.0, true);
    let anchor = app.world_mut().spawn(at(50.0, 0.0, 0.0)).id();
    app.world_mut().entity_mut(root).insert(ChildOf(anchor));
    ticks(&mut app, 2);
    assert_eq!(failures(&app), [(root, CompoundError::NotRoot)]);
    move_in_place(&mut app, children[0], 1.0);
    let added = app
        .world_mut()
        .spawn((cube(0.25), at(6.0, 0.0, 0.0), ChildOf(root)))
        .id();
    app.world_mut().entity_mut(root).insert(FixedChildPoses);
    expect_none(&mut app, 5, "held");
    assert!(is_top(&mut app, 0.0, 0.0, children[0], 0.25));
    assert_eq!(collider_below(&mut app, 6.0, 0.0), None);
    app.world_mut().entity_mut(root).remove::<ChildOf>();
    expect_publication(&mut app, 1, 1, "released");
    assert!(
        is_top(&mut app, 0.0, 0.0, children[0], 1.25),
        "the moved pose"
    );
    assert!(is_top(&mut app, 6.0, 0.0, added, 0.25));
    assert_eq!(failures(&app), [(root, CompoundError::NotRoot)]);
}

#[test]
fn scale_a_child_added_to_a_live_static_compound_keeps_its_body() {
    for fixed in [true, false] {
        let mut app = app(1, false);
        let (root, _) = scene(&mut app, 0.0, fixed);
        let id = body(&mut app, root).expect("a body");
        let added = app
            .world_mut()
            .spawn((cube(0.25), at(6.0, 0.0, 0.0), ChildOf(root)))
            .id();
        expect_publication(&mut app, 1, 1, mode(fixed));
        let hit = ray(&mut app, [6.0, 10.0, 0.0], Vec3::NEG_Y * 20.0).expect("hit");
        assert_eq!(
            (hit.body, hit.collider),
            (id, Some(added)),
            "{}",
            mode(fixed)
        );
        assert_eq!(body(&mut app, root), Some(id));
        assert_eq!(body_count(&app), 1);
    }
}

/// How the updates between an edit and its first `Prepare` pass.
#[derive(Clone, Copy, Debug)]
enum Gap {
    /// Three updates with `Time<Virtual>` paused.
    VirtualPaused,
    /// Three updates that advance no fixed tick.
    ZeroTick,
    /// Three ticks under `PhysicsPaused`: `Prepare` runs, the step does not.
    PhysicsPaused,
}

/// Which roots of a gap row build inline.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Roots {
    /// Neither: every publication waits for the latency.
    Latent,
    /// Both scenes' roots carry `InlineCompoundBuilds`.
    Inline,
    /// Only the first scene's root carries it.
    Mixed,
}

impl Roots {
    /// The latency of the first scene's root.
    fn latency(self, latency: u32) -> u64 {
        if self == Roots::Latent {
            u64::from(latency)
        } else {
            0
        }
    }
}

/// Runs the updates of `gap` and returns the publications seen in them; only an inline root
/// publishes there (under `PhysicsPaused`, whose ticks run `Prepare`).
fn pass_gap(app: &mut App, gap: Gap, roots: Roots) -> Vec<(u64, u64)> {
    match gap {
        Gap::VirtualPaused => {
            app.world_mut().resource_mut::<Time<Virtual>>().pause();
            for _ in 0..3 {
                support::update(app, 1, 0);
            }
            app.world_mut().resource_mut::<Time<Virtual>>().unpause();
            support::update(app, 0, 0);
            Vec::new()
        }
        Gap::ZeroTick => {
            for _ in 0..3 {
                support::update(app, 0, 0);
            }
            Vec::new()
        }
        Gap::PhysicsPaused => {
            app.insert_resource(PhysicsPaused(true));
            let steps = step(app);
            let seen = publications(app, 3);
            if roots == Roots::Latent {
                assert_eq!(
                    seen,
                    [],
                    "GATE broken: a publication while the step is paused"
                );
            }
            assert_eq!(step(app), steps, "GATE broken: a step ran while paused");
            app.insert_resource(PhysicsPaused(false));
            seen
        }
    }
}

/// Marks the roots of a gap row that build inline.
fn mark(app: &mut App, roots: Roots, root: Entity, other: Entity) {
    if roots != Roots::Latent {
        app.world_mut()
            .entity_mut(root)
            .insert(InlineCompoundBuilds);
    }
    if roots == Roots::Inline {
        app.world_mut()
            .entity_mut(other)
            .insert(InlineCompoundBuilds);
    }
}

/// One row of the gap matrix: `edit` is made, the gap passes, and the publication lands at the
/// request step plus the latency (the request step on inline roots; a mixed row publishes one
/// geometry per root); `check` then reads the geometry.
fn gap_row(
    (gap, latency, fixed, roots): (Gap, u32, bool, Roots),
    what: &str,
    edit: impl FnOnce(&mut App, Entity, &[Entity]) -> u64,
    check: impl FnOnce(&mut App, Entity, &[Entity]) -> bool,
) {
    let what = format!(
        "{what}, {gap:?}, latency {latency}, {}, {roots:?}",
        mode(fixed)
    );
    let mut app = app(latency, false);
    let (root, children) = scene(&mut app, 0.0, fixed);
    let (other, _) = scene(&mut app, 10.0, fixed);
    mark(&mut app, roots, root, other);
    let mut all = children.clone();
    all.push(other);
    let count = edit(&mut app, root, &all);
    let request = step(&app);
    let mut seen = pass_gap(&mut app, gap, roots);
    seen.extend(publications(&mut app, latency + 4));
    let expected = if roots == Roots::Mixed {
        vec![(request, 1), (request + u64::from(latency), count - 1)]
    } else {
        vec![(request + roots.latency(latency), count)]
    };
    assert_eq!(
        seen, expected,
        "{what}: one publication per root at the request step plus its latency"
    );
    assert!(check(&mut app, root, &all), "{what}: the new geometry");
    assert!(failures(&app).is_empty(), "{what}: {:?}", failures(&app));
}

fn gap_matrix(gap: Gap) {
    for latency in LATENCIES {
        for fixed in [true, false] {
            for roots in [Roots::Latent, Roots::Inline] {
                gap_rows((gap, latency, fixed, roots));
            }
            gap_row(
                (gap, latency, fixed, Roots::Mixed),
                "reparented from a marked root",
                |app, _, c| {
                    app.world_mut().entity_mut(c[1]).insert(ChildOf(c[3]));
                    2
                },
                |app, _, c| {
                    collider_below(app, 2.0, 0.0).is_none() && is_top(app, 2.0, 10.0, c[1], 0.25)
                },
            );
        }
    }
}

/// The rows of the gap matrix for one root mode.
fn gap_rows(row: (Gap, u32, bool, Roots)) {
    let (_, latency, fixed, _) = row;
    gap_row(
        row,
        "Collider replaced",
        |app, _, c| {
            app.world_mut().entity_mut(c[1]).insert(cube(0.5));
            1
        },
        |app, _, c| is_top(app, 2.0, 0.0, c[1], 0.5),
    );
    gap_row(
        row,
        "reparented",
        |app, _, c| {
            app.world_mut().entity_mut(c[1]).insert(ChildOf(c[3]));
            2
        },
        |app, _, c| collider_below(app, 2.0, 0.0).is_none() && is_top(app, 2.0, 10.0, c[1], 0.25),
    );
    gap_row(
        row,
        "marker inserted after a fixed move",
        |app, root, c| {
            if !fixed {
                app.world_mut().entity_mut(root).insert(FixedChildPoses);
                ticks(app, latency + 3);
            }
            move_in_place(app, c[1], 1.0);
            ticks(app, 4);
            assert!(
                is_top(app, 2.0, 0.0, c[1], 0.25),
                "GATE broken: moved early"
            );
            app.world_mut().entity_mut(root).insert(FixedChildPoses);
            1
        },
        |app, _, c| is_top(app, 2.0, 0.0, c[1], 1.25),
    );
    gap_row(
        row,
        "marker removed after a fixed move",
        |app, root, c| {
            if !fixed {
                app.world_mut().entity_mut(root).insert(FixedChildPoses);
                ticks(app, latency + 3);
            }
            move_in_place(app, c[1], 1.0);
            ticks(app, 4);
            assert!(
                is_top(app, 2.0, 0.0, c[1], 0.25),
                "GATE broken: moved early"
            );
            app.world_mut().entity_mut(root).remove::<FixedChildPoses>();
            1
        },
        |app, _, c| is_top(app, 2.0, 0.0, c[1], 1.25),
    );
    if !fixed {
        gap_row(
            row,
            "watched move",
            |app, _, c| {
                move_in_place(app, c[1], 1.0);
                1
            },
            |app, _, c| is_top(app, 2.0, 0.0, c[1], 1.25),
        );
    }
    transform_row(row);
}

/// The `Transform` of a member is removed across a gap (one failure, old geometry kept), then
/// inserted again across a gap (one publication).
fn transform_row((gap, latency, fixed, roots): (Gap, u32, bool, Roots)) {
    let what = format!(
        "Transform removed, {gap:?}, latency {latency}, {}, {roots:?}",
        mode(fixed)
    );
    let mut app = app(latency, false);
    let (root, children) = scene(&mut app, 0.0, fixed);
    if roots != Roots::Latent {
        app.world_mut()
            .entity_mut(root)
            .insert(InlineCompoundBuilds);
    }
    app.world_mut()
        .entity_mut(children[1])
        .remove::<Transform>();
    let seen = pass_gap(&mut app, gap, roots);
    assert_eq!(seen, [], "{what}: no publication");
    expect_none(&mut app, latency + 4, &what);
    assert_eq!(
        failures(&app),
        [(root, CompoundError::MissingTransform(children[1]))],
        "{what}: one failure"
    );
    assert!(
        is_top(&mut app, 2.0, 0.0, children[1], 0.25),
        "{what}: kept"
    );
    app.world_mut()
        .entity_mut(children[1])
        .insert(at(2.0, 0.5, 0.0));
    let request = step(&app);
    let mut seen = pass_gap(&mut app, gap, roots);
    seen.extend(publications(&mut app, latency + 4));
    assert_eq!(
        seen,
        [(request + roots.latency(latency), 1)],
        "{what}: inserted again"
    );
    assert!(is_top(&mut app, 2.0, 0.0, children[1], 0.75), "{what}");
    assert_eq!(failures(&app).len(), 1, "{what}: no duplicate failure");
}

#[test]
fn scale_edits_made_while_virtual_time_is_paused_are_published_once() {
    gap_matrix(Gap::VirtualPaused);
}

#[test]
fn scale_edits_made_across_updates_without_a_tick_are_published_once() {
    gap_matrix(Gap::ZeroTick);
}

#[test]
fn scale_edits_made_under_physics_paused_are_published_once() {
    gap_matrix(Gap::PhysicsPaused);
}
