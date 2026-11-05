//! Law 8, detach batches: every valid detach queued on a static parent when its build is
//! requested runs in one `Prepare` with one parent publication, in the `(StableId, spawn)` order
//! of the targets read at that moment, and each command ends in exactly one outcome. A command
//! that is invalid or whose body cannot be created fails alone and changes nothing for itself; the
//! others commit. Capacity commits the commands that fit, in order. Commands queued while a batch
//! is in flight wait for the next batch. A parent wider than the extent certificate detaches one
//! command per `Prepare`. A batch that creates bodies wakes a sleeper resting on a kept member or
//! on a member detached as static, and not a far one. The cases that commit run at one and at two
//! collision steps per tick.

mod compounds_support;
mod support;

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

use bevy::ecs::schedule::{Schedules, SingleThreadedExecutor};
use bevy::log::tracing::field::{Field, Visit};
use bevy::log::tracing::span::Id;
use bevy::log::tracing::{Event, Subscriber};
use bevy::log::tracing_subscriber::layer::{Context, Layer, SubscriberExt};
use bevy::log::tracing_subscriber::registry::LookupSpan;
use bevy::prelude::*;
use oxijolt::{BodyError, BodyId, FixedConstraintSettings, RVec3, Real, ShapeError, WorldSettings};
use oxijolt_bevy::{
    Collider, ColliderError, DetachCollider, DetachError, DetachFailed, DetachIsland, FixedJoint,
    InlineCompoundBuilds, Mass, RigidBody, StableId,
};

use compounds_support::{
    app_from_settings, app_with, body_count, cube, ray, rebuilds, settings_with_world,
    spawn_compound, tick, ticks, until_body,
};

const SUBSTEPS: [u32; 2] = [1, 2];

fn detach(app: &mut App, child: Entity) {
    app.world_mut()
        .commands()
        .entity(child)
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
}

fn detach_island(app: &mut App, destination: Entity, children: Vec<Entity>) {
    app.world_mut()
        .commands()
        .entity(destination)
        .queue(DetachIsland {
            children,
            motion: RigidBody::Dynamic,
        });
}

fn failures(app: &App) -> Vec<DetachFailed> {
    support::collected::<DetachFailed>(app).to_vec()
}

fn at(x: f32) -> Transform {
    Transform::from_xyz(x, 0.0, 0.0)
}

/// A leafless static parent at the origin with `n` cubes of half 0.25 m at x = 0, 2, 4, ..;
/// returns the parent and its children once the parent has its body.
fn row(app: &mut App, n: usize) -> (Entity, Vec<Entity>) {
    let children = (0..n).map(|k| (cube(0.25), at(2.0 * k as f32))).collect();
    let (root, children) = spawn_compound(app, RigidBody::Static, at(0.0), children);
    until_body(app, root, 8);
    (root, children)
}

/// The body a vertical ray at `x` hits, with the collider its sub-shape names.
fn hit_at(app: &mut App, x: f64) -> Option<(BodyId, Option<Entity>)> {
    ray(app, [x, 10.0, 0.0], Vec3::new(0.0, -20.0, 0.0)).map(|hit| (hit.body, hit.collider))
}

/// Asserts that the ray at `x` hits the body of `root` and names `child`.
fn assert_member_hit(app: &mut App, root: Entity, x: f64, child: Entity, what: &str) {
    let parent = support::body_of(app, root).expect("the parent has a body");
    assert_eq!(
        hit_at(app, x),
        Some((parent, Some(child))),
        "{what}: the ray at x = {x} hits the parent's child {child}"
    );
}

/// Ticks until every target in `targets` has a body or `limit` ticks passed; returns the tick
/// (counted from 1) at which each target first had one.
fn commit_ticks(app: &mut App, targets: &[Entity], limit: u32) -> Vec<Option<u32>> {
    let mut seen = vec![None; targets.len()];
    for t in 1..=limit {
        tick(app);
        for (k, &target) in targets.iter().enumerate() {
            if seen[k].is_none() && support::body_of(app, target).is_some() {
                seen[k] = Some(t);
            }
        }
    }
    seen
}

fn index_of(app: &mut App, entity: Entity) -> u32 {
    support::body_of(app, entity)
        .unwrap_or_else(|| panic!("{entity} has a body"))
        .index()
}

#[test]
fn law_8_a_batch_commits_in_one_prepare_with_one_publication() {
    const LATENCY: u32 = 2;
    for substeps in SUBSTEPS {
        let mut app = app_with(LATENCY, false, substeps);
        let (root, c) = row(&mut app, 6);
        app.world_mut().entity_mut(c[1]).insert(StableId(30));
        app.world_mut().entity_mut(c[3]).insert(StableId(20));
        // Let the label edits publish first.
        ticks(&mut app, 2 * LATENCY + 2);
        let destination = app.world_mut().spawn(StableId(10)).id();
        let start = rebuilds(&app);
        let bodies = body_count(&app);
        // Issued against key order: keys are destination 10, c3 20, c1 30, then c5 by spawn.
        detach(&mut app, c[5]);
        detach(&mut app, c[1]);
        detach(&mut app, c[3]);
        detach_island(&mut app, destination, vec![c[0], c[2]]);
        let targets = [destination, c[3], c[1], c[5]];
        let committed = commit_ticks(&mut app, &targets, 3 * LATENCY);
        let what = format!("substeps {substeps}");
        assert!(failures(&app).is_empty(), "{what}: {:?}", failures(&app));
        assert_eq!(
            committed,
            [Some(LATENCY + 1); 4],
            "{what}: every command commits in the same Prepare"
        );
        assert_eq!(rebuilds(&app) - start, 1, "{what}: one publication");
        assert_eq!(body_count(&app), bodies + 4, "{what}: one body per command");
        let indices: Vec<u32> = targets.iter().map(|&t| index_of(&mut app, t)).collect();
        assert!(
            indices.is_sorted(),
            "{what}: bodies are created in captured key order: {indices:?}"
        );
        // The parent keeps c4 only; the island owns c0 and c2.
        assert_member_hit(&mut app, root, 8.0, c[4], &what);
        for (k, &child) in [(1, &c[1]), (3, &c[3]), (5, &c[5])] {
            let own = support::body_of(&mut app, child);
            assert_eq!(
                hit_at(&mut app, 2.0 * k as f64).map(|(body, _)| body),
                own,
                "{what}: c{k} is its own body"
            );
        }
        let island = support::body_of(&mut app, destination).expect("the island body");
        for (k, child) in [(0, c[0]), (2, c[2])] {
            assert_eq!(
                app.world().get::<ChildOf>(child).map(ChildOf::parent),
                Some(destination),
                "{what}"
            );
            assert_eq!(
                hit_at(&mut app, 2.0 * k as f64),
                Some((island, Some(child))),
                "{what}"
            );
        }
        support::assert_d5(&mut app);
    }
}

#[test]
fn law_8_one_invalid_command_fails_alone() {
    const LATENCY: u32 = 3;
    let mut app = compounds_support::app(LATENCY, false);
    let (root, c) = row(&mut app, 4);
    let stale = compounds_support::diagnostics(&app).stale_compound_builds();
    detach(&mut app, c[0]);
    detach(&mut app, c[1]);
    detach(&mut app, c[2]);
    tick(&mut app);
    // The batch build is in flight; a member of the batch that is not the front gets a
    // `RigidBody`, which makes it no member (it stays a child: `NotRoot`, no body).
    app.world_mut().entity_mut(c[1]).insert(RigidBody::Dynamic);
    let committed = commit_ticks(&mut app, &[c[0], c[2]], 4 * LATENCY);
    let failed = failures(&app);
    assert_eq!(
        failed
            .iter()
            .map(|f| (f.target, f.parent, f.error.clone()))
            .collect::<Vec<_>>(),
        [(c[1], Some(root), DetachError::NotCompoundChild(c[1]))]
    );
    // The batch is built again without the refused command: one more latency.
    assert_eq!(committed, [Some(LATENCY + 1); 2], "{committed:?}");
    assert_eq!(support::body_of(&mut app, c[1]), None);
    assert_eq!(
        app.world().get::<ChildOf>(c[1]).map(ChildOf::parent),
        Some(root)
    );
    assert_eq!(
        compounds_support::diagnostics(&app).stale_compound_builds() - stale,
        1,
        "the first batch build is dropped once"
    );
}

#[test]
fn law_8_one_failing_creation_fails_alone() {
    const LATENCY: u32 = 1;
    for substeps in SUBSTEPS {
        let mut app = app_with(LATENCY, false, substeps);
        let (root, c) = row(&mut app, 5);
        app.world_mut().entity_mut(c[2]).insert(Mass(0.0));
        let start = rebuilds(&app);
        let bodies = body_count(&app);
        for &child in &c[1..4] {
            detach(&mut app, child);
        }
        let committed = commit_ticks(&mut app, &c[1..4], 4);
        let what = format!("substeps {substeps}");
        let failed = failures(&app);
        assert_eq!(failed.len(), 1, "{what}: {failed:?}");
        assert_eq!((failed[0].target, failed[0].parent), (c[2], Some(root)));
        assert!(
            matches!(
                failed[0].error,
                DetachError::Native(BodyError::InvalidValue(_))
            ),
            "{what}: {:?}",
            failed[0].error
        );
        assert_eq!(
            committed,
            [Some(LATENCY + 1), None, Some(LATENCY + 1)],
            "{what}: the others commit in the same Prepare"
        );
        assert_eq!(rebuilds(&app) - start, 1, "{what}");
        assert_eq!(body_count(&app), bodies + 2, "{what}");
        // The failed child is still a member of the parent and still hit on it.
        assert_eq!(
            app.world().get::<ChildOf>(c[2]).map(ChildOf::parent),
            Some(root)
        );
        for k in [0, 2, 4] {
            assert_member_hit(&mut app, root, 2.0 * k as f64, c[k], &what);
        }
        support::assert_d5(&mut app);
    }
}

#[test]
fn law_8_capacity_commits_the_commands_that_fit() {
    const LATENCY: u32 = 1;
    // The parent is the only body: room for two more.
    let world = WorldSettings::default()
        .gravity(oxijolt::Vec3::ZERO)
        .max_bodies(3);
    for substeps in SUBSTEPS {
        let mut app = app_from_settings(settings_with_world(world.clone(), LATENCY, substeps));
        let (root, c) = row(&mut app, 5);
        app.world_mut().entity_mut(c[3]).insert(StableId(1));
        app.world_mut().entity_mut(c[2]).insert(StableId(2));
        ticks(&mut app, 4);
        assert_eq!(body_count(&app), 1, "GATE broken: the parent is not alone");
        for &child in &c[..4] {
            detach(&mut app, child);
        }
        // Key order: c3, c2, c0, c1.
        let committed = commit_ticks(&mut app, &[c[3], c[2], c[0], c[1]], 4);
        let what = format!("substeps {substeps}");
        assert_eq!(
            committed,
            [Some(LATENCY + 1), Some(LATENCY + 1), None, None],
            "{what}"
        );
        assert_eq!(
            failures(&app)
                .iter()
                .map(|f| (f.target, f.parent, f.error.clone()))
                .collect::<Vec<_>>(),
            [c[0], c[1]].map(|target| (
                target,
                Some(root),
                DetachError::Native(BodyError::TooManyBodies)
            )),
            "{what}: the commands that do not fit fail in order"
        );
        assert!(
            index_of(&mut app, c[3]) < index_of(&mut app, c[2]),
            "{what}"
        );
        for k in [0, 1, 4] {
            assert_member_hit(&mut app, root, 2.0 * k as f64, c[k], &what);
        }
    }
}

#[test]
fn law_8_an_all_failed_batch_changes_nothing_and_wakes_nothing() {
    const LATENCY: u32 = 1;
    let mut app = compounds_support::app(LATENCY, true);
    let (root, c) = row(&mut app, 4);
    // A box resting on c1 until it sleeps.
    let resting = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube(0.25),
            Transform::from_xyz(2.0, 0.5, 0.0),
        ))
        .id();
    let id = until_body(&mut app, resting, 4);
    let mut asleep = false;
    for _ in 0..600 {
        tick(&mut app);
        if !support::native(&app, id).expect("the box").active {
            asleep = true;
            break;
        }
    }
    assert!(asleep, "GATE broken: the resting box never fell asleep");
    let before = support::native(&app, id).expect("the box");
    for &child in &c[..3] {
        app.world_mut().entity_mut(child).insert(Mass(0.0));
    }
    let start = rebuilds(&app);
    let bodies = body_count(&app);
    for &child in &c[..3] {
        detach(&mut app, child);
    }
    for _ in 0..LATENCY + 3 {
        tick(&mut app);
        assert!(
            !support::native(&app, id).expect("the box").active,
            "the resting box is woken"
        );
    }
    let failed = failures(&app);
    assert_eq!(
        failed.iter().map(|f| f.target).collect::<Vec<_>>(),
        c[..3].to_vec(),
        "{failed:?}"
    );
    assert!(
        failed
            .iter()
            .all(|f| matches!(f.error, DetachError::Native(BodyError::InvalidValue(_)))),
        "{failed:?}"
    );
    assert_eq!(rebuilds(&app), start, "nothing is published");
    assert_eq!(body_count(&app), bodies);
    assert_eq!(
        support::native(&app, id),
        Some(before),
        "the box did not move"
    );
    let parent = support::body_of(&mut app, root).expect("the parent");
    for (k, &child) in c.iter().enumerate() {
        // From below: the box rests on top of c1.
        let hit = ray(
            &mut app,
            [2.0 * k as f64, -10.0, 0.0],
            Vec3::new(0.0, 20.0, 0.0),
        )
        .map(|hit| (hit.body, hit.collider));
        assert_eq!(hit, Some((parent, Some(child))), "c{k} stays in the parent");
    }
}

#[test]
fn law_8_a_committed_batch_wakes_the_parents_neighbours() {
    const LATENCY: u32 = 3;
    // Members at x = 0, -3, -6 and the detach of x = -6. The sleeper rests on a kept member, or on
    // the detached piece when it leaves as a static body: a dynamic or kinematic piece under the
    // sleeper would wake it by contact whatever the parent does.
    let scenes = [
        ("on a kept member", 0.0, RigidBody::Dynamic),
        ("on the piece detached as static", -6.0, RigidBody::Static),
    ];
    let awake = |app: &App, id: BodyId| {
        support::native(app, id)
            .expect("GATE broken: the sleeper is native")
            .active
    };
    let mut red = Vec::new();
    for substeps in SUBSTEPS {
        for marked in [false, true] {
            for (on, x, motion) in scenes {
                let what = format!("substeps {substeps}, marked {marked}, sleeper {on}");
                let mut app = app_with(LATENCY, true, substeps);
                tick(&mut app);
                let world = app.world_mut();
                let mut root = world.spawn((RigidBody::Static, Transform::IDENTITY));
                if marked {
                    root.insert(InlineCompoundBuilds);
                }
                let root = root.id();
                let m =
                    [0.0, -3.0, -6.0].map(|x| world.spawn((cube(0.5), at(x), ChildOf(root))).id());
                // A far slab at x = 20, out of the parent's reach.
                world.spawn((RigidBody::Static, cube(0.5), at(20.0)));
                until_body(&mut app, root, 2 * LATENCY + 2);
                let [near, far] = [x, 20.0].map(|x| {
                    let entity = app
                        .world_mut()
                        .spawn((
                            RigidBody::Dynamic,
                            cube(0.25),
                            Transform::from_xyz(x, 0.75, 0.0),
                        ))
                        .id();
                    until_body(&mut app, entity, 2 * LATENCY + 2)
                });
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

                app.world_mut()
                    .commands()
                    .entity(m[2])
                    .queue(DetachCollider { motion });
                // Per tick until the commit: whether the sleeper is awake; then whether it is
                // awake in the commit tick. The far sleeper is watched over the whole window.
                let (mut early, mut at_commit, mut far_woke) = (false, None, false);
                for _ in 0..2 * LATENCY + 2 {
                    tick(&mut app);
                    far_woke |= awake(&app, far);
                    if at_commit.is_none() {
                        if support::body_of(&mut app, m[2]).is_some() {
                            at_commit = Some(awake(&app, near));
                        } else {
                            early |= awake(&app, near);
                        }
                    }
                }
                let failed = failures(&app);
                if at_commit.is_none() || !failed.is_empty() {
                    red.push(format!("{what}: the detach did not commit: {failed:?}"));
                }
                if early {
                    red.push(format!("{what}: the sleeper woke before the commit"));
                }
                if at_commit == Some(false) {
                    red.push(format!("{what}: the sleeper is asleep in the commit tick"));
                }
                if far_woke {
                    red.push(format!("{what}: the far sleeper woke"));
                }
            }
        }
    }
    assert!(red.is_empty(), "{red:#?}");
}

#[test]
fn law_8_a_leafless_parent_keeps_the_last_command_in_order() {
    const LATENCY: u32 = 1;
    let mut app = compounds_support::app(LATENCY, false);
    let (root, c) = row(&mut app, 3);
    for (child, label) in [(c[0], 3), (c[1], 1), (c[2], 2)] {
        app.world_mut().entity_mut(child).insert(StableId(label));
    }
    ticks(&mut app, 4);
    for &child in &c {
        detach(&mut app, child);
    }
    let committed = commit_ticks(&mut app, &c, 4);
    assert_eq!(committed, [None, Some(LATENCY + 1), Some(LATENCY + 1)]);
    let failed = failures(&app);
    assert_eq!(
        failed
            .iter()
            .map(|f| (f.target, f.parent, f.error.clone()))
            .collect::<Vec<_>>(),
        [(c[0], Some(root), DetachError::EmptyParent)],
        "the last command in key order is refused"
    );
    assert_member_hit(&mut app, root, 0.0, c[0], "the kept child");
}

#[test]
fn law_8_later_commands_wait_for_the_next_batch() {
    const LATENCY: u32 = 3;
    let mut app = compounds_support::app(LATENCY, false);
    let (_, c) = row(&mut app, 12);
    let mut seen: Vec<Option<u32>> = vec![None; 10];
    for t in 1..=30 {
        // Command `k` is queued before tick `k + 1`.
        if t <= 10 {
            detach(&mut app, c[t as usize - 1]);
        }
        tick(&mut app);
        for (k, slot) in seen.iter_mut().enumerate() {
            if slot.is_none() && support::body_of(&mut app, c[k]).is_some() {
                *slot = Some(t);
            }
        }
    }
    assert!(failures(&app).is_empty(), "{:?}", failures(&app));
    // The first batch is not delayed by the newcomers: c0 commits LATENCY ticks after its
    // request. Each later batch is everything queued until the tick after the previous commit.
    let first = 1 + LATENCY;
    let second = first + 1 + LATENCY;
    let third = second + 1 + LATENCY;
    let fourth = third + 1 + LATENCY;
    let expected: Vec<Option<u32>> = [
        first, second, second, second, second, third, third, third, third, fourth,
    ]
    .map(Some)
    .to_vec();
    assert_eq!(seen, expected);
}

#[test]
fn law_8_a_parent_wider_than_the_extent_certificate_detaches_one_command_per_prepare() {
    const LATENCY: u32 = 1;
    for substeps in SUBSTEPS {
        let mut app = app_with(LATENCY, false, substeps);
        // Children 2.2 km apart: every subset builds, but the certificate does not hold.
        let (root, c) = spawn_compound(
            &mut app,
            RigidBody::Static,
            at(0.0),
            [-1100.0, 0.0, 1100.0].map(|x| (cube(0.25), at(x))).to_vec(),
        );
        until_body(&mut app, root, 8);
        let start = rebuilds(&app);
        // Issued against key order: the single-command fallback takes c0 first, and c2's request
        // stays queued until the next batch.
        detach(&mut app, c[2]);
        detach(&mut app, c[0]);
        let committed = commit_ticks(&mut app, &[c[0], c[2]], 8);
        let what = format!("substeps {substeps}");
        assert!(failures(&app).is_empty(), "{what}: {:?}", failures(&app));
        assert_eq!(
            committed,
            [Some(LATENCY + 1), Some(2 * (LATENCY + 1))],
            "{what}: one command per Prepare"
        );
        assert_eq!(rebuilds(&app) - start, 2, "{what}: two publications");
        assert_member_hit(&mut app, root, 0.0, c[1], &what);
    }
}

#[test]
fn law_8_two_parents_share_capacity_in_parent_order() {
    const LATENCY: u32 = 1;
    // Two parents and room for three more bodies.
    let world = WorldSettings::default()
        .gravity(oxijolt::Vec3::ZERO)
        .max_bodies(5);
    let mut app = app_from_settings(settings_with_world(world, LATENCY, 1));
    let children = |x0: f32| {
        (0..3)
            .map(|k| (cube(0.25), at(x0 + 2.0 * k as f32)))
            .collect()
    };
    let (first, a) = spawn_compound(&mut app, RigidBody::Static, at(0.0), children(0.0));
    let (second, b) = spawn_compound(&mut app, RigidBody::Static, at(0.0), children(20.0));
    // The second parent comes first in parent order.
    app.world_mut().entity_mut(second).insert(StableId(1));
    until_body(&mut app, first, 8);
    until_body(&mut app, second, 8);
    ticks(&mut app, 4);
    assert_eq!(body_count(&app), 2, "GATE broken: other bodies exist");
    for &child in [a[0], a[1], b[0], b[1]].iter() {
        detach(&mut app, child);
    }
    let committed = commit_ticks(&mut app, &[b[0], b[1], a[0], a[1]], 4);
    let done = Some(LATENCY + 1);
    assert_eq!(committed, [done, done, done, None]);
    assert_eq!(
        failures(&app)
            .iter()
            .map(|f| (f.target, f.parent, f.error.clone()))
            .collect::<Vec<_>>(),
        [(
            a[1],
            Some(first),
            DetachError::Native(BodyError::TooManyBodies)
        )]
    );
    assert!(index_of(&mut app, b[1]) < index_of(&mut app, a[0]));
}

#[test]
fn law_8_constraint_removed_and_batch_requeued_in_one_update() {
    const LATENCY: u32 = 1;
    let mut app = compounds_support::app(LATENCY, false);
    let (root, c) = row(&mut app, 4);
    let sign = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube(0.2),
            Transform::from_xyz(4.0, 3.0, 0.0),
        ))
        .id();
    let settings = FixedConstraintSettings::new(
        RVec3::new(4.0 as Real, 3.0, 0.0),
        oxijolt::Vec3::new(1.0, 0.0, 0.0),
        oxijolt::Vec3::new(0.0, 1.0, 0.0),
    );
    let weld = app
        .world_mut()
        .spawn(FixedJoint::new(root, sign, settings))
        .id();
    ticks(&mut app, 3);
    assert!(
        support::joint_of(&mut app, weld).is_some(),
        "GATE broken: the weld was not created"
    );
    detach(&mut app, c[0]);
    detach(&mut app, c[1]);
    ticks(&mut app, 3);
    let refused = failures(&app);
    assert_eq!(
        refused.iter().map(|f| f.target).collect::<Vec<_>>(),
        [c[0], c[1]]
    );
    assert!(
        refused
            .iter()
            .all(|f| matches!(&f.error, DetachError::UsedByConstraint(list) if list.len() == 1)),
        "{refused:?}"
    );
    // One update: the weld goes and both commands come back.
    let start = rebuilds(&app);
    app.world_mut().entity_mut(weld).despawn();
    detach(&mut app, c[0]);
    detach(&mut app, c[1]);
    let committed = commit_ticks(&mut app, &[c[0], c[1]], 4);
    assert_eq!(failures(&app).len(), 2, "{:?}", failures(&app));
    assert_eq!(committed, [Some(LATENCY + 1); 2]);
    assert_eq!(rebuilds(&app) - start, 1);
}

#[test]
fn law_8_a_destination_that_gains_a_rigid_body_fails_once() {
    const LATENCY: u32 = 3;
    let mut app = compounds_support::app(LATENCY, false);
    let (root, c) = row(&mut app, 5);
    let destination = app
        .world_mut()
        .spawn(Transform::from_xyz(50.0, 0.0, 0.0))
        .id();
    detach_island(&mut app, destination, vec![c[0], c[1]]);
    detach(&mut app, c[2]);
    detach(&mut app, c[3]);
    tick(&mut app);
    // The batch is frozen; its destination becomes a body of its own.
    app.world_mut()
        .entity_mut(destination)
        .insert((RigidBody::Dynamic, cube(0.5)));
    let committed = commit_ticks(&mut app, &[c[2], c[3]], 4 * LATENCY);
    assert_eq!(
        failures(&app)
            .iter()
            .map(|f| (f.target, f.parent, f.error.clone()))
            .collect::<Vec<_>>(),
        [(destination, Some(root), DetachError::DestinationNotEmpty)]
    );
    assert!(committed.iter().all(Option::is_some), "{committed:?}");
    // The destination's body is the user's: its own cube, no island children.
    let own = support::body_of(&mut app, destination).expect("the user's body");
    assert_eq!(hit_at(&mut app, 50.0), Some((own, Some(destination))));
    for k in [0, 1] {
        assert_eq!(
            app.world().get::<ChildOf>(c[k]).map(ChildOf::parent),
            Some(root)
        );
        assert_member_hit(&mut app, root, 2.0 * k as f64, c[k], "kept island child");
    }
    support::assert_d5(&mut app);
}

#[test]
fn law_8_a_destination_stable_id_change_keeps_the_captured_order() {
    const LATENCY: u32 = 3;
    let mut app = compounds_support::app(LATENCY, false);
    let (_, c) = row(&mut app, 4);
    app.world_mut().entity_mut(c[2]).insert(StableId(40));
    ticks(&mut app, 2 * LATENCY + 2);
    let destination = app.world_mut().spawn(StableId(50)).id();
    detach_island(&mut app, destination, vec![c[0], c[1]]);
    detach(&mut app, c[2]);
    tick(&mut app);
    // Read now, the destination would come first.
    app.world_mut().entity_mut(destination).insert(StableId(1));
    let committed = commit_ticks(&mut app, &[c[2], destination], 2 * LATENCY);
    assert!(failures(&app).is_empty(), "{:?}", failures(&app));
    assert_eq!(committed, [Some(LATENCY); 2], "the batch is kept");
    assert!(
        index_of(&mut app, c[2]) < index_of(&mut app, destination),
        "created in the order captured with the batch"
    );
}

/// A root whose `Collider` was replaced while it was a leaf body keeps its creation shape; when it
/// gains children, the extent certificate must bound that shape, not the replacement. Here the
/// creation shape is a 3.8 km rod and the replacement a small cube. Read from the replacement, the
/// certificate would accept the batch: `a` (mass 0) fails its creation after `b` was created, the
/// remainder `{rod, a}` leaves the extent limit, and `b` is removed again (the breach path). Bounded
/// by the rod's unknown extent, the parent runs one command per `Prepare`, and each is refused by
/// its pure build because its remainder cannot be built: nothing is created.
#[test]
fn law_8_a_replaced_root_collider_does_not_widen_the_certificate() {
    const LATENCY: u32 = 1;
    let mut app = compounds_support::app(LATENCY, false);
    let rod = Collider::cuboid(Vec3::new(1900.0, 0.1, 0.1)).expect("a valid rod");
    let root = app
        .world_mut()
        .spawn((RigidBody::Static, rod, at(0.0)))
        .id();
    until_body(&mut app, root, 4);
    app.world_mut().entity_mut(root).insert(cube(0.25));
    tick(&mut app);
    let heavy = |x: f32| (cube(3.0), at(x), ChildOf(root));
    let a = app.world_mut().spawn((heavy(900.0), Mass(0.0))).id();
    let b = app.world_mut().spawn(heavy(-900.0)).id();
    ticks(&mut app, 4);
    assert!(
        rebuilds(&app) > 0,
        "GATE broken: the children never joined the root"
    );
    let bodies = body_count(&app);
    detach(&mut app, a);
    detach(&mut app, b);
    ticks(&mut app, 8);
    let failed = failures(&app);
    assert_eq!(
        failed.iter().map(|f| f.target).collect::<Vec<_>>(),
        [a, b],
        "{failed:?}"
    );
    for f in &failed {
        assert!(
            matches!(
                f.error,
                DetachError::Child { child, error: ColliderError::Shape(ShapeError::InvalidValue(_)) } if child == f.target
            ),
            "refused by its pure build, not after a creation: {f:?}"
        );
    }
    assert_eq!(body_count(&app), bodies);
    for child in [a, b] {
        assert_eq!(
            app.world().get::<ChildOf>(child).map(ChildOf::parent),
            Some(root)
        );
    }
}

/// Children whose computed mass is zero (a box thin enough that its `f32` mass underflows) make
/// Jolt keep a remainder's centre of mass at the parent origin instead of their mean, so the
/// certificate bounds the origin too. Here three children sit at x = 1999: two massless boxes and a
/// sphere. Without the origin, their 4 m span is certified, `b` fails its creation after `c` was
/// created, the inline remainder `{a, b}` reaches x = 2001 from the origin, and `c` is removed
/// again (the breach path), waking the sleeping neighbour. With it, the parent runs one command per
/// `Prepare`, and `c` is refused by its pure build: nothing is created.
#[test]
fn law_8_a_massless_remainder_does_not_widen_the_certificate() {
    const LATENCY: u32 = 1;
    let mut app = compounds_support::app(LATENCY, false);
    let root = app.world_mut().spawn((RigidBody::Static, at(0.0))).id();
    let thin = |half: f32| Collider::cuboid(Vec3::new(half, 1.0e-25, 1.0e-25)).expect("a box");
    let child = |collider: Collider| (collider, at(1999.0), ChildOf(root));
    let a = app.world_mut().spawn(child(thin(0.1))).id();
    let b = app.world_mut().spawn(child(thin(2.0))).id();
    let sphere = Collider::sphere(0.5).expect("a sphere");
    let c = app.world_mut().spawn(child(sphere)).id();
    until_body(&mut app, root, 6);
    ticks(&mut app, 2);
    let neighbour = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.1).expect("a sphere"),
            Transform::from_xyz(1999.0, 0.6, 0.0),
        ))
        .id();
    let id = until_body(&mut app, neighbour, 4);
    ticks(&mut app, 100);
    assert!(
        !support::native(&app, id).expect("the neighbour").active,
        "GATE broken: the neighbour never fell asleep"
    );
    let bodies = body_count(&app);
    detach(&mut app, b);
    app.world_mut().commands().entity(c).queue(DetachCollider {
        motion: RigidBody::Static,
    });
    ticks(&mut app, 4);
    let failed = failures(&app);
    assert_eq!(
        failed.iter().map(|f| f.target).collect::<Vec<_>>(),
        [b, c],
        "{failed:?}"
    );
    assert!(
        matches!(
            failed[0].error,
            DetachError::Native(BodyError::InvalidValue(_))
        ),
        "{failed:?}"
    );
    assert!(
        matches!(
            failed[1].error,
            DetachError::Child { child, error: ColliderError::Shape(ShapeError::InvalidValue(_)) } if child == c
        ),
        "refused by its pure build: {failed:?}"
    );
    assert!(
        !support::native(&app, id).expect("the neighbour").active,
        "the neighbour is woken"
    );
    assert_eq!(body_count(&app), bodies);
    // A body created and removed again would have left its index at sequence 2.
    let fresh = app
        .world_mut()
        .spawn((RigidBody::Static, cube(0.1), at(20.0)))
        .id();
    let fresh = until_body(&mut app, fresh, 4);
    assert_eq!(
        fresh.sequence(),
        1,
        "no body was created and removed: {fresh:?}"
    );
    for child in [a, b, c] {
        assert_eq!(
            app.world().get::<ChildOf>(child).map(ChildOf::parent),
            Some(root)
        );
    }
}

/// Ticks until at least `count` detach failures were reported, at most `limit` ticks.
fn until_failures(app: &mut App, count: usize, limit: u32) {
    for _ in 0..limit {
        if failures(app).len() >= count {
            return;
        }
        tick(app);
    }
}

/// A command refused by the pure build (here `EmptyParent`, or a remainder that cannot be built)
/// and queued again at once, before the next `Prepare`, on unchanged geometry, ends again.
#[test]
fn law_8_a_refused_command_queued_again_at_once_ends_again() {
    const LATENCY: u32 = 1;
    let settle = 2 * LATENCY + 2;
    // One cube on a leafless parent: either command would empty it.
    let mut app = compounds_support::app(LATENCY, false);
    let (root, c) = row(&mut app, 1);
    let destination = app.world_mut().spawn_empty().id();
    for island in [false, true] {
        let target = if island { destination } else { c[0] };
        for round in 1..=3 {
            // Queued in the update that reported the previous refusal.
            if island {
                detach_island(&mut app, destination, vec![c[0]]);
            } else {
                detach(&mut app, c[0]);
            }
            let total = failures(&app).len() + 1;
            until_failures(&mut app, total, settle);
            let ended: Vec<DetachFailed> = failures(&app)
                .into_iter()
                .filter(|f| f.target == target)
                .collect();
            assert_eq!(
                ended.len(),
                round,
                "every command on {target} ends once: {ended:?}"
            );
            assert!(
                ended
                    .iter()
                    .all(|f| f.error == DetachError::EmptyParent && f.parent == Some(root)),
                "{ended:?}"
            );
        }
    }
    ticks(&mut app, settle);
    assert_eq!(failures(&app).len(), 6, "{:?}", failures(&app));
    assert!(support::body_of(&mut app, c[0]).is_none());
    assert!(support::body_of(&mut app, destination).is_none());

    // A remainder that cannot be built: a zero-scale sibling fails every build of the parent.
    let mut app = compounds_support::app(LATENCY, false);
    let (_, c) = row(&mut app, 2);
    app.world_mut()
        .get_mut::<Transform>(c[1])
        .expect("a child")
        .scale = Vec3::ZERO;
    ticks(&mut app, settle);
    assert!(
        failures(&app).is_empty(),
        "GATE broken: {:?}",
        failures(&app)
    );
    for round in 1..=3 {
        detach(&mut app, c[0]);
        until_failures(&mut app, round, settle);
        let ended = failures(&app);
        assert_eq!(ended.len(), round, "every command ends once: {ended:?}");
        assert!(ended.iter().all(|f| f.target == c[0]), "{ended:?}");
    }
    ticks(&mut app, settle);
    assert_eq!(failures(&app).len(), 3, "{:?}", failures(&app));
    assert!(support::body_of(&mut app, c[0]).is_none());
}

/// What the capturing layer saw: closed span names and the fields of each detach profile event.
#[derive(Default)]
struct Captured {
    closed: Vec<String>,
    profiles: Vec<BTreeMap<String, u64>>,
}

/// A layer that records what happens on one thread.
struct Capture {
    thread: std::thread::ThreadId,
    seen: Arc<Mutex<Captured>>,
}

impl Capture {
    fn here(&self) -> Option<std::sync::MutexGuard<'_, Captured>> {
        (std::thread::current().id() == self.thread).then(|| self.seen.lock().expect("capture"))
    }
}

struct Fields(BTreeMap<String, u64>);

impl Visit for Fields {
    fn record_u64(&mut self, field: &Field, value: u64) {
        self.0.insert(field.name().to_owned(), value);
    }

    fn record_i64(&mut self, field: &Field, value: i64) {
        self.0.insert(
            field.name().to_owned(),
            u64::try_from(value).unwrap_or(u64::MAX),
        );
    }

    fn record_debug(&mut self, _: &Field, _: &dyn std::fmt::Debug) {}
}

impl<S: Subscriber + for<'a> LookupSpan<'a>> Layer<S> for Capture {
    fn on_event(&self, event: &Event<'_>, _: Context<'_, S>) {
        if event.metadata().target() == "oxijolt_bevy::detach_profile"
            && let Some(mut seen) = self.here()
        {
            let mut fields = Fields(BTreeMap::new());
            event.record(&mut fields);
            seen.profiles.push(fields.0);
        }
    }

    fn on_close(&self, id: Id, ctx: Context<'_, S>) {
        if let (Some(span), Some(mut seen)) = (ctx.span(&id), self.here()) {
            seen.closed.push(span.name().to_owned());
        }
    }
}

#[test]
fn detach_profile_event_reports_the_batch() {
    const LATENCY: u32 = 1;
    let mut app = compounds_support::app(LATENCY, false);
    for (_, schedule) in app.world_mut().resource_mut::<Schedules>().iter_mut() {
        schedule.set_executor(SingleThreadedExecutor::new());
    }
    let (_, c) = row(&mut app, 4);
    // The process-wide subscriber (a scoped one misses callsites whose interest other tests of
    // this binary cached first); it records only this thread, where every system runs.
    let captured = Arc::new(Mutex::new(Captured::default()));
    let subscriber = bevy::log::tracing_subscriber::registry().with(Capture {
        thread: std::thread::current().id(),
        seen: Arc::clone(&captured),
    });
    bevy::log::tracing::subscriber::set_global_default(subscriber)
        .expect("GATE broken: another test set the global subscriber");
    for &child in &c[..3] {
        detach(&mut app, child);
    }
    ticks(&mut app, LATENCY + 1);
    assert!(
        c[..3]
            .iter()
            .all(|&child| support::body_of(&mut app, child).is_some()),
        "GATE broken: the batch did not commit"
    );
    let captured = captured.lock().expect("capture");
    assert_eq!(captured.profiles.len(), 1, "{:?}", captured.profiles);
    let profile = &captured.profiles[0];
    // A static parent: no native checks and no fallback.
    let counts = [
        ("batches", 1),
        ("outputs", 3),
        ("created", 3),
        ("checks", 0),
        ("body_checks", 0),
        ("fallback_commits", 0),
        ("fallback_outputs", 0),
    ];
    for (field, value) in counts {
        assert_eq!(profile.get(field), Some(&value), "{field}: {profile:?}");
    }
    let durations = [
        "create_ns",
        "set_shape_ns",
        "remainder_ns",
        "check_ns",
        "body_check_ns",
        "optimize_ns",
        "whole_ns",
    ];
    // Outputs were created, so no whole publication was built.
    assert_eq!(profile.get("whole_ns"), Some(&0), "{profile:?}");
    let mut expected: Vec<&str> = counts.iter().map(|(field, _)| *field).collect();
    expected.extend(durations);
    expected.sort_unstable();
    let fields: Vec<&str> = profile.keys().map(String::as_str).collect();
    assert_eq!(fields, expected, "the event's field list");
    assert!(
        captured
            .closed
            .iter()
            .any(|name| name == "oxijolt_bevy_prepare"),
        "{:?}",
        captured.closed
    );
}
