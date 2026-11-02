//! Law 8, waiting detaches: a detach command accepted by one `Prepare` and run at a later one ends
//! in a commit or exactly one typed `DetachFailed`, whatever changes while it waits: the root
//! stops being a root (its `RigidBody` removed for good or added back later, the root despawned),
//! the parent becomes a moving body, the child is despawned, an island's destination gains a
//! `ChildOf`, a `Collider` or a child or is despawned, the parent's body creation is refused or its
//! geometry cannot be built. A refused request does not hold back the next one on the same parent.

mod compounds_support;
mod support;

use bevy::prelude::*;
use oxijolt_bevy::{
    BodyCreationFailed, CompoundRebuildFailed, DetachCollider, DetachError, DetachFailed,
    DetachIsland, RigidBody,
};

use compounds_support::{body_count, collider_below, cube, spawn_compound, tick, ticks};

/// Latency of the waiting-detach tests, steps.
const WAIT: u32 = 3;

/// Ticks run after an edit: long enough for any refused request and the next one to finish.
const AFTER: u32 = 5 * WAIT;

fn at(x: f32, y: f32, z: f32) -> Transform {
    Transform::from_xyz(x, y, z)
}

/// A static compound of three unit cubes at x = 0, 4 and 8 and its body.
fn building(app: &mut App) -> (Entity, Vec<Entity>) {
    let (root, children) = spawn_compound(
        app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        [0.0, 4.0, 8.0]
            .map(|x| (cube(0.5), at(x, 0.0, 0.0)))
            .to_vec(),
    );
    compounds_support::until_body(app, root, 2 * WAIT + 2);
    (root, children)
}

fn detach(app: &mut App, child: Entity) {
    app.world_mut()
        .commands()
        .entity(child)
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
}

fn island(app: &mut App, destination: Entity, children: Vec<Entity>) {
    app.world_mut()
        .commands()
        .entity(destination)
        .queue(DetachIsland {
            children,
            motion: RigidBody::Dynamic,
        });
}

fn failed(app: &App) -> Vec<DetachFailed> {
    support::collected::<DetachFailed>(app).to_vec()
}

/// Asserts exactly one failure, for `target` on `root`, with `error`.
fn assert_one_failure(app: &App, target: Entity, root: Entity, error: DetachError, what: &str) {
    let failed = failed(app);
    assert_eq!(failed.len(), 1, "{what}: {failed:?}");
    assert_eq!(
        (failed[0].target, failed[0].parent, &failed[0].error),
        (target, Some(root), &error),
        "{what}"
    );
}

#[test]
fn law_8_a_waiting_detach_whose_root_stops_being_a_root_is_refused() {
    // A `RigidBody` removed and inserted again before the next `Prepare` keeps the root: the
    // detach runs.
    let mut app = compounds_support::app(WAIT, false);
    let (root, children) = building(&mut app);
    detach(&mut app, children[0]);
    tick(&mut app);
    app.world_mut()
        .entity_mut(root)
        .remove::<RigidBody>()
        .insert(RigidBody::Static);
    ticks(&mut app, AFTER);
    assert!(failed(&app).is_empty(), "{:?}", failed(&app));
    assert!(
        support::body_of(&mut app, children[0]).is_some(),
        "GATE broken: the detach of a kept root did not run"
    );

    for before_edit in [1, WAIT] {
        // The `RigidBody` removed for good.
        let mut app = compounds_support::app(WAIT, false);
        let (root, children) = building(&mut app);
        detach(&mut app, children[0]);
        ticks(&mut app, before_edit);
        app.world_mut().entity_mut(root).remove::<RigidBody>();
        ticks(&mut app, AFTER);
        let what = format!("removed after {before_edit} tick(s)");
        assert_one_failure(&app, children[0], root, DetachError::ParentGone, &what);
        assert_eq!(support::body_of(&mut app, children[0]), None, "{what}");
        assert_eq!(body_count(&app), 0, "{what}");
        support::assert_d5(&mut app);

        // Removed, then added back two ticks later: the root comes back with every child.
        let mut app = compounds_support::app(WAIT, false);
        let (root, children) = building(&mut app);
        detach(&mut app, children[0]);
        ticks(&mut app, before_edit);
        app.world_mut().entity_mut(root).remove::<RigidBody>();
        ticks(&mut app, 2);
        app.world_mut().entity_mut(root).insert(RigidBody::Static);
        ticks(&mut app, AFTER);
        let what = format!("removed after {before_edit} tick(s), added back");
        assert_one_failure(&app, children[0], root, DetachError::ParentGone, &what);
        assert!(support::body_of(&mut app, root).is_some(), "{what}");
        assert_eq!(support::body_of(&mut app, children[0]), None, "{what}");
        assert_eq!(body_count(&app), 1, "{what}");
        assert_eq!(
            collider_below(&mut app, 0.0, 0.0),
            Some(children[0]),
            "{what}"
        );
        support::assert_d5(&mut app);

        // The root despawned while an island and a collider detach wait on it.
        let mut app = compounds_support::app(WAIT, false);
        let (root, children) = building(&mut app);
        let destination = app.world_mut().spawn_empty().id();
        island(&mut app, destination, vec![children[0], children[1]]);
        detach(&mut app, children[2]);
        ticks(&mut app, before_edit);
        app.world_mut().entity_mut(root).despawn();
        ticks(&mut app, AFTER);
        let what = format!("despawned after {before_edit} tick(s)");
        let failed = failed(&app);
        assert_eq!(
            failed
                .iter()
                .map(|f| (f.target, f.parent, &f.error))
                .collect::<Vec<_>>(),
            [
                (destination, Some(root), &DetachError::ParentGone),
                (children[2], Some(root), &DetachError::ParentGone),
            ],
            "{what}"
        );
        assert_eq!(support::body_of(&mut app, destination), None, "{what}");
        assert_eq!(body_count(&app), 0, "{what}");
        support::assert_d5(&mut app);
    }
}

#[test]
fn law_8_a_waiting_island_whose_destination_changes_is_refused() {
    // Unedited, the island detach runs in the `Prepare` of tick WAIT + 1: an edit after `WAIT`
    // ticks lands on the eligibility tick.
    let mut app = compounds_support::app(WAIT, false);
    let (_, children) = building(&mut app);
    let destination = app.world_mut().spawn_empty().id();
    island(&mut app, destination, vec![children[0], children[1]]);
    ticks(&mut app, WAIT);
    assert_eq!(
        support::body_of(&mut app, destination),
        None,
        "GATE broken: the island detach ran before its eligibility tick"
    );
    tick(&mut app);
    assert!(
        support::body_of(&mut app, destination).is_some(),
        "GATE broken: the island detach did not run at its eligibility tick"
    );

    // A destination that already has a child is refused when the command is applied.
    let mut app = compounds_support::app(WAIT, false);
    let (_, children) = building(&mut app);
    let destination = app.world_mut().spawn_empty().id();
    app.world_mut().spawn(ChildOf(destination));
    island(&mut app, destination, vec![children[0], children[1]]);
    ticks(&mut app, AFTER);
    let refused = failed(&app);
    assert_eq!(
        refused
            .iter()
            .map(|f| (f.target, f.parent, &f.error))
            .collect::<Vec<_>>(),
        [(destination, None, &DetachError::DestinationNotEmpty)],
        "a destination with a child"
    );
    assert_eq!(support::body_of(&mut app, destination), None);
    assert_eq!(body_count(&app), 1);

    type Edit = fn(&mut App, Entity);
    let edits: [(&str, Edit, bool); 4] = [
        (
            "gains ChildOf",
            |app, destination| {
                let other = app.world_mut().spawn(Transform::default()).id();
                app.world_mut()
                    .entity_mut(destination)
                    .insert(ChildOf(other));
            },
            false,
        ),
        (
            "gains a Collider",
            |app, destination| {
                app.world_mut().entity_mut(destination).insert(cube(0.1));
            },
            false,
        ),
        (
            "gains a child",
            |app, destination| {
                app.world_mut().spawn(ChildOf(destination));
            },
            false,
        ),
        (
            "despawned",
            |app, destination| {
                app.world_mut().entity_mut(destination).despawn();
            },
            true,
        ),
    ];
    for (name, edit, gone) in edits {
        for before_edit in 1..=WAIT {
            let mut app = compounds_support::app(WAIT, false);
            let (root, children) = building(&mut app);
            let destination = app.world_mut().spawn_empty().id();
            island(&mut app, destination, vec![children[0], children[1]]);
            // A later request on the same parent runs once the island is refused.
            detach(&mut app, children[2]);
            ticks(&mut app, before_edit);
            edit(&mut app, destination);
            ticks(&mut app, AFTER);
            let what = format!("{name} after {before_edit} tick(s)");
            let error = if gone {
                DetachError::TargetGone(destination)
            } else {
                DetachError::DestinationNotEmpty
            };
            assert_one_failure(&app, destination, root, error, &what);
            if !gone {
                assert_eq!(support::body_of(&mut app, destination), None, "{what}");
            }
            for &child in &children[..2] {
                assert_eq!(
                    app.world().get::<ChildOf>(child).map(ChildOf::parent),
                    Some(root),
                    "{what}"
                );
            }
            assert_eq!(
                collider_below(&mut app, 0.0, 0.0),
                Some(children[0]),
                "{what}"
            );
            assert!(
                support::body_of(&mut app, children[2]).is_some(),
                "{what}: the next request on the parent stalled"
            );
            assert_eq!(body_count(&app), 2, "{what}");
            support::assert_d5(&mut app);
        }
    }
}

#[test]
fn law_8_a_waiting_detach_whose_parent_becomes_moving_is_refused() {
    for (motion, before_edit) in [RigidBody::Dynamic, RigidBody::Kinematic]
        .into_iter()
        .flat_map(|motion| (1..=WAIT).map(move |before_edit| (motion, before_edit)))
    {
        let mut app = compounds_support::app(WAIT, false);
        let (root, children) = building(&mut app);
        detach(&mut app, children[0]);
        ticks(&mut app, before_edit);
        app.world_mut().entity_mut(root).insert(motion);
        ticks(&mut app, AFTER);
        let what = format!("made {motion:?} after {before_edit} tick(s)");
        assert_one_failure(
            &app,
            children[0],
            root,
            DetachError::MovingParent(motion),
            &what,
        );
        assert_eq!(support::body_of(&mut app, children[0]), None, "{what}");
        assert_eq!(body_count(&app), 1, "{what}");
        assert_eq!(
            collider_below(&mut app, 0.0, 0.0),
            Some(children[0]),
            "{what}"
        );
    }
}

#[test]
fn law_8_a_waiting_detach_whose_child_is_despawned_is_target_gone() {
    for before_edit in 1..=WAIT {
        let mut app = compounds_support::app(WAIT, false);
        let (root, children) = building(&mut app);
        detach(&mut app, children[0]);
        ticks(&mut app, before_edit);
        app.world_mut().entity_mut(children[0]).despawn();
        ticks(&mut app, AFTER);
        let what = format!("despawned after {before_edit} tick(s)");
        assert_one_failure(
            &app,
            children[0],
            root,
            DetachError::TargetGone(children[0]),
            &what,
        );
        assert_eq!(body_count(&app), 1, "{what}");
        assert_eq!(collider_below(&mut app, 0.0, 0.0), None, "{what}");
        assert_eq!(
            collider_below(&mut app, 4.0, 0.0),
            Some(children[1]),
            "{what}"
        );
    }
}

/// Asserts the failures in order, each `(target, error)` on `root`.
fn assert_failures(app: &App, root: Entity, expected: &[(Entity, DetachError)], what: &str) {
    let failed = failed(app);
    assert_eq!(
        failed
            .iter()
            .map(|f| (f.target, f.parent, f.error.clone()))
            .collect::<Vec<_>>(),
        expected
            .iter()
            .map(|(target, error)| (*target, Some(root), error.clone()))
            .collect::<Vec<_>>(),
        "{what}"
    );
}

#[test]
fn law_8_a_detach_on_a_root_that_cannot_get_a_body_is_refused() {
    // The root's creation is refused (a scaled root): the detach queued before its body, and one
    // queued after the refusal, each end in one `ParentNotCreated`.
    let mut app = compounds_support::app(WAIT, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        Transform::from_scale(Vec3::splat(2.0)),
        [0.0, 4.0, 8.0]
            .map(|x| (cube(0.5), at(x, 0.0, 0.0)))
            .to_vec(),
    );
    detach(&mut app, children[0]);
    ticks(&mut app, AFTER);
    assert_failures(
        &app,
        root,
        &[(children[0], DetachError::ParentNotCreated)],
        "scaled root",
    );
    assert_eq!(
        support::collected::<BodyCreationFailed>(&app)
            .iter()
            .map(|f| f.entity)
            .collect::<Vec<_>>(),
        [root],
        "GATE broken: the scaled root's creation was not refused"
    );
    detach(&mut app, children[1]);
    ticks(&mut app, AFTER);
    assert_failures(
        &app,
        root,
        &[
            (children[0], DetachError::ParentNotCreated),
            (children[1], DetachError::ParentNotCreated),
        ],
        "scaled root, detach queued after the refusal",
    );
    assert_eq!(body_count(&app), 0);
    support::assert_d5(&mut app);

    // A scaled root moved every tick is refused again at each new pose: its detach still ends
    // once.
    let mut app = compounds_support::app(WAIT, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        Transform::from_scale(Vec3::splat(2.0)),
        [0.0, 4.0, 8.0]
            .map(|x| (cube(0.5), at(x, 0.0, 0.0)))
            .to_vec(),
    );
    detach(&mut app, children[0]);
    for _ in 0..AFTER {
        tick(&mut app);
        if let Some(mut transform) = app.world_mut().get_mut::<Transform>(root) {
            transform.translation.x += 1.0;
        }
    }
    assert_failures(
        &app,
        root,
        &[(children[0], DetachError::ParentNotCreated)],
        "scaled root moved every tick",
    );
    assert!(
        support::collected::<BodyCreationFailed>(&app).len() > 1,
        "GATE broken: the moving scaled root was not refused at each pose"
    );
    assert_eq!(body_count(&app), 0);

    // The root's geometry cannot be built (a child of zero scale).
    let mut app = compounds_support::app(WAIT, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.5), at(0.0, 0.0, 0.0)),
            (cube(0.5), at(4.0, 0.0, 0.0)),
            (cube(0.5), at(8.0, 0.0, 0.0).with_scale(Vec3::ZERO)),
        ],
    );
    detach(&mut app, children[0]);
    ticks(&mut app, AFTER);
    assert_failures(
        &app,
        root,
        &[(children[0], DetachError::ParentNotCreated)],
        "invalid child",
    );
    assert_eq!(
        support::collected::<CompoundRebuildFailed>(&app)
            .iter()
            .map(|f| f.parent)
            .collect::<Vec<_>>(),
        [root],
        "GATE broken: the invalid geometry was not refused"
    );
    detach(&mut app, children[1]);
    ticks(&mut app, AFTER);
    assert_failures(
        &app,
        root,
        &[
            (children[0], DetachError::ParentNotCreated),
            (children[1], DetachError::ParentNotCreated),
        ],
        "invalid child, detach queued after the failed build",
    );
    assert_eq!(body_count(&app), 0);
    support::assert_d5(&mut app);

    // A built root whose `RigidBody` is removed and inserted again with a scale in one update
    // keeps its waiting detach, and its new body is refused.
    for before_edit in 1..=WAIT {
        let mut app = compounds_support::app(WAIT, false);
        let (root, children) = building(&mut app);
        detach(&mut app, children[0]);
        ticks(&mut app, before_edit);
        app.world_mut()
            .entity_mut(root)
            .remove::<RigidBody>()
            .insert((RigidBody::Static, Transform::from_scale(Vec3::splat(2.0))));
        ticks(&mut app, AFTER);
        let what = format!("re-created with a scale after {before_edit} tick(s)");
        assert_failures(
            &app,
            root,
            &[(children[0], DetachError::ParentNotCreated)],
            &what,
        );
        assert_eq!(support::body_of(&mut app, children[0]), None, "{what}");
        assert_eq!(body_count(&app), 0, "{what}");
        support::assert_d5(&mut app);
    }
}
