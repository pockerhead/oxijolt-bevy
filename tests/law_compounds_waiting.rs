//! Law 8, waiting detaches: a detach command accepted by one `Prepare` and run at a later one ends
//! in a commit or exactly one typed `DetachFailed`, whatever changes while it waits: the root
//! stops being a root (its `RigidBody` removed for good or added back later, the root despawned),
//! the parent's `RigidBody` is edited (not applied to the live body, so it commits as the native
//! static parent), the child is despawned, an island's destination gains a
//! `ChildOf`, a `Collider`, a child or its own `RigidBody` and `Collider` or is despawned, the
//! parent's body creation is refused or its geometry cannot be built, the root gains a `ChildOf`
//! (held if it has a body), the target child gains its own `RigidBody`. A refused request does not hold back the next one on the same parent.

mod compounds_support;
mod support;

use bevy::prelude::*;
use oxijolt::{FixedConstraintSettings, MotionType};
use oxijolt_bevy::{
    BodyCreationError, BodyCreationFailed, Collider, CompoundError, CompoundRebuildFailed,
    DetachCollider, DetachError, DetachFailed, DetachIsland, FixedJoint, JoltWorld, Mass,
    RigidBody,
};

use compounds_support::{body_count, collider_below, cube, rebuilds, spawn_compound, tick, ticks};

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
    // `(name, edit, gone, user body)`.
    let edits: [(&str, Edit, bool, bool); 5] = [
        (
            "gains ChildOf",
            |app, destination| {
                let other = app.world_mut().spawn(Transform::default()).id();
                app.world_mut()
                    .entity_mut(destination)
                    .insert(ChildOf(other));
            },
            false,
            false,
        ),
        (
            "gains a Collider",
            |app, destination| {
                app.world_mut().entity_mut(destination).insert(cube(0.1));
            },
            false,
            false,
        ),
        (
            "gains a child",
            |app, destination| {
                app.world_mut().spawn(ChildOf(destination));
            },
            false,
            false,
        ),
        (
            "gains a RigidBody and a Collider",
            |app, destination| {
                app.world_mut().entity_mut(destination).insert((
                    RigidBody::Dynamic,
                    cube(0.1),
                    at(0.0, 20.0, 0.0),
                ));
            },
            false,
            true,
        ),
        (
            "despawned",
            |app, destination| {
                app.world_mut().entity_mut(destination).despawn();
            },
            true,
            false,
        ),
    ];
    for (name, edit, gone, user_body) in edits {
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
            if user_body {
                // The user's own cube, created by the ordinary path, not an island.
                let id = support::body_of(&mut app, destination).expect("the user's body");
                let hit = compounds_support::ray(&mut app, [0.0, 30.0, 0.0], Vec3::NEG_Y * 20.0)
                    .expect("the user's cube");
                assert_eq!((hit.body, hit.collider), (id, Some(destination)), "{what}");
                assert!(
                    app.world().get::<Children>(destination).is_none(),
                    "{what}: no child moved to the destination"
                );
            } else if !gone {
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
            assert_eq!(body_count(&app), 2 + u32::from(user_body), "{what}");
            support::assert_d5(&mut app);
        }
    }
}

#[test]
fn law_8_a_waiting_detach_whose_parent_rigid_body_is_edited_commits_as_native() {
    for (motion, before_edit) in [RigidBody::Dynamic, RigidBody::Kinematic]
        .into_iter()
        .flat_map(|motion| (1..=WAIT).map(move |before_edit| (motion, before_edit)))
    {
        let mut app = compounds_support::app(WAIT, false);
        let (root, children) = building(&mut app);
        detach(&mut app, children[0]);
        ticks(&mut app, before_edit);
        // A `RigidBody` changed on a live body is not applied: the native parent stays static.
        app.world_mut().entity_mut(root).insert(motion);
        ticks(&mut app, AFTER);
        let what = format!("made {motion:?} after {before_edit} tick(s)");
        assert_eq!(failed(&app), [], "{what}");
        let parent = support::body_of(&mut app, root).expect("the parent keeps its body");
        let native = app
            .world()
            .resource::<JoltWorld>()
            .body(parent)
            .map(|b| b.motion_type());
        assert_eq!(native, Ok(MotionType::Static), "{what}");
        let piece = support::body_of(&mut app, children[0]).expect("committed");
        let state = support::native(&app, piece).expect("the new body");
        assert_eq!(
            (state.linear, state.angular),
            (oxijolt::Vec3::ZERO, oxijolt::Vec3::ZERO),
            "{what}: a static parent hands no velocity"
        );
        assert_eq!(app.world().get::<Mass>(children[0]), None, "{what}");
        assert_eq!(body_count(&app), 2, "{what}");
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

/// Gives `root` a `ChildOf` to a new entity.
fn parent_root(app: &mut App, root: Entity) {
    let other = app.world_mut().spawn(Transform::default()).id();
    app.world_mut().entity_mut(root).insert(ChildOf(other));
}

/// The `CompoundRebuildFailed` messages so far, as `(parent, error)`.
fn rebuild_failures(app: &App) -> Vec<(Entity, CompoundError)> {
    support::collected::<CompoundRebuildFailed>(app)
        .iter()
        .map(|f| (f.parent, f.error.clone()))
        .collect()
}

#[test]
fn law_8_a_root_with_a_body_that_gains_a_parent_is_held() {
    for before_edit in 1..=WAIT {
        // An island and a collider detach wait when the root gains a `ChildOf`: each ends in one
        // `ParentNotRoot`, and the root keeps its body, its geometry and its children.
        let mut app = compounds_support::app(WAIT, false);
        let (root, children) = building(&mut app);
        let body = support::body_of(&mut app, root);
        let destination = app.world_mut().spawn_empty().id();
        island(&mut app, destination, vec![children[0], children[1]]);
        detach(&mut app, children[2]);
        ticks(&mut app, before_edit);
        parent_root(&mut app, root);
        ticks(&mut app, AFTER);
        let what = format!("parented after {before_edit} tick(s)");
        assert_failures(
            &app,
            root,
            &[
                (destination, DetachError::ParentNotRoot),
                (children[2], DetachError::ParentNotRoot),
            ],
            &what,
        );
        assert_eq!(
            rebuild_failures(&app),
            [(root, CompoundError::NotRoot)],
            "{what}"
        );
        assert_eq!(support::body_of(&mut app, root), body, "{what}");
        assert_eq!(support::body_of(&mut app, destination), None, "{what}");
        assert_eq!(support::body_of(&mut app, children[2]), None, "{what}");
        assert_eq!(body_count(&app), 1, "{what}");
        for (x, child) in [0.0, 4.0, 8.0].into_iter().zip(&children) {
            assert_eq!(collider_below(&mut app, x, 0.0), Some(*child), "{what}");
        }
        support::assert_d5(&mut app);
    }

    // While held: a member edit is not published, and two commands on one child queued in one
    // update are each refused at once, neither as an overlap.
    let mut app = compounds_support::app(WAIT, false);
    let (root, children) = building(&mut app);
    parent_root(&mut app, root);
    ticks(&mut app, 2);
    app.world_mut()
        .get_mut::<Transform>(children[0])
        .expect("a transform")
        .translation
        .x = -4.0;
    detach(&mut app, children[1]);
    detach(&mut app, children[1]);
    tick(&mut app);
    assert_failures(
        &app,
        root,
        &[
            (children[1], DetachError::ParentNotRoot),
            (children[1], DetachError::ParentNotRoot),
        ],
        "two commands while held",
    );
    ticks(&mut app, AFTER);
    assert_eq!(collider_below(&mut app, 0.0, 0.0), Some(children[0]));
    assert_eq!(collider_below(&mut app, -4.0, 0.0), None);
    assert_eq!(rebuild_failures(&app), [(root, CompoundError::NotRoot)]);

    // Released: the root is rebuilt from its current children and detaches run again.
    app.world_mut().entity_mut(root).remove::<ChildOf>();
    ticks(&mut app, AFTER);
    assert_eq!(collider_below(&mut app, 0.0, 0.0), None);
    assert_eq!(collider_below(&mut app, -4.0, 0.0), Some(children[0]));
    detach(&mut app, children[1]);
    ticks(&mut app, AFTER);
    assert_eq!(failed(&app).len(), 2, "{:?}", failed(&app));
    assert!(support::body_of(&mut app, children[1]).is_some());
    assert_eq!(rebuild_failures(&app), [(root, CompoundError::NotRoot)]);

    // Held again: reported again.
    parent_root(&mut app, root);
    ticks(&mut app, 2);
    assert_eq!(
        rebuild_failures(&app),
        [
            (root, CompoundError::NotRoot),
            (root, CompoundError::NotRoot)
        ]
    );
    support::assert_d5(&mut app);

    // Held, released with nothing to rebuild, held again: reported once per hold.
    let mut app = compounds_support::app(WAIT, false);
    let (root, _) = building(&mut app);
    for _ in 0..2 {
        parent_root(&mut app, root);
        ticks(&mut app, 2);
        app.world_mut().entity_mut(root).remove::<ChildOf>();
        ticks(&mut app, 2);
    }
    assert_eq!(
        rebuild_failures(&app),
        [
            (root, CompoundError::NotRoot),
            (root, CompoundError::NotRoot)
        ]
    );
    assert_eq!(rebuilds(&app), 0);
    support::assert_d5(&mut app);
}

#[test]
fn law_8_a_root_without_a_body_that_gains_a_parent_is_not_held() {
    // Only a root with a body is held. A detach waits on a root whose body is not created yet; the
    // root then gains a `ChildOf`: it stops being a compound root, and the detach ends in one
    // `ParentGone`, not `ParentNotRoot`.
    let mut app = compounds_support::app(WAIT, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        [0.0, 4.0, 8.0]
            .map(|x| (cube(0.5), at(x, 0.0, 0.0)))
            .to_vec(),
    );
    tick(&mut app);
    detach(&mut app, children[1]);
    tick(&mut app);
    assert_eq!(
        support::body_of(&mut app, root),
        None,
        "GATE broken: the root already has a body"
    );
    parent_root(&mut app, root);
    ticks(&mut app, AFTER);
    assert_one_failure(&app, children[1], root, DetachError::ParentGone, "bodiless");
    assert_eq!(rebuild_failures(&app), []);
    assert_eq!(body_count(&app), 0);
    support::assert_d5(&mut app);
}

#[test]
fn law_8_a_held_root_gets_no_shape_commit_after_its_constraints_go() {
    // A rebuild blocked by a weld is built but not committed; the root is then held and the weld
    // removed: the built geometry is not committed until the root loses its `ChildOf`.
    let mut app = compounds_support::app(1, false);
    let (root, children) = building(&mut app);
    let ball = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25).expect("valid sphere"),
            at(20.0, 3.0, 0.0),
        ))
        .id();
    let weld = FixedConstraintSettings::new(
        oxijolt::RVec3::new(20.0, 3.0, 0.0),
        oxijolt::Vec3::new(1.0, 0.0, 0.0),
        oxijolt::Vec3::new(0.0, 1.0, 0.0),
    );
    let joint = app
        .world_mut()
        .spawn(FixedJoint::new(root, ball, weld))
        .id();
    ticks(&mut app, 2);
    assert!(
        support::joint_of(&mut app, joint).is_some(),
        "GATE broken: no weld"
    );
    app.world_mut()
        .get_mut::<Transform>(children[0])
        .expect("a transform")
        .translation
        .x = -4.0;
    ticks(&mut app, 3);
    assert!(
        matches!(
            rebuild_failures(&app).as_slice(),
            [(parent, CompoundError::UsedByConstraint(_))] if *parent == root
        ),
        "GATE broken: the weld did not block the rebuild: {:?}",
        rebuild_failures(&app)
    );
    parent_root(&mut app, root);
    tick(&mut app);
    app.world_mut().despawn(joint);
    ticks(&mut app, 4);
    assert_eq!(collider_below(&mut app, 0.0, 0.0), Some(children[0]));
    assert_eq!(collider_below(&mut app, -4.0, 0.0), None);

    app.world_mut().entity_mut(root).remove::<ChildOf>();
    ticks(&mut app, 4);
    assert_eq!(collider_below(&mut app, -4.0, 0.0), Some(children[0]));
    support::assert_d5(&mut app);
}

#[test]
fn law_8_a_compound_child_that_gains_its_own_rigid_body_leaves_the_compound() {
    // A child that is not waiting: the root is rebuilt without it, and it gets no body (it has a
    // `ChildOf`).
    let mut app = compounds_support::app(WAIT, false);
    let (root, children) = building(&mut app);
    app.world_mut()
        .entity_mut(children[1])
        .insert(RigidBody::Static);
    ticks(&mut app, AFTER);
    assert_eq!(collider_below(&mut app, 4.0, 0.0), None);
    assert_eq!(collider_below(&mut app, 0.0, 0.0), Some(children[0]));
    assert_eq!(support::body_of(&mut app, children[1]), None);
    assert_eq!(body_count(&app), 1);
    assert!(
        support::collected::<BodyCreationFailed>(&app)
            .iter()
            .any(|f| f.entity == children[1] && f.error == BodyCreationError::NotRoot),
        "{:?}",
        support::collected::<BodyCreationFailed>(&app)
    );
    assert!(support::body_of(&mut app, root).is_some());
    support::assert_d5(&mut app);

    // The target of a waiting detach: one `NotCompoundChild`, and it gets no body.
    for before_edit in 1..=WAIT {
        let mut app = compounds_support::app(WAIT, false);
        let (root, children) = building(&mut app);
        detach(&mut app, children[1]);
        ticks(&mut app, before_edit);
        app.world_mut()
            .entity_mut(children[1])
            .insert(RigidBody::Static);
        ticks(&mut app, AFTER);
        let what = format!("RigidBody after {before_edit} tick(s)");
        assert_one_failure(
            &app,
            children[1],
            root,
            DetachError::NotCompoundChild(children[1]),
            &what,
        );
        assert_eq!(support::body_of(&mut app, children[1]), None, "{what}");
        assert_eq!(body_count(&app), 1, "{what}");
        assert_eq!(collider_below(&mut app, 4.0, 0.0), None, "{what}");
        support::assert_d5(&mut app);
    }
}
