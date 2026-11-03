//! One outcome per leaf body request that waits for its convex hull: whatever changes while the
//! hull cooks, the request ends with its body or exactly one `BodyCreationFailed`, and a new
//! request made by the change gets its own outcome. Edits of the pose, velocity, motion type,
//! `StableId` and `Mass` keep the request. Hull children of a compound follow the compound
//! rule: one publication or one rebuild failure per parent revision, superseded builds stale.

mod hulls_support;
mod support;

use bevy::prelude::*;
use oxijolt_bevy::{
    BodyCreationError, Collider, CompoundRebuildFailed, LinearVelocity, Mass, RigidBody, StableId,
};

use hulls_support::{app, assert_settled, creation_step, failures, hull, step, tick, ticks};

const LATENCY: u32 = 3;

/// What a scenario must end with.
#[derive(Debug, PartialEq)]
enum Outcome {
    /// The waiting request commits at its first sight + latency; no failure.
    Kept,
    /// The waiting request ends with one `RequestInvalidated`; afterwards the entity has a body
    /// (a new request committed) or not.
    Invalidated { body: bool },
    /// The waiting request ends with this one failure and no body.
    Failed(BodyCreationError),
}

/// Spawns a dynamic hull body, lets one `Prepare` accept its request, applies `edit` between two
/// ticks, drains, and checks the outcome and the ownership contract.
fn scenario(name: &str, outcome: Outcome, edit: impl FnOnce(&mut App, Entity, &Collider)) {
    let mut app = app(LATENCY);
    tick(&mut app);
    let shape = hull(14, 0.25);
    let entity = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            shape.clone(),
            Transform::from_xyz(0.0, 0.0, 0.0),
        ))
        .id();
    let first_sight = step(&app);
    tick(&mut app);
    assert_eq!(
        support::body_of(&mut app, entity),
        None,
        "GATE broken: {name}: no wait"
    );
    edit(&mut app, entity, &shape);
    let created = creation_step(&mut app, entity, 3 * LATENCY);
    ticks(&mut app, 2);
    let failures = failures(&app, entity);
    match outcome {
        Outcome::Kept => {
            assert_eq!(failures, vec![], "{name}");
            assert_eq!(
                created,
                Some(first_sight + u64::from(LATENCY)),
                "{name}: created by the waiting request"
            );
        }
        Outcome::Invalidated { body } => {
            assert_eq!(
                failures,
                vec![BodyCreationError::RequestInvalidated],
                "{name}"
            );
            let alive = app.world().get_entity(entity).is_ok();
            let has_body = alive && support::body_of(&mut app, entity).is_some();
            assert_eq!(has_body, body, "{name}: the new request's body");
        }
        Outcome::Failed(error) => {
            assert_eq!(failures, vec![error], "{name}");
            assert_eq!(support::body_of(&mut app, entity), None, "{name}");
        }
    }
    assert_settled(&mut app);
}

#[test]
fn law_hulls_despawn_while_cooking_invalidates_once() {
    scenario(
        "despawn",
        Outcome::Invalidated { body: false },
        |app, entity, _| {
            app.world_mut().entity_mut(entity).despawn();
        },
    );
}

#[test]
fn law_hulls_replaced_collider_invalidates_once() {
    scenario(
        "another hull",
        Outcome::Invalidated { body: true },
        |app, entity, _| {
            app.world_mut().entity_mut(entity).insert(hull(10, 1.0));
        },
    );
    scenario(
        "a primitive",
        Outcome::Invalidated { body: true },
        |app, entity, _| {
            let ball = Collider::sphere(0.5).expect("a ball");
            app.world_mut().entity_mut(entity).insert(ball);
        },
    );
    scenario(
        "a clone of the same hull",
        Outcome::Invalidated { body: true },
        |app, entity, shape| {
            app.world_mut().entity_mut(entity).insert(shape.clone());
        },
    );
    scenario(
        "Collider removed and added again between two ticks",
        Outcome::Invalidated { body: true },
        |app, entity, shape| {
            app.world_mut().entity_mut(entity).remove::<Collider>();
            app.world_mut().entity_mut(entity).insert(shape.clone());
        },
    );
    scenario(
        "Collider removed",
        Outcome::Invalidated { body: false },
        |app, entity, _| {
            app.world_mut().entity_mut(entity).remove::<Collider>();
        },
    );
}

#[test]
fn law_hulls_rigid_body_removed_and_added_invalidates_once() {
    scenario(
        "RigidBody removed and added again between two ticks",
        Outcome::Invalidated { body: true },
        |app, entity, _| {
            app.world_mut().entity_mut(entity).remove::<RigidBody>();
            app.world_mut()
                .entity_mut(entity)
                .insert(RigidBody::Dynamic);
        },
    );
    scenario(
        "RigidBody removed",
        Outcome::Invalidated { body: false },
        |app, entity, _| {
            app.world_mut().entity_mut(entity).remove::<RigidBody>();
        },
    );
}

#[test]
fn law_hulls_gaining_children_invalidates_once() {
    scenario(
        "becomes a compound root",
        Outcome::Invalidated { body: true },
        |app, entity, _| {
            let cube = Collider::cuboid(Vec3::splat(0.25)).expect("a cube");
            app.world_mut()
                .spawn((cube, Transform::from_xyz(2.0, 0.0, 0.0), ChildOf(entity)));
        },
    );
}

#[test]
fn law_hulls_rejected_inputs_end_the_request_once() {
    scenario(
        "ChildOf added",
        Outcome::Failed(BodyCreationError::NotRoot),
        |app, entity, _| {
            let ground = Collider::cuboid(Vec3::splat(1.0)).expect("a cube");
            let parent = app
                .world_mut()
                .spawn((
                    RigidBody::Static,
                    ground,
                    Transform::from_xyz(0.0, -10.0, 0.0),
                ))
                .id();
            app.world_mut().entity_mut(entity).insert(ChildOf(parent));
        },
    );
    scenario(
        "Transform removed",
        Outcome::Failed(BodyCreationError::MissingComponents {
            transform: true,
            linear_velocity: false,
            angular_velocity: false,
        }),
        |app, entity, _| {
            app.world_mut().entity_mut(entity).remove::<Transform>();
        },
    );
    scenario(
        "LinearVelocity removed",
        Outcome::Failed(BodyCreationError::MissingComponents {
            transform: false,
            linear_velocity: true,
            angular_velocity: false,
        }),
        |app, entity, _| {
            app.world_mut()
                .entity_mut(entity)
                .remove::<LinearVelocity>();
        },
    );
}

#[test]
fn law_hulls_edits_while_cooking_keep_the_request() {
    scenario("pose", Outcome::Kept, |app, entity, _| {
        app.world_mut()
            .entity_mut(entity)
            .insert(Transform::from_xyz(1.0, 2.0, 3.0));
    });
    scenario("velocity", Outcome::Kept, |app, entity, _| {
        app.world_mut()
            .entity_mut(entity)
            .insert(LinearVelocity(Vec3::X));
    });
    scenario("motion type", Outcome::Kept, |app, entity, _| {
        app.world_mut()
            .entity_mut(entity)
            .insert(RigidBody::Kinematic);
    });
    scenario("StableId", Outcome::Kept, |app, entity, _| {
        app.world_mut().entity_mut(entity).insert(StableId(7));
    });
    scenario("Mass", Outcome::Kept, |app, entity, _| {
        app.world_mut().entity_mut(entity).insert(Mass(3.0));
    });
}

#[test]
fn law_hulls_a_rejected_value_restored_while_waiting_still_ends_the_request() {
    // A request made after a rejection: its inputs return to the rejected ones while it waits.
    let mut app = app(LATENCY);
    tick(&mut app);
    let entity = app
        .world_mut()
        .spawn((RigidBody::Dynamic, hull(12, 0.7)))
        .id();
    app.world_mut().entity_mut(entity).remove::<Transform>();
    tick(&mut app);
    let missing = BodyCreationError::MissingComponents {
        transform: true,
        linear_velocity: false,
        angular_velocity: false,
    };
    assert_eq!(
        failures(&app, entity),
        vec![missing],
        "GATE broken: no first rejection"
    );
    app.world_mut()
        .entity_mut(entity)
        .insert(Transform::IDENTITY);
    tick(&mut app);
    app.world_mut().entity_mut(entity).remove::<Transform>();
    ticks(&mut app, 3 * LATENCY);
    assert_eq!(
        failures(&app, entity),
        vec![missing, missing],
        "the waiting request ends with its own failure"
    );
    assert_settled(&mut app);
}

#[test]
fn law_hulls_two_consumers_one_invalidated_one_committed() {
    let mut app = app(LATENCY);
    tick(&mut app);
    let shape = hull(18, 0.1);
    let kept = app
        .world_mut()
        .spawn((RigidBody::Dynamic, shape.clone()))
        .id();
    let dropped = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            shape,
            Transform::from_xyz(4.0, 0.0, 0.0),
        ))
        .id();
    let first_sight = step(&app);
    tick(&mut app);
    app.world_mut().entity_mut(dropped).despawn();
    assert_eq!(
        creation_step(&mut app, kept, 3 * LATENCY),
        Some(first_sight + u64::from(LATENCY))
    );
    ticks(&mut app, 2);
    assert_eq!(
        failures(&app, dropped),
        vec![BodyCreationError::RequestInvalidated]
    );
    assert_eq!(failures(&app, kept), vec![]);
    assert_settled(&mut app);
}

/// Compound publications, rebuild failures and stale builds so far.
fn compound_outcomes(app: &App) -> (u64, usize, u64) {
    let diagnostics = hulls_support::diagnostics(app);
    (
        diagnostics.compound_rebuilds(),
        support::collected::<CompoundRebuildFailed>(app).len(),
        diagnostics.stale_compound_builds(),
    )
}

#[test]
fn law_hulls_compound_child_edits_while_cooking_end_once_per_revision() {
    let mut app = app(LATENCY);
    support::collect::<CompoundRebuildFailed>(&mut app);
    let root = app
        .world_mut()
        .spawn((RigidBody::Static, Transform::from_xyz(0.0, 0.0, 0.0)))
        .id();
    app.world_mut()
        .spawn((hull(12, 0.0), Transform::default(), ChildOf(root)));
    creation_step(&mut app, root, 3 * LATENCY).expect("the compound body");
    let coplanar = || {
        let plane: Vec<Vec3> = (0..9)
            .map(|i| Vec3::new((i % 3) as f32, 0.5, (i / 3) as f32))
            .collect();
        Collider::convex_hull(plane).expect("the cheap checks pass")
    };
    let wait = |app: &mut App| ticks(app, 2 * LATENCY);
    let delta = |app: &App, before: (u64, usize, u64)| {
        let now = compound_outcomes(app);
        (now.0 - before.0, now.1 - before.1, now.2 - before.2)
    };

    // A hull child added, then replaced by another hull while the first build cooks: one
    // publication for the newest revision, the superseded build counted stale.
    let before = compound_outcomes(&app);
    let child = app
        .world_mut()
        .spawn((
            hull(16, 0.5),
            Transform::from_xyz(3.0, 0.0, 0.0),
            ChildOf(root),
        ))
        .id();
    tick(&mut app);
    app.world_mut().entity_mut(child).insert(hull(18, 1.5));
    wait(&mut app);
    assert_eq!(delta(&app, before), (1, 0, 1), "added, then replaced");

    // A failing hull child despawned while its build cooks: the geometry is the published one
    // again, so nothing is published or reported; the build is stale.
    let before = compound_outcomes(&app);
    let failing = app
        .world_mut()
        .spawn((
            coplanar(),
            Transform::from_xyz(-3.0, 0.0, 0.0),
            ChildOf(root),
        ))
        .id();
    tick(&mut app);
    app.world_mut().despawn(failing);
    wait(&mut app);
    assert_eq!(delta(&app, before), (0, 0, 1), "added, then despawned");

    // A failing hull child left to cook: one failure. Then replaced by a valid hull, and again
    // while that build cooks: one publication.
    let before = compound_outcomes(&app);
    let failing = app
        .world_mut()
        .spawn((
            coplanar(),
            Transform::from_xyz(-3.0, 0.0, 0.0),
            ChildOf(root),
        ))
        .id();
    wait(&mut app);
    assert_eq!(delta(&app, before), (0, 1, 0), "a failing child");
    let before = compound_outcomes(&app);
    app.world_mut().entity_mut(failing).insert(hull(9, 2.5));
    tick(&mut app);
    app.world_mut().entity_mut(failing).insert(hull(11, 3.5));
    wait(&mut app);
    assert_eq!(delta(&app, before), (1, 0, 1), "replaced twice");
    assert_settled(&mut app);
}
