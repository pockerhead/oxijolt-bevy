//! One outcome per leaf body request that waits under the creation budget: whatever changes while
//! it waits, the request ends with its body, one `BodyCreationFailed`, or one `RequestInvalidated`,
//! and a new request made by the change gets its own outcome. Edits of the pose, velocities,
//! motion type, body properties and `StableId` keep the request and are read when it is admitted.
//! Every scenario runs longer than the drain and ends with no record left
//! (`creation_deferred == false`) and a settled ownership report.

mod compounds_support;
mod hulls_support;
mod support;

use std::num::NonZeroU32;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use oxijolt::{MotionType, WorldSettings};
use oxijolt_bevy::{
    BodyCreationError, BodyCreationFailed, Friction, JoltEntities, JoltSettings, JoltWorld,
    LinearVelocity, RigidBody, StableId, ownership_report,
};

use compounds_support::{cube, extent};

/// Blockers with `StableId(1..=BLOCKERS)`, sorted before the target, one per `Prepare`.
const BLOCKERS: u64 = 4;

/// Ticks a scenario runs after its edit: longer than the drain.
const DRAIN: u32 = 2 * BLOCKERS as u32 + 4;

fn settings() -> JoltSettings {
    JoltSettings::new(WorldSettings::default().gravity(oxijolt::Vec3::ZERO))
        .with_creation_budget(NonZeroU32::MIN)
}

fn app(settings: JoltSettings) -> App {
    let mut app = support::app(settings);
    support::collect::<BodyCreationFailed>(&mut app);
    app
}

fn tick(app: &mut App) {
    support::update(app, 1, 1);
}

fn ticks(app: &mut App, n: u32) {
    for _ in 0..n {
        tick(app);
    }
}

fn deferred(app: &mut App, entity: Entity) -> bool {
    app.world_mut()
        .run_system_once(move |bodies: JoltEntities| bodies.creation_deferred(entity))
        .expect("JoltEntities is available")
}

fn failures(app: &App, entity: Entity) -> Vec<BodyCreationError> {
    support::collected::<BodyCreationFailed>(app)
        .iter()
        .filter(|failure| failure.entity == entity)
        .map(|failure| failure.error)
        .collect()
}

fn spawn_blockers(app: &mut App) -> Vec<Entity> {
    (1..=BLOCKERS)
        .map(|i| {
            app.world_mut()
                .spawn((
                    RigidBody::Dynamic,
                    cube(0.5),
                    Transform::from_xyz(3.0 * i as f32, 0.0, -10.0),
                    StableId(i),
                ))
                .id()
        })
        .collect()
}

/// An app with the blockers and a dynamic target cube at the origin, after the first `Prepare`:
/// one blocker created, the target deferred.
fn waiting() -> (App, Entity) {
    waiting_on(settings())
}

fn waiting_on(settings: JoltSettings) -> (App, Entity) {
    let mut app = app(settings);
    spawn_blockers(&mut app);
    let target = app
        .world_mut()
        .spawn((RigidBody::Dynamic, cube(0.5), Transform::IDENTITY))
        .id();
    tick(&mut app);
    assert!(
        deferred(&mut app, target),
        "GATE broken: the target does not wait"
    );
    (app, target)
}

/// Drains, then checks the target's failures, whether it has a body, that no record is left and
/// that ownership is settled.
fn assert_outcome(app: &mut App, target: Entity, expected: &[BodyCreationError], body: bool) {
    ticks(app, DRAIN);
    assert_eq!(failures(app, target), expected);
    assert_eq!(support::body_of(app, target).is_some(), body, "body");
    assert!(!deferred(app, target), "a record is left");
    assert_eq!(
        app.world()
            .resource::<oxijolt_bevy::JoltDiagnostics>()
            .deferred_body_creations(),
        0
    );
    let report = ownership_report(app.world_mut()).expect("GATE broken: no JoltWorld");
    assert!(report.is_settled(), "ownership: {report:?}");
}

#[test]
fn despawn_invalidates_once() {
    let (mut app, target) = waiting();
    app.world_mut().despawn(target);
    ticks(&mut app, DRAIN);
    assert_eq!(
        failures(&app, target),
        [BodyCreationError::RequestInvalidated]
    );
    assert!(!deferred(&mut app, target));
}

#[test]
fn rigid_body_removed_invalidates_once() {
    let (mut app, target) = waiting();
    app.world_mut().entity_mut(target).remove::<RigidBody>();
    assert_outcome(
        &mut app,
        target,
        &[BodyCreationError::RequestInvalidated],
        false,
    );
}

#[test]
fn rigid_body_readded_in_one_flush_invalidates_the_old_request() {
    let (mut app, target) = waiting();
    app.world_mut()
        .entity_mut(target)
        .remove::<RigidBody>()
        .insert(RigidBody::Dynamic);
    assert_outcome(
        &mut app,
        target,
        &[BodyCreationError::RequestInvalidated],
        true,
    );
}

#[test]
fn motion_type_edited_in_place_is_read_at_admission() {
    let (mut app, target) = waiting();
    *app.world_mut()
        .get_mut::<RigidBody>(target)
        .expect("GATE broken") = RigidBody::Static;
    assert_outcome(&mut app, target, &[], true);
    let id = support::body_of(&mut app, target).expect("created");
    let motion = app
        .world()
        .resource::<JoltWorld>()
        .body(id)
        .expect("live")
        .motion_type();
    assert_eq!(motion, MotionType::Static);
}

#[test]
fn collider_replaced_invalidates_then_creates_the_new_shape() {
    let (mut app, target) = waiting();
    app.world_mut().entity_mut(target).insert(cube(2.0));
    assert_outcome(
        &mut app,
        target,
        &[BodyCreationError::RequestInvalidated],
        true,
    );
    let top = extent(&mut app, [0.0; 3], Vec3::Y).expect("a hit");
    assert!((top - 2.0).abs() < 1e-3, "the new shape: {top}");
}

#[test]
fn collider_removed_invalidates_once() {
    let (mut app, target) = waiting();
    app.world_mut()
        .entity_mut(target)
        .remove::<oxijolt_bevy::Collider>();
    assert_outcome(
        &mut app,
        target,
        &[BodyCreationError::RequestInvalidated],
        false,
    );
}

#[test]
fn becoming_a_latent_compound_root_invalidates_in_that_prepare() {
    // Default latency, no InlineCompoundBuilds: the root's body comes in a later Prepare.
    let (mut app, target) = waiting();
    app.world_mut().spawn((
        cube(0.2),
        Transform::from_xyz(0.0, 0.0, 2.0),
        ChildOf(target),
    ));
    tick(&mut app);
    assert_eq!(
        failures(&app, target),
        [BodyCreationError::RequestInvalidated],
        "in the Prepare where the root appears"
    );
    assert!(!deferred(&mut app, target), "the record ends there");
    assert_outcome(
        &mut app,
        target,
        &[BodyCreationError::RequestInvalidated],
        true,
    );
}

#[test]
fn child_of_added_fails_once_with_not_root() {
    let (mut app, target) = waiting();
    let parent = app.world_mut().spawn(Transform::IDENTITY).id();
    app.world_mut().entity_mut(target).insert(ChildOf(parent));
    assert_outcome(&mut app, target, &[BodyCreationError::NotRoot], false);
}

#[test]
fn transform_removed_fails_once_with_missing_components() {
    let (mut app, target) = waiting();
    app.world_mut().entity_mut(target).remove::<Transform>();
    assert_outcome(
        &mut app,
        target,
        &[BodyCreationError::MissingComponents {
            transform: true,
            linear_velocity: false,
            angular_velocity: false,
        }],
        false,
    );
}

#[test]
fn kept_edits_commit_with_the_new_values() {
    let (mut app, target) = waiting();
    // StableId(0) sorts before every blocker: admitted at the next Prepare.
    app.world_mut().entity_mut(target).insert((
        Transform::from_xyz(0.0, 0.0, 50.0),
        LinearVelocity(Vec3::new(0.0, 1.0, 0.0)),
        Friction(0.9),
        StableId(0),
    ));
    tick(&mut app);
    let id = support::body_of(&mut app, target).expect("admitted first by its new StableId");
    let jolt = app.world().resource::<JoltWorld>();
    let body = jolt.body(id).expect("live");
    let (p, v) = (body.position(), body.linear_velocity());
    assert_eq!(body.friction(), 0.9);
    assert!(
        (p.z - 50.0).abs() < 1e-6 && p.y > 0.0 && p.y < 0.1,
        "pose {p:?}"
    );
    assert!(v.y > 0.9, "velocity {v:?}");
    assert_outcome(&mut app, target, &[], true);
}

#[test]
fn inputs_returning_to_a_failed_signature_fail_again_once() {
    let mut app = app(settings());
    let zero = Transform::IDENTITY.with_scale(Vec3::ZERO);
    let target = app
        .world_mut()
        .spawn((RigidBody::Dynamic, cube(0.5), zero))
        .id();
    tick(&mut app);
    let first = failures(&app, target);
    assert!(
        matches!(first[..], [BodyCreationError::InvalidScale { .. }]),
        "GATE broken: {first:?}"
    );
    spawn_blockers(&mut app);
    app.world_mut()
        .entity_mut(target)
        .insert(Transform::IDENTITY);
    tick(&mut app);
    assert!(
        deferred(&mut app, target),
        "GATE broken: the fixed request does not wait"
    );
    app.world_mut().entity_mut(target).insert(zero);
    ticks(&mut app, DRAIN);
    let all = failures(&app, target);
    assert!(
        matches!(
            all[..],
            [
                BodyCreationError::InvalidScale { .. },
                BodyCreationError::InvalidScale { .. }
            ]
        ),
        "{all:?}"
    );
    assert!(!deferred(&mut app, target), "stuck deferred");
    assert!(support::body_of(&mut app, target).is_none());
}

#[test]
fn hull_wait_moved_to_the_budget_then_despawned_invalidates_once() {
    const LATENCY: u32 = 3;
    let mut app = app(hulls_support::settings(LATENCY).with_creation_budget(NonZeroU32::MIN));
    let hull = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            hulls_support::hull(14, 0.25),
            Transform::IDENTITY,
        ))
        .id();
    // Twice the blockers: some still wait when the hull is ready.
    for i in 1..=2 * BLOCKERS {
        app.world_mut().spawn((
            RigidBody::Dynamic,
            cube(0.5),
            Transform::from_xyz(3.0 * i as f32, 0.0, -10.0),
            StableId(i),
        ));
    }
    tick(&mut app);
    assert!(
        !deferred(&mut app, hull),
        "GATE broken: a hull wait is no deferral"
    );
    let mut moved = false;
    for _ in 0..2 * LATENCY {
        tick(&mut app);
        if deferred(&mut app, hull) {
            moved = true;
            break;
        }
    }
    assert!(
        moved,
        "GATE broken: the hull request never waited under the budget"
    );
    assert!(support::body_of(&mut app, hull).is_none(), "GATE broken");
    app.world_mut().despawn(hull);
    ticks(&mut app, DRAIN);
    assert_eq!(
        failures(&app, hull),
        [BodyCreationError::RequestInvalidated]
    );
    assert!(!deferred(&mut app, hull));
    let report = ownership_report(app.world_mut()).expect("GATE broken: no JoltWorld");
    assert!(report.is_settled(), "ownership: {report:?}");
}

#[cfg(feature = "character")]
fn world(app: &App) -> &JoltWorld {
    app.world().resource::<JoltWorld>()
}

#[cfg(feature = "character")]
#[test]
fn a_character_gaining_a_rigid_body_waits_for_one_body() {
    use oxijolt_bevy::CharacterController;

    let mut app = app(settings());
    let entity = app
        .world_mut()
        .spawn((
            CharacterController::default(),
            oxijolt_bevy::Collider::capsule(0.5, 0.3).expect("valid capsule"),
            Transform::IDENTITY,
        ))
        .id();
    tick(&mut app);
    assert_eq!(world(&app).character_count(), 1, "GATE broken");
    spawn_blockers(&mut app);
    app.world_mut()
        .entity_mut(entity)
        .insert(RigidBody::Dynamic);
    tick(&mut app);
    assert_eq!(
        world(&app).character_count(),
        0,
        "the character goes at once"
    );
    assert!(
        deferred(&mut app, entity),
        "GATE broken: the body does not wait"
    );
    ticks(&mut app, DRAIN);
    assert!(support::body_of(&mut app, entity).is_some());
    assert!(!deferred(&mut app, entity));
    assert_eq!(failures(&app, entity), []);
    assert_eq!(
        world(&app).body_count(),
        BLOCKERS as u32 + 1,
        "the blockers and exactly one body for the entity"
    );
    let report = ownership_report(app.world_mut()).expect("GATE broken: no JoltWorld");
    assert!(report.is_settled(), "ownership: {report:?}");
}
