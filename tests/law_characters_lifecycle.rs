//! Characters, lifecycle: creation from the controller, the collider and the `Transform` at the
//! first `Prepare`, every creation failure typed and reported once per inputs, the body winning
//! over a character, removal by component removal and despawn at the next executed `Prepare`,
//! clones, duplicate stable identities, and the exclusion of characters from compounds.

#![cfg(feature = "character")]

mod support;

use std::error::Error;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{
    CharacterError, CharacterId, GroundState, ObjectLayer, QueryError, QueryFilter, RVec3, RayCast,
    Real, WorldSettings,
};
use oxijolt_bevy::{
    CharacterController, CharacterCreationError, CharacterCreationFailed, CharacterFilter,
    CharacterInputError, CharacterInputRejected, CharacterStatus, Collider, InlineCompoundBuilds,
    JoltDiagnostics, JoltEntities, JoltPlugin, JoltSettings, JoltWorld, RigidBody, StableId,
    ownership_report,
};
use support::{body_of, collect, collected, update};

type TestResult = Result<(), Box<dyn Error>>;

const HALF_HEIGHT: f32 = 0.5;
const RADIUS: f32 = 0.3;

/// A capsule character with its position at its feet.
fn controller() -> CharacterController {
    CharacterController::default().with_shape_offset(Vec3::new(0.0, HALF_HEIGHT + RADIUS, 0.0))
}

fn capsule() -> Collider {
    Collider::capsule(HALF_HEIGHT, RADIUS).expect("valid capsule")
}

fn character_at(x: f32) -> (CharacterController, Collider, Transform) {
    (controller(), capsule(), Transform::from_xyz(x, 0.0, 0.0))
}

/// An app with the character messages collected and a ground slab whose top is at y = 0.
fn scene(settings: JoltSettings) -> (App, Entity) {
    let mut app = support::app(settings);
    collect::<CharacterCreationFailed>(&mut app);
    collect::<CharacterInputRejected>(&mut app);
    let ground = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(20.0, 0.5, 20.0)).expect("valid box"),
            Transform::from_xyz(0.0, -0.5, 0.0),
        ))
        .id();
    (app, ground)
}

fn tick(app: &mut App) {
    update(app, 1, 1);
}

fn character_of(app: &mut App, entity: Entity) -> Option<CharacterId> {
    app.world_mut()
        .run_system_once(move |entities: JoltEntities| entities.character_of(entity))
        .expect("JoltEntities is available")
}

fn entity_of_character(app: &mut App, id: CharacterId) -> Option<Entity> {
    app.world_mut()
        .run_system_once(move |entities: JoltEntities| entities.entity_of_character(id))
        .expect("JoltEntities is available")
}

fn native_characters(app: &App) -> u32 {
    app.world().resource::<JoltWorld>().character_count()
}

fn failures(app: &App) -> Vec<(Entity, CharacterCreationError)> {
    collected::<CharacterCreationFailed>(app)
        .iter()
        .map(|m| (m.entity, m.error))
        .collect()
}

fn consistent(app: &mut App) -> bool {
    ownership_report(app.world_mut())
        .expect("GATE broken: no JoltWorld")
        .is_consistent()
}

fn settled(app: &mut App) -> bool {
    ownership_report(app.world_mut())
        .expect("GATE broken: no JoltWorld")
        .is_settled()
}

#[test]
fn a_character_stands_on_the_ground_after_its_first_tick() -> TestResult {
    let (mut app, ground) = scene(JoltSettings::default());
    let entity = app.world_mut().spawn(character_at(0.0)).id();
    tick(&mut app);
    let id = character_of(&mut app, entity).ok_or("no character")?;
    assert_eq!(entity_of_character(&mut app, id), Some(entity));
    assert_eq!(native_characters(&app), 1);
    let status = app
        .world()
        .get::<CharacterStatus>(entity)
        .ok_or("no status")?;
    assert_eq!(status.character(), Some(id));
    assert_eq!(status.ground_state(), GroundState::OnGround);
    let under = status.ground().ok_or("no ground")?;
    assert_eq!(
        (under.entity, under.collider, under.layer),
        (Some(ground), Some(ground), Some(ObjectLayer::NON_MOVING))
    );
    assert!(failures(&app).is_empty());
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn every_creation_error_is_typed() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let missing_collider = app
        .world_mut()
        .spawn((controller(), Transform::default()))
        .id();
    let hull = Collider::convex_hull(vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z])?;
    let unsupported_collider = app
        .world_mut()
        .spawn((controller(), hull, Transform::from_xyz(3.0, 0.0, 0.0)))
        .id();
    let scale = Vec3::new(1.0, 2.0, 1.0);
    let unsupported_scale = app
        .world_mut()
        .spawn((
            controller(),
            capsule(),
            Transform::from_xyz(6.0, 0.0, 0.0).with_scale(scale),
        ))
        .id();
    let parent = app.world_mut().spawn(Transform::default()).id();
    let not_root = app
        .world_mut()
        .spawn((character_at(9.0), ChildOf(parent)))
        .id();
    let has_rigid_body = app
        .world_mut()
        .spawn((character_at(12.0), RigidBody::Kinematic))
        .id();
    let missing_transform = app.world_mut().spawn(character_at(15.0)).id();
    app.world_mut()
        .entity_mut(missing_transform)
        .remove::<Transform>();
    let invalid = app
        .world_mut()
        .spawn((
            controller().with_mass(-1.0),
            capsule(),
            Transform::from_xyz(-3.0, 0.0, 0.0),
        ))
        .id();
    tick(&mut app);

    let mut got = failures(&app);
    got.sort_by_key(|(entity, _)| *entity);
    let mut want = vec![
        (missing_collider, CharacterCreationError::MissingCollider),
        (
            unsupported_collider,
            CharacterCreationError::UnsupportedCollider,
        ),
        (
            unsupported_scale,
            CharacterCreationError::UnsupportedScale(scale),
        ),
        (not_root, CharacterCreationError::NotRoot),
        (has_rigid_body, CharacterCreationError::HasRigidBody),
        (missing_transform, CharacterCreationError::MissingTransform),
    ];
    want.sort_by_key(|(entity, _)| *entity);
    let native: Vec<_> = got
        .iter()
        .filter(|(entity, _)| *entity == invalid)
        .copied()
        .collect();
    got.retain(|(entity, _)| *entity != invalid);
    assert_eq!(got, want);
    assert!(
        matches!(
            native.as_slice(),
            [(
                _,
                CharacterCreationError::Native(CharacterError::InvalidValue(_))
            )]
        ),
        "{native:?}"
    );
    assert_eq!(native_characters(&app), 0);
    assert!(body_of(&mut app, has_rigid_body).is_some(), "the body wins");
    assert!(consistent(&mut app));
    Ok(())
}

#[test]
fn a_full_world_refuses_the_inner_body() -> TestResult {
    let (mut app, _) = scene(JoltSettings::new(WorldSettings::default().max_bodies(1)));
    let entity = app
        .world_mut()
        .spawn((
            controller().with_inner_body(Some(ObjectLayer::MOVING)),
            capsule(),
            Transform::default(),
        ))
        .id();
    tick(&mut app);
    assert_eq!(
        failures(&app),
        [(
            entity,
            CharacterCreationError::Native(CharacterError::TooManyBodies)
        )]
    );
    assert_eq!(native_characters(&app), 0);
    Ok(())
}

#[test]
fn a_component_added_before_the_plugin_has_no_spawn_order() -> TestResult {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins);
    let entity = app.world_mut().spawn(character_at(0.0)).id();
    app.add_plugins(JoltPlugin::new(JoltSettings::default())?)
        .insert_resource(Time::<Fixed>::from_hz(support::HZ))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    collect::<CharacterCreationFailed>(&mut app);
    app.update();
    app.update();
    assert_eq!(
        failures(&app),
        [(entity, CharacterCreationError::MissingSpawnOrder)]
    );
    Ok(())
}

#[test]
fn a_failure_is_reported_once_per_inputs_and_retried_after_a_change() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = app
        .world_mut()
        .spawn((controller().with_mass(-1.0), Transform::default()))
        .id();
    for _ in 0..3 {
        tick(&mut app);
    }
    assert_eq!(
        failures(&app),
        [(entity, CharacterCreationError::MissingCollider)]
    );
    app.world_mut().entity_mut(entity).insert(capsule());
    for _ in 0..3 {
        tick(&mut app);
    }
    assert_eq!(failures(&app).len(), 2, "{:?}", failures(&app));
    assert!(matches!(
        failures(&app)[1],
        (
            _,
            CharacterCreationError::Native(CharacterError::InvalidValue(_))
        )
    ));
    app.world_mut()
        .entity_mut(entity)
        .insert(controller().with_mass(-2.0));
    tick(&mut app);
    assert_eq!(failures(&app).len(), 3, "a new value is a new failure");
    app.world_mut().entity_mut(entity).insert(controller());
    tick(&mut app);
    assert_eq!(failures(&app).len(), 3);
    assert!(
        character_of(&mut app, entity).is_some(),
        "retried and created"
    );
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn a_rigid_body_wins_until_it_is_removed() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = app
        .world_mut()
        .spawn((character_at(0.0), RigidBody::Dynamic))
        .id();
    for _ in 0..3 {
        tick(&mut app);
    }
    assert_eq!(
        failures(&app),
        [(entity, CharacterCreationError::HasRigidBody)]
    );
    assert!(body_of(&mut app, entity).is_some());
    assert_eq!(native_characters(&app), 0);

    app.world_mut().entity_mut(entity).remove::<RigidBody>();
    tick(&mut app);
    assert!(body_of(&mut app, entity).is_none());
    assert!(character_of(&mut app, entity).is_some());
    assert_eq!(native_characters(&app), 1);
    assert_eq!(failures(&app).len(), 1);
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn a_rigid_body_added_to_a_live_character_replaces_it() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = app.world_mut().spawn(character_at(0.0)).id();
    tick(&mut app);
    assert!(character_of(&mut app, entity).is_some(), "GATE broken");
    app.world_mut()
        .entity_mut(entity)
        .insert(RigidBody::Dynamic);
    tick(&mut app);
    assert_eq!(native_characters(&app), 0);
    assert_eq!(
        failures(&app),
        [(entity, CharacterCreationError::HasRigidBody)]
    );
    assert!(body_of(&mut app, entity).is_some());
    tick(&mut app);
    assert_eq!(failures(&app).len(), 1, "reported once");
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn removing_the_controller_removes_the_character_and_leaves_the_collider_inert() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = app.world_mut().spawn(character_at(0.0)).id();
    tick(&mut app);
    let bodies = app.world().resource::<JoltWorld>().body_count();
    app.world_mut()
        .entity_mut(entity)
        .remove::<CharacterController>();
    assert!(character_of(&mut app, entity).is_none(), "hidden at once");
    assert!(consistent(&mut app));
    tick(&mut app);
    assert_eq!(native_characters(&app), 0);
    assert!(body_of(&mut app, entity).is_none());
    assert_eq!(app.world().resource::<JoltWorld>().body_count(), bodies);
    assert!(app.world().get::<Collider>(entity).is_some());
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn the_status_resets_when_the_controller_goes_or_a_rigid_body_replaces_it() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let removed = app.world_mut().spawn(character_at(0.0)).id();
    let replaced = app.world_mut().spawn(character_at(3.0)).id();
    tick(&mut app);
    for entity in [removed, replaced] {
        let status = app
            .world()
            .get::<CharacterStatus>(entity)
            .ok_or("no status")?;
        assert!(
            status.character().is_some() && status.ground().is_some(),
            "GATE broken: {entity} has no live status: {status:?}"
        );
    }
    app.world_mut()
        .entity_mut(removed)
        .remove::<CharacterController>();
    app.world_mut()
        .entity_mut(replaced)
        .insert(RigidBody::Dynamic);
    tick(&mut app);
    assert_eq!(native_characters(&app), 0, "GATE broken");
    for entity in [removed, replaced] {
        assert_eq!(
            app.world().get::<CharacterStatus>(entity),
            Some(&CharacterStatus::default()),
            "{entity}: the status of a removed character"
        );
    }
    assert!(settled(&mut app));
    Ok(())
}

fn set_virtual_paused(app: &mut App, paused: bool) {
    let mut time = app.world_mut().resource_mut::<Time<Virtual>>();
    if paused {
        time.pause();
    } else {
        time.unpause();
    }
}

#[test]
fn despawn_removes_the_character_at_the_next_executed_prepare() -> TestResult {
    for inner in [None, Some(ObjectLayer::MOVING)] {
        let (mut app, _) = scene(JoltSettings::default());
        let entity = app
            .world_mut()
            .spawn((
                controller().with_inner_body(inner),
                capsule(),
                Transform::default(),
            ))
            .id();
        tick(&mut app);
        let bodies = app.world().resource::<JoltWorld>().body_count();
        assert_eq!(bodies, 1 + u32::from(inner.is_some()), "GATE broken");
        let id = character_of(&mut app, entity).ok_or("GATE broken")?;

        set_virtual_paused(&mut app, true);
        app.world_mut().despawn(entity);
        assert_eq!(entity_of_character(&mut app, id), None);
        for _ in 0..3 {
            update(&mut app, 1, 0);
        }
        assert_eq!(native_characters(&app), 1, "{inner:?}: waits for a Prepare");
        assert!(consistent(&mut app));
        assert!(!settled(&mut app));
        set_virtual_paused(&mut app, false);
        tick(&mut app);
        assert_eq!(native_characters(&app), 0, "{inner:?}");
        assert_eq!(app.world().resource::<JoltWorld>().body_count(), 1);
        assert!(settled(&mut app), "{inner:?}");
    }
    Ok(())
}

#[test]
fn a_controller_added_again_makes_a_new_character() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = app.world_mut().spawn(character_at(0.0)).id();
    tick(&mut app);
    let first = character_of(&mut app, entity).ok_or("GATE broken")?;
    app.world_mut()
        .entity_mut(entity)
        .remove::<CharacterController>()
        .insert(controller());
    tick(&mut app);
    let second = character_of(&mut app, entity).ok_or("no new character")?;
    assert_ne!(first, second);
    assert_eq!(native_characters(&app), 1);
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn a_clone_gets_a_character_of_its_own() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = app.world_mut().spawn(character_at(0.0)).id();
    tick(&mut app);
    let original = character_of(&mut app, entity).ok_or("GATE broken")?;
    let clone = app.world_mut().entity_mut(entity).clone_and_spawn();
    app.world_mut()
        .entity_mut(clone)
        .insert(Transform::from_xyz(3.0, 0.0, 0.0));
    assert!(character_of(&mut app, clone).is_none());
    assert!(consistent(&mut app));
    tick(&mut app);
    let copy = character_of(&mut app, clone).ok_or("the clone has no character")?;
    assert_ne!(original, copy);
    assert_eq!(character_of(&mut app, entity), Some(original));
    assert_eq!(native_characters(&app), 2);
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn shared_stable_ids_are_reported() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let first = app.world_mut().spawn((character_at(0.0), StableId(5))).id();
    let second = app.world_mut().spawn((character_at(3.0), StableId(5))).id();
    tick(&mut app);
    let duplicates = app
        .world()
        .resource::<JoltDiagnostics>()
        .duplicate_character_stable_ids()
        .to_vec();
    assert_eq!(duplicates, [(StableId(5), vec![first, second])]);
    assert_eq!(native_characters(&app), 2);
    Ok(())
}

#[test]
fn an_unknown_filter_layer_at_creation_keeps_the_character_and_is_reported_once() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let layer = ObjectLayer::new(9);
    let entity = app
        .world_mut()
        .spawn((
            character_at(0.0),
            CharacterFilter::default().with_layers([layer]),
        ))
        .id();
    tick(&mut app);
    assert!(character_of(&mut app, entity).is_some());
    let rejected: Vec<_> = collected::<CharacterInputRejected>(&app)
        .iter()
        .map(|m| (m.entity, m.error))
        .collect();
    assert_eq!(
        rejected,
        [(
            entity,
            CharacterInputError::Update(CharacterError::Query(QueryError::UnknownObjectLayer(
                layer
            )))
        )]
    );
    assert!(failures(&app).is_empty());
    Ok(())
}

/// A static compound root at the origin (a unit cube) with inline builds.
fn compound_root(app: &mut App) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::splat(0.5)).expect("valid box"),
            Transform::default(),
            InlineCompoundBuilds,
        ))
        .id()
}

/// The entity whose body a ray straight down through `(x, 0)` hits first.
fn body_below(app: &mut App, x: f32) -> Option<Entity> {
    let ray = RayCast::new(
        RVec3::new(Real::from(x), 10.0, 0.0),
        oxijolt::Vec3::new(0.0, -20.0, 0.0),
    );
    let hit = app
        .world()
        .resource::<JoltWorld>()
        .cast_ray(&ray, &QueryFilter::new())
        .ok()??;
    app.world_mut()
        .run_system_once(move |entities: JoltEntities| entities.entity_of(hit.body))
        .expect("JoltEntities is available")
}

#[test]
fn a_character_child_of_a_body_root_is_not_root_and_no_member() -> TestResult {
    let mut app = support::app(JoltSettings::default());
    collect::<CharacterCreationFailed>(&mut app);
    let root = compound_root(&mut app);
    let child = app
        .world_mut()
        .spawn((
            controller(),
            capsule(),
            Transform::from_xyz(3.0, 0.0, 0.0),
            ChildOf(root),
        ))
        .id();
    tick(&mut app);
    assert_eq!(body_below(&mut app, 0.0), Some(root), "GATE broken");
    assert_eq!(
        body_below(&mut app, 3.0),
        None,
        "the character is no member"
    );
    assert_eq!(failures(&app), [(child, CharacterCreationError::NotRoot)]);
    Ok(())
}

#[test]
fn a_live_character_that_gains_a_body_parent_is_no_member() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let root = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::splat(0.5)).expect("valid box"),
            Transform::from_xyz(0.0, 5.0, 0.0),
            InlineCompoundBuilds,
        ))
        .id();
    let entity = app.world_mut().spawn(character_at(3.0)).id();
    tick(&mut app);
    assert!(character_of(&mut app, entity).is_some(), "GATE broken");
    app.world_mut().entity_mut(entity).insert(ChildOf(root));
    for _ in 0..2 {
        tick(&mut app);
    }
    // The ground answers the ray at x = 3, never the root.
    assert_ne!(body_below(&mut app, 3.0), Some(root));
    assert!(consistent(&mut app));
    Ok(())
}

#[test]
fn a_member_that_gains_a_controller_leaves_the_compound_and_rejoins_without_it() -> TestResult {
    let mut app = support::app(JoltSettings::default());
    let root = compound_root(&mut app);
    let child = app
        .world_mut()
        .spawn((capsule(), Transform::from_xyz(3.0, 0.0, 0.0), ChildOf(root)))
        .id();
    tick(&mut app);
    assert_eq!(
        body_below(&mut app, 3.0),
        Some(root),
        "GATE broken: no member"
    );

    app.world_mut().entity_mut(child).insert(controller());
    tick(&mut app);
    assert_eq!(body_below(&mut app, 3.0), None, "left at the next Prepare");
    assert_eq!(body_below(&mut app, 0.0), Some(root));

    app.world_mut()
        .entity_mut(child)
        .remove::<CharacterController>();
    tick(&mut app);
    assert_eq!(body_below(&mut app, 3.0), Some(root), "rejoined");
    assert!(consistent(&mut app));
    Ok(())
}
