//! Characters, live geometry: a new primitive `Collider` replaces the shape and the inner body's
//! shape where it fits at the tick's pose, a shape offset change waits with it, a collider that
//! does not fit is reported once and retried on every tick that is not held; and the ground
//! velocity is read after the step. Each at 1 and 2 collision steps per tick.

#![cfg(feature = "character")]

mod characters_support;
mod support;

use std::error::Error;

use bevy::prelude::*;
use oxijolt::{CharacterError, ObjectLayer, QueryFilter, RVec3, RayCast, Real};
use oxijolt_bevy::{
    CharacterChange, CharacterController, CharacterFilter, CharacterInputError, CharacterStatus,
    CharacterUpdateSettings, Collider, Damping, ExternalForce, Friction, JoltSettings, JoltWorld,
    LinearVelocity, Mass, PhysicsPaused, PhysicsSystems, RigidBody, Teleport,
};

use characters_support::{
    HALF_HEIGHT, PADDING, RADIUS, capsule, changes, character_of, consistent, controller, position,
    rejections, scene, set_velocity, slab, status,
};
use support::{DT, update};

type TestResult = Result<(), Box<dyn Error>>;

fn tick(app: &mut App) {
    update(app, 1, 1);
}

fn run(app: &mut App, ticks: u32) {
    let mut left = ticks;
    while left > 0 {
        let k = left.min(10);
        update(app, k, u64::from(k));
        left -= k;
    }
}

fn settings(substeps: u32) -> JoltSettings {
    JoltSettings::default().with_substeps(substeps)
}

fn set_paused(app: &mut App, paused: bool) {
    app.world_mut().resource_mut::<PhysicsPaused>().0 = paused;
}

/// The radius of the wide capsule.
const WIDE: f32 = 0.5;

/// The character controller with an inner body; `offset` above the feet.
fn inner(offset: f32) -> CharacterController {
    controller()
        .with_inner_body(Some(ObjectLayer::MOVING))
        .with_shape_offset(Vec3::new(0.0, offset, 0.0))
}

/// The plain capsule's offset: its position is at its feet.
const OFFSET: f32 = HALF_HEIGHT + RADIUS;

/// A capsule as tall as the plain one and wider; at `WIDE_OFFSET` its position is at its feet.
fn wide() -> Collider {
    Collider::capsule(HALF_HEIGHT, WIDE).expect("valid capsule")
}

const WIDE_OFFSET: f32 = HALF_HEIGHT + WIDE;

/// A crouching capsule (top 1.0 m above the feet at `CROUCH_OFFSET`).
fn crouch() -> Collider {
    Collider::capsule(0.2, RADIUS).expect("valid capsule")
}

const CROUCH_OFFSET: f32 = 0.2 + RADIUS;

/// Spawns a character with an inner body, `collider` at `offset`, feet at `at`.
fn spawn(app: &mut App, at: Vec3, collider: Collider, offset: f32) -> Entity {
    app.world_mut()
        .spawn((inner(offset), collider, Transform::from_translation(at)))
        .id()
}

/// A static wall (0.5 m deep along x, 0.5 m wide along z, 2 m high) whose -x face is at `face`.
fn wall(app: &mut App, face: f32) -> Entity {
    slab(
        app,
        Vec3::new(face + 0.25, 1.0, 0.0),
        Vec3::new(0.25, 1.0, 0.25),
    )
}

/// A static ceiling slab over x in [-1, 1] whose underside is at `y`.
fn ceiling(app: &mut App, y: f32) -> Entity {
    slab(
        app,
        Vec3::new(0.0, y + 0.25, 0.0),
        Vec3::new(1.0, 0.25, 3.0),
    )
}

/// The native inner body of `entity`.
fn inner_body(app: &mut App, entity: Entity) -> oxijolt::BodyId {
    let id = character_of(app, entity).expect("GATE broken: no character");
    app.world()
        .resource::<JoltWorld>()
        .character(id)
        .expect("GATE broken: no native character")
        .inner_body()
        .expect("GATE broken: no inner body")
}

/// Whether a ray along +x, 1 m above the feet and 0.4 m to the side of the character's axis,
/// hits its inner body first: only a shape wider than 0.4 m reaches it.
fn reaches_side(app: &mut App, entity: Entity) -> bool {
    let body = inner_body(app, entity);
    let at = position(app, entity);
    let ray = RayCast::new(
        RVec3::new(
            Real::from(at.x - 5.0),
            Real::from(at.y + 1.0),
            Real::from(at.z + 0.4),
        ),
        oxijolt::Vec3::new(5.0, 0.0, 0.0),
    );
    let hit = app
        .world()
        .resource::<JoltWorld>()
        .cast_ray(&ray, &QueryFilter::new())
        .expect("GATE broken: ray refused");
    hit.is_some_and(|hit| hit.body == body)
}

/// The height above the feet of the top of the inner body (with the character padding): a ray
/// straight down through the axis.
fn top(app: &mut App, entity: Entity) -> f32 {
    let body = inner_body(app, entity);
    let at = position(app, entity);
    let ray = RayCast::new(
        RVec3::new(Real::from(at.x), Real::from(at.y + 5.0), Real::from(at.z)),
        oxijolt::Vec3::new(0.0, -5.0, 0.0),
    );
    let hits = app
        .world()
        .resource::<JoltWorld>()
        .cast_ray_all(&ray, &QueryFilter::new())
        .expect("GATE broken: ray refused");
    let hit = hits
        .iter()
        .find(|hit| hit.body == body)
        .expect("GATE broken: the ray misses the inner body");
    5.0 * (1.0 - hit.fraction)
}

fn native_offset(app: &mut App, entity: Entity) -> f32 {
    let id = character_of(app, entity).expect("GATE broken: no character");
    app.world()
        .resource::<JoltWorld>()
        .character(id)
        .expect("GATE broken: no native character")
        .shape_offset()
        .y
}

fn errors_of(app: &App, entity: Entity) -> Vec<CharacterInputError> {
    rejections(app)
        .iter()
        .filter(|m| m.entity == entity)
        .map(|m| m.error)
        .collect()
}

fn changes_of(app: &App, entity: Entity) -> Vec<CharacterChange> {
    changes(app)
        .iter()
        .filter(|m| m.entity == entity)
        .map(|m| m.change)
        .collect()
}

fn did_not_fit(app: &App, entity: Entity) -> usize {
    errors_of(app, entity)
        .iter()
        .filter(|error| **error == CharacterInputError::ColliderDidNotFit)
        .count()
}

/// Inserts `collider` with the controller of `offset` in one tick's inputs.
fn reshape(app: &mut App, entity: Entity, collider: Collider, offset: f32) {
    app.world_mut()
        .entity_mut(entity)
        .insert((collider, inner(offset)));
}

#[test]
fn a_new_collider_is_applied_live_with_its_inner_body() -> TestResult {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let (mut app, _) = scene(settings(substeps));
        // 0.25 m from the plain capsule (beyond the 0.1 m predictive distance), 0.05 m from the
        // wide one.
        let wall = wall(&mut app, 0.55);
        let entity = spawn(&mut app, Vec3::ZERO, capsule(), OFFSET);
        run(&mut app, 3);
        let before = status(&app, entity);
        assert!(
            before.contacts().iter().all(|c| c.entity != Some(wall)),
            "GATE broken: {what}"
        );
        assert!(!reaches_side(&mut app, entity), "GATE broken: {what}");

        set_paused(&mut app, true);
        reshape(&mut app, entity, wide(), WIDE_OFFSET);
        tick(&mut app);
        let after = status(&app, entity);
        assert!(
            after.contacts().iter().any(|c| c.entity == Some(wall)),
            "{what}: {:?}",
            after.contacts()
        );
        assert_eq!(after.step(), before.step(), "{what}: a paused tick");
        assert!(reaches_side(&mut app, entity), "{what}: the inner body");
        assert!(errors_of(&app, entity).is_empty(), "{what}");
        assert!(changes_of(&app, entity).is_empty(), "{what}");
    }
    Ok(())
}

#[test]
fn a_collider_that_does_not_fit_is_reported_once_keeps_the_old_shape_and_lands_when_there_is_room()
-> TestResult {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let (mut app, _) = scene(settings(substeps));
        // The wide capsule would be 0.05 m (plus padding) into the wall: more than 1.5 x slop.
        let wall = wall(&mut app, 0.45);
        let entity = spawn(&mut app, Vec3::ZERO, capsule(), OFFSET);
        run(&mut app, 3);
        let contacts = status(&app, entity).contacts().len();
        reshape(&mut app, entity, wide(), WIDE_OFFSET);
        run(&mut app, 10);
        assert_eq!(did_not_fit(&app, entity), 1, "{what}");
        assert_eq!(errors_of(&app, entity).len(), 1, "{what}");
        assert_eq!(status(&app, entity).contacts().len(), contacts, "{what}");
        assert!(!reaches_side(&mut app, entity), "{what}: the old shape");
        assert_eq!(native_offset(&mut app, entity), OFFSET, "{what}");

        app.world_mut().entity_mut(wall).despawn();
        tick(&mut app);
        assert!(reaches_side(&mut app, entity), "{what}: landed");
        assert_eq!(native_offset(&mut app, entity), WIDE_OFFSET, "{what}");
        assert_eq!(errors_of(&app, entity).len(), 1, "{what}: no message");
        assert!(consistent(&mut app));
    }
    Ok(())
}

#[test]
fn a_collider_that_does_not_fit_is_reported_once_across_a_filter_refusal() -> TestResult {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let (mut app, _) = scene(settings(substeps));
        let wall = wall(&mut app, 0.45);
        let entity = spawn(&mut app, Vec3::ZERO, capsule(), OFFSET);
        run(&mut app, 3);
        reshape(&mut app, entity, wide(), WIDE_OFFSET);
        run(&mut app, 3);
        assert_eq!(
            errors_of(&app, entity),
            [CharacterInputError::ColliderDidNotFit],
            "GATE broken: {what}"
        );

        // The retry is refused for the filter, then the filter is fixed: the collider still does
        // not fit, and that was reported already.
        let unknown = CharacterFilter::default().with_layers([ObjectLayer::new(42)]);
        app.world_mut().entity_mut(entity).insert(unknown);
        run(&mut app, 3);
        app.world_mut()
            .entity_mut(entity)
            .insert(CharacterFilter::default());
        run(&mut app, 3);
        let errors = errors_of(&app, entity);
        assert_eq!(did_not_fit(&app, entity), 1, "{what}: {errors:?}");
        let refused = errors
            .iter()
            .filter(|error| {
                matches!(
                    error,
                    CharacterInputError::Setting(
                        CharacterChange::Collider,
                        CharacterError::Query(_)
                    )
                )
            })
            .count();
        assert_eq!(refused, 1, "{what}: {errors:?}");
        assert!(!reaches_side(&mut app, entity), "{what}: the old shape");

        // Still retried: it lands once there is room, with no message.
        let before = errors.len();
        app.world_mut().entity_mut(wall).despawn();
        tick(&mut app);
        assert!(reaches_side(&mut app, entity), "{what}: landed");
        assert_eq!(errors_of(&app, entity).len(), before, "{what}");
    }
    Ok(())
}

#[test]
fn an_invalid_shape_offset_with_a_collider_is_reported_once() -> TestResult {
    let invalid = 3000.0;
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let offset_refused = |app: &App, entity: Entity| -> usize {
            errors_of(app, entity)
                .iter()
                .filter(|error| {
                    matches!(
                        error,
                        CharacterInputError::Setting(
                            CharacterChange::ShapeOffset,
                            CharacterError::InvalidValue(_)
                        )
                    )
                })
                .count()
        };

        // A collider that fits lands at the old offset; the offset is reported on that tick.
        let (mut app, _) = scene(settings(substeps));
        let entity = spawn(&mut app, Vec3::ZERO, capsule(), OFFSET);
        run(&mut app, 3);
        reshape(&mut app, entity, crouch(), invalid);
        tick(&mut app);
        assert_eq!(offset_refused(&app, entity), 1, "{what}: on the tick");
        assert_eq!(native_offset(&mut app, entity), OFFSET, "{what}");
        let landed = top(&mut app, entity);
        assert!(
            (landed - (OFFSET + 0.2 + RADIUS + PADDING)).abs() < 1e-3,
            "{what}: {landed}"
        );
        run(&mut app, 3);
        assert_eq!(offset_refused(&app, entity), 1, "{what}");
        assert_eq!(errors_of(&app, entity).len(), 1, "{what}");

        // A collider that waits: the offset is reported once while it waits.
        let (mut app, _) = scene(settings(substeps));
        wall(&mut app, 0.45);
        let entity = spawn(&mut app, Vec3::ZERO, capsule(), OFFSET);
        run(&mut app, 3);
        reshape(&mut app, entity, wide(), invalid);
        run(&mut app, 5);
        assert_eq!(offset_refused(&app, entity), 1, "{what}: waiting");
        assert_eq!(did_not_fit(&app, entity), 1, "{what}: waiting");
        assert_eq!(errors_of(&app, entity).len(), 2, "{what}: waiting");
        assert_eq!(native_offset(&mut app, entity), OFFSET, "{what}: waiting");
    }
    Ok(())
}

#[test]
fn standing_up_with_a_new_offset_under_a_ceiling_lands_after_leaving_it() -> TestResult {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let (mut app, _) = scene(settings(substeps));
        ceiling(&mut app, 1.3);
        let entity = spawn(&mut app, Vec3::ZERO, crouch(), CROUCH_OFFSET);
        run(&mut app, 3);
        let crouched = top(&mut app, entity);
        assert!(
            (crouched - 1.0 - PADDING).abs() < 1e-3,
            "GATE broken: {crouched}"
        );

        reshape(&mut app, entity, capsule(), OFFSET);
        let y = position(&app, entity).y.to_bits();
        for _ in 0..10 {
            tick(&mut app);
            assert_eq!(native_offset(&mut app, entity), CROUCH_OFFSET, "{what}");
            assert_eq!(position(&app, entity).y.to_bits(), y, "{what}");
        }
        assert_eq!(did_not_fit(&app, entity), 1, "{what}");

        // Walk out from under the ceiling (its edge is at x = 1).
        set_velocity(&mut app, entity, Vec3::new(2.0, 0.0, 0.0));
        while position(&app, entity).x < 1.5 {
            tick(&mut app);
        }
        set_velocity(&mut app, entity, Vec3::ZERO);
        tick(&mut app);
        assert_eq!(native_offset(&mut app, entity), OFFSET, "{what}");
        let stood = top(&mut app, entity);
        assert!(
            (stood - 2.0 * OFFSET - PADDING).abs() < 1e-3,
            "{what}: {stood}"
        );
        assert_eq!(errors_of(&app, entity).len(), 1, "{what}");
    }
    Ok(())
}

#[test]
fn the_same_collider_again_applies_a_new_offset_at_once() -> TestResult {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let (mut app, _) = scene(settings(substeps));
        let entity = spawn(&mut app, Vec3::ZERO, capsule(), OFFSET);
        run(&mut app, 3);
        let same = app
            .world()
            .get::<Collider>(entity)
            .cloned()
            .ok_or("no Collider")?;
        set_paused(&mut app, true);
        reshape(&mut app, entity, same, OFFSET + 0.1);
        tick(&mut app);
        assert_eq!(native_offset(&mut app, entity), OFFSET + 0.1, "{what}");
        assert!(errors_of(&app, entity).is_empty(), "{what}");
    }
    Ok(())
}

/// A sphere the character takes but its inner body cannot (no finite inverse mass).
fn speck() -> Collider {
    Collider::sphere(1e-20).expect("oxijolt sets no lower bound on a sphere's radius")
}

#[test]
fn an_inner_body_character_refuses_a_collider_its_inner_body_cannot_take() -> TestResult {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let (mut app, _) = scene(settings(substeps));
        let entity = spawn(&mut app, Vec3::ZERO, wide(), WIDE_OFFSET);
        run(&mut app, 3);
        let contacts = status(&app, entity).contacts().to_vec();
        app.world_mut().entity_mut(entity).insert(speck());
        run(&mut app, 5);
        let errors = errors_of(&app, entity);
        assert!(
            matches!(
                errors[..],
                [CharacterInputError::Setting(
                    CharacterChange::Collider,
                    CharacterError::InvalidValue(_)
                )]
            ),
            "{what}: {errors:?}"
        );
        assert_eq!(status(&app, entity).contacts(), &contacts[..], "{what}");
        assert!(
            reaches_side(&mut app, entity),
            "{what}: the old inner shape"
        );
    }
    Ok(())
}

#[test]
fn an_offset_change_with_a_refused_collider_still_applies() -> TestResult {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let (mut app, _) = scene(settings(substeps));
        let entity = spawn(&mut app, Vec3::ZERO, capsule(), OFFSET);
        run(&mut app, 3);
        set_paused(&mut app, true);
        reshape(&mut app, entity, speck(), OFFSET + 0.1);
        tick(&mut app);
        assert_eq!(native_offset(&mut app, entity), OFFSET + 0.1, "{what}");
        assert_eq!(errors_of(&app, entity).len(), 1, "{what}");
    }
    Ok(())
}

/// A character with the plain capsule next to a wall the wide capsule does not fit by, with the
/// wide capsule waiting.
fn waiting(substeps: u32) -> (App, Entity, Entity) {
    let (mut app, _) = scene(settings(substeps));
    let wall = wall(&mut app, 0.45);
    let entity = spawn(&mut app, Vec3::ZERO, capsule(), OFFSET);
    run(&mut app, 3);
    reshape(&mut app, entity, wide(), WIDE_OFFSET);
    run(&mut app, 3);
    assert_eq!(did_not_fit(&app, entity), 1, "GATE broken: nothing waits");
    (app, entity, wall)
}

#[test]
fn a_waiting_collider_follows_every_lifecycle_input() -> TestResult {
    for substeps in [1, 2] {
        let what = |row: &str| format!("substeps {substeps}, {row}");

        // Replaced again: one report for the new collider.
        let (mut app, entity, wall) = waiting(substeps);
        reshape(&mut app, entity, wide(), WIDE_OFFSET);
        run(&mut app, 5);
        assert_eq!(did_not_fit(&app, entity), 2, "{}", what("replaced"));
        app.world_mut().entity_mut(wall).despawn();
        tick(&mut app);
        assert!(reaches_side(&mut app, entity), "{}", what("replaced"));

        // Removed, then added again: one hold report, then the retry resumes.
        let (mut app, entity, wall) = waiting(substeps);
        app.world_mut().entity_mut(entity).remove::<Collider>();
        run(&mut app, 3);
        assert_eq!(
            changes_of(&app, entity),
            [CharacterChange::ColliderRemoved],
            "{}",
            what("removed")
        );
        app.world_mut().entity_mut(entity).insert(wide());
        run(&mut app, 3);
        assert_eq!(did_not_fit(&app, entity), 2, "{}", what("re-added"));
        app.world_mut().entity_mut(wall).despawn();
        tick(&mut app);
        assert!(reaches_side(&mut app, entity), "{}", what("re-added"));
        assert_eq!(errors_of(&app, entity).len(), 2, "{}", what("re-added"));

        // Held by a parent: no retry while held, even with room.
        let (mut app, entity, wall) = waiting(substeps);
        let parent = app.world_mut().spawn(Transform::default()).id();
        app.world_mut().entity_mut(entity).insert(ChildOf(parent));
        tick(&mut app);
        app.world_mut().entity_mut(wall).despawn();
        run(&mut app, 3);
        assert!(!reaches_side(&mut app, entity), "{}", what("held"));
        app.world_mut().entity_mut(entity).remove::<ChildOf>();
        tick(&mut app);
        assert!(reaches_side(&mut app, entity), "{}", what("released"));
        assert_eq!(errors_of(&app, entity).len(), 1, "{}", what("held"));

        // Controller removed, or the entity despawned: nothing reported, nothing left.
        for despawn in [false, true] {
            let (mut app, entity, _) = waiting(substeps);
            let before = (rejections(&app).len(), changes(&app).len());
            if despawn {
                app.world_mut().entity_mut(entity).despawn();
            } else {
                app.world_mut()
                    .entity_mut(entity)
                    .remove::<CharacterController>();
            }
            run(&mut app, 3);
            assert_eq!(
                (rejections(&app).len(), changes(&app).len()),
                before,
                "{}",
                what("removed controller")
            );
            assert!(consistent(&mut app), "{}", what("removed controller"));
            let characters = app.world().resource::<JoltWorld>().character_count();
            assert_eq!(characters, 0, "{}", what("orphan"));
        }

        // A hull while waiting: reported once, the native shape kept.
        let (mut app, entity, wall) = waiting(substeps);
        let hull = Collider::convex_hull(vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z])?;
        app.world_mut().entity_mut(entity).insert(hull);
        run(&mut app, 3);
        app.world_mut().entity_mut(wall).despawn();
        run(&mut app, 3);
        assert_eq!(
            changes_of(&app, entity),
            [CharacterChange::Collider],
            "{}",
            what("hull")
        );
        assert!(!reaches_side(&mut app, entity), "{}", what("hull"));
        // A hull is never sent, so the offset no longer waits with a collider.
        assert_eq!(
            native_offset(&mut app, entity),
            WIDE_OFFSET,
            "{}",
            what("hull")
        );
    }
    Ok(())
}

#[test]
fn a_collider_refused_for_its_filter_waits_for_a_new_filter() -> TestResult {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let (mut app, _) = scene(settings(substeps));
        let entity = spawn(&mut app, Vec3::ZERO, capsule(), OFFSET);
        run(&mut app, 3);
        set_paused(&mut app, true);
        app.world_mut()
            .entity_mut(entity)
            .insert(CharacterFilter::default().with_layers([ObjectLayer::new(42)]));
        reshape(&mut app, entity, wide(), WIDE_OFFSET);
        run(&mut app, 4);
        let refused = |app: &App| {
            errors_of(app, entity)
                .iter()
                .filter(|error| {
                    matches!(
                        error,
                        CharacterInputError::Setting(
                            CharacterChange::Collider,
                            CharacterError::Query(_)
                        )
                    )
                })
                .count()
        };
        assert_eq!(refused(&app), 1, "{what}");
        assert_eq!(
            errors_of(&app, entity).len(),
            1,
            "{what}: paused, no update"
        );
        assert!(!reaches_side(&mut app, entity), "{what}");
        assert_eq!(
            native_offset(&mut app, entity),
            OFFSET,
            "{what}: the offset waits"
        );

        app.world_mut()
            .entity_mut(entity)
            .insert(CharacterFilter::default());
        tick(&mut app);
        assert!(reaches_side(&mut app, entity), "{what}: applied");
        assert_eq!(native_offset(&mut app, entity), WIDE_OFFSET, "{what}");
        assert_eq!(refused(&app), 1, "{what}");
    }
    Ok(())
}

#[test]
fn a_hull_collider_stays_unsupported() -> TestResult {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let (mut app, _) = scene(settings(substeps));
        let entity = spawn(&mut app, Vec3::ZERO, capsule(), OFFSET);
        run(&mut app, 3);
        let hull = Collider::convex_hull(vec![
            Vec3::new(-0.6, 0.0, -0.6),
            Vec3::new(0.6, 0.0, -0.6),
            Vec3::new(0.0, 0.0, 0.6),
            Vec3::new(0.0, 1.6, 0.0),
        ])?;
        app.world_mut().entity_mut(entity).insert(hull);
        run(&mut app, 5);
        assert_eq!(
            changes_of(&app, entity),
            [CharacterChange::Collider],
            "{what}"
        );
        assert!(errors_of(&app, entity).is_empty(), "{what}");
        assert!(!reaches_side(&mut app, entity), "{what}: the capsule kept");
    }
    Ok(())
}

#[test]
fn a_teleport_and_a_collider_in_one_tick_fit_at_the_new_pose() -> TestResult {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let (mut app, _) = scene(settings(substeps));
        ceiling(&mut app, 1.3);
        let entity = spawn(&mut app, Vec3::ZERO, crouch(), CROUCH_OFFSET);
        run(&mut app, 3);
        set_paused(&mut app, true);
        reshape(&mut app, entity, capsule(), OFFSET);
        app.world_mut()
            .get_mut::<Transform>(entity)
            .ok_or("no Transform")?
            .translation = Vec3::new(5.0, 0.0, 0.0);
        tick(&mut app);
        assert_eq!(native_offset(&mut app, entity), OFFSET, "{what}");
        let stood = top(&mut app, entity);
        assert!(
            (stood - 2.0 * OFFSET - PADDING).abs() < 1e-3,
            "{what}: {stood}"
        );
        assert!(errors_of(&app, entity).is_empty(), "{what}");
    }
    Ok(())
}

#[test]
fn a_refused_pose_character_still_gets_its_collider() -> TestResult {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let (mut app, _) = scene(settings(substeps));
        let entity = spawn(&mut app, Vec3::ZERO, capsule(), OFFSET);
        run(&mut app, 3);
        reshape(&mut app, entity, wide(), WIDE_OFFSET);
        app.world_mut().entity_mut(entity).insert(Teleport);
        app.world_mut()
            .get_mut::<Transform>(entity)
            .ok_or("no Transform")?
            .translation = Vec3::new(f32::NAN, 0.0, 0.0);
        tick(&mut app);
        let errors = errors_of(&app, entity);
        assert!(
            matches!(errors[..], [CharacterInputError::Teleport(_)]),
            "{what}: {errors:?}"
        );
        // The shape landed at the native pose (the origin).
        assert_eq!(native_offset(&mut app, entity), WIDE_OFFSET, "{what}");
        let body = inner_body(&mut app, entity);
        let ray = RayCast::new(
            RVec3::new(-5.0, 1.0, 0.4),
            oxijolt::Vec3::new(5.0, 0.0, 0.0),
        );
        let hit = app
            .world()
            .resource::<JoltWorld>()
            .cast_ray(&ray, &QueryFilter::new())?;
        assert!(hit.is_some_and(|hit| hit.body == body), "{what}: {hit:?}");
    }
    Ok(())
}

/// What the gate system saw after `SyncFromPhysics` on each tick: the characters' ground
/// velocities and the platform's velocity.
#[derive(Resource, Default)]
struct Seen(Vec<(Vec3, Vec3, Vec3)>);

#[derive(Resource)]
struct Watched {
    platform: Entity,
    rider: Entity,
    refused: Entity,
}

fn watch(
    watched: Res<Watched>,
    statuses: Query<&CharacterStatus>,
    velocities: Query<&LinearVelocity>,
    mut seen: ResMut<Seen>,
) {
    let (Ok(rider), Ok(refused), Ok(platform)) = (
        statuses.get(watched.rider),
        statuses.get(watched.refused),
        velocities.get(watched.platform),
    ) else {
        return;
    };
    seen.0.push((
        rider.ground_velocity(),
        refused.ground_velocity(),
        platform.0,
    ));
}

/// The platform's mass, kg, and the force on it, N.
const PLATFORM_MASS: f32 = 100.0;
const PUSH: f32 = 100.0;

#[test]
fn ground_velocity_is_read_after_the_step() -> TestResult {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        let mut app = characters_support::app(settings(substeps));
        app.world_mut().spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(50.0, 0.5, 50.0))?,
            Friction(0.0),
            Transform::from_xyz(0.0, -0.5, 0.0),
        ));
        let platform = app
            .world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::cuboid(Vec3::new(3.0, 0.5, 3.0))?,
                Friction(0.0),
                Mass(PLATFORM_MASS),
                Damping {
                    linear: 0.0,
                    angular: 0.0,
                },
                ExternalForce(Vec3::new(PUSH, 0.0, 0.0)),
                Transform::from_xyz(0.0, 0.5, 0.0),
            ))
            .id();
        let rider_controller = controller().with_mass(0.0).with_max_strength(0.0);
        let rider = app
            .world_mut()
            .spawn((
                rider_controller,
                capsule(),
                Transform::from_xyz(0.0, 1.0, 0.0),
            ))
            .id();
        let invalid = oxijolt::ExtendedUpdateSettings::default().walk_stairs_min_step_forward(-1.0);
        let refused = app
            .world_mut()
            .spawn((
                rider_controller,
                capsule(),
                Transform::from_xyz(1.0, 1.0, 1.0),
                CharacterUpdateSettings(invalid),
            ))
            .id();
        app.insert_resource(Watched {
            platform,
            rider,
            refused,
        })
        .init_resource::<Seen>()
        .add_systems(
            FixedPostUpdate,
            watch.after(PhysicsSystems::SyncFromPhysics),
        );
        run(&mut app, 30);
        let seen = &app.world().resource::<Seen>().0;
        assert_eq!(seen.len(), 30, "GATE broken: {what}");
        let at_creation = seen[0].1;
        // F / m * dt: the platform gains 1 m/s^2 * (1/64) s = 0.015625 m/s per tick.
        let gain = PUSH / PLATFORM_MASS * DT;
        for (k, &(rider, refused, platform)) in seen.iter().enumerate() {
            assert_eq!(
                rider.to_array().map(f32::to_bits),
                platform.to_array().map(f32::to_bits),
                "{what}, tick {k}: rider {rider}, platform {platform}"
            );
            assert_eq!(
                refused.to_array().map(f32::to_bits),
                at_creation.to_array().map(f32::to_bits),
                "{what}, tick {k}: a refused update keeps its ground velocity"
            );
            if k > 0 {
                let step = platform.x - seen[k - 1].2.x;
                assert!((step - gain).abs() < 1e-4, "{what}, tick {k}: {step}");
            }
        }
        assert!(
            status(&app, rider).ground_velocity().x > 10.0 * gain,
            "GATE broken: {what}: the platform barely moved"
        );
        assert!(
            rejections(&app).iter().all(|m| m.entity == refused),
            "{what}"
        );
    }
    Ok(())
}
