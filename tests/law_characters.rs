//! Characters, inputs: the velocity drives the `Transform` on stepping ticks with no gravity of the
//! plugin; teleports, turns, holds and live changes on every tick; every refused input and every
//! unsupported change reported once per value; pause and the tick count per frame.

#![cfg(feature = "character")]

mod characters_support;
mod support;

use std::error::Error;
use std::time::Duration;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{
    CharacterError, ExtendedUpdateSettings, GroundState, ObjectLayer, QueryError, Real,
    WorldSettings,
};
use oxijolt_bevy::{
    CharacterChange, CharacterController, CharacterFilter, CharacterInputError, CharacterStatus,
    CharacterUpdateSettings, CharacterVelocity, Collider, JoltSettings, JoltWorld, PhysicsPaused,
    PhysicsStep, PhysicsSystems, Teleport,
};

use characters_support::{
    HALF_HEIGHT, RADIUS, capsule, changes, character_of, consistent, controller, position,
    rejections, scene, set_velocity, slab, spawn_character, status,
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

fn physics_step(app: &App) -> u64 {
    app.world().resource::<PhysicsStep>().get()
}

fn set_paused(app: &mut App, paused: bool) {
    app.world_mut().resource_mut::<PhysicsPaused>().0 = paused;
}

fn native_rotation(app: &mut App, entity: Entity) -> Quat {
    let id = character_of(app, entity).expect("GATE broken: no character");
    let rotation = app
        .world()
        .resource::<JoltWorld>()
        .character(id)
        .expect("GATE broken: no native character")
        .rotation();
    Quat::from_xyzw(rotation.x, rotation.y, rotation.z, rotation.w)
}

fn errors(app: &App) -> Vec<CharacterInputError> {
    rejections(app).iter().map(|m| m.error).collect()
}

#[test]
fn the_velocity_drives_the_transform() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = spawn_character(
        &mut app,
        Vec3::ZERO,
        CharacterVelocity(Vec3::new(1.0, 0.0, 0.0)),
    );
    tick(&mut app);
    let start = position(&app, entity);
    run(&mut app, 64);
    let end = position(&app, entity);
    // One second at 1 m/s on flat ground.
    assert!((end.x - start.x - 1.0).abs() < 1e-3, "{start} -> {end}");
    assert!(end.y.abs() < 1e-4, "{end}");
    let status = status(&app, entity);
    assert_eq!(status.ground_state(), GroundState::OnGround);
    assert_eq!(status.step(), physics_step(&app));
    assert!(rejections(&app).is_empty());
    Ok(())
}

#[test]
fn the_plugin_adds_no_gravity() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = spawn_character(&mut app, Vec3::new(0.0, 2.0, 0.0), ());
    run(&mut app, 30);
    let at = position(&app, entity);
    assert_eq!(
        at.to_array().map(f32::to_bits),
        Vec3::new(0.0, 2.0, 0.0).to_array().map(f32::to_bits)
    );
    assert_eq!(status(&app, entity).ground_state(), GroundState::InAir);
    Ok(())
}

#[test]
fn the_reported_velocity_is_the_commanded_one() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    // A wall whose face is at x = 1.
    slab(&mut app, Vec3::new(1.5, 1.0, 0.0), Vec3::new(0.5, 1.0, 3.0));
    // Spawned 0.1 m into the wall at zero velocity: pushed out, velocity zero.
    let inside = spawn_character(&mut app, Vec3::new(0.8, 0.0, 0.0), ());
    run(&mut app, 10);
    assert!(
        position(&app, inside).x <= 1.0 - RADIUS + 1e-3,
        "{}",
        position(&app, inside)
    );
    assert_eq!(status(&app, inside).velocity(), Vec3::ZERO);
    // Walking into the wall: blocked, the commanded velocity is still reported.
    let walker = spawn_character(
        &mut app,
        Vec3::new(0.0, 0.0, 2.0),
        CharacterVelocity(Vec3::new(1.0, 0.0, 0.0)),
    );
    run(&mut app, 64);
    let at = position(&app, walker);
    assert!(at.x <= 1.0 - RADIUS + 1e-3, "{at}");
    assert_eq!(status(&app, walker).velocity(), Vec3::new(1.0, 0.0, 0.0));
    Ok(())
}

#[test]
fn a_transform_change_teleports_and_a_turn_does_not_refresh() -> TestResult {
    let (mut app, ground) = scene(JoltSettings::default());
    let entity = spawn_character(&mut app, Vec3::ZERO, ());
    tick(&mut app);
    // Paused: no update, so only the teleport path can change the status.
    set_paused(&mut app, true);
    app.world_mut().despawn(ground);
    tick(&mut app);
    assert_eq!(status(&app, entity).ground_state(), GroundState::OnGround);

    // A turn alone: Jolt turns, the contacts are not refreshed.
    let turned = Quat::from_rotation_y(0.5);
    app.world_mut()
        .get_mut::<Transform>(entity)
        .ok_or("no Transform")?
        .rotation = turned;
    tick(&mut app);
    assert!(native_rotation(&mut app, entity).dot(turned).abs() > 1.0 - 1e-6);
    assert_eq!(status(&app, entity).ground_state(), GroundState::OnGround);

    // A teleport to the same bits under `Teleport`: refreshed, the marker goes.
    app.world_mut().entity_mut(entity).insert(Teleport);
    tick(&mut app);
    assert!(app.world().get::<Teleport>(entity).is_none());
    assert_eq!(status(&app, entity).ground_state(), GroundState::InAir);
    assert_eq!(position(&app, entity), Vec3::ZERO);

    // A translation change teleports.
    app.world_mut()
        .get_mut::<Transform>(entity)
        .ok_or("no Transform")?
        .translation = Vec3::new(3.0, 1.0, 0.0);
    tick(&mut app);
    let id = character_of(&mut app, entity).ok_or("no character")?;
    let native = app
        .world()
        .resource::<JoltWorld>()
        .character(id)?
        .position();
    assert_eq!(native.x, 3.0 as Real);
    assert_eq!(native.y, 1.0 as Real);
    assert_eq!(physics_step(&app), 1, "paused ticks do not step");
    assert!(rejections(&app).is_empty());
    Ok(())
}

#[test]
fn a_refused_teleport_keeps_the_marker_and_is_reported_once() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = spawn_character(&mut app, Vec3::ZERO, ());
    tick(&mut app);
    let far = Vec3::new(f32::MAX, 0.0, 0.0);
    app.world_mut()
        .entity_mut(entity)
        .insert((Transform::from_translation(far), Teleport));
    run(&mut app, 3);
    assert!(matches!(
        errors(&app)[..],
        [CharacterInputError::Teleport(CharacterError::InvalidValue(
            _
        ))]
    ));
    assert!(app.world().get::<Teleport>(entity).is_some());
    // A reachable pose is accepted and the marker goes.
    app.world_mut()
        .get_mut::<Transform>(entity)
        .ok_or("no Transform")?
        .translation = Vec3::new(1.0, 0.0, 0.0);
    tick(&mut app);
    assert!(app.world().get::<Teleport>(entity).is_none());
    assert_eq!(errors(&app).len(), 1);
    assert!((position(&app, entity).x - 1.0).abs() < 1e-6);
    Ok(())
}

#[test]
fn a_teleport_refused_by_its_filter_is_retried_once_the_filter_changes() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = spawn_character(&mut app, Vec3::ZERO, CharacterVelocity(Vec3::ZERO));
    run(&mut app, 2);
    let id = character_of(&mut app, entity).ok_or("GATE broken: no character")?;
    let native = |app: &App| -> Result<(Real, Real), CharacterError> {
        let p = app
            .world()
            .resource::<JoltWorld>()
            .character(id)?
            .position();
        Ok((p.x, p.z))
    };
    // One tick: an unknown filter layer and a moved `Transform`. The teleport is refused for its
    // filter and the native pose stays where it was.
    let target = Vec3::new(2.0, 0.0, 0.0);
    app.world_mut().entity_mut(entity).insert((
        CharacterFilter::default().with_layers([ObjectLayer::new(77)]),
        Transform::from_translation(target),
    ));
    tick(&mut app);
    assert_eq!(
        errors(&app),
        [CharacterInputError::Teleport(CharacterError::Query(
            QueryError::UnknownObjectLayer(ObjectLayer::new(77))
        ))]
    );
    assert_eq!(native(&app)?, (0.0, 0.0), "the refused teleport moved Jolt");

    // A valid filter and a velocity: the teleport lands on the next tick and every later tick
    // updates the character, nothing more is reported.
    app.world_mut().entity_mut(entity).insert((
        CharacterFilter::default(),
        CharacterVelocity(Vec3::new(0.0, 0.0, 1.0)),
    ));
    tick(&mut app);
    assert_eq!(native(&app)?.0, 2.0 as Real, "the teleport was not retried");
    let mut z = native(&app)?.1;
    for _ in 0..20 {
        tick(&mut app);
        assert_eq!(status(&app, entity).step(), physics_step(&app), "no update");
        let (x, now) = native(&app)?;
        assert_eq!(x, 2.0 as Real);
        assert!(
            now > z,
            "the velocity does not move the character: {now} after {z}"
        );
        z = now;
    }
    assert!((position(&app, entity).z as Real - z).abs() < 1e-5);
    assert_eq!(errors(&app).len(), 1);
    Ok(())
}

/// A filter that excludes the ground on even ticks and selects everything on odd ones.
fn toggle_filter(app: &mut App, entity: Entity, ground: Entity, ticks: u32) {
    for i in 0..ticks {
        let filter = if i % 2 == 0 {
            CharacterFilter::default().excluding(ground)
        } else {
            CharacterFilter::default()
        };
        app.world_mut().entity_mut(entity).insert(filter);
        tick(app);
    }
}

#[test]
fn a_pose_refused_for_its_value_is_reported_once_whatever_the_filter_does() -> TestResult {
    let (mut app, ground) = scene(JoltSettings::default());
    let entity = spawn_character(&mut app, Vec3::ZERO, CharacterVelocity(Vec3::ZERO));
    run(&mut app, 2);
    app.world_mut()
        .get_mut::<Transform>(entity)
        .ok_or("no Transform")?
        .translation = Vec3::new(f32::MAX, 0.0, 0.0);
    tick(&mut app);
    // The filter changes every tick: no filter can make the pose valid, so nothing is retried.
    toggle_filter(&mut app, entity, ground, 10);
    assert!(
        matches!(
            errors(&app)[..],
            [CharacterInputError::Teleport(CharacterError::InvalidValue(
                _
            ))]
        ),
        "{:?}",
        errors(&app)
    );
    // A reachable pose is accepted.
    app.world_mut()
        .get_mut::<Transform>(entity)
        .ok_or("no Transform")?
        .translation = Vec3::new(1.0, 0.0, 0.0);
    tick(&mut app);
    assert_eq!(errors(&app).len(), 1);
    assert!((position(&app, entity).x - 1.0).abs() < 1e-6);
    assert_eq!(status(&app, entity).step(), physics_step(&app), "no update");
    Ok(())
}

#[test]
fn a_refused_turn_is_reported_once_whatever_the_filter_does() -> TestResult {
    let (mut app, ground) = scene(JoltSettings::default());
    let entity = spawn_character(&mut app, Vec3::ZERO, CharacterVelocity(Vec3::ZERO));
    run(&mut app, 2);
    // |q| = 1.063: not a unit quaternion, refused by Jolt's rotation setter.
    app.world_mut()
        .get_mut::<Transform>(entity)
        .ok_or("no Transform")?
        .rotation = Quat::from_xyzw(0.0, 0.7, 0.0, 0.8);
    run(&mut app, 2);
    toggle_filter(&mut app, entity, ground, 6);
    assert!(
        matches!(
            errors(&app)[..],
            [CharacterInputError::Teleport(CharacterError::InvalidValue(
                _
            ))]
        ),
        "a refused turn is reported again: {:?}",
        errors(&app)
    );
    // A unit rotation is accepted and the character moves again.
    let turned = Quat::from_rotation_y(0.5);
    app.world_mut()
        .get_mut::<Transform>(entity)
        .ok_or("no Transform")?
        .rotation = turned;
    set_velocity(&mut app, entity, Vec3::new(0.0, 0.0, 1.0));
    run(&mut app, 5);
    assert!(native_rotation(&mut app, entity).dot(turned).abs() > 1.0 - 1e-6);
    assert!(
        position(&app, entity).z > 0.05,
        "{}",
        position(&app, entity)
    );
    assert_eq!(errors(&app).len(), 1);
    Ok(())
}

#[test]
fn physics_paused_stops_motion_and_a_paused_clock_stops_everything() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = spawn_character(&mut app, Vec3::ZERO, CharacterVelocity(Vec3::X));
    tick(&mut app);
    set_paused(&mut app, true);
    let held = position(&app, entity);
    let step = status(&app, entity).step();
    run(&mut app, 10);
    assert_eq!(position(&app, entity), held);
    assert_eq!(status(&app, entity).step(), step);
    set_paused(&mut app, false);

    app.world_mut().resource_mut::<Time<Virtual>>().pause();
    let before = (position(&app, entity), physics_step(&app));
    for _ in 0..3 {
        app.insert_resource(TimeUpdateStrategy::FixedTimesteps(2));
        app.update();
    }
    assert_eq!((position(&app, entity), physics_step(&app)), before);
    app.world_mut().resource_mut::<Time<Virtual>>().unpause();
    tick(&mut app);
    assert!(position(&app, entity).x > before.0.x);
    Ok(())
}

#[test]
fn zero_one_and_many_ticks_per_update_give_the_same_motion() -> TestResult {
    let walk = |chunks: &[u32]| -> Vec<[u32; 3]> {
        let (mut app, _) = scene(JoltSettings::default());
        let entity = spawn_character(
            &mut app,
            Vec3::ZERO,
            CharacterVelocity(Vec3::new(1.0, -0.5, 0.25)),
        );
        let mut seen = Vec::new();
        for &k in chunks {
            if k == 0 {
                app.insert_resource(TimeUpdateStrategy::ManualDuration(Duration::ZERO));
                app.update();
            } else {
                update(&mut app, k, u64::from(k));
            }
            seen.push(position(&app, entity).to_array().map(f32::to_bits));
        }
        vec![seen.last().copied().unwrap_or_default()]
    };
    let ones = walk(&[1; 12]);
    let mixed = walk(&[1, 0, 3, 0, 0, 8]);
    assert_eq!(ones, mixed);
    Ok(())
}

#[test]
fn an_unknown_filter_layer_is_reported_once() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = spawn_character(&mut app, Vec3::ZERO, CharacterVelocity(Vec3::X));
    tick(&mut app);
    let at = position(&app, entity);
    app.world_mut()
        .entity_mut(entity)
        .insert(CharacterFilter::default().with_layers([ObjectLayer::new(99)]));
    run(&mut app, 5);
    assert!(matches!(
        errors(&app)[..],
        [CharacterInputError::Update(CharacterError::Query(
            QueryError::UnknownObjectLayer(_)
        ))]
    ));
    assert_eq!(position(&app, entity), at, "a refused update moves nothing");
    // A valid filter again: the character moves.
    app.world_mut()
        .entity_mut(entity)
        .remove::<CharacterFilter>();
    tick(&mut app);
    assert!(position(&app, entity).x > at.x);
    Ok(())
}

#[test]
fn the_weight_limit_and_invalid_update_settings_are_reported_once() -> TestResult {
    let heavy_world = WorldSettings::default().gravity(oxijolt::Vec3::new(0.0, -1.0e5, 0.0));
    let (mut app, _) = scene(JoltSettings::new(heavy_world));
    let heavy = app
        .world_mut()
        .spawn((
            controller().with_mass(1.0e6),
            capsule(),
            Transform::from_xyz(0.0, 0.0, 0.0),
        ))
        .id();
    run(&mut app, 4);
    assert!(matches!(
        errors(&app)[..],
        [CharacterInputError::Update(CharacterError::InvalidValue(_))]
    ));
    assert!(rejections(&app).iter().all(|m| m.entity == heavy));

    let (mut app, _) = scene(JoltSettings::default());
    let entity = spawn_character(&mut app, Vec3::ZERO, ());
    let invalid = ExtendedUpdateSettings::default().walk_stairs_min_step_forward(-1.0);
    app.world_mut()
        .entity_mut(entity)
        .insert(CharacterUpdateSettings(invalid));
    run(&mut app, 4);
    assert!(matches!(
        errors(&app)[..],
        [CharacterInputError::Update(CharacterError::InvalidValue(_))]
    ));
    Ok(())
}

#[test]
fn every_input_error_is_reported_once_per_value() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = spawn_character(&mut app, Vec3::ZERO, ());
    tick(&mut app);
    // Velocity: longer than oxijolt's limit.
    set_velocity(&mut app, entity, Vec3::new(1000.0, 0.0, 0.0));
    run(&mut app, 3);
    // Penetration recovery speed: outside [0, 1].
    let speedy = controller().with_penetration_recovery_speed(2.0);
    app.world_mut().entity_mut(entity).insert(speedy);
    run(&mut app, 3);
    // Teleport: out of range.
    app.world_mut()
        .get_mut::<Transform>(entity)
        .ok_or("no Transform")?
        .translation = Vec3::new(f32::MAX, 0.0, 0.0);
    run(&mut app, 3);
    // Update: an unknown layer (the velocity is fine again first).
    app.world_mut()
        .get_mut::<Transform>(entity)
        .ok_or("no Transform")?
        .translation = Vec3::ZERO;
    set_velocity(&mut app, entity, Vec3::ZERO);
    app.world_mut()
        .entity_mut(entity)
        .insert(CharacterFilter::default().with_layers([ObjectLayer::new(42)]));
    run(&mut app, 3);
    let seen: Vec<_> = errors(&app)
        .iter()
        .map(|error| match error {
            CharacterInputError::Velocity(_) => "velocity",
            CharacterInputError::Teleport(_) => "teleport",
            CharacterInputError::PenetrationRecoverySpeed(_) => "recovery",
            CharacterInputError::Update(_) => "update",
            _ => "unknown",
        })
        .collect();
    assert_eq!(seen, ["velocity", "recovery", "teleport", "update"]);
    // A valid recovery speed is applied live.
    app.world_mut()
        .entity_mut(entity)
        .insert(controller().with_penetration_recovery_speed(0.5));
    tick(&mut app);
    let id = character_of(&mut app, entity).ok_or("no character")?;
    let speed = app
        .world()
        .resource::<JoltWorld>()
        .character(id)?
        .penetration_recovery_speed();
    assert_eq!(speed, 0.5);
    assert!(changes(&app).is_empty(), "{:?}", changes(&app));
    Ok(())
}

/// One live edit of each creation-only setting, and the change it must report.
fn setting_edits() -> Vec<(CharacterController, CharacterChange)> {
    let c = controller();
    vec![
        (c.with_max_slope_angle(0.3), CharacterChange::MaxSlopeAngle),
        (c.with_mass(80.0), CharacterChange::Mass),
        (c.with_max_strength(1.0), CharacterChange::MaxStrength),
        (c.with_shape_offset(Vec3::Y), CharacterChange::ShapeOffset),
        (
            c.with_predictive_contact_distance(0.2),
            CharacterChange::PredictiveContactDistance,
        ),
        (
            c.with_character_padding(0.03),
            CharacterChange::CharacterPadding,
        ),
        (
            c.with_collision_tolerance(0.002),
            CharacterChange::CollisionTolerance,
        ),
        (
            c.with_back_face_collision(false),
            CharacterChange::BackFaceCollision,
        ),
        (
            c.with_enhanced_internal_edge_removal(true),
            CharacterChange::EnhancedInternalEdgeRemoval,
        ),
        (c.with_max_num_hits(8), CharacterChange::MaxNumHits),
        (
            c.with_hit_reduction_cos_max_angle(0.9),
            CharacterChange::HitReductionCosMaxAngle,
        ),
        (
            c.with_max_collision_iterations(2),
            CharacterChange::MaxCollisionIterations,
        ),
        (
            c.with_max_constraint_iterations(3),
            CharacterChange::MaxConstraintIterations,
        ),
        (
            c.with_min_time_remaining(0.001),
            CharacterChange::MinTimeRemaining,
        ),
        (
            c.with_supporting_volume((Vec3::Y, -0.5)),
            CharacterChange::SupportingVolume,
        ),
        (
            c.with_inner_body(Some(ObjectLayer::MOVING)),
            CharacterChange::InnerBody,
        ),
    ]
}

#[test]
fn every_live_change_is_reported_once_per_value_and_every_hold_resumes() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = spawn_character(&mut app, Vec3::ZERO, ());
    tick(&mut app);
    let id = character_of(&mut app, entity).ok_or("no character")?;
    let mut expected = Vec::new();
    for (edit, change) in setting_edits() {
        app.world_mut().entity_mut(entity).insert(edit);
        run(&mut app, 2);
        // The same value again reports nothing new; back to the creation value neither.
        app.world_mut().entity_mut(entity).insert(edit);
        tick(&mut app);
        app.world_mut().entity_mut(entity).insert(controller());
        tick(&mut app);
        expected.push(change);
    }
    // A second field changed while the first stays changed: only the second is new.
    let mass = controller().with_mass(81.0);
    app.world_mut().entity_mut(entity).insert(mass);
    tick(&mut app);
    app.world_mut()
        .entity_mut(entity)
        .insert(mass.with_max_strength(2.0));
    tick(&mut app);
    app.world_mut().entity_mut(entity).insert(controller());
    tick(&mut app);
    expected.extend([CharacterChange::Mass, CharacterChange::MaxStrength]);
    // A replaced collider and a scale.
    app.world_mut().entity_mut(entity).insert(capsule());
    run(&mut app, 2);
    expected.push(CharacterChange::Collider);
    let scale = Vec3::new(1.0, 2.0, 1.0);
    app.world_mut()
        .get_mut::<Transform>(entity)
        .ok_or("no Transform")?
        .scale = scale;
    run(&mut app, 2);
    expected.push(CharacterChange::Scale(scale));
    app.world_mut()
        .get_mut::<Transform>(entity)
        .ok_or("no Transform")?
        .scale = Vec3::ONE;
    tick(&mut app);
    let seen: Vec<_> = changes(&app).iter().map(|m| m.change).collect();
    assert_eq!(seen, expected);
    assert!(
        changes(&app)
            .iter()
            .all(|m| m.entity == entity && m.character == id)
    );
    assert_eq!(
        character_of(&mut app, entity),
        Some(id),
        "the character stays"
    );

    // The holds: no motion while held, one report per entry, motion again after.
    set_velocity(&mut app, entity, Vec3::X);
    let parent = app.world_mut().spawn(Transform::default()).id();
    let holds: [(&str, CharacterChange); 3] = [
        ("parent", CharacterChange::Parent),
        ("transform", CharacterChange::TransformRemoved),
        ("collider", CharacterChange::ColliderRemoved),
    ];
    for (hold, change) in holds {
        let before = changes(&app).len();
        let at = position(&app, entity);
        let kept = app
            .world()
            .get::<Transform>(entity)
            .copied()
            .ok_or("no Transform")?;
        match hold {
            "parent" => {
                app.world_mut().entity_mut(entity).insert(ChildOf(parent));
            }
            "transform" => {
                app.world_mut().entity_mut(entity).remove::<Transform>();
            }
            _ => {
                app.world_mut().entity_mut(entity).remove::<Collider>();
            }
        }
        run(&mut app, 3);
        if hold != "transform" {
            assert_eq!(position(&app, entity), at, "held by {hold}");
        }
        let new: Vec<_> = changes(&app)[before..].iter().map(|m| m.change).collect();
        assert_eq!(new, [change], "entry into the {hold} hold");
        match hold {
            "parent" => {
                app.world_mut().entity_mut(entity).remove::<ChildOf>();
            }
            "transform" => {
                app.world_mut().entity_mut(entity).insert(kept);
            }
            _ => {
                app.world_mut().entity_mut(entity).insert(capsule());
            }
        }
        run(&mut app, 3);
        assert!(
            position(&app, entity).x > at.x,
            "resumed after the {hold} hold"
        );
    }
    // The re-added collider is a new one, reported as such.
    assert_eq!(
        changes(&app).last().map(|m| m.change),
        Some(CharacterChange::Collider)
    );
    assert!(rejections(&app).is_empty(), "{:?}", rejections(&app));
    assert!(consistent(&mut app));
    Ok(())
}

#[derive(Resource)]
struct Target(Entity);

fn steer(target: Res<Target>, mut velocities: Query<&mut CharacterVelocity>) {
    if let Ok(mut velocity) = velocities.get_mut(target.0) {
        velocity.0 = Vec3::new(2.0, 0.0, 0.0);
    }
}

#[test]
fn a_velocity_written_before_the_set_acts_in_the_same_tick() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    let entity = spawn_character(&mut app, Vec3::ZERO, ());
    tick(&mut app);
    app.insert_resource(Target(entity)).add_systems(
        FixedPostUpdate,
        steer
            .after(PhysicsSystems::SyncToPhysics)
            .before(PhysicsSystems::Characters),
    );
    tick(&mut app);
    let x = position(&app, entity).x;
    assert!((x - 2.0 * DT).abs() < 1e-5, "{x}");
    let status: &CharacterStatus = &status(&app, entity);
    assert_eq!(status.velocity(), Vec3::new(2.0, 0.0, 0.0));
    let _ = (HALF_HEIGHT, RADIUS);
    Ok(())
}
