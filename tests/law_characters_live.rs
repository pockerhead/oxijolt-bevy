//! Characters, live settings: every setting Jolt changes live is written to the native character on
//! the tick it changes (also while held), a refused value is reported once per value and the
//! character keeps the value it has; each at 1 and 2 collision steps per tick.

#![cfg(feature = "character")]

mod characters_support;
mod support;

use std::error::Error;

use bevy::prelude::*;
use oxijolt::limits::MAX_CHARACTER_HITS;
use oxijolt::{CharacterError, CharacterRef, GroundState, ObjectLayer, Real, WorldSettings};
use oxijolt_bevy::{
    CharacterChange, CharacterController, CharacterCreationError, CharacterCreationFailed,
    CharacterInputError, Collider, Friction, JoltSettings, JoltWorld, PhysicsPaused, RigidBody,
};

use characters_support::{
    Walk, capsule, changes, character_of, consistent, controller, install_walk, position, ramp,
    rejections, scene, slab, spawn_character, status,
};
use support::{collected, update};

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

/// What `read` returns for the native character of `entity`, through the `JoltWorld` hatch.
fn native<T>(app: &mut App, entity: Entity, read: impl FnOnce(&CharacterRef<'_>) -> T) -> T {
    let id = character_of(app, entity).expect("GATE broken: no character");
    let jolt = app.world().resource::<JoltWorld>();
    let character = jolt
        .character(id)
        .expect("GATE broken: no native character");
    read(&character)
}

/// The input errors reported for `entity`.
fn errors_of(app: &App, entity: Entity) -> Vec<CharacterInputError> {
    rejections(app)
        .iter()
        .filter(|m| m.entity == entity)
        .map(|m| m.error)
        .collect()
}

/// The unsupported changes reported for `entity`.
fn changes_of(app: &App, entity: Entity) -> Vec<CharacterChange> {
    changes(app)
        .iter()
        .filter(|m| m.entity == entity)
        .map(|m| m.change)
        .collect()
}

fn close(a: &[f32], b: &[f32]) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(x, y)| (x - y).abs() <= 1e-6 * y.abs().max(1.0))
}

/// One live setting: a valid edit, the value the hatch getter then reads, and an edit oxijolt
/// refuses (none for a setter that cannot fail).
struct Setting {
    change: CharacterChange,
    valid: CharacterController,
    want: Vec<f32>,
    invalid: Option<CharacterController>,
    read: fn(&CharacterRef<'_>) -> Vec<f32>,
}

/// The public contract of one live setting at `substeps`: applied on the tick, no message; an
/// invalid value reported once over several ticks (also when inserted again), the native value
/// kept; the creation value applied again.
fn applies_live(case: &Setting, substeps: u32) -> TestResult {
    let what = format!("{:?}, substeps {substeps}", case.change);
    let (mut app, _) = scene(settings(substeps));
    let entity = spawn_character(&mut app, Vec3::ZERO, ());
    tick(&mut app);
    let created = native(&mut app, entity, case.read);
    assert!(
        !close(&created, &case.want),
        "GATE broken: {what}: the edit is the creation value"
    );

    app.world_mut().entity_mut(entity).insert(case.valid);
    tick(&mut app);
    let applied = native(&mut app, entity, case.read);
    assert!(close(&applied, &case.want), "{what}: {applied:?}");
    assert!(errors_of(&app, entity).is_empty(), "{what}");

    if let Some(invalid) = case.invalid {
        app.world_mut().entity_mut(entity).insert(invalid);
        run(&mut app, 3);
        app.world_mut().entity_mut(entity).insert(invalid);
        run(&mut app, 2);
        let errors = errors_of(&app, entity);
        assert!(
            matches!(
                errors[..],
                [CharacterInputError::Setting(change, CharacterError::InvalidValue(_))]
                    if change == case.change
            ),
            "{what}: {errors:?}"
        );
        let kept = native(&mut app, entity, case.read);
        assert!(close(&kept, &case.want), "{what}: kept {kept:?}");
    }

    app.world_mut().entity_mut(entity).insert(controller());
    tick(&mut app);
    let back = native(&mut app, entity, case.read);
    assert!(close(&back, &created), "{what}: back {back:?}");
    assert!(
        errors_of(&app, entity).len() <= 1,
        "{what}: {:?}",
        errors_of(&app, entity)
    );
    assert!(changes_of(&app, entity).is_empty(), "{what}");
    assert!(consistent(&mut app));
    Ok(())
}

fn check(case: &Setting) -> TestResult {
    for substeps in [1, 2] {
        applies_live(case, substeps)?;
    }
    Ok(())
}

#[test]
fn max_slope_angle_is_applied_live() -> TestResult {
    let angle = 30.0_f32.to_radians();
    check(&Setting {
        change: CharacterChange::MaxSlopeAngle,
        valid: controller().with_max_slope_angle(angle),
        want: vec![angle.cos()],
        invalid: Some(controller().with_max_slope_angle(2.0)),
        read: |c| vec![c.cos_max_slope_angle()],
    })?;
    // Witness: on a 40-degree ramp the ground turns steep after the next update and walkable
    // again when the 50-degree default is back.
    for substeps in [1, 2] {
        let (mut app, _) = scene(settings(substeps));
        install_walk(&mut app);
        let slope = 40.0_f32.to_radians();
        ramp(&mut app, Vec3::new(0.5, 0.0, 0.0), slope, 8.0);
        let entity = spawn_character(
            &mut app,
            Vec3::new(2.5, 2.0 * slope.tan() + 0.02, 0.0),
            Walk::new(Vec3::ZERO),
        );
        run(&mut app, 10);
        let state = |app: &App| status(app, entity).ground_state();
        assert_eq!(state(&app), GroundState::OnGround, "substeps {substeps}");
        app.world_mut()
            .entity_mut(entity)
            .insert(controller().with_max_slope_angle(angle));
        tick(&mut app);
        assert_eq!(
            state(&app),
            GroundState::OnSteepGround,
            "substeps {substeps}"
        );
        app.world_mut().entity_mut(entity).insert(controller());
        tick(&mut app);
        assert_eq!(state(&app), GroundState::OnGround, "substeps {substeps}");
    }
    Ok(())
}

#[test]
fn mass_is_applied_live() -> TestResult {
    check(&Setting {
        change: CharacterChange::Mass,
        valid: controller().with_mass(80.0),
        want: vec![80.0],
        invalid: Some(controller().with_mass(-1.0)),
        read: |c| vec![c.mass()],
    })
}

const BOX: f32 = 0.25;

/// Three stacked 125 kg boxes (friction 0.5) at x = 1 and a walker toward them at 1 m/s with
/// 300 N, which moves nothing; after 60 ticks the strength goes to 600 N live. The mean box x
/// before and 120 ticks after the change.
fn push_after_live_strength(substeps: u32) -> (f32, f32) {
    let (mut app, _) = scene(settings(substeps));
    install_walk(&mut app);
    let boxes: Vec<Entity> = (0..3)
        .map(|i| {
            app.world_mut()
                .spawn((
                    RigidBody::Dynamic,
                    Collider::cuboid(Vec3::splat(BOX)).expect("valid box"),
                    Friction(0.5),
                    Transform::from_xyz(1.0, BOX + 2.0 * BOX * i as f32, 0.0),
                ))
                .id()
        })
        .collect();
    let hero = spawn_character(&mut app, Vec3::ZERO, (Walk::new(Vec3::X),));
    app.world_mut()
        .entity_mut(hero)
        .insert(controller().with_max_strength(300.0));
    let mean = |app: &App| boxes.iter().map(|&b| position(app, b).x).sum::<f32>() / 3.0;
    run(&mut app, 60);
    let before = mean(&app);
    app.world_mut()
        .entity_mut(hero)
        .insert(controller().with_max_strength(600.0));
    run(&mut app, 120);
    (before, mean(&app))
}

#[test]
fn max_strength_is_applied_live() -> TestResult {
    check(&Setting {
        change: CharacterChange::MaxStrength,
        valid: controller().with_max_strength(600.0),
        want: vec![600.0],
        invalid: Some(controller().with_max_strength(-1.0)),
        read: |c| vec![c.max_strength()],
    })?;
    // Witness: 300 N moves no box of the stack, 600 N set live pushes it (observed thresholds,
    // `law_characters_motion`).
    for substeps in [1, 2] {
        let (before, after) = push_after_live_strength(substeps);
        assert!((before - 1.0).abs() < 0.01, "substeps {substeps}: {before}");
        assert!(after > 1.5, "substeps {substeps}: {after}");
    }
    Ok(())
}

#[test]
fn enhanced_internal_edge_removal_is_applied_live() -> TestResult {
    // The setter cannot fail: apply, then toggle back.
    check(&Setting {
        change: CharacterChange::EnhancedInternalEdgeRemoval,
        valid: controller().with_enhanced_internal_edge_removal(true),
        want: vec![1.0],
        invalid: None,
        read: |c| vec![f32::from(u8::from(c.enhanced_internal_edge_removal()))],
    })
}

#[test]
fn max_num_hits_is_applied_live() -> TestResult {
    check(&Setting {
        change: CharacterChange::MaxNumHits,
        valid: controller().with_max_num_hits(MAX_CHARACTER_HITS),
        want: vec![MAX_CHARACTER_HITS as f32],
        invalid: Some(controller().with_max_num_hits(MAX_CHARACTER_HITS + 1)),
        read: |c| vec![c.max_num_hits() as f32],
    })?;
    // Witness: next to two boxes on the ground, one hit is not enough after the next update.
    for substeps in [1, 2] {
        let (mut app, _) = scene(settings(substeps));
        for x in [-0.56, 0.56] {
            slab(&mut app, Vec3::new(x, 0.5, 0.0), Vec3::splat(BOX));
        }
        let entity = spawn_character(&mut app, Vec3::ZERO, ());
        run(&mut app, 2);
        let exceeded = |app: &App| status(app, entity).max_hits_exceeded();
        assert!(!exceeded(&app), "substeps {substeps}");
        assert!(status(&app, entity).contacts().len() >= 2, "GATE broken");
        app.world_mut()
            .entity_mut(entity)
            .insert(controller().with_max_num_hits(1));
        tick(&mut app);
        assert!(exceeded(&app), "substeps {substeps}");
    }
    Ok(())
}

#[test]
fn hit_reduction_cos_max_angle_is_applied_live() -> TestResult {
    check(&Setting {
        change: CharacterChange::HitReductionCosMaxAngle,
        valid: controller().with_hit_reduction_cos_max_angle(0.9),
        want: vec![0.9],
        invalid: Some(controller().with_hit_reduction_cos_max_angle(f32::NAN)),
        read: |c| vec![c.hit_reduction_cos_max_angle()],
    })
}

#[test]
fn supporting_volume_is_applied_live() -> TestResult {
    // Only the constant changes: a comparison of the normal alone misses it.
    check(&Setting {
        change: CharacterChange::SupportingVolume,
        valid: controller().with_supporting_volume((Vec3::Y, -0.5)),
        want: vec![0.0, 1.0, 0.0, -0.5],
        invalid: Some(controller().with_supporting_volume((Vec3::new(0.0, 2.0, 0.0), -0.5))),
        read: |c| {
            let (normal, constant) = c.supporting_volume();
            vec![normal.x, normal.y, normal.z, constant]
        },
    })
}

#[test]
fn shape_offset_is_applied_live() -> TestResult {
    let offset = Vec3::new(0.0, 0.9, 0.0);
    check(&Setting {
        change: CharacterChange::ShapeOffset,
        valid: controller().with_shape_offset(offset),
        want: vec![0.0, 0.9, 0.0],
        invalid: Some(controller().with_shape_offset(Vec3::new(0.0, 3000.0, 0.0))),
        read: |c| {
            let offset = c.shape_offset();
            vec![offset.x, offset.y, offset.z]
        },
    })?;
    // Witness: the inner body moves by the change of the offset (on a paused tick: an update
    // would stick the raised shape back to the floor).
    for substeps in [1, 2] {
        let (mut app, _) = scene(settings(substeps));
        let inner = controller().with_inner_body(Some(ObjectLayer::MOVING));
        let entity = spawn_character(&mut app, Vec3::ZERO, ());
        app.world_mut().entity_mut(entity).insert(inner);
        run(&mut app, 2);
        let inner_y = |app: &mut App| -> Real {
            let body = native(app, entity, |c| c.inner_body()).expect("GATE broken: no inner body");
            app.world()
                .resource::<JoltWorld>()
                .body(body)
                .expect("GATE broken: no inner body")
                .position()
                .y
        };
        let before = inner_y(&mut app);
        app.world_mut().resource_mut::<PhysicsPaused>().0 = true;
        app.world_mut()
            .entity_mut(entity)
            .insert(inner.with_shape_offset(offset));
        tick(&mut app);
        let moved = inner_y(&mut app) - before;
        let delta =
            Real::from(offset.y - characters_support::HALF_HEIGHT - characters_support::RADIUS);
        assert!(
            (moved - delta).abs() < 1e-4 as Real,
            "substeps {substeps}: moved {moved}, want {delta}"
        );
        assert!(errors_of(&app, entity).is_empty());
    }
    Ok(())
}

#[test]
fn a_creation_with_too_many_hits_fails() -> TestResult {
    for substeps in [1, 2] {
        let (mut app, _) = scene(settings(substeps));
        let entity = app
            .world_mut()
            .spawn((
                controller().with_max_num_hits(MAX_CHARACTER_HITS + 1),
                capsule(),
                Transform::default(),
            ))
            .id();
        run(&mut app, 3);
        let failures: Vec<_> = collected::<CharacterCreationFailed>(&app)
            .iter()
            .filter(|m| m.entity == entity)
            .map(|m| m.error)
            .collect();
        assert!(
            matches!(
                failures[..],
                [CharacterCreationError::Native(
                    CharacterError::InvalidValue(_)
                )]
            ),
            "substeps {substeps}: {failures:?}"
        );
        assert_eq!(character_of(&mut app, entity), None);
    }
    Ok(())
}

#[test]
fn a_refused_setting_is_kept_apart_per_field() -> TestResult {
    for substeps in [1, 2] {
        let (mut app, _) = scene(settings(substeps));
        let entity = spawn_character(&mut app, Vec3::ZERO, ());
        tick(&mut app);
        // Two different refused values: one shared refusal slot would resend the first.
        let both = controller().with_mass(-1.0).with_max_strength(-2.0);
        app.world_mut().entity_mut(entity).insert(both);
        run(&mut app, 3);
        // One field fixed, the other still refused with the same value: nothing new.
        app.world_mut()
            .entity_mut(entity)
            .insert(both.with_mass(80.0));
        run(&mut app, 3);
        let errors = errors_of(&app, entity);
        assert!(
            matches!(
                errors[..],
                [
                    CharacterInputError::Setting(CharacterChange::Mass, _),
                    CharacterInputError::Setting(CharacterChange::MaxStrength, _),
                ]
            ),
            "substeps {substeps}: {errors:?}"
        );
        assert_eq!(native(&mut app, entity, |c| c.mass()), 80.0);
        assert_eq!(native(&mut app, entity, |c| c.max_strength()), 100.0);
    }
    Ok(())
}

#[test]
fn a_refused_value_sent_again_after_a_valid_one_is_reported_again() -> TestResult {
    for substeps in [1, 2] {
        let (mut app, _) = scene(settings(substeps));
        let entity = spawn_character(&mut app, Vec3::ZERO, ());
        tick(&mut app);
        let refused = controller().with_mass(-1.0);
        app.world_mut().entity_mut(entity).insert(refused);
        run(&mut app, 2);
        app.world_mut()
            .entity_mut(entity)
            .insert(controller().with_mass(80.0));
        run(&mut app, 2);
        app.world_mut().entity_mut(entity).insert(refused);
        run(&mut app, 2);
        let errors = errors_of(&app, entity);
        assert!(
            matches!(
                errors[..],
                [
                    CharacterInputError::Setting(CharacterChange::Mass, _),
                    CharacterInputError::Setting(CharacterChange::Mass, _),
                ]
            ),
            "substeps {substeps}: {errors:?}"
        );
        assert_eq!(native(&mut app, entity, |c| c.mass()), 80.0);
    }
    Ok(())
}

#[test]
fn a_value_setting_applies_while_held() -> TestResult {
    for substeps in [1, 2] {
        let (mut app, _) = scene(settings(substeps));
        let entity = spawn_character(&mut app, Vec3::ZERO, ());
        tick(&mut app);
        let parent = app.world_mut().spawn(Transform::default()).id();
        app.world_mut().entity_mut(entity).insert(ChildOf(parent));
        tick(&mut app);
        app.world_mut()
            .entity_mut(entity)
            .insert(controller().with_mass(80.0));
        tick(&mut app);
        assert_eq!(
            native(&mut app, entity, |c| c.mass()),
            80.0,
            "substeps {substeps}"
        );
        assert_eq!(changes_of(&app, entity), [CharacterChange::Parent]);
        assert!(errors_of(&app, entity).is_empty());
    }
    Ok(())
}

#[test]
fn a_second_mass_that_fails_the_weight_check_is_reported() -> TestResult {
    // mass * g * dt > 1e9 for both masses: 8e5 * 1e5 / 64 = 1.25e9 and 9e5 * 1e5 / 64 = 1.4e9.
    let heavy = WorldSettings::default().gravity(oxijolt::Vec3::new(0.0, -1.0e5, 0.0));
    for substeps in [1, 2] {
        let (mut app, _) = scene(JoltSettings::new(heavy.clone()).with_substeps(substeps));
        let entity = app
            .world_mut()
            .spawn((
                controller().with_mass(8.0e5),
                capsule(),
                Transform::default(),
            ))
            .id();
        run(&mut app, 3);
        app.world_mut()
            .entity_mut(entity)
            .insert(controller().with_mass(9.0e5));
        run(&mut app, 3);
        let errors = errors_of(&app, entity);
        assert!(
            matches!(
                errors[..],
                [
                    CharacterInputError::Update(CharacterError::InvalidValue(_)),
                    CharacterInputError::Update(CharacterError::InvalidValue(_)),
                ]
            ),
            "substeps {substeps}: {errors:?}"
        );
        assert_eq!(native(&mut app, entity, |c| c.mass()), 9.0e5);
    }
    Ok(())
}

/// One live input that can be refused: an edit oxijolt refuses, a valid edit, the error it is
/// reported with and the value the hatch getter reads.
struct Refusable {
    what: &'static str,
    refused: CharacterController,
    valid: CharacterController,
    reported: fn(&CharacterInputError) -> bool,
    read: fn(&CharacterRef<'_>) -> Vec<f32>,
}

fn is_setting(error: &CharacterInputError, change: CharacterChange) -> bool {
    matches!(error, CharacterInputError::Setting(c, _) if *c == change)
}

fn refusables() -> [Refusable; 8] {
    let c = controller();
    [
        Refusable {
            what: "max_slope_angle",
            refused: c.with_max_slope_angle(2.0),
            valid: c.with_max_slope_angle(30.0_f32.to_radians()),
            reported: |e| is_setting(e, CharacterChange::MaxSlopeAngle),
            read: |c| vec![c.cos_max_slope_angle()],
        },
        Refusable {
            what: "mass",
            refused: c.with_mass(-1.0),
            valid: c.with_mass(80.0),
            reported: |e| is_setting(e, CharacterChange::Mass),
            read: |c| vec![c.mass()],
        },
        Refusable {
            what: "max_strength",
            refused: c.with_max_strength(-1.0),
            valid: c.with_max_strength(600.0),
            reported: |e| is_setting(e, CharacterChange::MaxStrength),
            read: |c| vec![c.max_strength()],
        },
        Refusable {
            what: "max_num_hits",
            refused: c.with_max_num_hits(MAX_CHARACTER_HITS + 1),
            valid: c.with_max_num_hits(MAX_CHARACTER_HITS),
            reported: |e| is_setting(e, CharacterChange::MaxNumHits),
            read: |c| vec![c.max_num_hits() as f32],
        },
        Refusable {
            what: "hit_reduction_cos_max_angle",
            refused: c.with_hit_reduction_cos_max_angle(f32::NAN),
            valid: c.with_hit_reduction_cos_max_angle(0.9),
            reported: |e| is_setting(e, CharacterChange::HitReductionCosMaxAngle),
            read: |c| vec![c.hit_reduction_cos_max_angle()],
        },
        Refusable {
            what: "supporting_volume",
            refused: c.with_supporting_volume((Vec3::new(0.0, 2.0, 0.0), -0.5)),
            valid: c.with_supporting_volume((Vec3::Y, -0.5)),
            reported: |e| is_setting(e, CharacterChange::SupportingVolume),
            read: |c| {
                let (normal, constant) = c.supporting_volume();
                vec![normal.x, normal.y, normal.z, constant]
            },
        },
        Refusable {
            what: "shape_offset",
            refused: c.with_shape_offset(Vec3::new(0.0, 3000.0, 0.0)),
            valid: c.with_shape_offset(Vec3::new(0.0, 0.9, 0.0)),
            reported: |e| is_setting(e, CharacterChange::ShapeOffset),
            read: |c| {
                let offset = c.shape_offset();
                vec![offset.x, offset.y, offset.z]
            },
        },
        Refusable {
            what: "penetration_recovery_speed",
            refused: c.with_penetration_recovery_speed(2.0),
            valid: c.with_penetration_recovery_speed(0.5),
            reported: |e| matches!(e, CharacterInputError::PenetrationRecoverySpeed(_)),
            read: |c| vec![c.penetration_recovery_speed()],
        },
    ]
}

#[test]
fn a_refused_value_sent_again_after_the_applied_one_is_reported_again() -> TestResult {
    // Every row runs; the failing ones are listed together.
    let mut failures = Vec::new();
    for substeps in [1, 2] {
        for case in refusables() {
            let what = format!("{}, substeps {substeps}", case.what);
            let (mut app, _) = scene(settings(substeps));
            let entity = spawn_character(&mut app, Vec3::ZERO, ());
            tick(&mut app);
            let created = native(&mut app, entity, case.read);
            // Refused X, back to the applied value, X; then a valid Y and X again. Y is held for
            // one tick only: a second tick at the applied Y would clear the refusal of X anyway.
            let steps = [
                (case.refused, 1, 2),
                (controller(), 0, 2),
                (case.refused, 1, 2),
                (case.valid, 0, 1),
                (case.refused, 1, 2),
            ];
            let mut reports = 0;
            let mut held = created.clone();
            let before = failures.len();
            for (i, (edit, more, ticks)) in steps.into_iter().enumerate() {
                app.world_mut().entity_mut(entity).insert(edit);
                run(&mut app, ticks);
                reports += more;
                let errors = errors_of(&app, entity);
                if errors.len() != reports || !errors.iter().all(case.reported) {
                    failures.push(format!("{what}, step {i}: {errors:?}"));
                    break;
                }
                let now = native(&mut app, entity, case.read);
                if more == 0 {
                    held = now;
                } else if !close(&now, &held) {
                    // A refused value leaves the native one as it was.
                    failures.push(format!("{what}, step {i}: {now:?}, held {held:?}"));
                    break;
                }
            }
            assert!(
                failures.len() > before || !close(&held, &created),
                "GATE broken: {what}: Y is the creation value"
            );
            assert!(changes_of(&app, entity).is_empty(), "{what}");
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
    Ok(())
}

#[test]
fn a_refused_offset_sent_again_after_the_applied_one_while_held_is_reported_again() -> TestResult {
    for substeps in [1, 2] {
        let (mut app, _) = scene(settings(substeps));
        let entity = spawn_character(&mut app, Vec3::ZERO, ());
        tick(&mut app);
        let refused = controller().with_shape_offset(Vec3::new(0.0, 3000.0, 0.0));
        app.world_mut().entity_mut(entity).insert(refused);
        run(&mut app, 2);
        // Held: the geometry waits, the offset goes back to the applied one and to X again.
        let parent = app.world_mut().spawn(Transform::default()).id();
        app.world_mut().entity_mut(entity).insert(ChildOf(parent));
        tick(&mut app);
        app.world_mut().entity_mut(entity).insert(controller());
        tick(&mut app);
        app.world_mut().entity_mut(entity).insert(refused);
        tick(&mut app);
        app.world_mut().entity_mut(entity).remove::<ChildOf>();
        run(&mut app, 2);
        let errors = errors_of(&app, entity);
        assert!(
            matches!(
                errors[..],
                [
                    CharacterInputError::Setting(CharacterChange::ShapeOffset, _),
                    CharacterInputError::Setting(CharacterChange::ShapeOffset, _),
                ]
            ),
            "substeps {substeps}: {errors:?}"
        );
        assert_eq!(changes_of(&app, entity), [CharacterChange::Parent]);
        let offset = native(&mut app, entity, |c| c.shape_offset());
        let applied = controller().shape_offset();
        assert!(
            close(&[offset.x, offset.y, offset.z], &applied.to_array()),
            "substeps {substeps}: {offset:?}"
        );
    }
    Ok(())
}
