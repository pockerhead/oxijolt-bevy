//! Live changes of characters on the engine: the shape-change depth, the inner-body pre-check, the
//! offset that comes back when a shape does not fit, the same-shape skip that keeps world states
//! restorable, and the ground velocity refresh after a step, proven on a real `PhysicsWorld`.
//!
//! Every test checks its native input first (`GATE broken: ...`), then the outcome.

use std::collections::BTreeMap;
use std::error::Error;
use std::sync::Arc;

use oxijolt::{
    BodySettings, CharacterError, ExtendedUpdateSettings, ObjectLayer, RVec3, Shape, StateError,
    Vec3, WorldSettings,
};

use super::characters::{DT, HALF_HEIGHT, RADIUS, at, capsule, character, prepare};
use super::support::{TestResult, body, engine, engine_with};
use crate::engine::Engine;
use crate::engine::characters::{CharacterInput, CharacterScope, GeometryOutcome};

/// The owner of the test character.
const OWNER: u64 = 100;
/// The owner of the static ceiling.
const CEILING: u64 = 1;
/// The underside of the ceiling, metres.
const CEILING_BOTTOM: f32 = 2.0;

/// The creation offset of the test characters: the capsule's centre above the feet.
fn feet_offset() -> Vec3 {
    Vec3::new(0.0, HALF_HEIGHT + RADIUS, 0.0)
}

fn bits(v: Vec3) -> [u32; 3] {
    [v.x, v.y, v.z].map(f32::to_bits)
}

#[allow(
    clippy::useless_conversion,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
fn rbits(v: RVec3) -> [u64; 3] {
    [f64::from(v.x), f64::from(v.y), f64::from(v.z)].map(f64::to_bits)
}

/// A static slab whose underside is at `CEILING_BOTTOM`, owned by `CEILING`.
fn ceiling(engine: &mut Engine) -> Result<(), Box<dyn Error>> {
    // Half height 0.5 m: the centre is 0.5 m above `CEILING_BOTTOM`.
    let slab = Arc::new(Shape::new_box(Vec3::new(5.0, 0.5, 5.0))?);
    let settings = BodySettings::new_static().position(at(0.0, 2.5, 0.0));
    engine.queue_body(body(&slab, CEILING, None, CEILING, settings));
    Ok(())
}

/// A capsule of radius `RADIUS` whose top, with the creation offset, is at `top` (character at
/// the origin).
fn capsule_with_top(top: f32) -> Result<Arc<Shape>, Box<dyn Error>> {
    let half_height = top - feet_offset().y - RADIUS;
    Ok(Arc::new(Shape::new_capsule(half_height, RADIUS)?))
}

/// An engine with the ceiling and one character of `OWNER` at the origin under it.
fn under_ceiling(
    settings: WorldSettings,
    inner_body: Option<ObjectLayer>,
) -> Result<Engine, Box<dyn Error>> {
    let mut engine = engine_with(settings)?;
    ceiling(&mut engine)?;
    engine.queue_character(character(OWNER, 2, at(0.0, 0.0, 0.0), inner_body)?);
    prepare(&mut engine)?;
    if engine.character_of(OWNER).is_none() {
        return Err("GATE broken: no character".into());
    }
    Ok(engine)
}

fn shape_offset(engine: &Engine) -> Result<Vec3, Box<dyn Error>> {
    let id = engine
        .character_of(OWNER)
        .ok_or("GATE broken: no character")?;
    Ok(engine.world().character(id)?.shape_offset())
}

fn inner_position(engine: &Engine) -> Result<RVec3, Box<dyn Error>> {
    let id = engine
        .character_of(OWNER)
        .ok_or("GATE broken: no character")?;
    let inner = engine
        .world()
        .character(id)?
        .inner_body()
        .ok_or("GATE broken: no inner body")?;
    Ok(engine.world().body(inner)?.position())
}

fn fitted(outcome: Option<GeometryOutcome>) -> bool {
    matches!(
        outcome,
        Some(GeometryOutcome::Fitted {
            offset_error: None,
            inner_error: None,
            ..
        })
    )
}

#[test]
fn shape_change_depth_follows_the_world_slop() -> TestResult {
    // Slop 0.2 m: the limit is 1.5 x 0.2 = 0.3 m. Jolt subtracts the character padding (0.02 m)
    // from contact distances, so a capsule 0.20 m into the ceiling is 0.22 m deep for the test
    // (fits, 0.08 m below the limit) and one 0.35 m into it is 0.37 m deep (refused, 0.07 m above).
    // At the default slop (0.03 m limit) both are refused.
    let scope = CharacterScope::default();
    let settings = WorldSettings::default().penetration_slop(0.2);
    for (into, fits) in [(0.20, true), (0.35, false)] {
        let mut engine = under_ceiling(settings.clone(), None)?;
        let tall = capsule_with_top(CEILING_BOTTOM + into)?;
        let outcome = engine.set_character_geometry(OWNER, &tall, None, &scope);
        assert_eq!(fitted(outcome.clone()), fits, "{into} m: {outcome:?}");
        if !fits {
            assert_eq!(
                outcome,
                Some(GeometryOutcome::DidNotFit { offset_error: None }),
                "{into} m"
            );
        }
        assert_eq!(engine.same_character_shape(OWNER, &tall), fits, "{into} m");
    }
    Ok(())
}

#[test]
fn an_inner_body_shape_the_body_rule_refuses_is_caught_by_the_pre_check() -> TestResult {
    let engine = under_ceiling(WorldSettings::default(), Some(ObjectLayer::MOVING))?;
    let speck = Shape::new_sphere(1e-20)?;
    assert!(
        matches!(
            engine.check_inner_body_shape(OWNER, &speck),
            Some(Err(CharacterError::InvalidValue(_)))
        ),
        "{:?}",
        engine.check_inner_body_shape(OWNER, &speck)
    );
    let fine = capsule()?;
    assert_eq!(engine.check_inner_body_shape(OWNER, &fine), Some(Ok(())));

    // The hazard the pre-check guards: oxijolt's `set_shape` takes the shape, its
    // `set_inner_body_shape` refuses it, so without the check the two would part.
    let mut engine = under_ceiling(WorldSettings::default(), Some(ObjectLayer::MOVING))?;
    let id = engine.character_of(OWNER).ok_or("GATE broken")?;
    let mut character = engine.world_mut().character_mut(id)?;
    assert_eq!(
        character.set_shape(&speck, 0.03, &oxijolt::QueryFilter::new()),
        Ok(true)
    );
    assert!(
        matches!(
            character.set_inner_body_shape(&speck),
            Err(CharacterError::InvalidValue(_))
        ),
        "the inner body takes a speck now: retire the pre-check"
    );

    // Without an inner body there is nothing to check.
    let plain = under_ceiling(WorldSettings::default(), None)?;
    assert_eq!(plain.check_inner_body_shape(OWNER, &speck), Some(Ok(())));
    Ok(())
}

#[test]
fn a_did_not_fit_restores_the_offset_and_the_inner_body_position() -> TestResult {
    let mut engine = under_ceiling(WorldSettings::default(), Some(ObjectLayer::MOVING))?;
    let (offset, inner) = (shape_offset(&engine)?, inner_position(&engine)?);
    if bits(offset) != bits(feet_offset()) {
        return Err(format!("GATE broken: offset {offset:?}").into());
    }
    let tall = capsule_with_top(CEILING_BOTTOM + 0.3)?;
    let raised = Vec3::new(0.0, feet_offset().y + 0.2, 0.0);
    let outcome = engine.set_character_geometry(
        OWNER,
        &tall,
        Some((raised, feet_offset())),
        &CharacterScope::default(),
    );
    assert_eq!(
        outcome,
        Some(GeometryOutcome::DidNotFit { offset_error: None })
    );
    assert_eq!(bits(shape_offset(&engine)?), bits(offset));
    assert_eq!(rbits(inner_position(&engine)?), rbits(inner));
    assert!(!engine.same_character_shape(OWNER, &tall));
    Ok(())
}

#[test]
fn a_fit_with_a_new_offset_tests_at_the_new_offset() -> TestResult {
    // At the creation offset the long capsule reaches 0.1 m into the ceiling (refused at the
    // default slop); 0.3 m lower it stays 0.2 m below it.
    let mut engine = under_ceiling(WorldSettings::default(), Some(ObjectLayer::MOVING))?;
    let long = capsule_with_top(CEILING_BOTTOM + 0.1)?;
    let lowered = Vec3::new(0.0, feet_offset().y - 0.3, 0.0);
    let outcome = engine.set_character_geometry(
        OWNER,
        &long,
        Some((lowered, feet_offset())),
        &CharacterScope::default(),
    );
    assert!(fitted(outcome.clone()), "{outcome:?}");
    assert_eq!(bits(shape_offset(&engine)?), bits(lowered));
    assert!(engine.same_character_shape(OWNER, &long));

    // The same shape at the creation offset does not fit: the scene has the power to tell.
    let mut control = under_ceiling(WorldSettings::default(), Some(ObjectLayer::MOVING))?;
    let outcome = control.set_character_geometry(OWNER, &long, None, &CharacterScope::default());
    assert_eq!(
        outcome,
        Some(GeometryOutcome::DidNotFit { offset_error: None }),
        "GATE broken: the long capsule fits at the old offset"
    );
    Ok(())
}

#[test]
fn the_same_shape_again_keeps_world_states_restorable() -> TestResult {
    let mut engine = engine()?;
    let request = character(OWNER, 1, at(0.0, 0.0, 0.0), Some(ObjectLayer::MOVING))?;
    let shape = Arc::clone(&request.shape);
    engine.queue_character(request);
    prepare(&mut engine)?;

    let state = engine.world().save_state();
    assert!(engine.same_character_shape(OWNER, &shape));
    assert!(!engine.same_character_shape(OWNER, &capsule()?));
    assert_eq!(engine.world_mut().restore_state(&state), Ok(()));

    // What the skip avoids: setting the same shape again goes through the inner body, which
    // makes the saved state unrestorable.
    let outcome = engine.set_character_geometry(OWNER, &shape, None, &CharacterScope::default());
    assert!(fitted(outcome.clone()), "GATE broken: {outcome:?}");
    assert_eq!(
        engine.world_mut().restore_state(&state),
        Err(StateError::WorldChanged)
    );
    Ok(())
}

/// The bodies of `engine` as bits: position, rotation, velocities and activation, by owner.
type BodyBits = Vec<(u64, [u64; 3], [u32; 4], [u32; 3], [u32; 3], bool)>;

fn body_bits(engine: &Engine) -> Result<BodyBits, Box<dyn Error>> {
    let mut out = Vec::new();
    for (owner, id, _) in engine.body_records() {
        let body = engine.world().body(id)?;
        out.push((
            owner,
            rbits(body.position()),
            {
                let q = body.rotation();
                [q.x, q.y, q.z, q.w].map(f32::to_bits)
            },
            bits(body.linear_velocity()),
            bits(body.angular_velocity()),
            body.is_active(),
        ));
    }
    Ok(out)
}

const FLOOR: u64 = 1;
const PLATFORM: u64 = 2;

/// A character (mass 0, max strength 0) standing still on a 100 kg platform pushed by 100 N over
/// a frictionless floor, for 120 steps; `after_step` runs after every step.
fn platform_run(
    after_step: impl Fn(&mut Engine) -> Result<(), Box<dyn Error>>,
) -> Result<BodyBits, Box<dyn Error>> {
    let mut engine = engine()?;
    let floor = Arc::new(Shape::new_box(Vec3::new(50.0, 0.5, 50.0))?);
    let floor_settings = BodySettings::new_static()
        .position(at(0.0, -0.5, 0.0))
        .friction(0.0);
    engine.queue_body(body(&floor, FLOOR, None, FLOOR, floor_settings));
    let deck = Arc::new(Shape::new_box(Vec3::new(3.0, 0.5, 3.0))?);
    let deck_settings = BodySettings::new_dynamic()
        .position(at(0.0, 0.5, 0.0))
        .friction(0.0)
        .mass(100.0);
    engine.queue_body(body(&deck, PLATFORM, None, PLATFORM, deck_settings));
    let mut request = character(OWNER, 3, at(0.0, 1.0, 0.0), None)?;
    request.spec.mass = 0.0;
    request.spec.max_strength = 0.0;
    engine.queue_character(request);
    prepare(&mut engine)?;
    let platform = engine.body_of(PLATFORM).ok_or("GATE broken: no platform")?;
    let input = CharacterInput {
        velocity: Vec3::ZERO,
        settings: ExtendedUpdateSettings::default(),
        scope: CharacterScope::default(),
    };
    let inputs = BTreeMap::from([(OWNER, input)]);
    for tick in 0..120_u64 {
        engine
            .world_mut()
            .body_mut(platform)?
            .add_force(Vec3::new(100.0, 0.0, 0.0))?;
        engine.clear_updated_characters();
        let results = engine.update_characters(DT, &inputs);
        if results.iter().any(|(_, result)| result.is_err()) {
            return Err(format!("GATE broken: {results:?}").into());
        }
        if !engine.step(DT, 1, tick + 1)?.is_complete() {
            return Err("GATE broken: incomplete step".into());
        }
        after_step(&mut engine)?;
    }
    body_bits(&engine)
}

#[test]
fn refreshing_the_ground_velocity_changes_no_body() -> TestResult {
    let plain = platform_run(|_| Ok(()))?;
    let refreshed = platform_run(|engine| {
        let platform = engine.body_of(PLATFORM).ok_or("GATE broken")?;
        let velocity = engine.world().body(platform)?.linear_velocity();
        let refreshed = engine.refresh_ground_velocities();
        // Zero angular velocity: Jolt's ground velocity is the platform's linear velocity.
        if refreshed != [(OWNER, velocity)] {
            return Err(
                format!("GATE broken: refreshed {refreshed:?}, platform {velocity:?}").into(),
            );
        }
        Ok(())
    })?;
    assert_eq!(plain, refreshed);

    // Power: a refresh that also writes the platform's velocity (a value 1e-3 m/s off) is seen.
    let sabotaged = platform_run(|engine| {
        engine.refresh_ground_velocities();
        let platform = engine.body_of(PLATFORM).ok_or("GATE broken")?;
        let velocity = engine.world().body(platform)?.linear_velocity();
        engine
            .world_mut()
            .body_mut(platform)?
            .set_linear_velocity(Vec3::new(velocity.x + 1e-3, velocity.y, velocity.z))?;
        Ok(())
    })?;
    assert_ne!(plain, sabotaged, "GATE broken: the comparison has no power");
    Ok(())
}

#[test]
fn the_updated_list_is_this_ticks() -> TestResult {
    const OTHER: u64 = 101;
    let mut engine = engine()?;
    super::characters::ground(&mut engine, 1)?;
    engine.queue_character(character(OWNER, 2, at(0.0, 0.0, 0.0), None)?);
    engine.queue_character(character(OTHER, 3, at(3.0, 0.0, 0.0), None)?);
    prepare(&mut engine)?;
    let valid = CharacterInput {
        velocity: Vec3::ZERO,
        settings: ExtendedUpdateSettings::default(),
        scope: CharacterScope::default(),
    };
    let invalid = CharacterInput {
        settings: ExtendedUpdateSettings::default().walk_stairs_min_step_forward(-1.0),
        ..valid.clone()
    };
    let inputs = BTreeMap::from([(OWNER, invalid), (OTHER, valid)]);
    engine.clear_updated_characters();
    let results = engine.update_characters(DT, &inputs);
    let refused: Vec<bool> = results.iter().map(|(_, result)| result.is_err()).collect();
    if refused != [true, false] {
        return Err(format!("GATE broken: {results:?}").into());
    }
    assert_eq!(engine.updated_characters, [OTHER]);
    let refreshed: Vec<u64> = engine
        .refresh_ground_velocities()
        .into_iter()
        .map(|(owner, _)| owner)
        .collect();
    assert_eq!(refreshed, [OTHER]);
    assert!(engine.updated_characters.is_empty());
    assert!(engine.refresh_ground_velocities().is_empty());
    Ok(())
}
