//! The engine's property setters on a real world: they keep the body, its owner and its
//! constraints, a mass change under a constraint is refused, and a refused value changes nothing.

use oxijolt::{
    Activation, AnyConstraintId, BodyError, BodyId, BodySettings, GroupFilterTableBuilder,
    MotionQuality, MotionType, ObjectLayer,
};

use super::support::{A, AB, B, TestResult, body, cube, engine, hinge};
use crate::engine::Engine;

/// Two dynamic bodies A and B joined by a hinge AB, created in one prepare.
fn hinged() -> Result<(Engine, BodyId, AnyConstraintId), Box<dyn std::error::Error>> {
    let mut engine = engine()?;
    let shape = cube()?;
    for owner in [A, B] {
        engine.queue_body(body(
            &shape,
            owner,
            None,
            owner,
            BodySettings::new_dynamic(),
        ));
    }
    engine.queue_joint(hinge(AB, None, AB, [A, B]));
    let report = engine.prepare();
    assert_eq!(report.creation_failures, []);
    let b = engine.body_of(B).ok_or("body B missing")?;
    let ab = engine.joint_of(AB).ok_or("hinge missing")?;
    Ok((engine, b, ab))
}

#[test]
fn setters_keep_the_body_id_and_constraints() -> TestResult {
    let (mut engine, b, ab) = hinged()?;
    let count = engine.world().body_count();
    let table = GroupFilterTableBuilder::new(1)?.build();
    let group = oxijolt::CollisionGroup::new(&table, 5, 0)?;
    let act = Activation::Activate;

    engine.set_friction(b, 0.9)?;
    engine.set_restitution(b, 0.5)?;
    engine.set_object_layer(b, ObjectLayer::NON_MOVING, act)?;
    engine.set_collision_group(b, Some(&group), act)?;
    engine.set_gravity_factor(b, 0.25)?;
    engine.set_linear_damping(b, 0.3)?;
    engine.set_angular_damping(b, 0.4)?;
    engine.set_motion_quality(b, MotionQuality::LinearCast)?;
    engine.set_motion_quality(b, MotionQuality::Discrete)?;
    engine.set_sensor(b, true, act)?;

    let body = engine.world().body(b)?;
    assert_eq!(body.friction(), 0.9);
    assert_eq!(body.restitution(), 0.5);
    assert_eq!(body.object_layer(), ObjectLayer::NON_MOVING);
    assert!(body.collision_group_is(Some(&group)));
    assert_eq!(body.gravity_factor(), Some(0.25));
    assert_eq!(body.linear_damping(), Some(0.3));
    assert_eq!(body.angular_damping(), Some(0.4));
    assert!(body.is_sensor());
    assert_eq!(body.user_data(), B, "the owner stays in the user data");
    assert_eq!(engine.body_of(B), Some(b));
    assert_eq!(engine.owner_of_body(b), Some(B));
    assert_eq!(engine.joint_of(AB), Some(ab));
    let joints: Vec<_> = engine.world().constraints_of_body(b).collect();
    assert_eq!(joints, [ab]);
    assert_eq!(engine.world().body_count(), count);
    Ok(())
}

#[test]
fn mass_under_a_constraint_is_refused_and_changes_nothing() -> TestResult {
    let (mut engine, b, ab) = hinged()?;
    let mass = engine.world().body(b)?.mass();
    assert_eq!(
        engine.set_mass(b, Some(5.0), Activation::Activate),
        Err(BodyError::UsedByConstraint(b))
    );
    assert_eq!(
        engine.set_mass(b, None, Activation::Activate),
        Err(BodyError::UsedByConstraint(b))
    );
    assert_eq!(engine.world().body(b)?.mass(), mass);
    assert_eq!(engine.joint_of(AB), Some(ab));
    Ok(())
}

#[test]
fn kinematic_mass_is_kept_for_dynamic() -> TestResult {
    let mut engine = engine()?;
    let shape = cube()?;
    engine.queue_body(body(&shape, A, None, A, BodySettings::new_kinematic()));
    engine.prepare();
    let id = engine.body_of(A).ok_or("kinematic body missing")?;

    engine.set_mass(id, Some(7.0), Activation::Activate)?;
    assert_eq!(
        engine.world().body(id)?.mass(),
        None,
        "kinematic reads no mass"
    );
    engine
        .world_mut()
        .body_mut(id)?
        .set_motion_type(MotionType::Dynamic, Activation::Activate)?;
    let mass = engine.world().body(id)?.mass().ok_or("dynamic mass")?;
    assert!(
        (mass - 7.0).abs() < 1e-5,
        "mass {mass}, inverse mass round trip"
    );
    Ok(())
}

#[test]
fn failed_setters_keep_the_field() -> TestResult {
    let mut engine = engine()?;
    let shape = cube()?;
    engine.queue_body(body(&shape, A, None, A, BodySettings::new_dynamic()));
    engine.queue_body(body(&shape, B, None, B, BodySettings::new_dynamic()));
    engine.prepare();
    let a = engine.body_of(A).ok_or("body A missing")?;
    let b = engine.body_of(B).ok_or("body B missing")?;
    let act = Activation::Activate;
    let before = |engine: &Engine, id| -> Result<_, BodyError> {
        let body = engine.world().body(id)?;
        Ok((
            body.friction(),
            body.restitution(),
            body.object_layer(),
            body.gravity_factor(),
            body.linear_damping(),
            body.angular_damping(),
            body.motion_quality(),
            body.is_sensor(),
            body.mass(),
        ))
    };
    let start = before(&engine, a)?;

    assert!(engine.set_friction(a, -1.0).is_err());
    assert!(engine.set_restitution(a, 2.0).is_err());
    assert_eq!(
        engine.set_object_layer(a, ObjectLayer::new(99), act),
        Err(BodyError::UnknownObjectLayer(ObjectLayer::new(99)))
    );
    assert!(engine.set_gravity_factor(a, f32::NAN).is_err());
    assert!(engine.set_linear_damping(a, -1.0).is_err());
    assert!(engine.set_angular_damping(a, -1.0).is_err());
    assert!(engine.set_mass(a, Some(-1.0), act).is_err());
    assert_eq!(before(&engine, a)?, start);

    // A sensor refuses continuous collision detection, and the other way round.
    engine.set_sensor(a, true, act)?;
    assert!(
        engine
            .set_motion_quality(a, MotionQuality::LinearCast)
            .is_err()
    );
    assert_eq!(
        engine.world().body(a)?.motion_quality(),
        Some(MotionQuality::Discrete)
    );
    engine.set_motion_quality(b, MotionQuality::LinearCast)?;
    assert!(engine.set_sensor(b, true, act).is_err());
    assert!(!engine.world().body(b)?.is_sensor());
    Ok(())
}
