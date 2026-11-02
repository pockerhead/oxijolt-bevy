//! Body properties live: a change, insert or removal of a property component reaches the same
//! native body through oxijolt's setter (the `BodyId` stays), also on ticks that do not step; a
//! refusal is reported once per request and keeps the previous value.

mod properties_support;
mod support;

use std::time::Duration;

use bevy::prelude::*;
use oxijolt::{BodyError, MotionQuality, ObjectLayer, QueryFilter, RVec3, RayCast};
use oxijolt_bevy::{
    BodyInputError, Ccd, Collider, CollisionGroup, CollisionLayer, Damping, ExternalForce,
    ExternalImpulse, Friction, GravityScale, JoltWorld, Mass, PhysicsPaused, PhysicsStep,
    Restitution, RigidBody, Sensor,
};
use properties_support::{
    THIRD, app, awake, created, cube, group_table, identity, props, read, rejections,
};
use support::{DT, update, update_with_timestep};

/// One live change on a fresh dynamic cube: `change` edits the entity, `check` reads the native
/// body afterwards.
type Row = (
    &'static str,
    fn(&mut EntityWorldMut),
    fn(&oxijolt::BodyRef<'_>) -> bool,
);

#[test]
fn live_changes_keep_the_body_id() {
    let rows: [Row; 10] = [
        (
            "friction",
            |e| {
                e.insert(Friction(0.8));
            },
            |b| b.friction() == 0.8,
        ),
        (
            "restitution",
            |e| {
                e.insert(Restitution(0.6));
            },
            |b| b.restitution() == 0.6,
        ),
        (
            "layer",
            |e| {
                e.insert(CollisionLayer(THIRD));
            },
            |b| b.object_layer() == THIRD,
        ),
        (
            "gravity",
            |e| {
                e.insert(GravityScale(-0.5));
            },
            |b| b.gravity_factor() == Some(-0.5),
        ),
        (
            "linear damping",
            |e| {
                e.insert(Damping {
                    linear: 0.7,
                    angular: 0.05,
                });
            },
            |b| b.linear_damping() == Some(0.7) && b.angular_damping() == Some(0.05),
        ),
        (
            "angular damping",
            |e| {
                e.insert(Damping {
                    linear: 0.05,
                    angular: 0.9,
                });
            },
            |b| b.linear_damping() == Some(0.05) && b.angular_damping() == Some(0.9),
        ),
        (
            "sensor",
            |e| {
                e.insert(Sensor);
            },
            |b| b.is_sensor(),
        ),
        (
            "ccd",
            |e| {
                e.insert(Ccd);
            },
            |b| b.motion_quality() == Some(MotionQuality::LinearCast),
        ),
        (
            "group",
            |e| {
                let group = oxijolt::CollisionGroup::new(&group_table(), 3, 0).expect("group");
                e.insert(CollisionGroup(group));
            },
            |b| !b.collision_group_is(None),
        ),
        (
            "mass",
            |e| {
                e.insert(Mass(42.0));
            },
            |b| b.mass() == Some(42.0),
        ),
    ];
    for (name, change, check) in rows {
        let mut app = app();
        let entity = cube(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
        update(&mut app, 1, 1);
        let before = identity(&mut app, entity);
        let id = before.0.expect("GATE broken: no body");
        assert!(!read(&app, id, check), "GATE broken: {name} already holds");

        change(&mut app.world_mut().entity_mut(entity));
        update(&mut app, 1, 1);
        assert!(read(&app, id, check), "{name}: not applied natively");
        assert_eq!(
            identity(&mut app, entity),
            before,
            "{name}: identity changed"
        );
        assert_eq!(rejections(&app), [], "{name}");
    }
}

#[test]
fn removed_property_restores_the_default() {
    let mut app = app();
    let group = oxijolt::CollisionGroup::new(&group_table(), 3, 0).expect("group");
    let all = (
        Friction(0.8),
        Restitution(0.6),
        CollisionLayer(THIRD),
        GravityScale(0.5),
        Damping {
            linear: 0.7,
            angular: 0.9,
        },
        CollisionGroup(group),
        Mass(42.0),
    );
    let solid = cube(&mut app, RigidBody::Dynamic, Vec3::ZERO, (all.clone(), Ccd));
    let sensor = cube(&mut app, RigidBody::Dynamic, Vec3::X * 5.0, (all, Sensor));
    let fixed = cube(
        &mut app,
        RigidBody::Static,
        Vec3::X * 10.0,
        CollisionLayer(THIRD),
    );
    let moving_in_ground_layer = cube(
        &mut app,
        RigidBody::Dynamic,
        Vec3::X * 15.0,
        CollisionLayer(ObjectLayer::NON_MOVING),
    );
    let plain = cube(&mut app, RigidBody::Dynamic, Vec3::X * 20.0, ());
    let plain_static = cube(&mut app, RigidBody::Static, Vec3::X * 25.0, ());
    update(&mut app, 1, 1);
    let ids = [
        solid,
        sensor,
        fixed,
        moving_in_ground_layer,
        plain,
        plain_static,
    ]
    .map(|entity| created(&mut app, entity));
    let [
        solid_id,
        sensor_id,
        fixed_id,
        moving_id,
        plain_id,
        plain_static_id,
    ] = ids;
    assert_ne!(props(&app, solid_id), props(&app, plain_id), "GATE broken");

    for entity in [solid, sensor, fixed, moving_in_ground_layer] {
        app.world_mut().entity_mut(entity).remove::<(
            Friction,
            Restitution,
            CollisionLayer,
            GravityScale,
            Damping,
            CollisionGroup,
            Mass,
            Sensor,
            Ccd,
        )>();
    }
    update(&mut app, 1, 1);
    assert_eq!(rejections(&app), []);
    let plain_props = props(&app, plain_id);
    assert_eq!(props(&app, solid_id), plain_props, "solid body");
    assert_eq!(props(&app, sensor_id), plain_props, "sensor body");
    assert_eq!(props(&app, moving_id), plain_props, "moving body");
    assert_eq!(props(&app, moving_id).layer, ObjectLayer::MOVING);
    assert_eq!(props(&app, fixed_id), props(&app, plain_static_id));
    assert_eq!(props(&app, fixed_id).layer, ObjectLayer::NON_MOVING);
}

/// Property changes and an impulse on a tick that `halt` keeps from stepping: the properties
/// apply, the impulse waits.
fn property_changes_apply_on_halted_ticks(halt: fn(&mut App, bool)) {
    let mut app = app();
    let entity = cube(&mut app, RigidBody::Dynamic, Vec3::ZERO, Damping::ZERO);
    update(&mut app, 1, 1);
    let id = created(&mut app, entity);
    let step = app.world().resource::<PhysicsStep>().get();

    app.world_mut().entity_mut(entity).insert((
        Friction(0.9),
        CollisionLayer(THIRD),
        Mass(5.0),
        ExternalImpulse(Vec3::X * 10.0),
    ));
    halt(&mut app, true);
    assert_eq!(app.world().resource::<PhysicsStep>().get(), step, "halted");
    let got = props(&app, id);
    assert_eq!(got.friction, 0.9f32.to_bits());
    assert_eq!(got.layer, THIRD);
    assert_eq!(got.mass, Some(5.0f32.to_bits()));
    let impulse = app.world().get::<ExternalImpulse>(entity).expect("impulse");
    assert_eq!(impulse.0, Vec3::X * 10.0, "the impulse waits for a step");
    assert_eq!(read(&app, id, |b| b.linear_velocity()), oxijolt::Vec3::ZERO);
    assert_eq!(rejections(&app), []);

    halt(&mut app, false);
    assert_eq!(app.world().resource::<PhysicsStep>().get(), step + 1);
    let velocity = read(&app, id, |b| b.linear_velocity()).x;
    assert!(
        (velocity - 2.0).abs() < 1e-4,
        "impulse over the new mass: {velocity}"
    );
}

#[test]
fn property_changes_apply_on_physics_paused_ticks() {
    property_changes_apply_on_halted_ticks(|app, paused| {
        app.insert_resource(PhysicsPaused(paused));
        update(app, 1, 1);
    });
}

#[test]
fn property_changes_apply_on_invalid_timestep_ticks() {
    property_changes_apply_on_halted_ticks(|app, invalid| {
        // Two seconds is past the step's bound on `dt`.
        let timestep = if invalid {
            Duration::from_secs(2)
        } else {
            Duration::from_secs_f64(1.0 / 64.0)
        };
        update_with_timestep(app, timestep, 1);
    });
}

#[test]
fn removal_during_virtual_pause_is_applied_after_resume() {
    let mut app = app();
    let entity = cube(&mut app, RigidBody::Dynamic, Vec3::ZERO, Friction(0.9));
    update(&mut app, 1, 1);
    let id = created(&mut app, entity);

    app.world_mut().resource_mut::<Time<Virtual>>().pause();
    app.world_mut().entity_mut(entity).remove::<Friction>();
    for _ in 0..3 {
        update(&mut app, 1, 0);
    }
    assert_eq!(props(&app, id).friction, 0.9f32.to_bits(), "no fixed tick");

    app.world_mut().resource_mut::<Time<Virtual>>().unpause();
    update(&mut app, 1, 1);
    assert_eq!(props(&app, id).friction, Friction::default().0.to_bits());
}

#[test]
fn rejected_property_is_reported_once_and_not_retried() {
    let mut app = app();
    let entity = cube(&mut app, RigidBody::Dynamic, Vec3::ZERO, Friction(0.4));
    update(&mut app, 1, 1);
    let id = created(&mut app, entity);
    let set = |app: &mut App, friction: f32| {
        app.world_mut()
            .entity_mut(entity)
            .insert(Friction(friction));
        for _ in 0..3 {
            update(app, 1, 1);
        }
    };

    set(&mut app, -1.0);
    let errors = rejections(&app);
    assert!(
        matches!(
            errors[..],
            [BodyInputError::Friction(BodyError::InvalidValue(_))]
        ),
        "{errors:?}"
    );
    assert_eq!(props(&app, id).friction, 0.4f32.to_bits());
    // The accepted value again, then the same refused value: reported again.
    set(&mut app, 0.4);
    assert_eq!(rejections(&app).len(), 1);
    set(&mut app, -1.0);
    assert_eq!(rejections(&app).len(), 2);
    set(&mut app, 0.6);
    assert_eq!(props(&app, id).friction, 0.6f32.to_bits());
    assert_eq!(rejections(&app).len(), 2);
    let messages = support::collected::<oxijolt_bevy::BodyInputRejected>(&app);
    assert!(messages.iter().all(|m| m.entity == entity && m.body == id));
}

#[test]
fn damping_fields_accept_and_reject_independently() {
    let mut app = app();
    let entity = cube(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, entity);
    let set = |app: &mut App, linear: f32, angular: f32| {
        let damping = Damping { linear, angular };
        app.world_mut().entity_mut(entity).insert(damping);
        update(app, 1, 1);
        update(app, 1, 1);
        let got = props(app, id);
        (
            got.linear_damping.map(f32::from_bits),
            got.angular_damping.map(f32::from_bits),
        )
    };

    assert_eq!(set(&mut app, 0.2, -1.0), (Some(0.2), Some(0.05)));
    assert!(matches!(
        rejections(&app)[..],
        [BodyInputError::AngularDamping(BodyError::InvalidValue(_))]
    ));
    assert_eq!(set(&mut app, -1.0, 0.3), (Some(0.2), Some(0.3)));
    assert!(matches!(
        rejections(&app)[1..],
        [BodyInputError::LinearDamping(BodyError::InvalidValue(_))]
    ));
    assert_eq!(set(&mut app, 0.4, 0.3), (Some(0.4), Some(0.3)));
    // Back to the creation values: each field was cached as Jolt took it.
    assert_eq!(set(&mut app, 0.05, 0.05), (Some(0.05), Some(0.05)));
    assert_eq!(rejections(&app).len(), 2);
}

#[test]
fn sensor_and_ccd_change_together_in_both_directions() {
    let mut app = app();
    let entity = cube(&mut app, RigidBody::Dynamic, Vec3::ZERO, Sensor);
    update(&mut app, 1, 1);
    let id = created(&mut app, entity);
    let state = |app: &App| (props(app, id).sensor, props(app, id).quality);

    app.world_mut()
        .entity_mut(entity)
        .remove::<Sensor>()
        .insert(Ccd);
    update(&mut app, 1, 1);
    assert_eq!(state(&app), (false, Some(MotionQuality::LinearCast)));

    app.world_mut()
        .entity_mut(entity)
        .remove::<Ccd>()
        .insert(Sensor);
    update(&mut app, 1, 1);
    assert_eq!(state(&app), (true, Some(MotionQuality::Discrete)));
    assert_eq!(rejections(&app), []);
}

#[test]
fn sensor_ccd_rejection_recovers_after_partner_change() {
    let mut app = app();
    let entity = cube(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, entity);
    app.world_mut().entity_mut(entity).insert(Sensor);
    update(&mut app, 1, 1);
    assert!(props(&app, id).sensor, "GATE broken: no sensor");

    app.world_mut().entity_mut(entity).insert(Ccd);
    update(&mut app, 1, 1);
    update(&mut app, 1, 1);
    assert!(matches!(
        rejections(&app)[..],
        [BodyInputError::Ccd(BodyError::InvalidValue(_))]
    ));
    assert_eq!(props(&app, id).quality, Some(MotionQuality::Discrete));

    app.world_mut().entity_mut(entity).remove::<Sensor>();
    update(&mut app, 1, 1);
    assert!(!props(&app, id).sensor);
    assert_eq!(props(&app, id).quality, Some(MotionQuality::LinearCast));
    assert_eq!(rejections(&app).len(), 1);
}

#[test]
fn sensor_ccd_rejection_recovers_after_ccd_removal() {
    let mut app = app();
    let entity = cube(&mut app, RigidBody::Dynamic, Vec3::ZERO, Ccd);
    update(&mut app, 1, 1);
    let id = created(&mut app, entity);
    assert_eq!(
        props(&app, id).quality,
        Some(MotionQuality::LinearCast),
        "GATE broken: no CCD"
    );
    let before = identity(&mut app, entity);

    app.world_mut().entity_mut(entity).insert(Sensor);
    update(&mut app, 1, 1);
    update(&mut app, 1, 1);
    assert!(matches!(
        rejections(&app)[..],
        [BodyInputError::Sensor(BodyError::InvalidValue(_))]
    ));
    assert!(!props(&app, id).sensor);

    // Only CCD goes; the Sensor request stays as it was and is tried again.
    app.world_mut().entity_mut(entity).remove::<Ccd>();
    update(&mut app, 1, 1);
    assert_eq!(props(&app, id).quality, Some(MotionQuality::Discrete));
    assert!(props(&app, id).sensor);
    assert_eq!(rejections(&app).len(), 1);
    assert_eq!(identity(&mut app, entity), before);
}

/// The distance along +X from x = -5 to the first body surface on the X axis.
fn surface_distance(app: &App) -> f32 {
    let world = app.world().resource::<JoltWorld>();
    let ray = RayCast::new(
        RVec3::new(-5.0, 0.0, 0.0),
        oxijolt::Vec3::new(10.0, 0.0, 0.0),
    );
    let hit = world
        .cast_ray(&ray, &QueryFilter::new())
        .expect("a valid ray")
        .expect("GATE broken: the ray hits nothing");
    hit.distance
}

#[test]
fn mass_change_uses_the_creation_shape() {
    let mut app = app();
    let entity = cube(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, entity);
    let shape_mass = props(&app, id).mass;
    assert!((surface_distance(&app) - 4.5).abs() < 1e-4, "GATE broken");

    // A later collider is not applied, also not by a mass change.
    let bigger = Collider::sphere(2.0).expect("valid radius");
    app.world_mut()
        .entity_mut(entity)
        .insert((bigger, Mass(5.0)));
    update(&mut app, 1, 1);
    assert_eq!(props(&app, id).mass, Some(5.0f32.to_bits()));
    assert!(
        (surface_distance(&app) - 4.5).abs() < 1e-4,
        "shape replaced"
    );

    app.world_mut().entity_mut(entity).remove::<Mass>();
    update(&mut app, 1, 1);
    assert_eq!(props(&app, id).mass, shape_mass, "back to the cube's mass");
    assert!(
        (surface_distance(&app) - 4.5).abs() < 1e-4,
        "shape replaced"
    );
    assert_eq!(rejections(&app), []);

    // Unchanged inputs call no setter: the body falls asleep and stays asleep.
    for _ in 0..256 {
        if !awake(&app, id) {
            break;
        }
        update(&mut app, 1, 1);
    }
    assert!(!awake(&app, id), "GATE broken: the body never slept");
    for _ in 0..8 {
        update(&mut app, 1, 1);
        assert!(!awake(&app, id), "an unchanged mass woke the body");
    }
}

#[test]
fn mass_change_on_a_body_with_a_persistent_force_is_accepted() {
    const FORCE: f32 = 10.0;
    const MASS: f32 = 5.0;
    let mut app = app();
    let entity = cube(
        &mut app,
        RigidBody::Dynamic,
        Vec3::ZERO,
        (Damping::ZERO, ExternalForce(Vec3::X * FORCE)),
    );
    update(&mut app, 1, 1);
    let id = created(&mut app, entity);
    update(&mut app, 1, 1);
    let speed = |app: &App| read(app, id, |b| b.linear_velocity()).x;

    app.world_mut().entity_mut(entity).insert(Mass(MASS));
    let before = speed(&app);
    update(&mut app, 1, 1);
    assert_eq!(rejections(&app), []);
    assert_eq!(props(&app, id).mass, Some(MASS.to_bits()));
    let gain = speed(&app) - before;
    let expected = FORCE / MASS * DT;
    assert!(
        ((gain - expected) / expected).abs() < 1e-5,
        "velocity gain {gain}, expected {expected}"
    );
}
