//! Body properties at creation: every property component is passed to native creation, absent
//! ones give oxijolt's defaults, a static body ignores the motion-only fields, and an invalid
//! value is a typed creation failure reported once and retried after a change.

mod properties_support;
mod support;

use std::sync::Arc;

use bevy::prelude::*;
use oxijolt::{
    BodyError, BodySettings, MotionQuality, ObjectLayer, PhysicsWorld, Shape, WorldSettings,
};
use oxijolt_bevy::{
    BodyCreationError, Ccd, CollisionGroup, CollisionLayer, Damping, Friction, GravityScale, Mass,
    Restitution, RigidBody, Sensor,
};
use properties_support::{
    HALF, Props, THIRD, app, created, creation_errors, cube, group_table, identity, props, read,
    rejections, three_layers,
};
use support::{body_of, update};

#[test]
fn properties_are_read_at_creation() {
    let mut app = app();
    let group = oxijolt::CollisionGroup::new(&group_table(), 7, 1).expect("a valid group");
    let full = cube(
        &mut app,
        RigidBody::Dynamic,
        Vec3::ZERO,
        (
            Friction(0.7),
            Restitution(0.4),
            CollisionLayer(THIRD),
            GravityScale(0.5),
            Damping {
                linear: 0.3,
                angular: 0.6,
            },
            CollisionGroup(group.clone()),
            Mass(5.0),
        ),
    );
    let sensor = cube(&mut app, RigidBody::Dynamic, Vec3::X * 5.0, Sensor);
    let ccd = cube(&mut app, RigidBody::Dynamic, Vec3::X * 10.0, Ccd);
    update(&mut app, 1, 1);
    assert_eq!(rejections(&app), []);

    let id = created(&mut app, full);
    let got = props(&app, id);
    assert_eq!(f32::from_bits(got.friction), 0.7);
    assert_eq!(f32::from_bits(got.restitution), 0.4);
    assert_eq!(got.layer, THIRD);
    assert_eq!(got.gravity, Some(0.5f32.to_bits()));
    assert_eq!(got.linear_damping, Some(0.3f32.to_bits()));
    assert_eq!(got.angular_damping, Some(0.6f32.to_bits()));
    assert_eq!(got.quality, Some(MotionQuality::Discrete));
    assert!(!got.sensor);
    assert!(read(&app, id, |body| body.collision_group_is(Some(&group))));
    assert_eq!(got.mass, Some(5.0f32.to_bits()));

    let sensor_id = created(&mut app, sensor);
    assert!(props(&app, sensor_id).sensor);
    assert_eq!(
        props(&app, sensor_id).quality,
        Some(MotionQuality::Discrete)
    );
    let ccd_id = created(&mut app, ccd);
    assert_eq!(props(&app, ccd_id).quality, Some(MotionQuality::LinearCast));
    assert!(!props(&app, ccd_id).sensor);
}

/// The fields of a bare native cube built with `settings` in a fresh default world.
fn bare(settings: &BodySettings) -> Props {
    let mut world = PhysicsWorld::new(WorldSettings::default()).expect("a default world");
    let shape =
        Arc::new(Shape::new_box(oxijolt::Vec3::new(HALF, HALF, HALF)).expect("valid extents"));
    let id = world.create_body(&shape, settings).expect("a bare body");
    Props::of(&world.body(id).expect("the bare body"))
}

#[test]
fn property_defaults_equal_oxijolt_defaults() {
    let mut app = app();
    let dynamic = cube(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    let kinematic = cube(&mut app, RigidBody::Kinematic, Vec3::X * 5.0, ());
    let fixed = cube(&mut app, RigidBody::Static, Vec3::X * 10.0, ());
    // Every component at its `Default` gives the same body as no component.
    let defaults = cube(
        &mut app,
        RigidBody::Dynamic,
        Vec3::X * 15.0,
        (
            Friction::default(),
            Restitution::default(),
            CollisionLayer::default(),
            GravityScale::default(),
            Damping::default(),
        ),
    );
    update(&mut app, 1, 1);

    let dynamic_bare = bare(&BodySettings::new_dynamic());
    let [dynamic, defaults, kinematic, fixed] =
        [dynamic, defaults, kinematic, fixed].map(|entity| created(&mut app, entity));
    assert_eq!(props(&app, dynamic), dynamic_bare);
    assert_eq!(props(&app, defaults), dynamic_bare);
    assert_eq!(props(&app, kinematic), bare(&BodySettings::new_kinematic()));
    let static_props = props(&app, fixed);
    assert_eq!(static_props, bare(&BodySettings::new_static()));
    assert_eq!(static_props.layer, ObjectLayer::NON_MOVING);
    assert_eq!(dynamic_bare.layer, ObjectLayer::MOVING);
    assert!(dynamic_bare.no_group && !dynamic_bare.sensor);
    // The shape's own mass at 1000 kg/m³: a 1 m cube.
    let mass = f32::from_bits(dynamic_bare.mass.expect("a dynamic mass"));
    assert!((mass - 1000.0).abs() < 1e-2, "shape mass {mass}");
}

#[test]
fn kinematic_mass_is_accepted_at_creation_and_live() {
    let mut app = app();
    let mover = cube(&mut app, RigidBody::Kinematic, Vec3::ZERO, Mass(3.0));
    update(&mut app, 1, 1);
    assert_eq!(creation_errors(&app, mover), []);
    let before = identity(&mut app, mover);
    assert!(before.0.is_some());

    app.world_mut().entity_mut(mover).insert(Mass(4.0));
    update(&mut app, 1, 1);
    app.world_mut().entity_mut(mover).remove::<Mass>();
    update(&mut app, 1, 1);
    assert_eq!(rejections(&app), []);
    assert_eq!(identity(&mut app, mover), before);
}

#[test]
fn static_body_ignores_motion_properties() {
    let mut app = app();
    let fixed = cube(
        &mut app,
        RigidBody::Static,
        Vec3::ZERO,
        (
            GravityScale(f32::NAN),
            Damping {
                linear: -1.0,
                angular: -1.0,
            },
            Ccd,
            Mass(-1.0),
            Friction(0.9),
            Restitution(0.3),
            CollisionLayer(THIRD),
        ),
    );
    update(&mut app, 1, 1);
    assert_eq!(creation_errors(&app, fixed), []);
    let id = created(&mut app, fixed);
    let got = props(&app, id);
    assert_eq!(f32::from_bits(got.friction), 0.9);
    assert_eq!(f32::from_bits(got.restitution), 0.3);
    assert_eq!(got.layer, THIRD);

    // Live changes of the ignored fields stay ignored.
    app.world_mut().entity_mut(fixed).insert((
        GravityScale(2.0),
        Damping {
            linear: -2.0,
            angular: 0.5,
        },
        Mass(7.0),
    ));
    app.world_mut().entity_mut(fixed).remove::<Ccd>();
    update(&mut app, 1, 1);
    assert_eq!(rejections(&app), []);
    assert_eq!(body_of(&mut app, fixed), Some(id));
}

#[test]
fn invalid_property_at_creation_is_typed_and_retried_after_a_change() {
    assert_eq!(three_layers().object_layer_count(), 3, "GATE broken: table");
    type Spoil = Box<dyn Fn(&mut EntityWorldMut)>;
    type Repair = fn(&mut EntityWorldMut);
    type Row = (&'static str, Spoil, Repair);
    let rows: [Row; 4] = [
        (
            "friction NaN",
            Box::new(|e| {
                e.insert(Friction(f32::NAN));
            }),
            |e| {
                e.insert(Friction(0.5));
            },
        ),
        (
            "restitution 2",
            Box::new(|e| {
                e.insert(Restitution(2.0));
            }),
            |e| {
                e.insert(Restitution(0.5));
            },
        ),
        (
            "layer 7 of 3",
            Box::new(|e| {
                e.insert(CollisionLayer(ObjectLayer::new(7)));
            }),
            |e| {
                e.insert(CollisionLayer(THIRD));
            },
        ),
        (
            "sensor with ccd",
            Box::new(|e| {
                e.insert((Sensor, Ccd));
            }),
            |e| {
                e.remove::<Ccd>();
            },
        ),
    ];
    for (name, spoil, repair) in rows {
        let mut app = app();
        let entity = cube(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
        spoil(&mut app.world_mut().entity_mut(entity));
        for _ in 0..4 {
            update(&mut app, 1, 1);
        }
        let errors = creation_errors(&app, entity);
        assert!(
            matches!(errors[..], [BodyCreationError::Native(_)]),
            "{name}: one typed failure over four ticks: {errors:?}"
        );
        if name == "layer 7 of 3" {
            assert_eq!(
                errors[0],
                BodyCreationError::Native(BodyError::UnknownObjectLayer(ObjectLayer::new(7)))
            );
        }
        assert_eq!(body_of(&mut app, entity), None, "{name}");

        repair(&mut app.world_mut().entity_mut(entity));
        update(&mut app, 1, 1);
        assert!(
            body_of(&mut app, entity).is_some(),
            "{name}: created after repair"
        );
        update(&mut app, 1, 1);
        assert_eq!(creation_errors(&app, entity).len(), 1, "{name}");
    }
}
