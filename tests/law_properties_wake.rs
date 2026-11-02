//! Which live property changes wake bodies: value setters wake nothing; filter changes (layer,
//! group, sensor) and the mass wake the body and the non-static bodies within the speculative
//! contact distance, not a far sleeper, and writing the same value again wakes nothing. Activity
//! is read after a `PhysicsPaused` tick, which applies properties and integrates nothing.

mod properties_support;
mod support;

use bevy::prelude::*;
use oxijolt::{BodyId, ObjectLayer, WorldSettings};
use oxijolt_bevy::{
    Ccd, CollisionGroup, CollisionLayer, Damping, Friction, GravityScale, Mass, PhysicsPaused,
    Restitution, RigidBody, Sensor,
};
use properties_support::{
    THIRD, app_with, awake, created, cube, group_table, rejections, three_layers,
};
use support::update;

/// A ground, a cube `body` resting on it, a `near` cube 1 cm beside it (inside the speculative
/// contact distance, not touching) and a `far` cube, all asleep.
struct Sleepers {
    app: App,
    body: Entity,
    ids: [BodyId; 3],
}

fn sleepers() -> Sleepers {
    let mut app = app_with(WorldSettings::default(), three_layers());
    let collider = oxijolt_bevy::Collider::cuboid(Vec3::new(20.0, 0.5, 20.0)).expect("extents");
    app.world_mut().spawn((
        RigidBody::Static,
        collider,
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));
    let body = cube(&mut app, RigidBody::Dynamic, Vec3::new(0.0, 0.5, 0.0), ());
    let near = cube(&mut app, RigidBody::Dynamic, Vec3::new(1.01, 0.5, 0.0), ());
    let far = cube(&mut app, RigidBody::Dynamic, Vec3::new(10.0, 0.5, 0.0), ());
    update(&mut app, 1, 1);
    let ids = [body, near, far].map(|entity| created(&mut app, entity));
    for _ in 0..512 {
        if ids.iter().all(|&id| !awake(&app, id)) {
            break;
        }
        update(&mut app, 1, 1);
    }
    let asleep = ids.map(|id| !awake(&app, id));
    assert_eq!(
        asleep, [true; 3],
        "GATE broken: the cubes did not fall asleep"
    );
    app.insert_resource(PhysicsPaused(true));
    Sleepers { app, body, ids }
}

/// Runs `change` on the body and one paused tick; returns which of body, near and far are awake.
fn after(fixture: &mut Sleepers, change: impl FnOnce(&mut EntityWorldMut)) -> [bool; 3] {
    change(&mut fixture.app.world_mut().entity_mut(fixture.body));
    update(&mut fixture.app, 1, 1);
    let app = &fixture.app;
    fixture.ids.map(|id| awake(app, id))
}

#[test]
fn value_changes_wake_nothing() {
    type Row = (&'static str, fn(&mut EntityWorldMut));
    let rows: [Row; 5] = [
        ("friction", |e| {
            e.insert(Friction(0.9));
        }),
        ("restitution", |e| {
            e.insert(Restitution(0.5));
        }),
        ("gravity", |e| {
            e.insert(GravityScale(0.5));
        }),
        ("damping", |e| {
            e.insert(Damping::ZERO);
        }),
        ("ccd", |e| {
            e.insert(Ccd);
        }),
    ];
    for (name, change) in rows {
        let mut fixture = sleepers();
        assert_eq!(
            after(&mut fixture, change),
            [false; 3],
            "{name} woke a body"
        );
        assert_eq!(rejections(&fixture.app), [], "{name}");
    }
}

#[test]
fn filter_and_mass_changes_wake_the_body_and_its_neighbours() {
    let table = group_table();
    let first = oxijolt::CollisionGroup::new(&table, 1, 0).expect("group");
    let second = oxijolt::CollisionGroup::new(&table, 2, 0).expect("group");
    type Change = Box<dyn Fn(&mut EntityWorldMut)>;
    type Row = (&'static str, Change, Change, Change);
    // (name, initial components, the same value again, a new value)
    let rows: Vec<Row> = vec![
        (
            "layer",
            Box::new(|e| {
                e.insert(CollisionLayer(ObjectLayer::MOVING));
            }),
            Box::new(|e| {
                e.insert(CollisionLayer(ObjectLayer::MOVING));
            }),
            Box::new(|e| {
                e.insert(CollisionLayer(THIRD));
            }),
        ),
        (
            "group",
            Box::new({
                let first = first.clone();
                move |e| {
                    e.insert(CollisionGroup(first.clone()));
                }
            }),
            Box::new(move |e| {
                e.insert(CollisionGroup(first.clone()));
            }),
            Box::new(move |e| {
                e.insert(CollisionGroup(second.clone()));
            }),
        ),
        (
            "sensor",
            Box::new(|_| {}),
            Box::new(|e| {
                e.remove::<Sensor>();
            }),
            Box::new(|e| {
                e.insert(Sensor);
            }),
        ),
        (
            "mass",
            Box::new(|e| {
                e.insert(Mass(500.0));
            }),
            Box::new(|e| {
                e.insert(Mass(500.0));
            }),
            Box::new(|e| {
                e.insert(Mass(600.0));
            }),
        ),
    ];
    for (name, initial, same, new) in rows {
        let mut fixture = sleepers();
        initial(&mut fixture.app.world_mut().entity_mut(fixture.body));
        // The initial value reaches Jolt on a stepping tick, then everything sleeps again.
        fixture.app.insert_resource(PhysicsPaused(false));
        update(&mut fixture.app, 1, 1);
        for _ in 0..512 {
            if fixture.ids.iter().all(|&id| !awake(&fixture.app, id)) {
                break;
            }
            update(&mut fixture.app, 1, 1);
        }
        let asleep = fixture.ids.map(|id| !awake(&fixture.app, id));
        assert_eq!(asleep, [true; 3], "GATE broken: {name}: not asleep again");
        fixture.app.insert_resource(PhysicsPaused(true));

        assert_eq!(
            after(&mut fixture, |e| same(e)),
            [false; 3],
            "{name}: same value woke"
        );
        assert_eq!(
            after(&mut fixture, |e| new(e)),
            [true, true, false],
            "{name}: body and near neighbour wake, the far sleeper does not"
        );
        assert_eq!(rejections(&fixture.app), [], "{name}");
    }
}

/// A kinematic body is woken by its own filter or mass change like a dynamic one (only a static
/// body is set with `DontActivate`). Every row runs, then the rows that did not wake are reported
/// together.
#[test]
fn filter_changes_wake_a_sleeping_kinematic_body() {
    let table = group_table();
    let first = oxijolt::CollisionGroup::new(&table, 1, 0).expect("group");
    let second = oxijolt::CollisionGroup::new(&table, 2, 0).expect("group");
    type Change = Box<dyn Fn(&mut EntityWorldMut)>;
    type Row = (&'static str, Change, Change, Change);
    // (name, initial components, the same value again, a new value)
    let rows: Vec<Row> = vec![
        (
            "layer",
            Box::new(|e| {
                e.insert(CollisionLayer(ObjectLayer::MOVING));
            }),
            Box::new(|e| {
                e.insert(CollisionLayer(ObjectLayer::MOVING));
            }),
            Box::new(|e| {
                e.insert(CollisionLayer(THIRD));
            }),
        ),
        (
            "group",
            Box::new({
                let first = first.clone();
                move |e| {
                    e.insert(CollisionGroup(first.clone()));
                }
            }),
            Box::new(move |e| {
                e.insert(CollisionGroup(first.clone()));
            }),
            Box::new(move |e| {
                e.insert(CollisionGroup(second.clone()));
            }),
        ),
        (
            "sensor",
            Box::new(|_| {}),
            Box::new(|e| {
                e.remove::<Sensor>();
            }),
            Box::new(|e| {
                e.insert(Sensor);
            }),
        ),
        (
            "mass",
            Box::new(|e| {
                e.insert(Mass(500.0));
            }),
            Box::new(|e| {
                e.insert(Mass(500.0));
            }),
            Box::new(|e| {
                e.insert(Mass(600.0));
            }),
        ),
    ];
    let mut not_woken = Vec::new();
    for (name, initial, same, new) in rows {
        let mut app = app_with(WorldSettings::default(), three_layers());
        let body = cube(&mut app, RigidBody::Kinematic, Vec3::new(0.0, 3.0, 0.0), ());
        initial(&mut app.world_mut().entity_mut(body));
        update(&mut app, 1, 1);
        let id = created(&mut app, body);
        for _ in 0..512 {
            if !awake(&app, id) {
                break;
            }
            update(&mut app, 1, 1);
        }
        assert!(
            !awake(&app, id),
            "GATE broken: {name}: the kinematic body did not fall asleep"
        );
        app.insert_resource(PhysicsPaused(true));

        same(&mut app.world_mut().entity_mut(body));
        update(&mut app, 1, 1);
        assert!(
            !awake(&app, id),
            "{name}: same value woke the kinematic body"
        );
        new(&mut app.world_mut().entity_mut(body));
        update(&mut app, 1, 1);
        if !awake(&app, id) {
            not_woken.push(name);
        }
        assert_eq!(rejections(&app), [], "{name}");
    }
    assert_eq!(
        not_woken,
        Vec::<&str>::new(),
        "a filter or mass change left the sleeping kinematic body asleep"
    );
}
