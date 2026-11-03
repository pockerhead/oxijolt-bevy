//! Reuse and isolation of convex hulls: clones share one cook in a world, a hull stays ready in
//! a world while any clone lives, and the creation steps of an App never depend on another App
//! that shares the same `Collider` value, on `Collider::cook`, or on the order they run in.

mod hulls_support;
mod support;

use bevy::prelude::*;
use oxijolt_bevy::{BodyCreationError, Collider, ColliderError, RigidBody};

use hulls_support::{app, creation_step, diagnostics, failures, hull, step, tick, ticks};

const LATENCY: u32 = 2;

#[test]
fn law_hulls_clones_share_one_cook_per_world() {
    let mut app = app(LATENCY);
    tick(&mut app);
    let shape = hull(24, 0.3);
    let first_sight = step(&app);
    let entities: Vec<Entity> = (0..1000)
        .map(|i| {
            let at = Transform::from_xyz((i % 40) as f32 * 3.0, 0.0, (i / 40) as f32 * 3.0);
            app.world_mut()
                .spawn((RigidBody::Static, shape.clone(), at))
                .id()
        })
        .collect();
    ticks(&mut app, LATENCY + 1);
    for &entity in &entities {
        assert!(
            support::body_of(&mut app, entity).is_some(),
            "every clone is created"
        );
    }
    assert_eq!(
        diagnostics(&app).hull_cooks(),
        1,
        "one wait for 1000 clones"
    );
    assert_eq!(step(&app), first_sight + u64::from(LATENCY) + 1);

    // Every entity gone, the value kept: the hull stays ready in this world.
    for entity in entities {
        app.world_mut().entity_mut(entity).despawn();
    }
    tick(&mut app);
    let late = app
        .world_mut()
        .spawn((RigidBody::Dynamic, shape.clone()))
        .id();
    let now = step(&app);
    assert_eq!(
        creation_step(&mut app, late, 1),
        Some(now),
        "created at once"
    );
    assert_eq!(diagnostics(&app).hull_cooks(), 1);
}

/// The creation step, relative to its first sight, of a body made of `shape` spawned after
/// `delay` ticks of a fresh App; `before_wait` runs between the first sight and the creation.
fn creation_offset(shape: &Collider, delay: u32, before_wait: impl FnOnce()) -> u64 {
    let mut app = app(LATENCY);
    ticks(&mut app, delay);
    let entity = app
        .world_mut()
        .spawn((RigidBody::Dynamic, shape.clone()))
        .id();
    let first_sight = step(&app);
    tick(&mut app);
    before_wait();
    let created = creation_step(&mut app, entity, 4 * LATENCY).expect("created");
    created - first_sight
}

#[test]
fn law_hulls_apps_sharing_a_collider_are_isolated() {
    let solo = creation_offset(&hull(20, 0.5), 1, || {});
    assert_eq!(
        solo,
        u64::from(LATENCY),
        "a solo App creates at first sight + L"
    );

    // Sequential, both orders: the second App waits as long as the first.
    let shared = hull(20, 0.5);
    let a = creation_offset(&shared, 1, || {});
    let b = creation_offset(&shared, 3, || {});
    assert_eq!((a, b), (solo, solo), "App A then App B");
    let shared = hull(20, 0.5);
    let b = creation_offset(&shared, 3, || {});
    let a = creation_offset(&shared, 1, || {});
    assert_eq!((a, b), (solo, solo), "App B then App A");

    // `cook` before any App, and during another App's wait.
    let shared = hull(20, 0.5);
    shared.cook().expect("the hull builds");
    assert_eq!(creation_offset(&shared, 2, || {}), solo, "cooked before");
    let shared = hull(20, 0.5);
    let cooking = shared.clone();
    let during = creation_offset(&shared, 2, move || {
        cooking.cook().expect("the hull builds");
    });
    assert_eq!(during, solo, "cooked during the wait");

    // Interleaved: two Apps tick in turns, both waiting for the same value.
    let shared = hull(20, 0.5);
    let (mut a, mut b) = (app(LATENCY), app(LATENCY));
    tick(&mut a);
    let ea = a
        .world_mut()
        .spawn((RigidBody::Dynamic, shared.clone()))
        .id();
    let sa = step(&a);
    tick(&mut a);
    let eb = b
        .world_mut()
        .spawn((RigidBody::Dynamic, shared.clone()))
        .id();
    let sb = step(&b);
    let (mut ca, mut cb) = (None, None);
    for _ in 0..4 * LATENCY {
        for (app, entity, created) in [(&mut a, ea, &mut ca), (&mut b, eb, &mut cb)] {
            if created.is_none() {
                let before = step(app);
                tick(app);
                if support::body_of(app, entity).is_some() {
                    *created = Some(before);
                }
            }
        }
    }
    assert_eq!(ca.map(|c| c - sa), Some(solo), "interleaved App A");
    assert_eq!(cb.map(|c| c - sb), Some(solo), "interleaved App B");
}

#[test]
fn law_hulls_a_shared_failure_is_reported_per_world() {
    let plane: Vec<Vec3> = (0..9)
        .map(|i| Vec3::new((i % 3) as f32, 0.0, (i / 3) as f32))
        .collect();
    let shared = Collider::convex_hull(plane).expect("the cheap checks pass");
    let error = shared.cook().expect_err("a coplanar cloud");
    assert!(matches!(error, ColliderError::Shape(_)));
    for delay in [1, 4] {
        let mut app = app(LATENCY);
        ticks(&mut app, delay);
        let entity = app
            .world_mut()
            .spawn((RigidBody::Dynamic, shared.clone()))
            .id();
        tick(&mut app);
        assert!(
            failures(&app, entity).is_empty(),
            "delay {delay}: the world waits first"
        );
        ticks(&mut app, LATENCY + 2);
        assert_eq!(
            failures(&app, entity),
            vec![BodyCreationError::Collider(error)],
            "delay {delay}: one failure in each world"
        );
        assert_eq!(diagnostics(&app).hull_cooks(), 1);
    }
}

/// A compound whose hull children were cooked by another App is still created at its own first
/// sight + latency: the build resolves the shared cell, but the time is this App's.
#[test]
fn law_hulls_a_compound_of_hulls_another_app_cooked_waits_its_own_latency() {
    let shape = hull(18, 0.8);
    let mut first = app(LATENCY);
    tick(&mut first);
    let leaf = first
        .world_mut()
        .spawn((RigidBody::Static, shape.clone()))
        .id();
    creation_step(&mut first, leaf, 3 * LATENCY).expect("the leaf in the first App");

    let mut second = app(LATENCY);
    tick(&mut second);
    let root = second
        .world_mut()
        .spawn((RigidBody::Static, Transform::default()))
        .id();
    second.world_mut().spawn((
        shape.clone(),
        Transform::from_xyz(2.0, 0.0, 0.0),
        ChildOf(root),
    ));
    let first_sight = step(&second);
    assert_eq!(
        creation_step(&mut second, root, 3 * LATENCY),
        Some(first_sight + u64::from(LATENCY)),
        "the second App's compound"
    );
    assert_eq!(diagnostics(&second).hull_cooks(), 1);
}
