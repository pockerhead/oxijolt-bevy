//! Law 8, inline builds over time: a build waiting when `InlineCompoundBuilds` is inserted keeps
//! its tick, a real edit after the marker supersedes it inline (the old build is counted stale at
//! its own eligibility tick and never overwrites), and removing the marker makes later requests
//! latent again; waiting detaches whose inputs change end in one outcome. An inline build
//! publishes in the first `Prepare` also under `PhysicsPaused` or an invalid timestep, and not
//! before a `Prepare` runs. Refusals keep their types on marked roots and recover in the
//! `Prepare` of the repair. Hull children of marked roots are ready in the `Prepare` that builds
//! them, cooked here or by another world, and a leaf of the same source is created with them. Every
//! row runs at 1 and 2 collision steps.

mod compounds_support;
mod hulls_support;
mod support;

use std::time::Duration;

use bevy::prelude::*;
use oxijolt::FixedConstraintSettings;
use oxijolt_bevy::{
    BodyCreationFailed, Collider, CompoundError, CompoundRebuildFailed, DetachCollider,
    DetachError, DetachFailed, DetachIsland, FixedJoint, InlineCompoundBuilds, PhysicsPaused,
    RigidBody,
};

use compounds_support::{
    app_with, body_count, cube, diagnostics, ray, rebuilds, spawn_compound, step, tick, ticks,
    until_body,
};

/// The build latency of every app here, steps.
const LATENCY: u32 = 3;

/// The collision steps per physics step every row runs at.
const SUBSTEPS: [u32; 2] = [1, 2];

fn at(x: f32, y: f32, z: f32) -> Transform {
    Transform::from_xyz(x, y, z)
}

fn failures(app: &App) -> Vec<DetachFailed> {
    support::collected::<DetachFailed>(app).to_vec()
}

fn rebuild_failures(app: &App) -> Vec<(Entity, CompoundError)> {
    support::collected::<CompoundRebuildFailed>(app)
        .iter()
        .map(|f| (f.parent, f.error.clone()))
        .collect()
}

/// A static root at the origin with members at x = 0, 2, 4, marked when `marked`, settled.
fn row(app: &mut App, marked: bool) -> (Entity, Vec<Entity>) {
    let (root, members) = spawn_compound(
        app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        [0.0, 2.0, 4.0]
            .map(|x| (cube(0.25), at(x, 0.0, 0.0)))
            .to_vec(),
    );
    if marked {
        app.world_mut()
            .entity_mut(root)
            .insert(InlineCompoundBuilds);
    }
    until_body(app, root, 2 * LATENCY + 2);
    ticks(app, LATENCY + 2);
    (root, members)
}

/// The height of the surface hit straight down at `x`, and its collider.
fn top(app: &mut App, x: f64) -> Option<(Option<Entity>, f64)> {
    ray(app, [x, 10.0, 0.0], Vec3::NEG_Y * 20.0).map(|h| (h.collider, 10.0 - f64::from(h.distance)))
}

fn is_top(app: &mut App, x: f64, collider: Entity, height: f64) -> bool {
    top(app, x).is_some_and(|(c, h)| c == Some(collider) && (h - height).abs() < 1e-5)
}

fn raise(app: &mut App, child: Entity, y: f32) {
    app.world_mut()
        .get_mut::<Transform>(child)
        .expect("GATE broken: the child has a Transform")
        .translation
        .y = y;
}

/// Runs `n` ticks and returns `(step, count)` for every tick that published geometry, `step` the
/// step its `Prepare` ran at.
fn publications(app: &mut App, n: u32) -> Vec<(u64, u64)> {
    let mut seen = Vec::new();
    for _ in 0..n {
        let (at_step, before) = (step(app), rebuilds(app));
        tick(app);
        let count = rebuilds(app) - before;
        if count > 0 {
            seen.push((at_step, count));
        }
    }
    seen
}

#[test]
fn law_8_inline_a_waiting_build_keeps_its_tick_when_the_marker_is_inserted() {
    for substeps in SUBSTEPS {
        println!("substeps {substeps}");
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m) = row(&mut app, false);
        raise(&mut app, m[1], 1.0);
        let request = step(&app);
        tick(&mut app);
        app.world_mut()
            .entity_mut(root)
            .insert(InlineCompoundBuilds);
        let inline = diagnostics(&app).inline_compound_builds();
        let seen = publications(&mut app, LATENCY + 3);
        assert_eq!(
            seen,
            [(request + u64::from(LATENCY), 1)],
            "the waiting rebuild"
        );
        assert!(is_top(&mut app, 2.0, m[1], 1.25));
        assert_eq!(
            diagnostics(&app).inline_compound_builds(),
            inline,
            "the marker requests nothing"
        );

        // A waiting batch keeps its tick too.
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m) = row(&mut app, false);
        app.world_mut()
            .commands()
            .entity(m[2])
            .queue(DetachCollider {
                motion: RigidBody::Dynamic,
            });
        let request = step(&app);
        tick(&mut app);
        app.world_mut()
            .entity_mut(root)
            .insert(InlineCompoundBuilds);
        let mut committed = None;
        for _ in 0..LATENCY + 3 {
            let now = step(&app);
            tick(&mut app);
            if committed.is_none() && support::body_of(&mut app, m[2]).is_some() {
                committed = Some(now);
            }
        }
        assert_eq!(
            committed,
            Some(request + u64::from(LATENCY)),
            "the waiting batch"
        );
        assert!(failures(&app).is_empty(), "{:?}", failures(&app));
    }
}

#[test]
fn law_8_inline_an_edit_after_the_marker_supersedes_the_waiting_build() {
    for substeps in SUBSTEPS {
        println!("substeps {substeps}");
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m) = row(&mut app, false);
        raise(&mut app, m[1], 1.0);
        let old = step(&app);
        tick(&mut app);
        app.world_mut()
            .entity_mut(root)
            .insert(InlineCompoundBuilds);
        raise(&mut app, m[1], 2.0);
        let stale = diagnostics(&app).stale_compound_builds();
        let seen = publications(&mut app, 1);
        assert_eq!(
            seen,
            [(old + 1, 1)],
            "the new edit publishes in its own Prepare"
        );
        while step(&app) < old + u64::from(LATENCY) {
            assert_eq!(
                diagnostics(&app).stale_compound_builds(),
                stale,
                "not stale before its eligibility tick"
            );
            assert!(is_top(&mut app, 2.0, m[1], 2.25), "the new geometry");
            tick(&mut app);
        }
        tick(&mut app);
        assert_eq!(
            diagnostics(&app).stale_compound_builds(),
            stale + 1,
            "stale at the old eligibility tick"
        );
        assert_eq!(publications(&mut app, LATENCY + 2), [], "nothing more");
        assert!(
            is_top(&mut app, 2.0, m[1], 2.25),
            "the old geometry never lands"
        );

        // The marker removed: later requests wait for the latency again.
        app.world_mut()
            .entity_mut(root)
            .remove::<InlineCompoundBuilds>();
        assert_eq!(
            publications(&mut app, 2),
            [],
            "removing it requests nothing"
        );
        raise(&mut app, m[1], 0.0);
        let request = step(&app);
        assert_eq!(
            publications(&mut app, LATENCY + 3),
            [(request + u64::from(LATENCY), 1)]
        );
    }
}

#[test]
fn law_8_inline_waiting_detaches_whose_inputs_change_end_once() {
    for substeps in SUBSTEPS {
        println!("substeps {substeps}");
        // The owner's `RigidBody` removed and added back after the marker: one `ParentGone`, and the
        // marked root's new body is built in the `Prepare` that sees it again.
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m) = row(&mut app, false);
        app.world_mut()
            .commands()
            .entity(m[0])
            .queue(DetachCollider {
                motion: RigidBody::Dynamic,
            });
        tick(&mut app);
        app.world_mut()
            .entity_mut(root)
            .insert(InlineCompoundBuilds);
        app.world_mut().entity_mut(root).remove::<RigidBody>();
        ticks(&mut app, 2);
        app.world_mut().entity_mut(root).insert(RigidBody::Static);
        tick(&mut app);
        assert!(support::body_of(&mut app, root).is_some(), "built inline");
        ticks(&mut app, LATENCY + 2);
        let failed = failures(&app);
        assert_eq!(failed.len(), 1, "{failed:?}");
        assert_eq!(
            (failed[0].target, &failed[0].error),
            (m[0], &DetachError::ParentGone)
        );
        assert_eq!(support::body_of(&mut app, m[0]), None);
        assert!(is_top(&mut app, 0.0, m[0], 0.25), "the member is back");

        // The destination of a waiting island despawned after the marker: one `TargetGone`.
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m) = row(&mut app, false);
        let destination = app.world_mut().spawn_empty().id();
        app.world_mut()
            .commands()
            .entity(destination)
            .queue(DetachIsland {
                children: vec![m[0], m[1]],
                motion: RigidBody::Dynamic,
            });
        tick(&mut app);
        app.world_mut()
            .entity_mut(root)
            .insert(InlineCompoundBuilds);
        app.world_mut().despawn(destination);
        ticks(&mut app, LATENCY + 3);
        let failed = failures(&app);
        assert_eq!(failed.len(), 1, "{failed:?}");
        assert_eq!(
            (failed[0].target, &failed[0].error),
            (destination, &DetachError::TargetGone(destination))
        );
        assert!(is_top(&mut app, 0.0, m[0], 0.25));
        assert_eq!(body_count(&app), 1);
    }
}

/// A marked static root with a member at x = 0 and a dynamic cube at x = 3 (no gravity), and the
/// swap of the cube into the root queued in this flush.
fn swap_scene(app: &mut App) -> (Entity, Entity) {
    let (root, _) = spawn_compound(
        app,
        RigidBody::Static,
        Transform::IDENTITY,
        vec![(cube(0.25), at(0.0, 0.0, 0.0))],
    );
    app.world_mut()
        .entity_mut(root)
        .insert(InlineCompoundBuilds);
    let body = app
        .world_mut()
        .spawn((RigidBody::Dynamic, cube(0.25), at(3.0, 0.0, 0.0)))
        .id();
    until_body(app, root, 2);
    ticks(app, 2);
    app.world_mut()
        .entity_mut(body)
        .remove::<RigidBody>()
        .insert(ChildOf(root));
    (root, body)
}

fn hit_entity(app: &mut App, x: f64) -> Option<(Option<Entity>, Option<Entity>)> {
    ray(app, [x, 5.0, 0.0], Vec3::NEG_Y * 10.0).map(|h| (h.entity, h.collider))
}

#[test]
fn law_8_inline_a_paused_prepare_publishes_and_no_prepare_publishes_nothing() {
    for substeps in [1, 2] {
        let what = format!("substeps {substeps}");
        // `PhysicsPaused`: the first `Prepare` publishes; the step does not run.
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, body) = swap_scene(&mut app);
        app.insert_resource(PhysicsPaused(true));
        let (steps, r0) = (step(&app), rebuilds(&app));
        tick(&mut app);
        assert_eq!(
            hit_entity(&mut app, 3.0),
            Some((Some(root), Some(body))),
            "{what}"
        );
        assert_eq!(step(&app), steps, "{what}: paused");
        assert_eq!(rebuilds(&app) - r0, 1, "{what}");
        ticks(&mut app, 2);
        app.insert_resource(PhysicsPaused(false));
        ticks(&mut app, LATENCY + 2);
        assert_eq!(
            rebuilds(&app) - r0,
            1,
            "{what}: nothing more after unpausing"
        );

        // An invalid timestep: published, the error kept.
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, body) = swap_scene(&mut app);
        let (steps, r0) = (step(&app), rebuilds(&app));
        support::update_with_timestep(&mut app, Duration::from_secs(2), 1);
        assert!(
            diagnostics(&app).step_error().is_some(),
            "GATE broken: {what}: dt is valid"
        );
        assert_eq!(step(&app), steps, "{what}");
        assert_eq!(
            hit_entity(&mut app, 3.0),
            Some((Some(root), Some(body))),
            "{what}"
        );
        assert_eq!(rebuilds(&app) - r0, 1, "{what}");

        // `Time<Virtual>` paused, then updates without a tick: no `Prepare`, no publication.
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, body) = swap_scene(&mut app);
        let (prepares, r0) = (diagnostics(&app).prepares(), rebuilds(&app));
        app.world_mut().resource_mut::<Time<Virtual>>().pause();
        for _ in 0..3 {
            support::update(&mut app, 1, 0);
        }
        app.world_mut().resource_mut::<Time<Virtual>>().unpause();
        for _ in 0..3 {
            support::update(&mut app, 0, 0);
        }
        assert_eq!(
            diagnostics(&app).prepares(),
            prepares,
            "GATE broken: {what}"
        );
        assert_eq!(rebuilds(&app), r0, "{what}: no Prepare, no publication");
        assert_ne!(
            hit_entity(&mut app, 3.0).and_then(|h| h.0),
            Some(root),
            "{what}: not published yet"
        );
        let request = step(&app);
        assert_eq!(
            publications(&mut app, LATENCY + 2),
            [(request, 1)],
            "{what}"
        );
        assert_eq!(
            hit_entity(&mut app, 3.0),
            Some((Some(root), Some(body))),
            "{what}"
        );
    }
}

#[test]
fn law_8_inline_refusals_keep_their_types_and_recover_at_the_repair() {
    for substeps in SUBSTEPS {
        println!("substeps {substeps}");
        // A member without a `Transform`.
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m) = row(&mut app, true);
        app.world_mut().entity_mut(m[1]).remove::<Transform>();
        assert_eq!(publications(&mut app, LATENCY + 2), []);
        assert_eq!(
            rebuild_failures(&app),
            [(root, CompoundError::MissingTransform(m[1]))]
        );
        assert!(is_top(&mut app, 2.0, m[1], 0.25), "kept");
        app.world_mut().entity_mut(m[1]).insert(at(2.0, 1.0, 0.0));
        let request = step(&app);
        assert_eq!(
            publications(&mut app, LATENCY + 2),
            [(request, 1)],
            "repaired"
        );
        assert!(is_top(&mut app, 2.0, m[1], 1.25));

        // A constrained root; the joint removed in the update that retries.
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m) = row(&mut app, true);
        let ball = app
            .world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::sphere(0.25).expect("valid sphere"),
                at(0.0, 3.0, 0.0),
            ))
            .id();
        let weld = FixedConstraintSettings::new(
            oxijolt::RVec3::new(0.0, 3.0, 0.0),
            oxijolt::Vec3::new(1.0, 0.0, 0.0),
            oxijolt::Vec3::new(0.0, 1.0, 0.0),
        );
        let joint = app
            .world_mut()
            .spawn(FixedJoint::new(root, ball, weld))
            .id();
        ticks(&mut app, 2);
        assert!(
            support::joint_of(&mut app, joint).is_some(),
            "GATE broken: no joint"
        );
        raise(&mut app, m[1], 1.0);
        assert_eq!(publications(&mut app, LATENCY + 2), []);
        let failed = rebuild_failures(&app);
        assert_eq!(failed.len(), 1, "{failed:?}");
        assert!(
            matches!(failed[0].1, CompoundError::UsedByConstraint(_)),
            "{failed:?}"
        );
        assert!(is_top(&mut app, 2.0, m[1], 0.25), "kept");
        app.world_mut().despawn(joint);
        let request = step(&app);
        assert_eq!(
            publications(&mut app, LATENCY + 2),
            [(request, 1)],
            "repaired"
        );
        assert!(is_top(&mut app, 2.0, m[1], 1.25));
        assert_eq!(rebuild_failures(&app).len(), 1);

        // A held root.
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let (root, m) = row(&mut app, true);
        let anchor = app.world_mut().spawn(at(50.0, 0.0, 0.0)).id();
        app.world_mut().entity_mut(root).insert(ChildOf(anchor));
        raise(&mut app, m[1], 1.0);
        assert_eq!(publications(&mut app, LATENCY + 2), []);
        assert_eq!(rebuild_failures(&app), [(root, CompoundError::NotRoot)]);
        assert!(is_top(&mut app, 2.0, m[1], 0.25), "kept");
        app.world_mut().entity_mut(root).remove::<ChildOf>();
        let request = step(&app);
        assert_eq!(
            publications(&mut app, LATENCY + 2),
            [(request, 1)],
            "released"
        );
        assert!(is_top(&mut app, 2.0, m[1], 1.25));

        // A root whose body was created scaled.
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        let root = app
            .world_mut()
            .spawn((
                RigidBody::Static,
                cube(0.25),
                at(0.0, 0.0, 0.0).with_scale(Vec3::splat(2.0)),
                InlineCompoundBuilds,
            ))
            .id();
        until_body(&mut app, root, 2);
        let child = app
            .world_mut()
            .spawn((cube(0.25), at(3.0, 0.0, 0.0), ChildOf(root)))
            .id();
        assert_eq!(publications(&mut app, LATENCY + 2), []);
        assert_eq!(rebuild_failures(&app), [(root, CompoundError::ScaledRoot)]);
        assert_eq!(hit_entity(&mut app, 6.0), None, "the leaf shape is kept");
        // Repaired: the body removed, then created again unscaled with its child.
        app.world_mut().entity_mut(root).remove::<RigidBody>();
        tick(&mut app);
        app.world_mut()
            .entity_mut(root)
            .insert((RigidBody::Static, at(0.0, 0.0, 0.0)));
        tick(&mut app);
        assert_eq!(
            hit_entity(&mut app, 3.0),
            Some((Some(root), Some(child))),
            "created with the child in the Prepare of the repair"
        );
        assert_eq!(rebuild_failures(&app).len(), 1);
    }
}

#[test]
fn law_8_inline_hull_children_are_ready_in_the_prepare_that_builds_them() {
    for substeps in SUBSTEPS {
        println!("substeps {substeps}");
        let shared = hulls_support::hull(16, 0.4);
        let mut app = app_with(LATENCY, false, substeps);
        tick(&mut app);
        // A fresh hull child of a new marked root, and the same source on a new leaf in the same
        // flush: both in the first `Prepare`.
        let root = app
            .world_mut()
            .spawn((RigidBody::Static, Transform::IDENTITY, InlineCompoundBuilds))
            .id();
        app.world_mut()
            .spawn((shared.clone(), at(0.0, 0.0, 0.0), ChildOf(root)));
        let leaf = app
            .world_mut()
            .spawn((RigidBody::Dynamic, shared.clone(), at(0.0, 10.0, 0.0)))
            .id();
        let now = step(&app);
        assert_eq!(
            hulls_support::creation_step(&mut app, root, 1),
            Some(now),
            "the root"
        );
        assert!(
            support::body_of(&mut app, leaf).is_some(),
            "the leaf in the same Prepare"
        );
        assert_eq!(diagnostics(&app).hull_cooks(), 1);

        // A leaf already waiting for a fresh source is created in the `Prepare` of a marked build
        // of it.
        let fresh = hulls_support::hull(12, 1.3);
        let waiting = app
            .world_mut()
            .spawn((RigidBody::Dynamic, fresh.clone(), at(5.0, 10.0, 0.0)))
            .id();
        tick(&mut app);
        assert_eq!(
            support::body_of(&mut app, waiting),
            None,
            "GATE broken: not waiting"
        );
        app.world_mut()
            .spawn((fresh.clone(), at(5.0, 0.0, 0.0), ChildOf(root)));
        let request = step(&app);
        assert_eq!(
            publications(&mut app, 1),
            [(request, 1)],
            "the new hull child"
        );
        assert!(
            support::body_of(&mut app, waiting).is_some(),
            "the waiting leaf"
        );
        assert_eq!(diagnostics(&app).hull_cooks(), 2);
        assert!(support::collected::<BodyCreationFailed>(&app).is_empty());

        // The unmarked latency is unchanged.
        let unmarked = app
            .world_mut()
            .spawn((RigidBody::Static, at(0.0, 0.0, 20.0)))
            .id();
        app.world_mut().spawn((
            hulls_support::hull(20, 2.0),
            at(0.0, 0.0, 0.0),
            ChildOf(unmarked),
        ));
        let first_sight = step(&app);
        assert_eq!(
            hulls_support::creation_step(&mut app, unmarked, 2 * LATENCY),
            Some(first_sight + u64::from(LATENCY))
        );

        // A hull another app cooked: this app's marked root is still built in its first `Prepare`.
        let mut second = app_with(LATENCY, false, substeps);
        tick(&mut second);
        let other = second
            .world_mut()
            .spawn((RigidBody::Static, Transform::IDENTITY, InlineCompoundBuilds))
            .id();
        second
            .world_mut()
            .spawn((fresh.clone(), at(0.0, 0.0, 0.0), ChildOf(other)));
        let now = step(&second);
        assert_eq!(
            hulls_support::creation_step(&mut second, other, 1),
            Some(now)
        );
        assert_eq!(diagnostics(&second).hull_cooks(), 1);
        assert_eq!(diagnostics(&second).late_compound_builds(), 0);
    }
}
