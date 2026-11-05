//! Every input that reaches a sleeping body: each scene first puts its body to sleep (checked
//! natively), then makes one change on a tick where nothing else touches the body, and checks that
//! the change reaches Jolt. Pose, scale, `Teleport`, removed inputs, velocities, impulses, persistent
//! loads, kinematic targets and edits made while Bevy's `Disabled` hid the entity; then the full
//! walk with most bodies awake. The property inputs are in `law_sync_properties`.

mod properties_support;
mod support;
mod sync_support;

use std::num::NonZeroU32;
use std::time::Duration;

use bevy::ecs::entity_disabling::Disabled;
use bevy::ecs::system::EntityCommand;
use bevy::prelude::*;
use oxijolt::BodyId;
use oxijolt_bevy::{
    AngularVelocity, BodyInputError, Collider, Damping, DetachCollider, ExternalForce,
    ExternalImpulse, ExternalTorque, Friction, GravityScale, InlineCompoundBuilds, JoltSettings,
    LinearVelocity, RigidBody, Teleport,
};
use properties_support::props;
use support::{body_of, native, update, update_with_timestep};
use sync_support::*;

#[test]
fn transform_write_on_a_sleeper_teleports_it() {
    let mut app = gravity_app();
    ground(&mut app);
    let moved = rester(&mut app, 0.0, ());
    let scaled = rester(&mut app, 3.0, ());
    let ids = sleep(&mut app, &[moved, scaled]);

    transform_mut(&mut app, moved).translation.x = 1.0;
    update(&mut app, 1, 1);
    let at = position(&app, ids[0]);
    assert!((at.x - 1.0).abs() < 1e-3, "pose not applied: {at:?}");
    assert!(awake(&app, ids[0]), "the teleport wakes the body");

    transform_mut(&mut app, scaled).scale = Vec3::splat(2.0);
    for _ in 0..5 {
        update(&mut app, 1, 1);
    }
    assert_eq!(
        rejections_of(&app, scaled),
        [BodyInputError::UnsupportedScale(Vec3::splat(2.0))]
    );
}

#[test]
fn transform_write_on_a_static_body_moves_it_without_waking() {
    let mut app = gravity_app();
    ground(&mut app);
    let plate = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(1.0, 0.1, 1.0)).expect("valid plate"),
            Transform::from_xyz(0.0, 0.1, 0.0),
        ))
        .id();
    let rider = spawn(
        &mut app,
        RigidBody::Dynamic,
        Vec3::new(0.0, 0.2 + HALF, 0.0),
        (),
    );
    let ids = sleep(&mut app, &[rider]);
    let plate_id = id(&mut app, plate);

    transform_mut(&mut app, plate).translation.x = 0.01;
    update(&mut app, 1, 1);
    assert_eq!(
        position(&app, plate_id).x,
        real(0.01),
        "static pose applied"
    );
    assert!(!awake(&app, ids[0]), "a static move wakes no neighbour");
}

#[test]
fn teleport_at_the_cached_pose_of_a_sleeping_kinematic() {
    let mut app = gravity_app();
    let body = spawn(&mut app, RigidBody::Kinematic, Vec3::new(0.0, 1.0, 0.0), ());
    let ids = sleep(&mut app, &[body]);

    app.world_mut().entity_mut(body).insert(Teleport);
    update(&mut app, 1, 1);
    assert!(
        !app.world().entity(body).contains::<Teleport>(),
        "the marker is consumed"
    );
    assert!(awake(&app, ids[0]), "the teleport wakes the body");
}

/// A `Teleport` at the cached pose is applied on a paused tick too, where no kinematic move
/// visits the body: a sleeping kinematic and a sleeping dynamic body.
#[test]
fn teleport_on_a_tick_that_does_not_step() {
    let mut app = gravity_app();
    ground(&mut app);
    let kinematic = spawn(&mut app, RigidBody::Kinematic, Vec3::new(0.0, 2.0, 0.0), ());
    let dynamic = rester(&mut app, 3.0, ());
    let ids = sleep(&mut app, &[kinematic, dynamic]);

    paused(&mut app, true);
    update(&mut app, 1, 1);
    for body in [kinematic, dynamic] {
        app.world_mut().entity_mut(body).insert(Teleport);
    }
    update(&mut app, 1, 1);
    for (body, id) in [kinematic, dynamic].into_iter().zip(ids) {
        assert!(
            !app.world().entity(body).contains::<Teleport>(),
            "the marker of {body} is consumed on the paused tick"
        );
        assert!(awake(&app, id), "the teleport wakes {body}");
    }
}

#[test]
fn removed_inputs_are_reported_once_each() {
    let mut app = gravity_app();
    ground(&mut app);
    let bodies = [
        rester(&mut app, 0.0, ()),
        rester(&mut app, 2.0, ()),
        rester(&mut app, 4.0, ()),
    ];
    sleep(&mut app, &bodies);
    let expected = [
        BodyInputError::TransformRemoved,
        BodyInputError::LinearVelocityRemoved,
        BodyInputError::AngularVelocityRemoved,
    ];
    let remove = |app: &mut App| {
        let world = app.world_mut();
        world.entity_mut(bodies[0]).remove::<Transform>();
        world.entity_mut(bodies[1]).remove::<LinearVelocity>();
        world.entity_mut(bodies[2]).remove::<AngularVelocity>();
    };
    remove(&mut app);
    for _ in 0..10 {
        update(&mut app, 1, 1);
    }
    for (body, error) in bodies.iter().zip(expected) {
        assert_eq!(rejections_of(&app, *body), [error], "first removal");
    }

    let world = app.world_mut();
    world
        .entity_mut(bodies[0])
        .insert(Transform::from_xyz(0.0, HALF, 0.0));
    world
        .entity_mut(bodies[1])
        .insert(LinearVelocity::default());
    world
        .entity_mut(bodies[2])
        .insert(AngularVelocity::default());
    for _ in 0..3 {
        update(&mut app, 1, 1);
    }
    remove(&mut app);
    for _ in 0..10 {
        update(&mut app, 1, 1);
    }
    for (body, error) in bodies.iter().zip(expected) {
        assert_eq!(rejections_of(&app, *body), [error, error], "second removal");
    }
}

#[test]
fn velocity_and_impulse_writes_on_sleepers() {
    let mut app = gravity_app();
    ground(&mut app);
    let bodies = [
        rester(&mut app, 0.0, ()),
        rester(&mut app, 2.0, ()),
        rester(&mut app, 4.0, ()),
    ];
    let ids = sleep(&mut app, &bodies);

    let world = app.world_mut();
    world
        .get_mut::<LinearVelocity>(bodies[0])
        .expect("GATE broken")
        .0 = Vec3::new(1.0, 0.0, 0.0);
    world
        .get_mut::<AngularVelocity>(bodies[1])
        .expect("GATE broken")
        .0 = Vec3::new(0.0, 1.0, 0.0);
    world
        .entity_mut(bodies[2])
        .insert(ExternalImpulse(Vec3::new(0.0, 0.0, 60.0)));
    update(&mut app, 1, 1);

    let state = |app: &App, k: usize| native(app, ids[k]).expect("GATE broken");
    assert!(state(&app, 0).linear.x > 0.9, "{:?}", state(&app, 0));
    assert!(state(&app, 1).angular.y > 0.5, "{:?}", state(&app, 1));
    // 60 N·s on 125 kg is 0.48 m/s; applied twice it would be about 0.96.
    let z = state(&app, 2).linear.z;
    assert!(z > 0.4 && z < 0.49, "impulse applied once: {z}");
    assert_eq!(
        app.world().get::<ExternalImpulse>(bodies[2]),
        Some(&ExternalImpulse(Vec3::ZERO)),
        "the impulse is consumed"
    );
    for k in 0..3 {
        assert!(state(&app, k).active, "body {k} woken");
    }
    update(&mut app, 1, 1);
    let z = state(&app, 2).linear.z;
    assert!(z > 0.4 && z < 0.49, "impulse applied once: {z}");
}

#[test]
fn near_zero_velocity_on_a_sleeper() {
    let mut app = gravity_app();
    ground(&mut app);
    let body = rester(&mut app, 0.0, ());
    let ids = sleep(&mut app, &[body]);

    let written = Vec3::new(1e-9, 0.0, 0.0);
    app.world_mut()
        .get_mut::<LinearVelocity>(body)
        .expect("GATE broken")
        .0 = written;
    update(&mut app, 1, 1);
    let state = native(&app, ids[0]).expect("GATE broken");
    assert!(!state.active, "a near-zero velocity does not wake");
    assert_eq!(
        state.linear.x.to_bits(),
        written.x.to_bits(),
        "the near-zero velocity is set"
    );
}

#[test]
fn step_only_inputs_wait_for_a_stepping_tick() {
    let mut app = gravity_app();
    ground(&mut app);
    let first = rester(&mut app, 0.0, ());
    let second = rester(&mut app, 2.0, ());
    let ids = sleep(&mut app, &[first, second]);
    let write = |app: &mut App, entity: Entity| {
        app.world_mut()
            .get_mut::<LinearVelocity>(entity)
            .expect("GATE broken")
            .0 = Vec3::new(1.0, 0.0, 0.0);
    };

    paused(&mut app, true);
    update(&mut app, 1, 1);
    write(&mut app, first);
    for _ in 0..3 {
        update(&mut app, 1, 1);
    }
    assert_eq!(native(&app, ids[0]).expect("GATE broken").linear.x, 0.0);
    paused(&mut app, false);
    update(&mut app, 1, 1);
    let state = native(&app, ids[0]).expect("GATE broken");
    assert!(
        state.active && state.linear.x > 0.9,
        "paused write: {state:?}"
    );

    write(&mut app, second);
    update_with_timestep(&mut app, Duration::from_secs(2), 1);
    assert_eq!(native(&app, ids[1]).expect("GATE broken").linear.x, 0.0);
    update_with_timestep(&mut app, Duration::from_secs_f64(1.0 / 64.0), 1);
    let state = native(&app, ids[1]).expect("GATE broken");
    assert!(
        state.active && state.linear.x > 0.9,
        "rejected-timestep write: {state:?}"
    );
}

#[test]
fn impulse_before_creation_applies_once() {
    let mut app = support::app(
        JoltSettings::default().with_creation_budget(NonZeroU32::new(1).expect("nonzero")),
    );
    ground(&mut app);
    update(&mut app, 1, 1);
    let ballast = ballast(&mut app, 8);
    for _ in &ballast {
        update(&mut app, 1, 1);
    }
    assert!(
        ballast.iter().all(|&b| body_of(&mut app, b).is_some()),
        "GATE broken: ballast"
    );
    let impulse = ExternalImpulse(Vec3::new(0.0, 0.0, 60.0));
    let fillers = [rester(&mut app, 4.0, ()), rester(&mut app, 6.0, ())];
    let target = rester(&mut app, 0.0, impulse);
    for _ in 0..2 {
        update(&mut app, 1, 1);
        assert_eq!(
            body_of(&mut app, target),
            None,
            "GATE broken: created early"
        );
    }
    update(&mut app, 1, 1);
    let target_id = id(&mut app, target);
    assert!(fillers.iter().all(|&f| body_of(&mut app, f).is_some()));
    let z = native(&app, target_id).expect("GATE broken").linear.z;
    assert!(z > 0.4 && z < 0.49, "impulse applied once at creation: {z}");
    assert_eq!(
        app.world().get::<ExternalImpulse>(target),
        Some(&ExternalImpulse(Vec3::ZERO))
    );

    // Created on a paused tick: the impulse waits for the first stepping tick.
    paused(&mut app, true);
    let late = rester(&mut app, 10.0, impulse);
    update(&mut app, 1, 1);
    let late_id = id(&mut app, late);
    update(&mut app, 1, 1);
    assert_eq!(native(&app, late_id).expect("GATE broken").linear.z, 0.0);
    paused(&mut app, false);
    update(&mut app, 1, 1);
    let z = native(&app, late_id).expect("GATE broken").linear.z;
    assert!(
        z > 0.4 && z < 0.49,
        "impulse applied once after the pause: {z}"
    );
    update(&mut app, 1, 1);
    let z = native(&app, late_id).expect("GATE broken").linear.z;
    assert!(
        z > 0.4 && z < 0.49,
        "impulse applied once after the pause: {z}"
    );
}

#[test]
fn persistent_force_on_a_sleeper() {
    let mut app = floating_app(|s| s);
    let body = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, Damping::ZERO);
    ballast(&mut app, 2);
    let ids = sleep(&mut app, &[body]);

    // 125 N on 125 kg: 1 m/s² gives 1/64 m/s per tick.
    app.world_mut()
        .entity_mut(body)
        .insert(ExternalForce(Vec3::new(CUBE_MASS, 0.0, 0.0)));
    let mut previous = 0.0;
    for tick in 1..=5 {
        update(&mut app, 1, 1);
        let v = native(&app, ids[0]).expect("GATE broken").linear.x;
        let gain = v - previous;
        assert!(
            (gain - 1.0 / 64.0).abs() < 1e-5,
            "tick {tick}: velocity gain {gain}, expected 1/64"
        );
        previous = v;
    }
}

#[test]
fn zero_loads_do_nothing_and_torque_alone_counts() {
    let mut app = floating_app(|s| s);
    let bodies: Vec<Entity> = (0..5)
        .map(|k| {
            spawn(
                &mut app,
                RigidBody::Dynamic,
                Vec3::new(3.0 * k as f32, 0.0, 0.0),
                Damping::ZERO,
            )
        })
        .collect();
    let ids = sleep(&mut app, &bodies);

    let world = app.world_mut();
    for &body in &bodies[..3] {
        world.entity_mut(body).insert(ExternalForce(Vec3::ZERO));
    }
    world.entity_mut(bodies[3]).insert((
        ExternalForce(Vec3::ZERO),
        ExternalTorque(Vec3::new(0.0, 10.0, 0.0)),
    ));
    world
        .entity_mut(bodies[4])
        .insert(ExternalForce(Vec3::new(10.0, 0.0, 0.0)));
    for _ in 0..3 {
        update(&mut app, 1, 1);
    }
    for &id in &ids[..3] {
        let state = native(&app, id).expect("GATE broken");
        assert!(!state.active, "a zero load wakes nothing: {state:?}");
        assert_eq!(
            (state.linear, state.angular),
            (oxijolt::Vec3::ZERO, oxijolt::Vec3::ZERO)
        );
    }
    assert!(native(&app, ids[3]).expect("GATE broken").angular.y > 0.0);
    assert!(native(&app, ids[4]).expect("GATE broken").linear.x > 0.0);
}

/// A sleeping kinematic body gets a target 1 m away on a tick `halt` keeps from stepping; the
/// first stepping tick after it moves the body there.
fn kinematic_target_while_halted(halt: fn(&mut App), resume: fn(&mut App)) {
    let mut app = gravity_app();
    let body = spawn(&mut app, RigidBody::Kinematic, Vec3::new(0.0, 1.0, 0.0), ());
    let ids = sleep(&mut app, &[body]);

    transform_mut(&mut app, body).translation.x = 1.0;
    halt(&mut app);
    assert_eq!(position(&app, ids[0]).x, 0.0, "no move without a step");
    resume(&mut app);
    let at = position(&app, ids[0]);
    assert!(
        (at.x - 1.0).abs() < 1e-4 && (at.y - 1.0).abs() < 1e-4,
        "the target is reached: {at:?}"
    );
}

#[test]
fn kinematic_target_written_while_paused() {
    kinematic_target_while_halted(
        |app| {
            paused(app, true);
            for _ in 0..3 {
                update(app, 1, 1);
            }
        },
        |app| {
            paused(app, false);
            update(app, 1, 1);
        },
    );
    kinematic_target_while_halted(
        |app| update_with_timestep(app, Duration::from_secs(2), 1),
        |app| update_with_timestep(app, Duration::from_secs_f64(1.0 / 64.0), 1),
    );
}

#[test]
fn kinematic_detach_output_follows_a_paused_target() {
    let mut app = gravity_app();
    let root = app
        .world_mut()
        .spawn((RigidBody::Static, Transform::IDENTITY, InlineCompoundBuilds))
        .id();
    let children: Vec<Entity> = (0..2)
        .map(|k| {
            app.world_mut()
                .spawn((
                    cube(),
                    Transform::from_xyz(k as f32, 1.0, 0.0),
                    ChildOf(root),
                ))
                .id()
        })
        .collect();
    update(&mut app, 1, 1);
    DetachCollider {
        motion: RigidBody::Kinematic,
    }
    .apply(app.world_mut().entity_mut(children[1]));
    let ids = sleep(&mut app, &[children[1]]);
    let start = position(&app, ids[0]);
    assert_eq!(start.x, 1.0, "GATE broken: the output's pose");

    paused(&mut app, true);
    update(&mut app, 1, 1);
    let target = transform_mut(&mut app, children[1]).translation + Vec3::new(0.0, 0.0, 1.0);
    transform_mut(&mut app, children[1]).translation = target;
    for _ in 0..3 {
        update(&mut app, 1, 1);
    }
    assert_eq!(position(&app, ids[0]), start, "no move while paused");
    paused(&mut app, false);
    update(&mut app, 1, 1);
    let at = position(&app, ids[0]);
    assert!(
        (at.z - real(target.z)).abs() < 1e-4 && (at.x - real(target.x)).abs() < 1e-4,
        "the target is reached: {at:?}, target {target:?}"
    );
}

/// A sleeper hidden by `Disabled` gets a pose, a velocity and a friction edit; returns the app,
/// the entity and its id, still disabled.
fn disabled_sleeper_with_edits() -> (App, Entity, BodyId) {
    let mut app = gravity_app();
    ground(&mut app);
    let body = rester(&mut app, 0.0, ());
    let ids = sleep(&mut app, &[body]);
    app.world_mut().entity_mut(body).insert(Disabled);
    update(&mut app, 1, 1);
    let mut entity = app.world_mut().entity_mut(body);
    entity
        .get_mut::<Transform>()
        .expect("GATE broken")
        .translation
        .z = 0.4;
    entity.get_mut::<LinearVelocity>().expect("GATE broken").0 = Vec3::new(1.0, 0.0, 0.0);
    entity.insert(Friction(0.7));
    for _ in 0..3 {
        update(&mut app, 1, 1);
    }
    let state = native(&app, ids[0]).expect("GATE broken");
    assert!(
        !state.active && state.position.z.abs() < 1e-3,
        "GATE broken: an edit reached Jolt while disabled: {state:?}"
    );
    (app, body, ids[0])
}

#[test]
fn edits_while_disabled_apply_on_re_enable() {
    let (mut app, body, id) = disabled_sleeper_with_edits();
    app.world_mut().entity_mut(body).remove::<Disabled>();
    update(&mut app, 1, 1);
    let state = native(&app, id).expect("GATE broken");
    assert!((state.position.z - 0.4).abs() < 1e-3, "pose: {state:?}");
    assert!(state.linear.x > 0.9, "velocity: {state:?}");
    assert_eq!(props(&app, id).friction, 0.7f32.to_bits(), "friction");
}

#[test]
fn edits_while_disabled_wait_for_a_stepping_tick() {
    let (mut app, body, id) = disabled_sleeper_with_edits();
    paused(&mut app, true);
    app.world_mut().entity_mut(body).remove::<Disabled>();
    update(&mut app, 1, 1);
    let state = native(&app, id).expect("GATE broken");
    assert!(
        (state.position.z - 0.4).abs() < 1e-3,
        "pose on the paused tick: {state:?}"
    );
    assert_eq!(state.linear.x, 0.0, "velocity waits: {state:?}");
    assert_eq!(props(&app, id).friction, 0.7f32.to_bits(), "friction");
    update(&mut app, 1, 1);
    paused(&mut app, false);
    update(&mut app, 1, 1);
    let state = native(&app, id).expect("GATE broken");
    assert!(
        state.linear.x > 0.9,
        "velocity on the stepping tick: {state:?}"
    );
}

/// The narrowed contract: a write that bypasses change detection names no candidate, so the body
/// sync never sees it.
#[test]
fn bypassed_writes_are_not_seen() {
    let mut app = gravity_app();
    ground(&mut app);
    let body = rester(&mut app, 0.0, ());
    let ids = sleep(&mut app, &[body]);
    let before = position(&app, ids[0]);
    transform_mut(&mut app, body)
        .bypass_change_detection()
        .translation
        .x = 1.0;
    for _ in 0..3 {
        update(&mut app, 1, 1);
    }
    assert_eq!(
        position(&app, ids[0]),
        before,
        "the bypassed pose reached Jolt"
    );
    assert!(!awake(&app, ids[0]), "the bypassed pose woke the body");
}

/// Moves `entity`'s `Transform` 1 m along x without a change mark.
fn bypassed_move(app: &mut App, entity: Entity) -> f32 {
    let mut transform = transform_mut(app, entity);
    let transform = transform.bypass_change_detection();
    transform.translation.x += 1.0;
    transform.translation.x
}

/// Which path each tick takes, seen through a write that bypasses change detection on a sleeper:
/// the candidates leave it alone, the full walk (every live body, on a stepping tick after a
/// readback of at least half of the bodies) applies it. The walk subsumes a step-only input left
/// on a paused tick in between, and a paused tick keeps the readback count for the next stepping
/// tick. Once every body sleeps again, the candidates are back.
#[test]
fn full_walk_with_most_bodies_awake() {
    let mut app = gravity_app();
    ground(&mut app);
    let sleeper = rester(&mut app, 0.0, ());
    let slider = rester(&mut app, -3.0, ());
    let floaters: Vec<Entity> = (0..4)
        .map(|k| {
            let at = Vec3::new(5.0 + 2.0 * k as f32, 3.0, 0.0);
            spawn(&mut app, RigidBody::Dynamic, at, GravityScale(0.0))
        })
        .collect();
    let mut all = vec![sleeper, slider];
    all.extend(&floaters);
    let ids = sleep(&mut app, &all);
    let (sleeper_id, slider_id) = (ids[0], ids[1]);

    // Below the threshold (nothing awake): the bypassed pose is not applied.
    let before = position(&app, sleeper_id);
    bypassed_move(&mut app, sleeper);
    update(&mut app, 1, 1);
    assert_eq!(position(&app, sleeper_id), before, "candidates: applied");

    // Four of seven bodies wake; the readback of this tick names them.
    for &floater in &floaters {
        app.world_mut()
            .get_mut::<LinearVelocity>(floater)
            .expect("GATE broken: no velocity")
            .0 = Vec3::X;
    }
    update(&mut app, 1, 1);
    for &id in &ids[2..] {
        assert!(awake(&app, id), "GATE broken: a floater sleeps");
    }
    assert!(!awake(&app, sleeper_id), "GATE broken: the sleeper woke");
    assert_eq!(position(&app, sleeper_id), before, "candidates: applied");

    // A paused tick: the slider's velocity waits for a stepping tick.
    paused(&mut app, true);
    app.world_mut()
        .get_mut::<LinearVelocity>(slider)
        .expect("GATE broken: no velocity")
        .0 = Vec3::new(0.0, 0.0, 2.0);
    update(&mut app, 1, 1);
    assert!(!awake(&app, slider_id), "GATE broken: the paused velocity");
    assert_eq!(position(&app, sleeper_id), before, "paused: applied");

    // The stepping tick after it walks every body: both inputs reach Jolt.
    paused(&mut app, false);
    update(&mut app, 1, 1);
    // Set before the step, which then lets the woken body settle by a few um.
    let moved = position(&app, sleeper_id);
    assert!((moved.x - real(1.0)).abs() < 1e-3, "full walk: {moved:?}");
    assert!(awake(&app, slider_id), "full walk: the waiting velocity");

    // Every body stops and sleeps: the candidates again.
    for &floater in &floaters {
        app.world_mut()
            .get_mut::<LinearVelocity>(floater)
            .expect("GATE broken: no velocity")
            .0 = Vec3::ZERO;
    }
    let ids = sleep(&mut app, &all);
    let before = position(&app, ids[0]);
    bypassed_move(&mut app, sleeper);
    update(&mut app, 1, 1);
    assert_eq!(position(&app, ids[0]), before, "candidates again: applied");
}
