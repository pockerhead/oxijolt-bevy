//! Law 9, pauses: both pauses (`Time<Virtual>` and `PhysicsPaused`) freeze the render, and the
//! pause boundaries: a `PhysicsPaused` or a rejected timestep freezes the render from the first
//! frame that sees it, also before the first tick without a step, keeps it frozen until the first
//! tick that steps, and a pose accepted meanwhile resets the history.

mod interpolation_support;
mod support;

use std::time::Duration;

use bevy::prelude::*;
use oxijolt::StepError;
use oxijolt_bevy::{JoltDiagnostics, PhysicsInterpolation, RigidBody, Teleport};

use interpolation_support::scenes::{
    Driven, blending_pair, install_fixed_inputs, moving, queue_fixed_write, settle_half, spawn,
};
use interpolation_support::{
    STEP_NS, alpha, assert_near, assert_render, bits, blend, expect_reset, frame, mixed_script,
    native_pose, physics_step, rendered, rendered_bits, set_physics_paused, set_virtual_paused,
    steps, track, zero_gravity,
};

/// Sets the fixed timestep to `ns` and drops the overstep, so the next frames tick at the new rate.
fn set_timestep(app: &mut App, ns: u64) {
    let mut fixed = app.world_mut().resource_mut::<Time<Fixed>>();
    let overstep = fixed.overstep();
    fixed.discard_overstep(overstep);
    fixed.set_timestep(Duration::from_nanos(ns));
}

#[test]
fn law_9_physics_pause_freezes_before_the_first_paused_tick() {
    let (mut app, bodies) = blending_pair();
    let frozen = bodies.map(|entity| rendered_bits(&app, entity));
    let native = bodies.map(|entity| bits(native_pose(&mut app, entity)));
    let step = physics_step(&app);
    let mut fractions = vec![alpha(&app).to_bits()];
    set_physics_paused(&mut app, true);
    for ns in [steps(1, 8), steps(1, 8), 0, steps(1, 16)] {
        assert_eq!(
            frame(&mut app, ns),
            0,
            "GATE broken: a frame before the first paused tick ticked"
        );
        fractions.push(alpha(&app).to_bits());
        for (entity, frozen) in bodies.into_iter().zip(frozen) {
            assert_eq!(
                rendered_bits(&app, entity),
                frozen,
                "the render moved before the first paused tick"
            );
        }
    }
    let mut paused_ticks = 0;
    for ns in [steps(1, 4), steps(1, 3), 0] {
        paused_ticks += frame(&mut app, ns);
        for (entity, frozen) in bodies.into_iter().zip(frozen) {
            assert_eq!(rendered_bits(&app, entity), frozen, "paused render moved");
        }
    }
    assert_eq!(physics_step(&app), step, "a paused tick stepped");
    set_physics_paused(&mut app, false);
    assert_eq!(
        frame(&mut app, steps(1, 8)),
        0,
        "GATE broken: the resume frame ticked"
    );
    fractions.push(alpha(&app).to_bits());
    for (entity, frozen) in bodies.into_iter().zip(frozen) {
        assert_eq!(
            rendered_bits(&app, entity),
            frozen,
            "the render moved before the first stepping tick"
        );
    }
    assert_eq!(frame(&mut app, steps(3, 4)), 1);
    for entity in bodies {
        assert_render(&app, entity, "at the first stepping tick");
    }
    for ns in mixed_script() {
        frame(&mut app, ns);
        for entity in bodies {
            assert_render(&app, entity, "after the physics pause");
        }
    }
    assert!(physics_step(&app) > step);
    assert_ne!(
        frozen, native,
        "GATE broken: the frozen render was not eased"
    );
    assert!(paused_ticks > 0, "GATE broken: no paused tick ran");
    fractions.sort_unstable();
    fractions.dedup();
    assert!(
        fractions.len() > 2,
        "GATE broken: the overstep did not move in zero-tick frames"
    );
}

#[test]
fn law_9_rejected_timestep_freezes_resets_and_recovers() {
    let (mut app, bodies) = blending_pair();
    let [mover, spinner] = bodies;
    let frozen = bodies.map(|entity| rendered_bits(&app, entity));
    let native = bodies.map(|entity| bits(native_pose(&mut app, entity)));
    let step = physics_step(&app);
    // 500 ns is below oxijolt's minimum delta time: every tick at it is rejected.
    set_timestep(&mut app, 500);
    let mut fractions = Vec::new();
    let mut rejected_ticks = 0;
    for ns in [125, 250, 250, 125, 125, 750] {
        rejected_ticks += frame(&mut app, ns);
        fractions.push(alpha(&app).to_bits());
        for (index, entity) in bodies.into_iter().enumerate() {
            assert_eq!(
                rendered_bits(&app, entity),
                frozen[index],
                "the render moved under a rejected timestep"
            );
            assert_eq!(bits(native_pose(&mut app, entity)), native[index]);
        }
    }
    assert_eq!(physics_step(&app), step, "a rejected tick stepped");
    assert_eq!(
        app.world().resource::<JoltDiagnostics>().step_error(),
        Some(StepError::InvalidDeltaTime),
        "GATE broken: the timestep was not rejected"
    );

    let desired = (Vec3::new(2.0, 3.0, 4.0), Quat::from_rotation_x(0.4));
    app.world_mut().entity_mut(mover).insert((
        Transform::from_translation(desired.0).with_rotation(desired.1),
        Teleport,
    ));
    expect_reset(&mut app, mover);
    rejected_ticks += frame(&mut app, 500);
    assert!(app.world().get::<Teleport>(mover).is_none());
    assert_eq!(bits(native_pose(&mut app, mover)), bits(desired));
    for ns in [0, 125, 500] {
        rejected_ticks += frame(&mut app, ns);
        assert_eq!(
            rendered_bits(&app, mover),
            bits(desired),
            "the history did not restart at the accepted teleport"
        );
        assert_eq!(
            rendered_bits(&app, spinner),
            frozen[1],
            "paused render moved"
        );
    }
    assert_eq!(physics_step(&app), step, "a rejected tick stepped");

    set_timestep(&mut app, STEP_NS);
    assert_eq!(frame(&mut app, STEP_NS), 1);
    assert_eq!(
        physics_step(&app),
        step + 1,
        "the valid timestep did not step"
    );
    for entity in bodies {
        assert_render(&app, entity, "at the first stepping tick");
    }
    for ns in mixed_script() {
        frame(&mut app, ns);
        for entity in bodies {
            assert_render(&app, entity, "after the rejected timestep");
        }
    }
    assert_ne!(
        frozen, native,
        "GATE broken: the frozen render was not eased"
    );
    assert_ne!(
        bits(desired),
        frozen[0],
        "GATE broken: the teleport went to the frozen render"
    );
    assert!(rejected_ticks > 0, "GATE broken: no rejected tick ran");
    fractions.sort_unstable();
    fractions.dedup();
    assert!(
        fractions.len() > 1,
        "GATE broken: the overstep did not change"
    );
}

#[test]
fn law_9_virtual_pause_freezes() {
    let (mut app, bodies) = blending_pair();
    let frozen = bodies.map(|entity| rendered_bits(&app, entity));
    let native = bodies.map(|entity| bits(native_pose(&mut app, entity)));
    set_virtual_paused(&mut app, true);
    for ns in [
        0,
        steps(1, 3),
        steps(7, 4),
        STEP_NS,
        steps(5, 2),
        0,
        steps(1, 8),
    ] {
        assert_eq!(frame(&mut app, ns), 0);
        for (entity, frozen) in bodies.into_iter().zip(frozen) {
            assert_eq!(rendered_bits(&app, entity), frozen, "paused render moved");
        }
    }
    set_virtual_paused(&mut app, false);
    for ns in mixed_script() {
        frame(&mut app, ns);
        for entity in bodies {
            assert_render(&app, entity, "after the virtual pause");
        }
    }
    assert_ne!(
        frozen, native,
        "GATE broken: the frozen render was not eased"
    );
}

#[test]
fn law_9_physics_paused_freezes() {
    let (mut app, bodies) = blending_pair();
    let frozen = bodies.map(|entity| rendered_bits(&app, entity));
    let native = bodies.map(|entity| bits(native_pose(&mut app, entity)));
    let step = physics_step(&app);
    set_physics_paused(&mut app, true);
    let mut fractions = Vec::new();
    let mut ticks = 0;
    for ns in [
        steps(5, 4),
        steps(1, 3),
        steps(2, 1),
        0,
        steps(1, 8),
        steps(3, 2),
    ] {
        ticks += frame(&mut app, ns);
        fractions.push(alpha(&app).to_bits());
        for (entity, frozen) in bodies.into_iter().zip(frozen) {
            assert_eq!(rendered_bits(&app, entity), frozen, "paused render moved");
        }
    }
    set_physics_paused(&mut app, false);
    assert_eq!(frame(&mut app, STEP_NS), 1);
    for entity in bodies {
        assert_render(&app, entity, "after the physics pause");
    }
    for ns in mixed_script() {
        frame(&mut app, ns);
        for entity in bodies {
            assert_render(&app, entity, "after the physics pause");
        }
    }
    assert_ne!(
        frozen, native,
        "GATE broken: the frozen render was not eased"
    );
    assert!(ticks > 0, "GATE broken: no paused tick ran");
    fractions.sort_unstable();
    fractions.dedup();
    assert!(
        fractions.len() > 1,
        "GATE broken: the overstep did not change"
    );
    assert!(physics_step(&app) > step);
}

#[test]
fn law_9_paused_pose_writes_reset_history() {
    let mut app = interpolation_support::app(zero_gravity());
    install_fixed_inputs(&mut app);
    let marked = PhysicsInterpolation;
    let dynamic = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.0, 0.0, 0.0),
        (
            moving(Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 2.0, 0.0)),
            marked,
        ),
    );
    let same_bits = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.0, 4.0, 0.0),
        (
            moving(Vec3::new(-2.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
            marked,
        ),
    );
    let fixed = spawn(
        &mut app,
        RigidBody::Static,
        Transform::from_xyz(-5.0, 0.0, 0.0),
        marked,
    );
    let teleported = spawn(
        &mut app,
        RigidBody::Kinematic,
        Transform::from_xyz(4.0, 1.0, 0.0),
        marked,
    );
    let targeted = spawn(
        &mut app,
        RigidBody::Kinematic,
        Transform::from_xyz(4.0, 4.0, 0.0),
        marked,
    );
    for entity in [dynamic, same_bits, fixed, teleported, targeted] {
        track(&mut app, entity);
    }
    {
        let mut driven = app.world_mut().resource_mut::<Driven>();
        driven.entities = vec![teleported, targeted];
        driven.enabled = true;
    }
    settle_half(&mut app, 4);
    let eased = rendered_bits(&app, same_bits);
    let eased_native = bits(native_pose(&mut app, same_bits));
    let targeted_old = native_pose(&mut app, targeted);
    app.world_mut().resource_mut::<Driven>().enabled = false;
    set_physics_paused(&mut app, true);
    let poses = [
        (
            dynamic,
            (Vec3::new(1.0, -2.0, 3.0), Quat::from_rotation_x(0.5)),
        ),
        (
            fixed,
            (Vec3::new(-6.0, 1.0, 0.0), Quat::from_rotation_y(0.4)),
        ),
        (
            teleported,
            (Vec3::new(8.0, 1.0, 2.0), Quat::from_rotation_z(0.3)),
        ),
    ];
    for (entity, pose) in poses {
        queue_fixed_write(&mut app, entity, Some(pose), true);
        expect_reset(&mut app, entity);
    }
    let target = (Vec3::new(6.0, 4.0, 0.0), Quat::from_rotation_y(0.6));
    queue_fixed_write(&mut app, targeted, Some(target), false);
    app.world_mut().entity_mut(same_bits).insert(Teleport);
    expect_reset(&mut app, same_bits);
    let step = physics_step(&app);
    for ns in [STEP_NS, steps(1, 3), steps(5, 4), 0, steps(2, 1)] {
        frame(&mut app, ns);
        for (entity, pose) in poses {
            assert_eq!(bits(native_pose(&mut app, entity)), bits(pose), "accepted");
            assert_eq!(rendered_bits(&app, entity), bits(pose), "paused render");
        }
        assert_eq!(bits(native_pose(&mut app, same_bits)), eased, "accepted");
        assert_eq!(rendered_bits(&app, same_bits), eased, "paused render");
        assert_eq!(
            rendered_bits(&app, targeted),
            bits(target),
            "pending target"
        );
    }
    assert_eq!(
        physics_step(&app),
        step,
        "GATE broken: a paused tick stepped"
    );
    set_physics_paused(&mut app, false);
    for ns in [STEP_NS, steps(1, 3), steps(5, 4)] {
        frame(&mut app, ns);
        for entity in [dynamic, same_bits, fixed, teleported] {
            assert_render(&app, entity, "after the paused teleport");
        }
        if ns == STEP_NS {
            let new = native_pose(&mut app, targeted);
            assert_near(
                rendered(&app, targeted),
                blend(targeted_old, new, alpha(&app)),
                "a paused kinematic target keeps the history",
            );
            assert!(
                (new.0 - targeted_old.0).length() > 0.5,
                "GATE broken: the target did not move the body"
            );
        }
    }
    assert_ne!(eased, eased_native, "GATE broken: the render was not eased");
}
