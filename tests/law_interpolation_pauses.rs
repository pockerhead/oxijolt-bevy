//! Law 9, the pause boundaries: a `PhysicsPaused` or a rejected timestep freezes the render from
//! the first frame that sees it, also before the first tick without a step, keeps it frozen until
//! the first tick that steps, and a pose accepted meanwhile resets the history.

mod interpolation_support;
mod support;

use std::time::Duration;

use bevy::prelude::*;
use oxijolt::StepError;
use oxijolt_bevy::{JoltDiagnostics, Teleport};

use interpolation_support::scenes::blending_pair;
use interpolation_support::{
    STEP_NS, alpha, assert_render, bits, expect_reset, frame, mixed_script, native_pose,
    physics_step, rendered_bits, set_physics_paused, steps,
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
