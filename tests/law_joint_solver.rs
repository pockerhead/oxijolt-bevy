//! `JointSolverOverrides`: per-joint priority and step overrides reach the native joint at creation
//! and live, on all nine kinds, on the same native joint; `None` and removal restore the creation
//! values; an equal value wakes nothing; a recreated or cloned joint gets its own baseline.

mod breakables_support;
mod support;

use bevy::prelude::*;
use oxijolt::{ConstraintType, FixedConstraintSettings};
use oxijolt_bevy::{FixedJoint, JointSolverOverrides, RigidBody};

use breakables_support::{
    Solver, X, Y, active, app as new_app, joint, nine_rigs, point, settle, solver_of, tick, unit,
};
use support::update;

/// The solver values the rigs are created with: non-default on every field.
const CREATED: Solver = (3, 7, 5);

fn all(priority: u32, velocity: u8, position: u8) -> JointSolverOverrides {
    JointSolverOverrides {
        priority: Some(priority),
        velocity_steps_override: Some(velocity),
        position_steps_override: Some(position),
    }
}

/// Asserts the native values of every rig.
fn assert_rigs(app: &mut App, rigs: &[(ConstraintType, Entity)], expected: Solver, what: &str) {
    for &(kind, entity) in rigs {
        assert_eq!(solver_of(app, entity), expected, "{kind:?}: {what}");
    }
}

#[test]
fn overrides_apply_at_creation_and_live_on_every_kind() {
    let mut app = new_app(1);
    let rigs = nine_rigs(&mut app, Vec3::ZERO, CREATED);
    for &(_, entity) in &rigs {
        app.world_mut().entity_mut(entity).insert(all(10, 20, 30));
    }
    tick(&mut app);
    assert_rigs(&mut app, &rigs, (10, 20, 30), "at creation");
    let ids: Vec<_> = rigs.iter().map(|&(_, e)| joint(&mut app, e)).collect();

    // Live, one field at a time, each setter on its own.
    for (value, expected) in [
        (all(11, 20, 30), (11, 20, 30)),
        (all(11, 21, 30), (11, 21, 30)),
        (all(11, 21, 31), (11, 21, 31)),
    ] {
        for &(_, entity) in &rigs {
            app.world_mut().entity_mut(entity).insert(value);
        }
        tick(&mut app);
        assert_rigs(&mut app, &rigs, expected, "live");
    }
    let now: Vec<_> = rigs.iter().map(|&(_, e)| joint(&mut app, e)).collect();
    assert_eq!(now, ids, "the same native joints");
}

#[test]
fn none_and_removal_restore_the_creation_values() {
    let mut app = new_app(1);
    let rigs = nine_rigs(&mut app, Vec3::ZERO, CREATED);
    tick(&mut app);
    assert_rigs(&mut app, &rigs, CREATED, "GATE broken: created");
    for &(_, entity) in &rigs {
        app.world_mut().entity_mut(entity).insert(all(10, 20, 30));
    }
    tick(&mut app);
    // Each field back to `None` restores its own creation value.
    for &(_, entity) in &rigs {
        app.world_mut()
            .entity_mut(entity)
            .insert(JointSolverOverrides {
                priority: None,
                ..all(10, 20, 30)
            });
    }
    tick(&mut app);
    assert_rigs(&mut app, &rigs, (3, 20, 30), "priority None");
    for &(_, entity) in &rigs {
        app.world_mut()
            .entity_mut(entity)
            .insert(JointSolverOverrides {
                priority: None,
                velocity_steps_override: None,
                position_steps_override: Some(30),
            });
    }
    tick(&mut app);
    assert_rigs(&mut app, &rigs, (3, 7, 30), "velocity None");
    for &(_, entity) in &rigs {
        app.world_mut()
            .entity_mut(entity)
            .insert(JointSolverOverrides::default());
    }
    tick(&mut app);
    assert_rigs(&mut app, &rigs, CREATED, "all None");

    // Removal restores too, also when it happens across updates without a fixed tick.
    for &(_, entity) in &rigs {
        app.world_mut().entity_mut(entity).insert(all(10, 20, 30));
    }
    tick(&mut app);
    for &(_, entity) in &rigs {
        app.world_mut()
            .entity_mut(entity)
            .remove::<JointSolverOverrides>();
    }
    for _ in 0..3 {
        update(&mut app, 0, 0);
    }
    tick(&mut app);
    assert_rigs(&mut app, &rigs, CREATED, "removed across zero-tick updates");
}

#[test]
fn boundary_values_reach_the_native_joint() {
    let mut app = new_app(1);
    let rigs = nine_rigs(&mut app, Vec3::ZERO, CREATED);
    for (value, expected) in [
        (all(0, 0, 0), (0, 0, 0)),
        (all(u32::MAX, 255, 255), (u32::MAX, 255, 255)),
    ] {
        for &(_, entity) in &rigs {
            app.world_mut().entity_mut(entity).insert(value);
        }
        tick(&mut app);
        assert_rigs(&mut app, &rigs, expected, "boundary");
    }
}

#[test]
fn an_equal_value_wakes_nothing_and_a_change_wakes_the_pair() {
    let mut app = new_app(1);
    let anchor = unit(&mut app, RigidBody::Static, Vec3::new(0.0, 2.0, 0.0));
    let block = unit(&mut app, RigidBody::Dynamic, Vec3::ZERO);
    let settings = FixedConstraintSettings::new(point(Vec3::ZERO), X, Y)
        .constraint_priority(CREATED.0)
        .velocity_steps_override(CREATED.1)
        .position_steps_override(CREATED.2);
    let weld = app
        .world_mut()
        .spawn(FixedJoint::new(anchor, block, settings))
        .id();
    settle(&mut app, block, 600);
    // The creation values written as overrides: nothing to write, the pair sleeps on.
    app.world_mut().entity_mut(weld).insert(all(3, 7, 5));
    for _ in 0..3 {
        tick(&mut app);
        assert!(!active(&mut app, block), "an equal value woke the pair");
    }
    // A changed field is written and wakes the pair.
    app.world_mut().entity_mut(weld).insert(all(3, 8, 5));
    tick(&mut app);
    assert!(
        active(&mut app, block),
        "GATE broken: a write did not wake the pair"
    );
    assert_eq!(solver_of(&mut app, weld), (3, 8, 5));
}

#[test]
fn a_recreated_joint_gets_the_overrides_on_its_new_baseline() {
    let mut app = new_app(1);
    let anchor = unit(&mut app, RigidBody::Static, Vec3::new(0.0, 2.0, 0.0));
    let block = unit(&mut app, RigidBody::Dynamic, Vec3::ZERO);
    let with = |solver: Solver| {
        FixedConstraintSettings::new(point(Vec3::ZERO), X, Y)
            .constraint_priority(solver.0)
            .velocity_steps_override(solver.1)
            .position_steps_override(solver.2)
    };
    let overrides = JointSolverOverrides {
        velocity_steps_override: Some(40),
        ..Default::default()
    };
    let weld = app
        .world_mut()
        .spawn((FixedJoint::new(anchor, block, with(CREATED)), overrides))
        .id();
    tick(&mut app);
    assert_eq!(solver_of(&mut app, weld), (3, 40, 5));
    let old = joint(&mut app, weld);

    // The kind removed and added again with other settings: a new native joint.
    app.world_mut().entity_mut(weld).remove::<FixedJoint>();
    tick(&mut app);
    app.world_mut()
        .entity_mut(weld)
        .insert(FixedJoint::new(anchor, block, with((9, 11, 13))));
    tick(&mut app);
    assert_ne!(joint(&mut app, weld), old, "GATE broken: not recreated");
    assert_eq!(
        solver_of(&mut app, weld),
        (9, 40, 13),
        "overrides on the new joint"
    );
    app.world_mut()
        .entity_mut(weld)
        .remove::<JointSolverOverrides>();
    tick(&mut app);
    assert_eq!(solver_of(&mut app, weld), (9, 11, 13), "the new baseline");

    // Replaced within one update (no tick between): the cache of the old id is not reused.
    app.world_mut().entity_mut(weld).insert(overrides);
    tick(&mut app);
    assert_eq!(solver_of(&mut app, weld), (9, 40, 13));
    let old = joint(&mut app, weld);
    app.world_mut().entity_mut(weld).remove::<FixedJoint>();
    app.world_mut()
        .entity_mut(weld)
        .insert(FixedJoint::new(anchor, block, with((21, 22, 23))));
    tick(&mut app);
    assert_ne!(joint(&mut app, weld), old, "GATE broken: not recreated");
    assert_eq!(
        solver_of(&mut app, weld),
        (21, 40, 23),
        "overrides on the replaced joint"
    );
    app.world_mut()
        .entity_mut(weld)
        .remove::<JointSolverOverrides>();
    tick(&mut app);
    assert_eq!(
        solver_of(&mut app, weld),
        (21, 22, 23),
        "the replaced baseline"
    );
}

#[test]
fn a_cloned_joint_shares_no_solver_state() {
    let mut app = new_app(1);
    let rigs = nine_rigs(&mut app, Vec3::ZERO, CREATED);
    let original = rigs[0].1;
    app.world_mut().entity_mut(original).insert(all(10, 20, 30));
    tick(&mut app);
    let clone = app.world_mut().entity_mut(original).clone_and_spawn();
    tick(&mut app);
    assert_ne!(joint(&mut app, clone), joint(&mut app, original));
    assert_eq!(
        solver_of(&mut app, clone),
        (10, 20, 30),
        "the clone's own joint"
    );
    app.world_mut()
        .entity_mut(clone)
        .remove::<JointSolverOverrides>();
    tick(&mut app);
    assert_eq!(solver_of(&mut app, clone), CREATED, "the clone's baseline");
    assert_eq!(
        solver_of(&mut app, original),
        (10, 20, 30),
        "the original untouched"
    );
}
