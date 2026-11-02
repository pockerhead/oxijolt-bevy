//! Law 10, lifecycle rows: threshold validation and its typed messages, non-fixed kinds rejected,
//! the registration follows the native joint through creation, removal, orphaning and cloning, and
//! ticks that do not step neither sample nor break. Every row runs at substeps 1 and 2.

mod breakables_support;
mod support;

use std::time::Duration;

use bevy::prelude::*;
use oxijolt::{ConstraintType, FixedConstraintSettings};
use oxijolt_bevy::{BreakableJoint, BreakableJointError, FixedJoint, PhysicsPaused, RigidBody};

use breakables_support::{
    Hang, SUBSTEPS, WEIGHT, X, Y, app as new_app, broken, enabled, enabled_any, hang, joint,
    limits, nine_rigs, point, rejected, step_count, tick, unsupported, visited,
};
use support::{collected, update, update_with_timestep};

/// The error as comparable bits (a NaN payload compares by bits).
fn error_bits(error: BreakableJointError) -> (u8, u32) {
    match error {
        BreakableJointError::MaxForce(value) => (0, value.to_bits()),
        BreakableJointError::MaxTorque(value) => (1, value.to_bits()),
        BreakableJointError::ConfirmSteps => (2, 0),
        other => panic!("GATE broken: unknown error {other:?}"),
    }
}

/// Invalid limit values: zero, negative zero, negative, NaN and negative infinity.
const INVALID: [f32; 5] = [0.0, -0.0, -1.0, f32::NAN, f32::NEG_INFINITY];

#[test]
fn invalid_thresholds_are_rejected_typed_and_corrected_values_register() {
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let mut cases: Vec<(Hang, BreakableJoint, BreakableJointError)> = Vec::new();
        let mut x = 0.0;
        let mut rig = |app: &mut App| {
            let rig = hang(app, Vec3::new(x, 0.0, 0.0));
            x += 4.0;
            rig
        };
        for value in INVALID {
            cases.push((
                rig(&mut app),
                limits(value, f32::INFINITY, 1),
                BreakableJointError::MaxForce(value),
            ));
            cases.push((
                rig(&mut app),
                limits(f32::INFINITY, value, 1),
                BreakableJointError::MaxTorque(value),
            ));
        }
        cases.push((
            rig(&mut app),
            limits(0.5 * WEIGHT, f32::INFINITY, 0),
            BreakableJointError::ConfirmSteps,
        ));
        // The first failing field is reported: force, then torque, then confirm_steps.
        cases.push((
            rig(&mut app),
            limits(f32::NAN, 0.0, 0),
            BreakableJointError::MaxForce(f32::NAN),
        ));
        cases.push((
            rig(&mut app),
            limits(0.5 * WEIGHT, -1.0, 0),
            BreakableJointError::MaxTorque(-1.0),
        ));
        let accepted = rig(&mut app);
        for (rig, value, _) in &cases {
            app.world_mut().entity_mut(rig.weld).insert(*value);
        }
        app.world_mut()
            .entity_mut(accepted.weld)
            .insert(limits(f32::INFINITY, f32::INFINITY, 1));
        for _ in 0..3 {
            tick(&mut app);
            // Only the accepted weld is registered and evaluated.
            assert_eq!(visited(&app), 1, "substeps {substeps}");
        }
        let mut got: Vec<(Entity, (u8, u32))> = rejected(&app)
            .iter()
            .map(|m| (m.entity, error_bits(m.error)))
            .collect();
        let mut expected: Vec<(Entity, (u8, u32))> = cases
            .iter()
            .map(|(rig, _, error)| (rig.weld, error_bits(*error)))
            .collect();
        got.sort();
        expected.sort();
        assert_eq!(got, expected, "substeps {substeps}");
        assert!(
            broken(&app).is_empty(),
            "substeps {substeps}: an invalid weld broke"
        );

        // Corrected: every weld registers and breaks on its weight.
        for (rig, _, _) in &cases {
            app.world_mut()
                .entity_mut(rig.weld)
                .insert(limits(0.5 * WEIGHT, f32::INFINITY, 1));
        }
        tick(&mut app);
        assert_eq!(visited(&app), cases.len() + 1, "substeps {substeps}");
        assert_eq!(broken(&app).len(), cases.len(), "substeps {substeps}");
        assert_eq!(rejected(&app).len(), cases.len(), "no new rejection");
    }
}

#[test]
fn a_rejection_is_reported_once_per_distinct_value() {
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let rig = hang(&mut app, Vec3::ZERO);
        let nan = limits(f32::NAN, f32::INFINITY, 1);
        app.world_mut().entity_mut(rig.weld).insert(nan);
        for _ in 0..3 {
            tick(&mut app);
        }
        // The same NaN inserted again is not a new value.
        app.world_mut().entity_mut(rig.weld).insert(nan);
        tick(&mut app);
        assert_eq!(rejected(&app).len(), 1, "substeps {substeps}: NaN repeated");
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.0, f32::INFINITY, 1));
        tick(&mut app);
        tick(&mut app);
        assert_eq!(rejected(&app).len(), 2, "substeps {substeps}: a new value");
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.5 * WEIGHT, f32::INFINITY, 1));
        tick(&mut app);
        assert_eq!(
            broken(&app).len(),
            1,
            "substeps {substeps}: correction did not register"
        );
    }
}

#[test]
fn every_non_fixed_kind_is_unsupported_and_stays_live() {
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let rigs = nine_rigs(&mut app, Vec3::ZERO, (0, 0, 0));
        assert_eq!(rigs.len(), 9);
        for (_, entity) in &rigs {
            app.world_mut().entity_mut(*entity).insert(limits(
                f32::MIN_POSITIVE,
                f32::MIN_POSITIVE,
                1,
            ));
        }
        for _ in 0..3 {
            tick(&mut app);
        }
        let mut got: Vec<(Entity, ConstraintType)> = unsupported(&app)
            .iter()
            .map(|m| (m.entity, m.kind))
            .collect();
        let mut expected: Vec<(Entity, ConstraintType)> = rigs
            .iter()
            .filter(|(kind, _)| *kind != ConstraintType::Fixed)
            .map(|(kind, entity)| (*entity, *kind))
            .collect();
        got.sort_by_key(|(entity, _)| *entity);
        expected.sort_by_key(|(entity, _)| *entity);
        assert_eq!(got, expected, "substeps {substeps}");
        assert_eq!(expected.len(), 8);
        for (kind, entity) in rigs
            .iter()
            .filter(|(kind, _)| *kind != ConstraintType::Fixed)
        {
            assert!(
                enabled_any(&mut app, *entity),
                "substeps {substeps}: {kind:?} disabled"
            );
        }
        // Only the fixed weld breaks.
        let joints: Vec<Entity> = broken(&app).iter().map(|m| m.joint).collect();
        assert_eq!(joints, vec![rigs[0].1], "substeps {substeps}");
    }
}

#[test]
fn the_registration_follows_the_native_joint() {
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let label = |what: &str| format!("substeps {substeps}: {what}");

        // Breakable first, then the kind on entities without bodies, then the bodies.
        let anchor = app.world_mut().spawn_empty().id();
        let block = app.world_mut().spawn_empty().id();
        let weld = app
            .world_mut()
            .spawn(limits(0.5 * WEIGHT, f32::INFINITY, 1))
            .id();
        tick(&mut app);
        app.world_mut().entity_mut(weld).insert(FixedJoint::new(
            anchor,
            block,
            FixedConstraintSettings::new(point(Vec3::ZERO), X, Y),
        ));
        tick(&mut app);
        assert!(broken(&app).is_empty(), "{}", label("broke without bodies"));
        app.world_mut().entity_mut(anchor).insert((
            RigidBody::Static,
            breakables_support::cube(0.5),
            Transform::from_xyz(0.0, 2.0, 0.0),
        ));
        app.world_mut().entity_mut(block).insert((
            RigidBody::Dynamic,
            breakables_support::cube(0.5),
            Transform::default(),
        ));
        tick(&mut app);
        tick(&mut app);
        let joints: Vec<Entity> = broken(&app).iter().map(|m| m.joint).collect();
        assert_eq!(joints, vec![weld], "{}", label("late bodies"));

        // The kind removed and added again: a new native joint whose count starts at 0.
        let rig = hang(&mut app, Vec3::new(4.0, 0.0, 0.0));
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.5 * WEIGHT, f32::INFINITY, 3));
        tick(&mut app);
        tick(&mut app);
        let old = joint(&mut app, rig.weld);
        let fixed = app
            .world_mut()
            .entity_mut(rig.weld)
            .take::<FixedJoint>()
            .expect("the weld");
        tick(&mut app);
        app.world_mut().entity_mut(rig.weld).insert(fixed);
        tick(&mut app);
        let new = joint(&mut app, rig.weld);
        assert_ne!(new, old, "GATE broken: the native joint was not recreated");
        tick(&mut app);
        assert_eq!(
            broken(&app).len(),
            1,
            "{}",
            label("new joint used the old count")
        );
        tick(&mut app);
        assert_eq!(broken(&app).len(), 2, "{}", label("new joint never broke"));
        assert_eq!(broken(&app)[1].joint, rig.weld);

        // The kind replaced within one update (no tick between): the native joint is recreated in
        // the next Prepare with the same outcome, and the new id still starts at 0.
        let rig = hang(&mut app, Vec3::new(20.0, 0.0, 0.0));
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.5 * WEIGHT, f32::INFINITY, 3));
        tick(&mut app);
        tick(&mut app);
        let old = joint(&mut app, rig.weld);
        let before = broken(&app).len();
        let fixed = app
            .world_mut()
            .entity_mut(rig.weld)
            .take::<FixedJoint>()
            .expect("the weld");
        app.world_mut().entity_mut(rig.weld).insert(fixed);
        tick(&mut app);
        assert_ne!(joint(&mut app, rig.weld), old, "GATE broken: not recreated");
        tick(&mut app);
        assert_eq!(
            broken(&app).len(),
            before,
            "{}",
            label("replaced joint used the old count")
        );
        tick(&mut app);
        assert_eq!(
            broken(&app).len(),
            before + 1,
            "{}",
            label("replaced joint never broke")
        );

        // The component removed: the weld no longer breaks.
        let rig = hang(&mut app, Vec3::new(8.0, 0.0, 0.0));
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.5 * WEIGHT, f32::INFINITY, 2));
        tick(&mut app);
        app.world_mut()
            .entity_mut(rig.weld)
            .remove::<BreakableJoint>();
        for _ in 0..4 {
            tick(&mut app);
        }
        assert_eq!(
            broken(&app).len(),
            3,
            "{}",
            label("removed breakable broke")
        );
        assert!(enabled(&mut app, rig.weld));

        // Despawned weld and orphaned weld (its block despawned): no break, no stale entry.
        let despawned = hang(&mut app, Vec3::new(12.0, 0.0, 0.0));
        let orphaned = hang(&mut app, Vec3::new(16.0, 0.0, 0.0));
        for rig in [despawned, orphaned] {
            app.world_mut()
                .entity_mut(rig.weld)
                .insert(limits(0.5 * WEIGHT, f32::INFINITY, 3));
        }
        tick(&mut app);
        app.world_mut().entity_mut(despawned.weld).despawn();
        app.world_mut().entity_mut(orphaned.block).despawn();
        for _ in 0..4 {
            tick(&mut app);
        }
        assert_eq!(
            broken(&app).len(),
            3,
            "{}",
            label("despawn or orphan broke")
        );
        let orphans = collected::<oxijolt_bevy::JointOrphaned>(&app);
        assert!(
            orphans.iter().any(|m| m.entity == orphaned.weld),
            "GATE broken: no orphan message"
        );
    }
}

#[test]
fn a_cloned_weld_gets_its_own_registration() {
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let rig = hang(&mut app, Vec3::ZERO);
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.2 * WEIGHT, f32::INFINITY, 2));
        tick(&mut app);
        let clone = app.world_mut().entity_mut(rig.weld).clone_and_spawn();
        tick(&mut app);
        // The original breaks on its second sample; the clone has its own count (two redundant
        // welds share the load in a way the solver chooses, so its break comes a little later).
        let joints: Vec<Entity> = broken(&app).iter().map(|m| m.joint).collect();
        assert_eq!(joints, vec![rig.weld], "substeps {substeps}");
        assert_ne!(joint(&mut app, clone), joint(&mut app, rig.weld));
        for _ in 0..4 {
            tick(&mut app);
        }
        let joints: Vec<Entity> = broken(&app).iter().map(|m| m.joint).collect();
        assert_eq!(joints, vec![rig.weld, clone], "substeps {substeps}");
    }
}

#[test]
fn ticks_that_do_not_step_neither_sample_nor_break() {
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let rig = hang(&mut app, Vec3::ZERO);
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.5 * WEIGHT, f32::INFINITY, 3));
        tick(&mut app);
        tick(&mut app);
        assert_eq!(visited(&app), 1);

        app.insert_resource(PhysicsPaused(true));
        tick(&mut app);
        app.insert_resource(PhysicsPaused(false));
        app.world_mut().resource_mut::<Time<Virtual>>().pause();
        update(&mut app, 1, 0);
        app.world_mut().resource_mut::<Time<Virtual>>().unpause();
        update(&mut app, 0, 0);
        update_with_timestep(&mut app, Duration::from_secs(2), 1);
        assert_eq!(
            step_count(&app),
            2,
            "GATE broken: a non-stepping tick stepped"
        );
        assert_eq!(
            visited(&app),
            1,
            "substeps {substeps}: no pass leaves the diagnostic"
        );
        assert!(
            broken(&app).is_empty(),
            "substeps {substeps}: broke without a step"
        );
        update_with_timestep(&mut app, Duration::from_secs_f64(1.0 / 64.0), 1);
        // The last update stepped: the count went on from step 2 to step 3 and broke.
        assert_eq!(
            step_count(&app),
            3,
            "GATE broken: the resumed tick did not step"
        );
        let messages = broken(&app);
        assert_eq!(messages.len(), 1, "substeps {substeps}");
        assert_eq!(messages[0].step, 3);
    }
}
