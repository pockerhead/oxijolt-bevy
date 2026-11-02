//! Law 10, freshness rows: a step evaluates a breakable joint only if an endpoint was active
//! immediately before the native step, or the step put it to sleep. Sleeping joints, and joints
//! whose bodies a collision woke inside the step, are not evaluated and their count is untouched.
//! Every row runs at substeps 1 and 2.

mod breakables_support;
mod support;

use bevy::prelude::*;
use oxijolt::FixedConstraintSettings;
use oxijolt_bevy::{
    Collider, ExternalForce, ExternalImpulse, FixedJoint, JointSolverOverrides, JoltWorld,
    LinearVelocity, RigidBody,
};

use breakables_support::{
    SUBSTEPS, WEIGHT, active, app as new_app, broken, deactivated_at, enabled, fixed_impulse, hang,
    hang_ordered, joint, limits, settle, step_count, tick, unit, visited,
};

/// The cap on the ticks a rig may take to fall asleep.
const SLEEP_CAP: u32 = 600;

// ---------------------------------------------------------------------------------------------
// The probe: a sleeping cube on a weld to a static anchor, hit by a sphere, one tick.
// ---------------------------------------------------------------------------------------------

/// The probe's rate, Hz.
const PROBE_HZ: f64 = 60.0;
/// The probe sphere's speed along X, m/s.
const PROBE_SPEED: f32 = 20.0;
/// The force limit of the probe weld, N: below the cube's weight (about 9.8 kN).
const PROBE_MAX_FORCE: f32 = 5_000.0;

/// The probe rig at `substeps`: a static anchor cube (half extent 0.5) at (0, 2, 0) as `body1`, a
/// dynamic cube (half extent 0.5, 1000 kg) at the origin as `body2`, welded with the default fixed
/// settings, at 60 Hz, settled asleep, with the breakable inserted while asleep.
struct Probe {
    app: App,
    cube: Entity,
    weld: Entity,
}

fn probe(substeps: u32) -> Probe {
    let mut app = new_app(substeps);
    app.world_mut()
        .resource_mut::<Time<Fixed>>()
        .set_timestep_hz(PROBE_HZ);
    let anchor = unit(&mut app, RigidBody::Static, Vec3::new(0.0, 2.0, 0.0));
    let cube = unit(&mut app, RigidBody::Dynamic, Vec3::ZERO);
    let weld = app
        .world_mut()
        .spawn(FixedJoint::new(
            anchor,
            cube,
            FixedConstraintSettings::default(),
        ))
        .id();
    tick(&mut app);
    let id = support::body_of(&mut app, cube).expect("the cube is live");
    let mass: f32 = app
        .world()
        .resource::<JoltWorld>()
        .body(id)
        .expect("a native cube")
        .mass()
        .expect("a dynamic cube has a mass");
    assert!(
        (mass - 1000.0).abs() < 1e-2,
        "GATE broken: cube mass {mass} kg"
    );
    settle(&mut app, cube, 240);
    app.world_mut()
        .entity_mut(weld)
        .insert(limits(PROBE_MAX_FORCE, f32::INFINITY, 1));
    Probe { app, cube, weld }
}

/// Spawns the probe sphere (radius 0.25) at `(x, 0, 0)` moving at 20 m/s along X, runs the hit
/// tick and returns the position impulse before and after it.
fn hit(probe: &mut Probe, x: f32) -> (Vec3, Vec3) {
    tick(&mut probe.app);
    assert!(
        !active(&mut probe.app, probe.cube),
        "GATE broken: woke early"
    );
    assert!(broken(&probe.app).is_empty());
    let (before, _) = fixed_impulse(&mut probe.app, probe.weld);
    probe.app.world_mut().spawn((
        RigidBody::Dynamic,
        Collider::sphere(0.25).expect("a valid sphere"),
        Transform::from_xyz(x, 0.0, 0.0),
        LinearVelocity(Vec3::new(PROBE_SPEED, 0.0, 0.0)),
    ));
    tick(&mut probe.app);
    let report = probe
        .app
        .world()
        .resource::<oxijolt_bevy::JoltDiagnostics>()
        .last_step_report()
        .expect("a step report");
    assert!(report.is_complete(), "GATE broken: incomplete step");
    let (after, _) = fixed_impulse(&mut probe.app, probe.weld);
    (before, after)
}

fn bits(v: Vec3) -> [u32; 3] {
    v.to_array().map(f32::to_bits)
}

/// The hit step neither evaluates nor breaks, the next step evaluates and breaks.
fn assert_skipped_then_breaks(probe: &mut Probe, label: &str) {
    let hit_step = step_count(&probe.app);
    assert!(
        active(&mut probe.app, probe.cube),
        "{label}: GATE broken: the hit did not wake the cube"
    );
    assert_eq!(visited(&probe.app), 0, "{label}: evaluated on the hit step");
    assert!(
        broken(&probe.app).is_empty(),
        "{label}: broke on the hit step"
    );
    assert!(enabled(&mut probe.app, probe.weld));
    tick(&mut probe.app);
    assert_eq!(
        visited(&probe.app),
        1,
        "{label}: not evaluated after the hit"
    );
    let messages = broken(&probe.app);
    assert_eq!(messages.len(), 1, "{label}: no break after the hit");
    assert_eq!(messages[0].step, hit_step + 1);
}

#[test]
fn a_stale_sample_after_a_wake_by_impact_is_skipped_at_substeps_1() {
    let mut probe = probe(1);
    let (before, after) = hit(&mut probe, -0.76);
    assert_eq!(
        bits(before),
        bits(after),
        "GATE broken: the weld was solved in the hit step"
    );
    assert!(
        (before.y - 163.36).abs() < 0.1,
        "probe readout {before:?} N·s"
    );
    assert_skipped_then_breaks(&mut probe, "substeps 1, x = -0.76");
}

#[test]
fn a_stale_sample_after_a_wake_by_impact_is_skipped_at_substeps_2() {
    let mut probe = probe(2);
    let (before, after) = hit(&mut probe, -0.85);
    assert_eq!(
        bits(before),
        bits(after),
        "GATE broken: the weld was solved in the hit step"
    );
    assert!(
        (before.y - 81.72).abs() < 0.1,
        "probe readout {before:?} N·s"
    );
    assert_skipped_then_breaks(&mut probe, "substeps 2, x = -0.85");
}

#[test]
fn a_fresh_sample_after_a_wake_inside_the_step_is_skipped_at_substeps_2() {
    let mut probe = probe(2);
    let (before, after) = hit(&mut probe, -0.76);
    // Solved in the second collision step of the update: a fresh readout, still skipped.
    assert_ne!(
        bits(before),
        bits(after),
        "GATE broken: the weld was not solved"
    );
    assert!(after.x.abs() > 1000.0, "probe readout {after:?} N·s");
    let hit_step = step_count(&probe.app);
    assert!(
        !deactivated_at(&mut probe.app, probe.cube).contains(&hit_step),
        "GATE broken: the cube fell asleep in the hit step"
    );
    assert_skipped_then_breaks(&mut probe, "substeps 2, x = -0.76");
}

// ---------------------------------------------------------------------------------------------
// Plugin wakes before the step make the joint evaluated in that step.
// ---------------------------------------------------------------------------------------------

#[test]
fn an_impulse_applied_before_the_step_makes_the_joint_evaluated() {
    for substeps in SUBSTEPS {
        let mut probe = probe(substeps);
        tick(&mut probe.app);
        assert_eq!(visited(&probe.app), 0);
        probe
            .app
            .world_mut()
            .entity_mut(probe.cube)
            .insert(ExternalImpulse(Vec3::new(0.0, 1.0, 0.0)));
        tick(&mut probe.app);
        assert_eq!(visited(&probe.app), 1, "substeps {substeps}");
        assert_eq!(broken(&probe.app).len(), 1, "substeps {substeps}");
    }
}

#[test]
fn a_solver_override_change_makes_the_joint_evaluated() {
    for substeps in SUBSTEPS {
        let mut probe = probe(substeps);
        tick(&mut probe.app);
        probe
            .app
            .world_mut()
            .entity_mut(probe.weld)
            .insert(JointSolverOverrides {
                velocity_steps_override: Some(20),
                ..Default::default()
            });
        tick(&mut probe.app);
        assert_eq!(visited(&probe.app), 1, "substeps {substeps}");
        assert_eq!(broken(&probe.app).len(), 1, "substeps {substeps}");
    }
}

#[test]
fn creation_in_prepare_wakes_its_bodies_and_a_body_touching_a_sleeper_does_not() {
    for substeps in SUBSTEPS {
        // A new block welded to the sleeping cube, both created in Prepare.
        let mut probe = probe(substeps);
        tick(&mut probe.app);
        let block = unit(
            &mut probe.app,
            RigidBody::Dynamic,
            Vec3::new(0.0, -1.0, 0.0),
        );
        let cube = probe.cube;
        probe.app.world_mut().spawn((
            FixedJoint::new(
                cube,
                block,
                FixedConstraintSettings::new(
                    breakables_support::point(Vec3::new(0.0, -1.0, 0.0)),
                    breakables_support::X,
                    breakables_support::Y,
                ),
            ),
            limits(f32::INFINITY, f32::INFINITY, 1),
        ));
        tick(&mut probe.app);
        // Creating the new weld wakes the cube before the step: both welds are evaluated, and the
        // probe weld, loaded by one weight over its limit, breaks.
        assert_eq!(
            visited(&probe.app),
            2,
            "substeps {substeps}: creation wake not evaluated"
        );
        let messages = broken(&probe.app);
        assert_eq!(messages.len(), 1, "substeps {substeps}");
        assert_eq!(messages[0].joint, probe.weld);

        // A free body created touching the sleeping cube wakes it only inside the step.
        let mut probe = probe_fresh(substeps);
        probe.app.world_mut().spawn((
            RigidBody::Dynamic,
            breakables_support::cube(0.25),
            Transform::from_xyz(-0.75, 0.0, 0.0),
            LinearVelocity(Vec3::new(5.0, 0.0, 0.0)),
        ));
        tick(&mut probe.app);
        assert_eq!(
            visited(&probe.app),
            0,
            "substeps {substeps}: in-step wake evaluated"
        );
        tick(&mut probe.app);
        assert_eq!(visited(&probe.app), 1, "substeps {substeps}");
    }
}

/// A settled probe after one more sleeping tick.
fn probe_fresh(substeps: u32) -> Probe {
    let mut probe = probe(substeps);
    tick(&mut probe.app);
    probe
}

// ---------------------------------------------------------------------------------------------
// Sleep, deactivation and gaps (64 Hz hanging rigs).
// ---------------------------------------------------------------------------------------------

#[test]
fn sleeping_joints_are_not_evaluated_or_broken() {
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let sleeper = hang(&mut app, Vec3::ZERO);
        let awake = hang(&mut app, Vec3::new(4.0, 0.0, 0.0));
        // A small force keeps the second block awake.
        app.world_mut()
            .entity_mut(awake.block)
            .insert(ExternalForce(Vec3::new(0.0, -1.0, 0.0)));
        settle(&mut app, sleeper.block, SLEEP_CAP);
        // The sleeper keeps a readout of one weight, above its new limit.
        app.world_mut()
            .entity_mut(sleeper.weld)
            .insert(limits(0.5 * WEIGHT, f32::INFINITY, 1));
        app.world_mut()
            .entity_mut(awake.weld)
            .insert(limits(2.0 * WEIGHT, f32::INFINITY, 1));
        for _ in 0..5 {
            tick(&mut app);
            assert!(
                active(&mut app, awake.block),
                "GATE broken: the awake rig slept"
            );
            assert!(
                !active(&mut app, sleeper.block),
                "GATE broken: the sleeper woke"
            );
            assert_eq!(visited(&app), 1, "substeps {substeps}");
        }
        assert!(
            broken(&app).is_empty(),
            "substeps {substeps}: the sleeper broke"
        );
    }
}

/// Run 1 of the two-run construction: the step at which the hanging block falls asleep, from the
/// raw step batches, with no breakable inserted.
fn sleep_step(substeps: u32) -> u64 {
    let mut app = new_app(substeps);
    let rig = hang(&mut app, Vec3::ZERO);
    settle(&mut app, rig.block, SLEEP_CAP);
    let steps = deactivated_at(&mut app, rig.block);
    assert_eq!(
        steps,
        vec![step_count(&app)],
        "GATE broken: deactivation step"
    );
    steps[0]
}

/// Run 2: the same scene, with `BreakableJoint { 0.5 weight, infinite, 2 }` inserted so the
/// `Prepare` of the sleep step `s` registers it. Returns the app and the rig after step `s`.
fn rerun_to_sleep(substeps: u32, s: u64) -> (App, breakables_support::Hang) {
    let mut app = new_app(substeps);
    let rig = hang(&mut app, Vec3::ZERO);
    for _ in 1..s {
        tick(&mut app);
    }
    app.world_mut()
        .entity_mut(rig.weld)
        .insert(limits(0.5 * WEIGHT, f32::INFINITY, 2));
    tick(&mut app);
    assert_eq!(step_count(&app), s);
    assert_eq!(
        deactivated_at(&mut app, rig.block),
        vec![s],
        "GATE broken: run 2 diverged from run 1"
    );
    (app, rig)
}

#[test]
fn the_sample_of_the_step_that_puts_a_body_to_sleep_is_counted() {
    for substeps in SUBSTEPS {
        let s = sleep_step(substeps);
        let (app, rig) = {
            let (mut app, rig) = rerun_to_sleep(substeps, s);
            assert!(
                !active(&mut app, rig.block),
                "GATE broken: awake after step {s}"
            );
            (app, rig)
        };
        assert_eq!(
            visited(&app),
            1,
            "substeps {substeps}: step {s} not evaluated"
        );
        assert!(broken(&app).is_empty());
        let _ = rig;
    }
}

#[test]
fn a_gap_of_sleeping_steps_restarts_the_count() {
    const SLEEPING_STEPS: u64 = 3;
    for substeps in SUBSTEPS {
        let s = sleep_step(substeps);
        let (mut app, rig) = rerun_to_sleep(substeps, s);
        assert_eq!(
            visited(&app),
            1,
            "substeps {substeps}: step {s} not evaluated"
        );
        for _ in 0..SLEEPING_STEPS {
            tick(&mut app);
            assert_eq!(visited(&app), 0);
            assert!(
                !active(&mut app, rig.block),
                "GATE broken: woke while sleeping"
            );
        }
        // Woken before the step by an impulse: a fresh sample after a gap counts 1.
        app.world_mut()
            .entity_mut(rig.block)
            .insert(ExternalImpulse(Vec3::new(0.0, 1.0, 0.0)));
        tick(&mut app);
        assert_eq!(step_count(&app), s + SLEEPING_STEPS + 1);
        assert_eq!(
            visited(&app),
            1,
            "substeps {substeps}: the wake step was not evaluated"
        );
        assert!(
            broken(&app).is_empty(),
            "substeps {substeps}: the count survived the gap"
        );
        tick(&mut app);
        let messages = broken(&app);
        assert_eq!(messages.len(), 1, "substeps {substeps}");
        assert_eq!(messages[0].step, s + SLEEPING_STEPS + 2);
    }
}

#[test]
fn either_endpoint_wakes_the_joint() {
    for substeps in SUBSTEPS {
        for block_first in [false, true] {
            let mut app = new_app(substeps);
            let rig = hang_ordered(&mut app, Vec3::ZERO, block_first);
            settle(&mut app, rig.block, SLEEP_CAP);
            // The side, from the native record.
            let id = joint(&mut app, rig.weld);
            let typed = id
                .downcast::<oxijolt::FixedConstraint>()
                .expect("a fixed joint");
            let block_id = support::body_of(&mut app, rig.block).expect("a live block");
            let sides = app
                .world()
                .resource::<JoltWorld>()
                .constraint(typed)
                .expect("a native joint")
                .bodies();
            assert_eq!(
                sides[usize::from(!block_first)],
                block_id,
                "GATE broken: side"
            );

            app.world_mut()
                .entity_mut(rig.weld)
                .insert(limits(0.5 * WEIGHT, f32::INFINITY, 1));
            tick(&mut app);
            assert_eq!(visited(&app), 0);
            app.world_mut()
                .entity_mut(rig.block)
                .insert(ExternalImpulse(Vec3::new(0.0, 1.0, 0.0)));
            tick(&mut app);
            let label = format!("substeps {substeps}, block first {block_first}");
            assert_eq!(visited(&app), 1, "{label}");
            assert_eq!(broken(&app).len(), 1, "{label}");
        }
    }
}
