//! Law 10, load rows: force and torque are vector lengths over the collision step, confirmation
//! counts consecutive samples and resets, the cap and its ordering are deterministic, and a break
//! disables the joint natively with one message. Every row runs at substeps 1 and 2.

mod breakables_support;
mod support;

use bevy::prelude::*;
use oxijolt::FixedConstraintSettings;
use oxijolt_bevy::{
    ExternalForce, FixedJoint, JointBroken, JointDisabled, JoltSettings, PhysicsPaused, RigidBody,
};

use breakables_support::{
    Hang, SUBSTEPS, WEIGHT, X, Y, app as new_app, app_with, broken, enabled, fixed_impulse, hang,
    joint, limits, point, step_count, tick, unit, visited,
};
use support::DT;

/// The collision step at `substeps`, s.
fn collision_dt(substeps: u32) -> f32 {
    DT / substeps as f32
}

/// Ticks until the first `JointBroken`, at most `cap`; returns the tick count.
fn ticks_until_break(app: &mut App, cap: u32) -> Option<u32> {
    let before = broken(app).len();
    for n in 1..=cap {
        tick(app);
        if broken(app).len() > before {
            return Some(n);
        }
    }
    None
}

#[test]
fn force_is_the_length_of_the_impulse_vector() {
    // A diagonal load: gravity plus a horizontal force on X and Z, each one weight.
    const MAX_FORCE: f32 = 1.4 * WEIGHT;
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let rig = hang(&mut app, Vec3::ZERO);
        app.world_mut()
            .entity_mut(rig.block)
            .insert(ExternalForce(Vec3::new(WEIGHT, 0.0, WEIGHT)));
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(MAX_FORCE, f32::INFINITY, 1));
        let n = ticks_until_break(&mut app, 4);
        assert!(
            n.is_some(),
            "substeps {substeps}: the diagonal load never broke"
        );
        // The disabled joint keeps the breaking sample: every component below, the length above.
        let (position, _) = fixed_impulse(&mut app, rig.weld);
        let force = position / collision_dt(substeps);
        assert!(
            force.abs().max_element() < MAX_FORCE,
            "substeps {substeps}: a component {force:?} N reaches the limit"
        );
        assert!(force.length() > MAX_FORCE, "substeps {substeps}: {force:?}");
        let message = broken(&app)[0].clone();
        assert!((message.force - force.length()).abs() < 1e-3 * MAX_FORCE);
    }
}

#[test]
fn torque_is_the_length_of_the_rotation_impulse() {
    // The weld sits 0.5 m off the block's centre on X and on Z: gravity's torque about it has two
    // components of m·g·0.5 m each.
    const MAX_TORQUE: f32 = 6_000.0;
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let anchor = unit(&mut app, RigidBody::Static, Vec3::new(0.0, 2.0, 0.0));
        let block = unit(&mut app, RigidBody::Dynamic, Vec3::ZERO);
        let settings = FixedConstraintSettings::new(point(Vec3::new(0.5, 0.0, 0.5)), X, Y);
        let weld = app
            .world_mut()
            .spawn((
                FixedJoint::new(anchor, block, settings),
                limits(f32::INFINITY, MAX_TORQUE, 1),
            ))
            .id();
        let n = ticks_until_break(&mut app, 4);
        assert!(
            n.is_some(),
            "substeps {substeps}: the off-centre weld never broke"
        );
        let (_, rotation) = fixed_impulse(&mut app, weld);
        let torque = rotation / collision_dt(substeps);
        assert!(
            torque.abs().max_element() < MAX_TORQUE,
            "substeps {substeps}: a component of {torque:?} N·m reaches the limit"
        );
        assert!(
            torque.length() > MAX_TORQUE,
            "substeps {substeps}: {torque:?}"
        );
    }
}

#[test]
fn force_is_measured_over_the_collision_step() {
    // The threshold lies between F/2 and F: dividing by the whole step halves the force at
    // substeps 2 and the weld would hold.
    for substeps in [1, 2, 3, 4] {
        let mut app = new_app(substeps);
        let rig = hang(&mut app, Vec3::ZERO);
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.75 * WEIGHT, f32::INFINITY, 2));
        let n = ticks_until_break(&mut app, 4);
        assert_eq!(n, Some(2), "substeps {substeps}");
        let message = broken(&app)[0].clone();
        assert!(
            (message.force - WEIGHT).abs() < 0.05 * WEIGHT,
            "substeps {substeps}: {} N vs the weight {WEIGHT} N",
            message.force
        );
    }
}

#[test]
fn confirmation_needs_consecutive_over_limit_samples() {
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let rig = hang(&mut app, Vec3::ZERO);
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.5 * WEIGHT, f32::INFINITY, 3));
        tick(&mut app);
        tick(&mut app);
        assert!(
            broken(&app).is_empty(),
            "substeps {substeps}: broke before 3 samples"
        );
        assert_eq!(visited(&app), 1);
        tick(&mut app);
        let messages = broken(&app);
        assert_eq!(messages.len(), 1, "substeps {substeps}");
        assert_eq!(messages[0].step, 3);
    }
}

#[test]
fn a_disabled_joint_is_not_evaluated() {
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let rig = hang(&mut app, Vec3::ZERO);
        for _ in 0..3 {
            tick(&mut app);
        }
        app.world_mut().entity_mut(rig.weld).insert(JointDisabled);
        tick(&mut app);
        assert!(!enabled(&mut app, rig.weld), "GATE broken: not disabled");
        // The retained readout is one weight, far above the new limit.
        let (position, _) = fixed_impulse(&mut app, rig.weld);
        assert!(position.length() / collision_dt(substeps) > 0.9 * WEIGHT);
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.25 * WEIGHT, f32::INFINITY, 1));
        for _ in 0..5 {
            tick(&mut app);
            assert!(
                breakables_support::active(&mut app, rig.block),
                "GATE broken: the endpoint fell asleep"
            );
            assert_eq!(visited(&app), 0, "substeps {substeps}");
        }
        assert!(broken(&app).is_empty(), "substeps {substeps}");
    }
}

#[test]
fn an_under_limit_sample_resets_the_count() {
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let rig = hang(&mut app, Vec3::ZERO);
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.5 * WEIGHT, f32::INFINITY, 3));
        tick(&mut app);
        tick(&mut app);
        // One step with the weight carried by an upward force: the weld's sample is under.
        app.world_mut()
            .entity_mut(rig.block)
            .insert(ExternalForce(Vec3::new(0.0, WEIGHT, 0.0)));
        tick(&mut app);
        let (position, _) = fixed_impulse(&mut app, rig.weld);
        assert!(
            position.length() / collision_dt(substeps) < 0.5 * WEIGHT,
            "GATE broken: the relieved sample is over the limit"
        );
        app.world_mut()
            .entity_mut(rig.block)
            .remove::<ExternalForce>();
        tick(&mut app);
        tick(&mut app);
        assert!(
            broken(&app).is_empty(),
            "substeps {substeps}: the count survived"
        );
        tick(&mut app);
        let messages = broken(&app);
        assert_eq!(messages.len(), 1, "substeps {substeps}");
        assert_eq!(messages[0].step, 6);
    }
}

#[test]
fn a_changed_value_restarts_the_count_and_an_equal_one_keeps_it() {
    for substeps in SUBSTEPS {
        // Changed after two samples: three more are needed.
        let mut app = new_app(substeps);
        let rig = hang(&mut app, Vec3::ZERO);
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.5 * WEIGHT, f32::INFINITY, 3));
        tick(&mut app);
        tick(&mut app);
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.6 * WEIGHT, f32::INFINITY, 3));
        tick(&mut app);
        tick(&mut app);
        assert!(
            broken(&app).is_empty(),
            "substeps {substeps}: the changed value kept the count"
        );
        tick(&mut app);
        assert_eq!(broken(&app).len(), 1, "substeps {substeps}: changed");
        assert_eq!(broken(&app)[0].step, 5);

        // The same value inserted again after two samples: the third breaks.
        let mut app = app_with(JoltSettings::default().with_substeps(substeps));
        let rig = hang(&mut app, Vec3::ZERO);
        let value = limits(0.5 * WEIGHT, f32::INFINITY, 3);
        app.world_mut().entity_mut(rig.weld).insert(value);
        tick(&mut app);
        tick(&mut app);
        app.world_mut().entity_mut(rig.weld).insert(value);
        tick(&mut app);
        assert_eq!(broken(&app).len(), 1, "substeps {substeps}: equal value");
        assert_eq!(broken(&app)[0].step, 3);
    }
}

#[test]
fn disabling_resets_the_count() {
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let rig = hang(&mut app, Vec3::ZERO);
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.5 * WEIGHT, f32::INFINITY, 3));
        tick(&mut app);
        tick(&mut app);
        // Disabled and enabled again on ticks that do not step: no break pass sees the joint
        // disabled, so only the disable itself can reset the count.
        app.insert_resource(PhysicsPaused(true));
        app.world_mut().entity_mut(rig.weld).insert(JointDisabled);
        tick(&mut app);
        assert!(!enabled(&mut app, rig.weld), "GATE broken: not disabled");
        app.world_mut()
            .entity_mut(rig.weld)
            .remove::<JointDisabled>();
        tick(&mut app);
        assert!(
            enabled(&mut app, rig.weld),
            "GATE broken: not enabled again"
        );
        app.insert_resource(PhysicsPaused(false));
        assert_eq!(step_count(&app), 2, "GATE broken: a paused tick stepped");
        tick(&mut app);
        tick(&mut app);
        assert!(
            broken(&app).is_empty(),
            "substeps {substeps}: the count survived disabling"
        );
        tick(&mut app);
        assert_eq!(broken(&app).len(), 1, "substeps {substeps}");
        assert_eq!(broken(&app)[0].step, 5);
    }
}

/// The rigs of the cap law, all welds at the block's centre except `torque`.
struct CapRigs {
    /// Two welds whose severity overflows to `f32::MAX`: an exact tie.
    tie: [Hang; 2],
    /// Off-centre, `max_force` infinite: severity about 2.5 from torque alone.
    torque: Hang,
    /// Severity 2.
    two: Hang,
    /// Severity 1.5.
    one_and_half: Hang,
    /// Severity about 1.11, relieved before its second sample.
    relieved: Hang,
    /// Severity 0.5: never over.
    under: Hang,
}

fn cap_rigs(app: &mut App) -> CapRigs {
    let mut next_x = 0.0;
    let mut rig = |app: &mut App, value| {
        let rig = hang(app, Vec3::new(next_x, 0.0, 0.0));
        next_x += 4.0;
        app.world_mut().entity_mut(rig.weld).insert(value);
        rig
    };
    let tie = [
        rig(app, limits(f32::MIN_POSITIVE, f32::INFINITY, 1)),
        rig(app, limits(f32::MIN_POSITIVE, f32::INFINITY, 1)),
    ];
    let two = rig(app, limits(WEIGHT / 2.0, f32::INFINITY, 1));
    let one_and_half = rig(app, limits(WEIGHT / 1.5, f32::INFINITY, 1));
    let relieved = rig(app, limits(WEIGHT / 1.11, f32::INFINITY, 1));
    let under = rig(app, limits(2.0 * WEIGHT, f32::INFINITY, 1));
    // The torque rig: the weld 0.5 m off centre on X carries m·g·0.5 m.
    let x = next_x;
    let anchor = unit(app, RigidBody::Static, Vec3::new(x, 2.0, 0.0));
    let block = unit(app, RigidBody::Dynamic, Vec3::new(x, 0.0, 0.0));
    let settings = FixedConstraintSettings::new(point(Vec3::new(x + 0.5, 0.0, 0.0)), X, Y);
    let weld = app
        .world_mut()
        .spawn((
            FixedJoint::new(anchor, block, settings),
            limits(f32::INFINITY, WEIGHT * 0.5 / 2.5, 1),
        ))
        .id();
    CapRigs {
        tie,
        torque: Hang {
            anchor,
            block,
            weld,
        },
        two,
        one_and_half,
        relieved,
        under,
    }
}

#[test]
fn the_cap_breaks_the_most_severe_first_and_ties_by_raw_id() {
    for substeps in SUBSTEPS {
        let mut app = app_with(
            JoltSettings::default()
                .with_substeps(substeps)
                .with_max_breaks_per_step(2),
        );
        let rigs = cap_rigs(&mut app);
        tick(&mut app);
        // The tie by ascending raw id, read from the native ids.
        let mut tie: Vec<(u32, Entity)> = rigs
            .tie
            .iter()
            .map(|rig| (joint(&mut app, rig.weld).to_raw(), rig.weld))
            .collect();
        tie.sort();
        let joints = |app: &App| broken(app).iter().map(|m| m.joint).collect::<Vec<_>>();
        assert_eq!(
            joints(&app),
            vec![tie[0].1, tie[1].1],
            "substeps {substeps}: tick 1"
        );

        // The relieved rig is deferred and under at its next sample: it never breaks.
        app.world_mut()
            .entity_mut(rigs.relieved.block)
            .insert(ExternalForce(Vec3::new(0.0, WEIGHT, 0.0)));
        tick(&mut app);
        assert_eq!(
            joints(&app)[2..],
            [rigs.torque.weld, rigs.two.weld],
            "substeps {substeps}: tick 2"
        );
        tick(&mut app);
        assert_eq!(
            joints(&app)[4..],
            [rigs.one_and_half.weld],
            "substeps {substeps}: tick 3"
        );
        for _ in 0..3 {
            tick(&mut app);
        }
        assert_eq!(
            joints(&app).len(),
            5,
            "substeps {substeps}: relieved or under broke"
        );
        assert!(enabled(&mut app, rigs.relieved.weld));
        assert!(enabled(&mut app, rigs.under.weld));
        let steps: Vec<u64> = broken(&app).iter().map(|m| m.step).collect();
        assert_eq!(steps, [1, 1, 2, 2, 3]);
    }
}

#[test]
fn cap_zero_breaks_nothing_and_the_default_breaks_every_candidate() {
    for substeps in SUBSTEPS {
        let mut app = app_with(
            JoltSettings::default()
                .with_substeps(substeps)
                .with_max_breaks_per_step(0),
        );
        let rigs = cap_rigs(&mut app);
        for _ in 0..3 {
            tick(&mut app);
            // Sampling still runs: all seven welds are evaluated.
            assert_eq!(visited(&app), 7, "substeps {substeps}");
        }
        assert!(broken(&app).is_empty(), "substeps {substeps}: cap 0 broke");
        assert!(enabled(&mut app, rigs.tie[0].weld));

        let mut app = new_app(substeps);
        let rigs = cap_rigs(&mut app);
        tick(&mut app);
        let mut joints: Vec<Entity> = broken(&app).iter().map(|m| m.joint).collect();
        joints.sort();
        let mut expected = vec![
            rigs.tie[0].weld,
            rigs.tie[1].weld,
            rigs.torque.weld,
            rigs.two.weld,
            rigs.one_and_half.weld,
            rigs.relieved.weld,
        ];
        expected.sort();
        assert_eq!(joints, expected, "substeps {substeps}: default cap");
        assert!(enabled(&mut app, rigs.under.weld));
    }
}

#[test]
fn a_break_disables_natively_marks_and_reports_once() {
    for substeps in SUBSTEPS {
        let mut app = new_app(substeps);
        let rig = hang(&mut app, Vec3::ZERO);
        app.world_mut()
            .entity_mut(rig.weld)
            .insert(limits(0.75 * WEIGHT, f32::INFINITY, 2));
        tick(&mut app);
        let id = joint(&mut app, rig.weld);
        tick(&mut app);
        let messages = broken(&app);
        assert_eq!(messages.len(), 1, "substeps {substeps}");
        let message = &messages[0];
        assert_eq!(message.joint, rig.weld);
        assert_eq!(message.bodies, [rig.anchor, rig.block]);
        assert_eq!(message.step, step_count(&app));
        assert!(
            (message.force - WEIGHT).abs() < 0.05 * WEIGHT,
            "{} N",
            message.force
        );
        assert!(message.torque.is_finite() && message.torque < 0.01 * WEIGHT);
        assert!(
            !enabled(&mut app, rig.weld),
            "substeps {substeps}: still enabled natively"
        );
        assert!(
            app.world().get::<JointDisabled>(rig.weld).is_some(),
            "substeps {substeps}: no marker by the next Prepare"
        );
        for _ in 0..5 {
            tick(&mut app);
            assert!(
                !enabled(&mut app, rig.weld),
                "substeps {substeps}: enabled again"
            );
        }
        assert_eq!(
            broken(&app).len(),
            1,
            "substeps {substeps}: a second message"
        );
        assert_eq!(joint(&mut app, rig.weld), id, "the same native joint");

        // Enabled again: the weld pulls the fallen block back and needs a fresh count of two.
        app.world_mut()
            .entity_mut(rig.weld)
            .remove::<JointDisabled>();
        tick(&mut app);
        assert!(enabled(&mut app, rig.weld));
        assert_eq!(
            broken(&app).len(),
            1,
            "substeps {substeps}: broke on a stale count"
        );
        tick(&mut app);
        assert_eq!(broken(&app).len(), 2, "substeps {substeps}: second break");
    }
}

/// The hanging weld with `max_force` and no torque limit.
fn force_rig(app: &mut App, max_force: f32) -> Entity {
    let rig = hang(app, Vec3::ZERO);
    app.world_mut()
        .entity_mut(rig.weld)
        .insert(limits(max_force, f32::INFINITY, 1));
    rig.weld
}

/// A weld 0.5 m off the block's centre on X and Z with `max_torque` and no force limit.
fn torque_rig(app: &mut App, max_torque: f32) -> Entity {
    let anchor = unit(app, RigidBody::Static, Vec3::new(0.0, 2.0, 0.0));
    let block = unit(app, RigidBody::Dynamic, Vec3::ZERO);
    let settings = FixedConstraintSettings::new(point(Vec3::new(0.5, 0.0, 0.5)), X, Y);
    app.world_mut()
        .spawn((
            FixedJoint::new(anchor, block, settings),
            limits(f32::INFINITY, max_torque, 1),
        ))
        .id()
}

/// Builds `rig` with `limit` and runs one tick; returns the messages of that tick.
fn first_tick(substeps: u32, rig: fn(&mut App, f32) -> Entity, limit: f32) -> Vec<JointBroken> {
    let mut app = new_app(substeps);
    rig(&mut app, limit);
    tick(&mut app);
    assert_eq!(visited(&app), 1, "substeps {substeps}: not evaluated");
    broken(&app)
}

#[test]
fn a_sample_exactly_at_the_limit_is_not_over_and_one_ulp_above_is() {
    // The first sample is reproduced bit for bit in a fresh app. A tiny limit breaks at once and
    // its message carries that sample; the same sample against itself as the limit is not over
    // (strict `>`), and against the float just below it is.
    for substeps in SUBSTEPS {
        for (axis, rig) in [
            ("force", force_rig as fn(&mut App, f32) -> Entity),
            ("torque", torque_rig),
        ] {
            let probe = first_tick(substeps, rig, f32::MIN_POSITIVE);
            assert_eq!(probe.len(), 1, "substeps {substeps} {axis}: the probe held");
            let sample = if axis == "force" {
                probe[0].force
            } else {
                probe[0].torque
            };
            assert!(
                sample.is_normal() && sample > 0.0,
                "substeps {substeps} {axis}: {sample}"
            );

            let at = first_tick(substeps, rig, sample);
            assert!(
                at.is_empty(),
                "substeps {substeps} {axis}: broke at exactly the limit {sample}"
            );

            let below = f32::from_bits(sample.to_bits() - 1);
            let over = first_tick(substeps, rig, below);
            assert_eq!(
                over.len(),
                1,
                "substeps {substeps} {axis}: {sample} held against {below}"
            );
            let reached = if axis == "force" {
                over[0].force
            } else {
                over[0].torque
            };
            assert_eq!(
                reached.to_bits(),
                sample.to_bits(),
                "substeps {substeps} {axis}: the sample is not reproduced"
            );
        }
    }
}
