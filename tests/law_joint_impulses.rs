//! `JointImpulses`: every typed field is its native `total_lambda*` getter bit for bit, a fixed
//! joint reads the impulse of its load in the last collision step (N·s, `m·g·dt/n`), and a readout
//! changes only in a step the constraint is solved in.

mod joints_support;
mod support;

use std::error::Error;
use std::time::Duration;

use bevy::prelude::*;
use oxijolt::{
    AnyConstraintId, ConstraintKind, DistanceConstraint, DistanceConstraintSettings,
    FixedConstraint, FixedConstraintSettings, GearConstraint, GearConstraintSettings,
    HingeConstraint, HingeConstraintSettings, PointConstraint, PointConstraintSettings,
    PulleyConstraint, PulleyConstraintSettings, RackAndPinionConstraint,
    RackAndPinionConstraintSettings, SixDofAxis, SixDofConstraint, SixDofConstraintAxis,
    SixDofConstraintSettings, SliderConstraint, SliderConstraintSettings,
};
use oxijolt_bevy::{
    Damping, DistanceJoint, FixedJoint, GearJoint, HingeJoint, JointDisabled, JointImpulse,
    JoltSettings, JoltWorld, Mass, PhysicsPaused, PointJoint, PulleyJoint, RackAndPinionJoint,
    RigidBody, SixDofJoint, SliderJoint,
};

use joints_support::{X, Y, Z, body, point, step};
use support::{DT, impulse, joint_of, update_with_timestep};

type TestResult = Result<(), Box<dyn Error>>;

/// Jolt's default gravity, m/s².
const G: f32 = 9.81;

fn bits3(v: Vec3) -> [u32; 3] {
    v.to_array().map(f32::to_bits)
}

fn native_bits3(v: oxijolt::Vec3) -> [u32; 3] {
    [v.x, v.y, v.z].map(f32::to_bits)
}

fn typed<K: ConstraintKind>(id: AnyConstraintId) -> Result<oxijolt::ConstraintId<K>, String> {
    id.downcast::<K>()
        .ok_or_else(|| format!("{id:?} is not of the expected kind"))
}

/// Every field of `readout` as `(name, components)`, in declaration order.
fn fields(readout: &JointImpulse) -> Vec<(&'static str, Vec<f32>)> {
    let v = |v: &Vec3| v.to_array().to_vec();
    match readout {
        JointImpulse::Fixed { position, rotation } => {
            vec![("position", v(position)), ("rotation", v(rotation))]
        }
        JointImpulse::Point { position } => vec![("position", v(position))],
        JointImpulse::Distance { position } => vec![("position", vec![*position])],
        JointImpulse::Hinge {
            position,
            rotation,
            motor,
            rotation_limits,
        } => vec![
            ("position", v(position)),
            ("rotation", rotation.to_vec()),
            ("motor", vec![*motor]),
            ("rotation_limits", vec![*rotation_limits]),
        ],
        JointImpulse::Slider {
            position,
            motor,
            position_limits,
            rotation,
        } => vec![
            ("position", position.to_vec()),
            ("motor", vec![*motor]),
            ("position_limits", vec![*position_limits]),
            ("rotation", v(rotation)),
        ],
        JointImpulse::SixDof {
            position,
            rotation,
            motor_translation,
            motor_rotation,
        } => vec![
            ("position", v(position)),
            ("rotation", v(rotation)),
            ("motor_translation", v(motor_translation)),
            ("motor_rotation", v(motor_rotation)),
        ],
        JointImpulse::Gear { lambda } => vec![("lambda", vec![*lambda])],
        JointImpulse::RackAndPinion { lambda } => vec![("lambda", vec![*lambda])],
        JointImpulse::Pulley { position } => vec![("position", vec![*position])],
        _ => Vec::new(),
    }
}

/// Asserts that every field of `readout` equals the native getter of the joint `id`, bit for bit.
fn assert_native(world: &JoltWorld, id: AnyConstraintId, readout: &JointImpulse) -> TestResult {
    match *readout {
        JointImpulse::Fixed { position, rotation } => {
            let c = world.constraint(typed::<FixedConstraint>(id)?)?;
            assert_eq!(bits3(position), native_bits3(c.total_lambda_position()));
            assert_eq!(bits3(rotation), native_bits3(c.total_lambda_rotation()));
        }
        JointImpulse::Point { position } => {
            let c = world.constraint(typed::<PointConstraint>(id)?)?;
            assert_eq!(bits3(position), native_bits3(c.total_lambda_position()));
        }
        JointImpulse::Distance { position } => {
            let c = world.constraint(typed::<DistanceConstraint>(id)?)?;
            assert_eq!(position.to_bits(), c.total_lambda_position().to_bits());
        }
        JointImpulse::Hinge {
            position,
            rotation,
            motor,
            rotation_limits,
        } => {
            let c = world.constraint(typed::<HingeConstraint>(id)?)?;
            assert_eq!(bits3(position), native_bits3(c.total_lambda_position()));
            assert_eq!(
                rotation.map(f32::to_bits),
                c.total_lambda_rotation().map(f32::to_bits)
            );
            assert_eq!(motor.to_bits(), c.total_lambda_motor().to_bits());
            assert_eq!(
                rotation_limits.to_bits(),
                c.total_lambda_rotation_limits().to_bits()
            );
        }
        JointImpulse::Slider {
            position,
            motor,
            position_limits,
            rotation,
        } => {
            let c = world.constraint(typed::<SliderConstraint>(id)?)?;
            assert_eq!(
                position.map(f32::to_bits),
                c.total_lambda_position().map(f32::to_bits)
            );
            assert_eq!(motor.to_bits(), c.total_lambda_motor().to_bits());
            assert_eq!(
                position_limits.to_bits(),
                c.total_lambda_position_limits().to_bits()
            );
            assert_eq!(bits3(rotation), native_bits3(c.total_lambda_rotation()));
        }
        JointImpulse::SixDof {
            position,
            rotation,
            motor_translation,
            motor_rotation,
        } => {
            let c = world.constraint(typed::<SixDofConstraint>(id)?)?;
            assert_eq!(bits3(position), native_bits3(c.total_lambda_position()));
            assert_eq!(bits3(rotation), native_bits3(c.total_lambda_rotation()));
            assert_eq!(
                bits3(motor_translation),
                native_bits3(c.total_lambda_motor_translation())
            );
            assert_eq!(
                bits3(motor_rotation),
                native_bits3(c.total_lambda_motor_rotation())
            );
        }
        JointImpulse::Gear { lambda } => {
            let c = world.constraint(typed::<GearConstraint>(id)?)?;
            assert_eq!(lambda.to_bits(), c.total_lambda().to_bits());
        }
        JointImpulse::RackAndPinion { lambda } => {
            let c = world.constraint(typed::<RackAndPinionConstraint>(id)?)?;
            assert_eq!(lambda.to_bits(), c.total_lambda().to_bits());
        }
        JointImpulse::Pulley { position } => {
            let c = world.constraint(typed::<PulleyConstraint>(id)?)?;
            assert_eq!(position.to_bits(), c.total_lambda_position().to_bits());
        }
        _ => return Err(format!("unknown readout {readout:?}").into()),
    }
    Ok(())
}

/// The world point `(x, y, z)`.
fn at(x: f32, y: f32, z: f32) -> Vec3 {
    Vec3::new(x, y, z)
}

/// Spawns a static anchor at `(x, 3, 0)` and a dynamic block at `(x, 2, 0)`.
fn pair(app: &mut App, x: f32) -> (Entity, Entity) {
    (
        body(app, RigidBody::Static, at(x, 3.0, 0.0)),
        body(app, RigidBody::Dynamic, at(x, 2.0, 0.0)),
    )
}

/// Every rig of the readout law: `(name, joint entity)`. Rigs are 4 m apart and never touch.
fn rigs(app: &mut App) -> Vec<(&'static str, Entity)> {
    let mut rigs = Vec::new();

    // Fixed, welded off the block's centre so it carries a torque as well.
    let (a, b) = pair(app, 0.0);
    let settings = FixedConstraintSettings::new(point(at(0.4, 2.0, 0.0)), X, Y);
    rigs.push((
        "fixed",
        app.world_mut().spawn(FixedJoint::new(a, b, settings)).id(),
    ));

    // Point, off the block's centre: it swings.
    let (a, b) = pair(app, 4.0);
    let settings = PointConstraintSettings::new(point(at(4.3, 2.2, 0.0)));
    rigs.push((
        "point",
        app.world_mut().spawn(PointJoint::new(a, b, settings)).id(),
    ));

    // Distance: a rod from the anchor to the block.
    let (a, b) = pair(app, 8.0);
    let settings =
        DistanceConstraintSettings::new(point(at(8.0, 3.0, 0.0)), point(at(8.0, 2.0, 0.0)));
    rigs.push((
        "distance",
        app.world_mut()
            .spawn(DistanceJoint::new(a, b, settings))
            .id(),
    ));

    // Hinge: a horizontal pendulum, offset along the axis too, on narrow limits with friction.
    let (a, b) = pair(app, 12.0);
    let settings = HingeConstraintSettings::new(point(at(11.4, 2.0, -0.3)), Z, X)
        .limits(-0.2, 0.2)
        .max_friction_torque(0.5);
    rigs.push((
        "hinge",
        app.world_mut().spawn(HingeJoint::new(a, b, settings)).id(),
    ));

    // Slider: a tilted axis, an off-centre point, narrow limits and friction.
    let (a, b) = pair(app, 16.0);
    let h = std::f32::consts::FRAC_1_SQRT_2;
    let axis = oxijolt::Vec3::new(h, -h, 0.0);
    let normal = oxijolt::Vec3::new(h, h, 0.0);
    let settings = SliderConstraintSettings::new(point(at(16.3, 2.0, 0.0)), axis, normal)
        .limits(-0.1, 0.1)
        .max_friction_force(1.0);
    rigs.push((
        "slider",
        app.world_mut().spawn(SliderJoint::new(a, b, settings)).id(),
    ));

    // Six-DOF with every axis fixed, off the block's centre.
    let (a, b) = pair(app, 20.0);
    let settings = [
        SixDofConstraintAxis::TranslationX,
        SixDofConstraintAxis::TranslationY,
        SixDofConstraintAxis::TranslationZ,
        SixDofConstraintAxis::RotationX,
        SixDofConstraintAxis::RotationY,
        SixDofConstraintAxis::RotationZ,
    ]
    .into_iter()
    .fold(
        SixDofConstraintSettings::new(point(at(20.4, 2.0, 0.2)), X, Y),
        |settings, axis| settings.axis(axis, SixDofAxis::Fixed),
    );
    rigs.push((
        "six_dof_fixed",
        app.world_mut().spawn(SixDofJoint::new(a, b, settings)).id(),
    ));

    // Six-DOF with limited, rubbing translation Y and rotation Z, the other axes fixed.
    let (a, b) = pair(app, 24.0);
    let settings = SixDofConstraintSettings::new(point(at(24.4, 2.0, 0.2)), X, Y)
        .axis(SixDofConstraintAxis::TranslationX, SixDofAxis::Fixed)
        .axis(SixDofConstraintAxis::TranslationZ, SixDofAxis::Fixed)
        .axis(SixDofConstraintAxis::RotationX, SixDofAxis::Fixed)
        .axis(SixDofConstraintAxis::RotationY, SixDofAxis::Fixed)
        .axis(
            SixDofConstraintAxis::TranslationY,
            SixDofAxis::Limited {
                min: -0.1,
                max: 0.1,
            },
        )
        .axis(
            SixDofConstraintAxis::RotationZ,
            SixDofAxis::Limited {
                min: -0.2,
                max: 0.2,
            },
        )
        .max_friction(SixDofConstraintAxis::TranslationY, 2.0)
        .max_friction(SixDofConstraintAxis::RotationZ, 0.3);
    rigs.push((
        "six_dof_limited",
        app.world_mut().spawn(SixDofJoint::new(a, b, settings)).id(),
    ));

    // Gear: two pendulums whose gravity torques the gear sets against each other.
    let f = body(app, RigidBody::Static, at(30.0, 3.0, 0.0));
    let w1 = body(app, RigidBody::Dynamic, at(28.6, 2.0, 0.0));
    let w2 = body(app, RigidBody::Dynamic, at(31.4, 2.0, 0.0));
    let h1 = app
        .world_mut()
        .spawn(HingeJoint::new(
            f,
            w1,
            HingeConstraintSettings::new(point(at(28.2, 2.0, 0.0)), Z, X),
        ))
        .id();
    let h2 = app
        .world_mut()
        .spawn(HingeJoint::new(
            f,
            w2,
            HingeConstraintSettings::new(point(at(31.0, 2.0, 0.0)), Z, X),
        ))
        .id();
    let gear = GearJoint::new(w1, w2, h1, h2, GearConstraintSettings::new(Z, Z, 1.0));
    rigs.push(("gear", app.world_mut().spawn(gear).id()));

    // Rack and pinion: a pinion pendulum drives a rack on a slider along Z.
    let f = body(app, RigidBody::Static, at(36.0, 3.0, 0.0));
    let pinion = body(app, RigidBody::Dynamic, at(35.0, 2.0, 0.0));
    let rack = body(app, RigidBody::Dynamic, at(37.0, 2.0, 0.0));
    let hinge = app
        .world_mut()
        .spawn(HingeJoint::new(
            f,
            pinion,
            HingeConstraintSettings::new(point(at(34.6, 2.0, 0.0)), Z, X),
        ))
        .id();
    let slider = app
        .world_mut()
        .spawn(SliderJoint::new(
            f,
            rack,
            SliderConstraintSettings::new(point(at(37.0, 2.0, 0.0)), Z, X),
        ))
        .id();
    let joint = RackAndPinionJoint::new(
        pinion,
        rack,
        hinge,
        slider,
        RackAndPinionConstraintSettings::new(Z, Z, 2.0),
    );
    rigs.push(("rack_and_pinion", app.world_mut().spawn(joint).id()));

    // Pulley: two blocks of different mass on one rope.
    let b1 = body(app, RigidBody::Dynamic, at(40.0, 2.0, 0.0));
    let b2 = body(app, RigidBody::Dynamic, at(42.0, 2.0, 0.0));
    app.world_mut().entity_mut(b2).insert(Mass(3.0));
    let settings = PulleyConstraintSettings::new(
        point(at(40.0, 2.0, 0.0)),
        point(at(40.0, 4.0, 0.0)),
        point(at(42.0, 2.0, 0.0)),
        point(at(42.0, 4.0, 0.0)),
    );
    rigs.push((
        "pulley",
        app.world_mut()
            .spawn(PulleyJoint::new(b1, b2, settings))
            .id(),
    ));
    rigs
}

#[test]
fn every_impulse_field_equals_its_native_getter() -> TestResult {
    let mut app = joints_support::app(JoltSettings::default());
    let rigs = rigs(&mut app);
    // (kind, field) pairs seen nonzero over every rig and tick.
    let mut nonzero: Vec<(String, &'static str)> = Vec::new();
    let mut compared = 0;
    for tick in 0..40 {
        step(&mut app, 1, 1);
        for &(name, entity) in &rigs {
            let id = joint_of(&mut app, entity).ok_or_else(|| format!("{name}: no joint"))?;
            let readout = impulse(&mut app, entity).ok_or_else(|| format!("{name}: no readout"))?;
            assert_native(app.world().resource::<JoltWorld>(), id, &readout)?;
            compared += 1;
            let kind = format!("{:?}", id.kind());
            let fields = fields(&readout);
            for (field, values) in &fields {
                assert!(
                    values.iter().all(|v| v.is_finite()),
                    "{name} {field} at tick {tick}: {values:?}"
                );
                if values.iter().any(|&v| v != 0.0) && !nonzero.contains(&(kind.clone(), field)) {
                    nonzero.push((kind.clone(), field));
                }
            }
            // Fields of one type within a readout differ, so a swapped getter is visible.
            if tick == 39 {
                for (i, (a, va)) in fields.iter().enumerate() {
                    for (b, vb) in &fields[i + 1..] {
                        if va.len() == vb.len() && va.iter().any(|&v| v != 0.0) {
                            assert_ne!(va, vb, "{name}: {a} equals {b}");
                        }
                    }
                }
            }
        }
    }
    assert_eq!(compared, 40 * rigs.len());
    let expected = [
        ("Fixed", "position"),
        ("Fixed", "rotation"),
        ("Point", "position"),
        ("Distance", "position"),
        ("Hinge", "position"),
        ("Hinge", "rotation"),
        ("Hinge", "motor"),
        ("Hinge", "rotation_limits"),
        ("Slider", "position"),
        ("Slider", "motor"),
        ("Slider", "position_limits"),
        ("Slider", "rotation"),
        ("SixDof", "position"),
        ("SixDof", "rotation"),
        ("SixDof", "motor_translation"),
        ("SixDof", "motor_rotation"),
        ("Gear", "lambda"),
        ("RackAndPinion", "lambda"),
        ("Pulley", "position"),
    ];
    let missing: Vec<_> = expected
        .iter()
        .filter(|(kind, field)| !nonzero.contains(&((*kind).to_owned(), field)))
        .collect();
    assert_eq!(missing, Vec::<&(&str, &str)>::new(), "fields never nonzero");
    Ok(())
}

/// A static anchor and a block of `MASS` kg with no damping, welded at the block's centre 0.5 m
/// below the anchor's bottom face (no contact). Returns the weld entity.
const MASS: f32 = 2.0;

fn hanging_weld(app: &mut App, weld_x: f32) -> Entity {
    let (a, b) = pair(app, 0.0);
    app.world_mut()
        .entity_mut(b)
        .insert((Mass(MASS), Damping::ZERO));
    let settings = FixedConstraintSettings::new(point(at(weld_x, 2.0, 0.0)), X, Y);
    app.world_mut().spawn(FixedJoint::new(a, b, settings)).id()
}

fn fixed(readout: Option<JointImpulse>) -> Result<(Vec3, Vec3), String> {
    match readout {
        Some(JointImpulse::Fixed { position, rotation }) => Ok((position, rotation)),
        other => Err(format!("not a fixed readout: {other:?}")),
    }
}

#[test]
fn fixed_joint_holds_its_load() -> TestResult {
    for substeps in [1u32, 2] {
        let mut app = joints_support::app(JoltSettings::default().with_substeps(substeps));
        let weld = hanging_weld(&mut app, 0.0);
        for _ in 0..60 {
            step(&mut app, 1, 1);
        }
        let (position, _) = fixed(impulse(&mut app, weld))?;
        let expected = MASS * G * DT / substeps as f32;
        let error = (position.length() - expected).abs() / expected;
        assert!(
            error < 0.01,
            "substeps {substeps}: |position| {} N·s vs m·g·dt/n {expected} N·s",
            position.length()
        );
        // The force over the collision step is the weight.
        let force = position.length() / (DT / substeps as f32);
        assert!(
            (force - MASS * G).abs() < 0.01 * MASS * G,
            "force {force} N"
        );
    }
    Ok(())
}

#[test]
fn fixed_joint_reads_torque_off_centre() -> TestResult {
    let mut app = joints_support::app(JoltSettings::default());
    let weld = hanging_weld(&mut app, 0.5);
    for _ in 0..30 {
        step(&mut app, 1, 1);
    }
    let id = joint_of(&mut app, weld).ok_or("no joint")?;
    let readout = impulse(&mut app, weld).ok_or("no readout")?;
    let (_, rotation) = fixed(Some(readout))?;
    assert!(rotation.length() > 0.0, "no torque off centre");
    // The torque of the weight about the weld point: m·g·0.5 m, over one step.
    let expected = MASS * G * 0.5 * DT;
    assert!(
        (rotation.length() - expected).abs() < 0.05 * expected,
        "|rotation| {} vs {expected}",
        rotation.length()
    );
    assert_native(app.world().resource::<JoltWorld>(), id, &readout)?;
    Ok(())
}

fn set_virtual_paused(app: &mut App, paused: bool) {
    let mut time = app.world_mut().resource_mut::<Time<Virtual>>();
    if paused {
        time.pause();
    } else {
        time.unpause();
    }
}

#[test]
fn impulses_do_not_change_without_a_step() -> TestResult {
    let mut app = joints_support::app(JoltSettings::default());
    // A swinging pendulum: its readout changes in every step.
    let (a, b) = pair(&mut app, 0.0);
    let settings = HingeConstraintSettings::new(point(at(-0.8, 2.0, 0.0)), Z, X);
    let hinge = app.world_mut().spawn(HingeJoint::new(a, b, settings)).id();
    step(&mut app, 1, 1);
    step(&mut app, 1, 1);
    let mut last = impulse(&mut app, hinge).ok_or("no readout")?;

    let stepped = |app: &mut App, last: &mut JointImpulse| -> TestResult {
        step(app, 1, 1);
        let now = impulse(app, hinge).ok_or("no readout")?;
        assert_ne!(now, *last, "GATE broken: a step did not change the readout");
        *last = now;
        Ok(())
    };
    stepped(&mut app, &mut last)?;

    app.insert_resource(PhysicsPaused(true));
    step(&mut app, 1, 1);
    assert_eq!(impulse(&mut app, hinge), Some(last), "physics paused");
    app.insert_resource(PhysicsPaused(false));
    stepped(&mut app, &mut last)?;

    set_virtual_paused(&mut app, true);
    step(&mut app, 1, 0);
    assert_eq!(impulse(&mut app, hinge), Some(last), "virtual paused");
    set_virtual_paused(&mut app, false);
    stepped(&mut app, &mut last)?;

    step(&mut app, 0, 0);
    assert_eq!(impulse(&mut app, hinge), Some(last), "zero-tick update");
    stepped(&mut app, &mut last)?;

    update_with_timestep(&mut app, Duration::from_secs(2), 1);
    assert_eq!(impulse(&mut app, hinge), Some(last), "invalid timestep");
    update_with_timestep(&mut app, Duration::from_secs_f64(1.0 / 64.0), 1);
    let now = impulse(&mut app, hinge).ok_or("no readout")?;
    assert_ne!(now, last, "GATE broken: the valid step did not run");
    Ok(())
}

#[test]
fn sleeping_and_disabled_joints_keep_their_readouts() -> TestResult {
    let mut app = joints_support::app(JoltSettings::default());
    let weld = hanging_weld(&mut app, 0.0);
    let (a, b) = pair(&mut app, 4.0);
    let settings = HingeConstraintSettings::new(point(at(3.2, 2.0, 0.0)), Z, X);
    let hinge = app.world_mut().spawn(HingeJoint::new(a, b, settings)).id();
    step(&mut app, 1, 1);
    step(&mut app, 1, 1);

    // Disabled: no longer solved, the last values stay while the body falls.
    app.world_mut().entity_mut(hinge).insert(JointDisabled);
    step(&mut app, 1, 1);
    let held = impulse(&mut app, hinge).ok_or("no readout")?;
    for _ in 0..10 {
        step(&mut app, 1, 1);
        assert_eq!(impulse(&mut app, hinge), Some(held), "disabled");
    }

    // Asleep: the weld's block settles and sleeps, its readout stays at the last solved step.
    let block = {
        let world = app.world_mut();
        let mut query = world.query::<(Entity, &FixedJoint)>();
        query
            .iter(world)
            .find(|(entity, _)| *entity == weld)
            .map(|(_, joint)| joint.body2)
            .ok_or("no weld")?
    };
    let id = support::body_of(&mut app, block).ok_or("no block")?;
    let mut asleep = false;
    for _ in 0..600 {
        step(&mut app, 1, 1);
        if !app.world().resource::<JoltWorld>().body(id)?.is_active() {
            asleep = true;
            break;
        }
    }
    assert!(asleep, "GATE broken: the welded block never slept");
    let slept = impulse(&mut app, weld).ok_or("no readout")?;
    for _ in 0..10 {
        step(&mut app, 1, 1);
        assert_eq!(impulse(&mut app, weld), Some(slept), "asleep");
    }
    let (position, _) = fixed(Some(slept))?;
    assert!(
        position.length() > 0.0,
        "the sleeping weld keeps a nonzero value"
    );
    Ok(())
}

#[test]
fn removed_joint_reads_none() -> TestResult {
    let mut app = joints_support::app(JoltSettings::default());
    let weld = hanging_weld(&mut app, 0.0);
    step(&mut app, 1, 1);
    assert!(impulse(&mut app, weld).is_some());
    app.world_mut().entity_mut(weld).remove::<FixedJoint>();
    assert_eq!(impulse(&mut app, weld), None, "pending");
    step(&mut app, 1, 1);
    assert_eq!(impulse(&mut app, weld), None, "removed");
    Ok(())
}
