//! `joints`: all nine joint kinds on gravity-loaded rigs, no motors. A system after
//! `PhysicsSystems::Events` despawns the fixed tower's anchor body at tick 60 (its weld is
//! orphaned), a hinge a gear references at tick 90 (the gear is orphaned), puts `JointDisabled` on
//! the three point joints of a chain at tick 120 and takes it off two of them at tick 150. The
//! chain's joints carry stable ids in the reverse of their spawn order, so their query order is
//! not their raw-id order. Every native effect shows from the next tick's `Prepare`.

use bevy::prelude::*;
use oxijolt::{
    DistanceConstraintSettings, FixedConstraintSettings, GearConstraintSettings,
    HingeConstraintSettings, PointConstraintSettings, PulleyConstraintSettings, RVec3,
    RackAndPinionConstraintSettings, Real, SixDofAxis, SixDofConstraintAxis,
    SixDofConstraintSettings, SliderConstraintSettings,
};
use oxijolt_bevy::{
    Collider, DistanceJoint, FixedJoint, GearJoint, HingeJoint, JointDisabled, PhysicsStep,
    PhysicsSystems, PointJoint, PulleyJoint, RackAndPinionJoint, RigidBody, SixDofJoint,
    SliderJoint, StableId,
};

use super::{GROUND, row, spawn_ground};
use crate::determinism::joints::{self as digest, ARITY};
use crate::determinism::record::{Label, ScenePost};
use crate::determinism::{Jobs, Report, Request};

const X: oxijolt::Vec3 = oxijolt::Vec3::new(1.0, 0.0, 0.0);
const Y: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 1.0, 0.0);
const Z: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 0.0, 1.0);

/// Body labels: the tower's anchor and its two blocks.
const TOWER_ANCHOR: u32 = 0;
/// Every body label of the scene besides the ground: `0..BODIES`.
const BODIES: u32 = 25;

/// Joint labels.
const TOWER_WELD: u32 = 100;
const GEAR_HINGE: u32 = 107;
const GEAR: u32 = 109;
const CHAIN: [u32; 3] = [114, 115, 116];
/// Every joint label: `100..JOINTS_END`.
const JOINTS_END: u32 = 117;

const ANCHOR_TICK: u64 = 60;
const HINGE_TICK: u64 = 90;
const DISABLE_TICK: u64 = 120;
const ENABLE_TICK: u64 = 150;
/// The chain joints `ENABLE_TICK` enables again.
const REENABLED: [u32; 2] = [115, 116];

/// The kind code of every joint label, in label order from 100.
const KINDS: [u8; 17] = [
    digest::FIXED,
    digest::FIXED,
    digest::POINT,
    digest::DISTANCE,
    digest::HINGE,
    digest::SLIDER,
    digest::SIX_DOF,
    digest::HINGE,
    digest::HINGE,
    digest::GEAR,
    digest::HINGE,
    digest::SLIDER,
    digest::RACK_AND_PINION,
    digest::PULLEY,
    digest::POINT,
    digest::POINT,
    digest::POINT,
];

fn p(x: f32, y: f32, z: f32) -> RVec3 {
    RVec3::new(x as Real, y as Real, z as Real)
}

fn cube() -> Collider {
    Collider::cuboid(Vec3::splat(0.25)).expect("valid cube")
}

fn spawn_body(world: &mut World, label: u32, motion: RigidBody, at: Vec3) -> Entity {
    world
        .spawn((
            motion,
            cube(),
            Transform::from_translation(at),
            Label(label),
        ))
        .id()
}

fn spawn_joint(world: &mut World, label: u32, joint: impl Bundle) -> Entity {
    world.spawn((joint, Label(label))).id()
}

pub fn install(app: &mut App) {
    let world = app.world_mut();
    spawn_ground(world);
    let dynamic = RigidBody::Dynamic;
    let fixed = RigidBody::Static;

    // A welded tower hanging from its anchor.
    let anchor = spawn_body(world, TOWER_ANCHOR, fixed, Vec3::new(-16.0, 6.0, 0.0));
    let t1 = spawn_body(world, 1, dynamic, Vec3::new(-16.0, 5.0, 0.0));
    let t2 = spawn_body(world, 2, dynamic, Vec3::new(-16.0, 4.0, 0.0));
    let weld = |at: RVec3| FixedConstraintSettings::new(at, X, Y);
    spawn_joint(
        world,
        TOWER_WELD,
        FixedJoint::new(anchor, t1, weld(p(-16.0, 5.5, 0.0))),
    );
    spawn_joint(
        world,
        101,
        FixedJoint::new(t1, t2, weld(p(-16.0, 4.5, 0.0))),
    );

    // A point joint off the block's centre: it swings.
    let a = spawn_body(world, 3, fixed, Vec3::new(-12.0, 6.0, 0.0));
    let b = spawn_body(world, 4, dynamic, Vec3::new(-12.0, 5.0, 0.0));
    let settings = PointConstraintSettings::new(p(-11.7, 5.3, 0.0));
    spawn_joint(world, 102, PointJoint::new(a, b, settings));

    // A distance rod.
    let a = spawn_body(world, 5, fixed, Vec3::new(-8.0, 6.0, 0.0));
    let b = spawn_body(world, 6, dynamic, Vec3::new(-7.5, 5.0, 0.0));
    let settings = DistanceConstraintSettings::new(p(-8.0, 6.0, 0.0), p(-7.5, 5.0, 0.0));
    spawn_joint(world, 103, DistanceJoint::new(a, b, settings));

    // A passive hinge pendulum with limits and friction.
    let a = spawn_body(world, 7, fixed, Vec3::new(-4.0, 6.0, 0.0));
    let b = spawn_body(world, 8, dynamic, Vec3::new(-4.0, 5.0, 0.0));
    let settings = HingeConstraintSettings::new(p(-4.6, 5.0, -0.3), Z, X)
        .limits(-0.3, 0.3)
        .max_friction_torque(0.5);
    spawn_joint(world, 104, HingeJoint::new(a, b, settings));

    // A tilted slider with limits and friction.
    let a = spawn_body(world, 9, fixed, Vec3::new(0.0, 6.0, 0.0));
    let b = spawn_body(world, 10, dynamic, Vec3::new(0.0, 5.0, 0.0));
    let h = std::f32::consts::FRAC_1_SQRT_2;
    let settings = SliderConstraintSettings::new(
        p(0.3, 5.0, 0.0),
        oxijolt::Vec3::new(h, -h, 0.0),
        oxijolt::Vec3::new(h, h, 0.0),
    )
    .limits(-0.1, 0.1)
    .max_friction_force(1.0);
    spawn_joint(world, 105, SliderJoint::new(a, b, settings));

    // A six-DOF joint with limited, rubbing translation Y and rotation Z.
    let a = spawn_body(world, 11, fixed, Vec3::new(4.0, 6.0, 0.0));
    let b = spawn_body(world, 12, dynamic, Vec3::new(4.0, 5.0, 0.0));
    let settings = SixDofConstraintSettings::new(p(4.4, 5.0, 0.2), X, Y)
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
    spawn_joint(world, 106, SixDofJoint::new(a, b, settings));

    // A gear between two pendulums whose gravity torques it sets against each other.
    let f = spawn_body(world, 13, fixed, Vec3::new(10.0, 6.0, 0.0));
    let w1 = spawn_body(world, 14, dynamic, Vec3::new(8.6, 5.0, 0.0));
    let w2 = spawn_body(world, 15, dynamic, Vec3::new(11.4, 5.0, 0.0));
    let h1 = spawn_joint(
        world,
        GEAR_HINGE,
        HingeJoint::new(f, w1, HingeConstraintSettings::new(p(8.2, 5.0, 0.0), Z, X)),
    );
    let h2 = spawn_joint(
        world,
        108,
        HingeJoint::new(f, w2, HingeConstraintSettings::new(p(11.0, 5.0, 0.0), Z, X)),
    );
    let gear = GearJoint::new(w1, w2, h1, h2, GearConstraintSettings::new(Z, Z, 1.0));
    spawn_joint(world, GEAR, gear);

    // A pinion pendulum driving a rack on a slider along Z.
    let f = spawn_body(world, 16, fixed, Vec3::new(18.0, 6.0, 0.0));
    let pinion = spawn_body(world, 17, dynamic, Vec3::new(17.0, 5.0, 0.0));
    let rack = spawn_body(world, 18, dynamic, Vec3::new(19.0, 5.0, 0.0));
    let hinge = spawn_joint(
        world,
        110,
        HingeJoint::new(
            f,
            pinion,
            HingeConstraintSettings::new(p(16.6, 5.0, 0.0), Z, X),
        ),
    );
    let slider = spawn_joint(
        world,
        111,
        SliderJoint::new(
            f,
            rack,
            SliderConstraintSettings::new(p(19.0, 5.0, 0.0), Z, X),
        ),
    );
    let settings = RackAndPinionConstraintSettings::new(Z, Z, 2.0);
    spawn_joint(
        world,
        112,
        RackAndPinionJoint::new(pinion, rack, hinge, slider, settings),
    );

    // Two equal blocks on one pulley rope.
    let b1 = spawn_body(world, 19, dynamic, Vec3::new(24.0, 5.0, 0.0));
    let b2 = spawn_body(world, 20, dynamic, Vec3::new(26.0, 5.0, 0.0));
    let settings = PulleyConstraintSettings::new(
        p(24.0, 5.0, 0.0),
        p(24.0, 7.0, 0.0),
        p(26.0, 5.0, 0.0),
        p(26.0, 7.0, 0.0),
    );
    spawn_joint(world, 113, PulleyJoint::new(b1, b2, settings));

    // A chain of three point joints sharing bodies, spawned last first, stable ids first first.
    let a = spawn_body(world, 21, fixed, Vec3::new(30.0, 6.0, 0.0));
    let c1 = spawn_body(world, 22, dynamic, Vec3::new(30.0, 5.0, 0.0));
    let c2 = spawn_body(world, 23, dynamic, Vec3::new(30.0, 4.0, 0.0));
    let c3 = spawn_body(world, 24, dynamic, Vec3::new(30.0, 3.0, 0.0));
    let link = |y: f32| PointConstraintSettings::new(p(30.0, y, 0.0));
    let links = [(a, c1, 5.5), (c1, c2, 4.5), (c2, c3, 3.5)];
    for (i, &(b1, b2, y)) in links.iter().enumerate().rev() {
        let stable = StableId(i as u64 + 1);
        spawn_joint(world, CHAIN[i], (PointJoint::new(b1, b2, link(y)), stable));
    }

    app.add_systems(
        FixedPostUpdate,
        script.after(PhysicsSystems::Events).in_set(ScenePost),
    );
}

fn script(mut commands: Commands, labelled: Query<(Entity, &Label)>, step: Res<PhysicsStep>) {
    let entity = |label: u32| {
        labelled
            .iter()
            .find(|(_, l)| l.0 == label)
            .map(|(entity, _)| entity)
    };
    match step.get() {
        ANCHOR_TICK => {
            if let Some(e) = entity(TOWER_ANCHOR) {
                commands.entity(e).despawn();
            }
        }
        HINGE_TICK => {
            if let Some(e) = entity(GEAR_HINGE) {
                commands.entity(e).despawn();
            }
        }
        DISABLE_TICK => {
            for label in CHAIN {
                if let Some(e) = entity(label) {
                    commands.entity(e).insert(JointDisabled);
                }
            }
        }
        ENABLE_TICK => {
            for label in REENABLED {
                if let Some(e) = entity(label) {
                    commands.entity(e).remove::<JointDisabled>();
                }
            }
        }
        _ => {}
    }
}

pub fn expected(step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND];
    labels.extend((0..BODIES).filter(|&label| !(label == TOWER_ANCHOR && step >= ANCHOR_TICK)));
    labels
}

/// The joint labels mapped to a live joint after `step`.
pub fn expected_joints(step: u64) -> Vec<u32> {
    (100..JOINTS_END)
        .filter(|&label| {
            !((label == TOWER_WELD && step > ANCHOR_TICK)
                || (label == GEAR_HINGE && step >= HINGE_TICK)
                || (label == GEAR && step > HINGE_TICK))
        })
        .collect()
}

/// The orphans of a run: the tower's weld and the gear.
pub const ORPHANS: u64 = 2;

pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    let reference = row(rows, Jobs::Pool1, 1)?;
    let mut nonzero = [false; ARITY.len()];
    for tick in &reference.ticks {
        let step = tick.step;
        for &(label, raw) in reference.meta.joint_labels_at(step)? {
            let joint = reference.joint_of_label(step, label)?;
            let expected = KINDS[(label - 100) as usize];
            if joint.kind != expected {
                return Err(format!(
                    "tick {step}: joint label {label} ({raw:08x}) has kind {}, expected {expected}",
                    joint.kind
                ));
            }
            if joint
                .impulses
                .iter()
                .any(|&bits| f32::from_bits(bits) != 0.0)
            {
                nonzero[usize::from(joint.kind)] = true;
            }
            if let Some(bits) = joint
                .impulses
                .iter()
                .find(|&&bits| !f32::from_bits(bits).is_finite())
            {
                return Err(format!("tick {step}: joint {label} impulse {bits:08x}"));
            }
            let chain = CHAIN.contains(&label);
            let enabled = !chain
                || step <= DISABLE_TICK
                || (step > ENABLE_TICK && REENABLED.contains(&label));
            if joint.enabled != enabled {
                return Err(format!(
                    "tick {step}: joint {label} enabled {}, expected {enabled}",
                    joint.enabled
                ));
            }
        }
    }
    if let Some(kind) = nonzero.iter().position(|seen| !seen) {
        return Err(format!("no nonzero readout of joint kind {kind}"));
    }
    // The chain's raw ids follow their stable ids, against their spawn order.
    let raws: Vec<Option<u32>> = CHAIN
        .iter()
        .map(|&label| reference.meta.joint_raw_of(1, label))
        .collect::<Result<_, _>>()?;
    if !raws.windows(2).all(|pair| pair[0] < pair[1]) {
        return Err(format!(
            "chain raw ids {raws:?} do not follow the stable ids"
        ));
    }
    let spawned: Vec<u32> = CHAIN
        .iter()
        .map(|&label| {
            reference
                .meta
                .entities
                .iter()
                .find(|(l, _)| *l == label)
                .and_then(|&(_, bits)| Entity::try_from_bits(bits))
                .map(Entity::index_u32)
                .ok_or_else(|| format!("chain label {label} never seen"))
        })
        .collect::<Result<_, _>>()?;
    if !spawned.windows(2).all(|pair| pair[0] > pair[1]) {
        return Err(format!(
            "chain entity indices {spawned:?} not in reverse spawn order"
        ));
    }
    Ok(())
}
