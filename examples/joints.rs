//! Joints, headless: all nine joint kinds hanging from static anchors, no motors.
//!
//! - A fixed support welds a block under an anchor; its `JointImpulses` readout gives the force
//!   the weld carries over the executed step's collision-step interval (`dt / substeps`).
//! - A passive hinge with limits and friction swings; its angle is read through the read-only
//!   `JoltWorld` hatch.
//! - A gear couples two pendulums, a pulley hangs two blocks, and the point, distance, slider,
//!   six-DOF and rack-and-pinion joints complete the set.
//! - Despawning the gear rig's anchor takes its two hinges and the gear with it: each surviving
//!   joint entity gets one `JointOrphaned` message and `JointDisabled`.
//!
//! Exits with an error if a joint, a readout or an orphan is missing. It never writes to the native
//! world.

use std::error::Error;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::oxijolt::{
    DistanceConstraintSettings, FixedConstraintSettings, GearConstraintSettings, HingeConstraint,
    HingeConstraintSettings, PointConstraintSettings, PulleyConstraintSettings, RVec3,
    RackAndPinionConstraintSettings, Real, SixDofAxis, SixDofConstraintAxis,
    SixDofConstraintSettings, SliderConstraintSettings, Vec3 as JoltVec3,
};
use oxijolt_bevy::{
    Collider, DistanceJoint, FixedJoint, GearJoint, HingeJoint, JointDisabled, JointImpulse,
    JointImpulses, JointOrphaned, JoltEntities, JoltPlugin, JoltSettings, JoltWorld,
    PhysicsSystems, PointJoint, PulleyJoint, RackAndPinionJoint, RigidBody, SixDofJoint,
    SliderJoint,
};

const SUBSTEPS: u32 = 2;
const X: JoltVec3 = JoltVec3::new(1.0, 0.0, 0.0);
const Y: JoltVec3 = JoltVec3::new(0.0, 1.0, 0.0);
const Z: JoltVec3 = JoltVec3::new(0.0, 0.0, 1.0);

/// Every `JointOrphaned` seen.
#[derive(Resource, Default)]
struct Orphans(Vec<JointOrphaned>);

fn collect(mut reader: MessageReader<JointOrphaned>, mut orphans: ResMut<Orphans>) {
    orphans.0.extend(reader.read().copied());
}

fn p(x: f32, y: f32) -> RVec3 {
    RVec3::new(x as Real, y as Real, 0.0)
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(
            JoltSettings::default().with_substeps(SUBSTEPS),
        )?)
        .insert_resource(Time::<Fixed>::from_hz(64.0))
        // Four fixed ticks (64 Hz) per update, independent of the wall clock.
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(4))
        .init_resource::<Orphans>()
        .add_systems(FixedPostUpdate, collect.after(PhysicsSystems::Breakables));

    let cube = Collider::cuboid(Vec3::splat(0.25))?;
    let world = app.world_mut();
    let mut body = |motion: RigidBody, x: f32, y: f32| {
        world
            .spawn((motion, cube.clone(), Transform::from_xyz(x, y, 0.0)))
            .id()
    };
    let (s, d) = (RigidBody::Static, RigidBody::Dynamic);
    let support = (body(s, 0.0, 3.0), body(d, 0.0, 2.0));
    let hinged = (body(s, 4.0, 3.0), body(d, 4.6, 2.0));
    let gear_anchor = body(s, 9.0, 3.0);
    let wheels = (body(d, 8.0, 2.0), body(d, 10.0, 2.0));
    let pulled = (body(d, 13.0, 2.0), body(d, 15.0, 2.0));
    let point = (body(s, 18.0, 3.0), body(d, 18.0, 2.0));
    let rod = (body(s, 21.0, 3.0), body(d, 21.0, 2.0));
    let slid = (body(s, 24.0, 3.0), body(d, 24.0, 2.0));
    let six = (body(s, 27.0, 3.0), body(d, 27.0, 2.0));
    let rack_anchor = body(s, 31.0, 3.0);
    let rack = (body(d, 30.0, 2.0), body(d, 32.0, 2.0));

    let world = app.world_mut();
    let weld = world
        .spawn(FixedJoint::new(
            support.0,
            support.1,
            FixedConstraintSettings::new(p(0.0, 2.0), X, Y),
        ))
        .id();
    let hinge = world
        .spawn(HingeJoint::new(
            hinged.0,
            hinged.1,
            HingeConstraintSettings::new(p(4.0, 2.0), Z, X)
                .limits(-0.8, 0.8)
                .max_friction_torque(0.2),
        ))
        .id();
    // The gear's references: hinges on the anchor whose body 2 is the coupled wheel.
    let gear_hinges = (
        world
            .spawn(HingeJoint::new(
                gear_anchor,
                wheels.0,
                HingeConstraintSettings::new(p(7.6, 2.0), Z, X),
            ))
            .id(),
        world
            .spawn(HingeJoint::new(
                gear_anchor,
                wheels.1,
                HingeConstraintSettings::new(p(10.0, 2.0), Z, X),
            ))
            .id(),
    );
    let gear = world
        .spawn(GearJoint::new(
            wheels.0,
            wheels.1,
            gear_hinges.0,
            gear_hinges.1,
            GearConstraintSettings::new(Z, Z, 1.0),
        ))
        .id();
    let pulley = world
        .spawn(PulleyJoint::new(
            pulled.0,
            pulled.1,
            PulleyConstraintSettings::new(p(13.0, 2.0), p(13.0, 4.0), p(15.0, 2.0), p(15.0, 4.0)),
        ))
        .id();
    let six_dof = SixDofConstraintSettings::new(p(27.0, 2.0), X, Y)
        .axis(SixDofConstraintAxis::TranslationX, SixDofAxis::Fixed)
        .axis(SixDofConstraintAxis::TranslationY, SixDofAxis::Fixed)
        .axis(SixDofConstraintAxis::TranslationZ, SixDofAxis::Fixed);
    let pinion_hinge = world
        .spawn(HingeJoint::new(
            rack_anchor,
            rack.0,
            HingeConstraintSettings::new(p(29.6, 2.0), Z, X),
        ))
        .id();
    let rack_slider = world
        .spawn(SliderJoint::new(
            rack_anchor,
            rack.1,
            SliderConstraintSettings::new(p(32.0, 2.0), Z, X),
        ))
        .id();
    let others = [
        world
            .spawn(PointJoint::new(
                point.0,
                point.1,
                PointConstraintSettings::new(p(18.0, 2.25)),
            ))
            .id(),
        world
            .spawn(DistanceJoint::new(
                rod.0,
                rod.1,
                DistanceConstraintSettings::new(p(21.0, 3.0), p(21.0, 2.0)),
            ))
            .id(),
        world
            .spawn(SliderJoint::new(
                slid.0,
                slid.1,
                SliderConstraintSettings::new(p(24.0, 2.0), Z, X).limits(-0.5, 0.5),
            ))
            .id(),
        world.spawn(SixDofJoint::new(six.0, six.1, six_dof)).id(),
        pinion_hinge,
        rack_slider,
        world
            .spawn(RackAndPinionJoint::new(
                rack.0,
                rack.1,
                pinion_hinge,
                rack_slider,
                RackAndPinionConstraintSettings::new(Z, Z, 2.0),
            ))
            .id(),
    ];

    app.update(); // the first update only starts the clock
    for _ in 0..8 {
        app.update();
    }

    let all: Vec<Entity> = [weld, hinge, gear_hinges.0, gear_hinges.1, gear, pulley]
        .into_iter()
        .chain(others)
        .collect();
    let ids = app
        .world_mut()
        .run_system_once(move |joints: JoltEntities| {
            all.iter()
                .map(|&entity| joints.joint_of(entity))
                .collect::<Vec<_>>()
        })
        .map_err(|err| err.to_string())?;
    let mut kinds: Vec<String> = Vec::new();
    for id in &ids {
        let id = id.ok_or("a joint was not created")?;
        kinds.push(format!("{:?}", id.kind()));
    }
    kinds.sort();
    kinds.dedup();
    println!("{} joints of {} kinds: {kinds:?}", ids.len(), kinds.len());
    if kinds.len() != 9 {
        return Err(format!("expected nine kinds, got {kinds:?}").into());
    }

    let readouts = app
        .world_mut()
        .run_system_once(move |impulses: JointImpulses| {
            [weld, gear, pulley].map(|entity| impulses.get(entity))
        })
        .map_err(|err| err.to_string())?;
    let Some(JointImpulse::Fixed { position, rotation }) = readouts[0] else {
        return Err("no fixed readout".into());
    };
    // The readout is the impulse of the last collision step: divide by that interval.
    let dt = app
        .world()
        .resource::<Time<Fixed>>()
        .timestep()
        .as_secs_f32();
    let interval = dt / SUBSTEPS as f32;
    let force = position.length() / interval;
    println!(
        "weld: impulse {position} N·s, torque impulse {rotation} N·m·s, force {force:.2} N over {interval} s"
    );
    if force <= 0.0 {
        return Err("the weld carries no load".into());
    }
    println!("gear: {:?}, pulley: {:?}", readouts[1], readouts[2]);
    if readouts[1].is_none() || readouts[2].is_none() {
        return Err("a coupling readout is missing".into());
    }

    // The read-only hatch: the hinge's angle from the native constraint.
    let hinge_id = ids[1].ok_or("no hinge")?;
    let typed = hinge_id
        .downcast::<HingeConstraint>()
        .ok_or("the hinge is not a hinge")?;
    let angle = app
        .world()
        .resource::<JoltWorld>()
        .constraint(typed)?
        .current_angle();
    println!("hinge angle {angle:.3} rad");

    // The gear rig's anchor goes: its hinges and the gear are orphaned.
    app.world_mut().despawn(gear_anchor);
    app.update();
    let orphans = &app.world().resource::<Orphans>().0;
    for orphan in orphans {
        let disabled = app.world().get::<JointDisabled>(orphan.entity).is_some();
        println!(
            "orphaned: {} (joint {:?}), JointDisabled: {disabled}",
            orphan.entity, orphan.joint
        );
        if !disabled {
            return Err("an orphan has no JointDisabled".into());
        }
    }
    let mut orphaned: Vec<Entity> = orphans.iter().map(|orphan| orphan.entity).collect();
    orphaned.sort();
    let mut expected = vec![gear_hinges.0, gear_hinges.1, gear];
    expected.sort();
    if orphaned != expected {
        return Err(format!("orphans {orphaned:?}, expected {expected:?}").into());
    }
    Ok(())
}
