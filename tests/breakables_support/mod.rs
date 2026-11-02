//! Shared harness of the breakable and solver-override laws: an app that records the breakable
//! messages, a hanging weld rig, native reads through the `JoltWorld` hatch and one rig per joint
//! kind.

#![allow(
    dead_code,
    reason = "each breakable law uses a subset of the shared helpers"
)]

use bevy::prelude::*;
use oxijolt::{
    ActivationEvent, AnyConstraintId, ConstraintType, DistanceConstraint,
    DistanceConstraintSettings, FixedConstraint, FixedConstraintSettings, GearConstraint,
    GearConstraintSettings, HingeConstraint, HingeConstraintSettings, PointConstraint,
    PointConstraintSettings, PulleyConstraint, PulleyConstraintSettings, RVec3,
    RackAndPinionConstraint, RackAndPinionConstraintSettings, Real, SixDofAxis, SixDofConstraint,
    SixDofConstraintAxis, SixDofConstraintSettings, SliderConstraint, SliderConstraintSettings,
};
use oxijolt_bevy::{
    BreakableJoint, BreakableJointRejected, Collider, DistanceJoint, FixedJoint, GearJoint,
    HingeJoint, JointBroken, JointImpulse, JointOrphaned, JoltDiagnostics, JoltSettings, JoltWorld,
    PhysicsStep, PointJoint, PulleyJoint, RackAndPinionJoint, RigidBody, SixDofJoint, SliderJoint,
    StepEvents, UnsupportedBreakable,
};

use crate::support::{self, collect, collected};

/// Every behaviour row runs at these substep counts.
pub const SUBSTEPS: [u32; 2] = [1, 2];

/// Jolt's default gravity, m/s².
pub const G: f32 = 9.81;

/// The mass of a unit cube at Jolt's default density (1000 kg/m³), kg.
pub const BLOCK_MASS: f32 = 1000.0;

/// The weight a hanging unit cube puts on its weld, N.
pub const WEIGHT: f32 = BLOCK_MASS * G;

/// The world X axis.
pub const X: oxijolt::Vec3 = oxijolt::Vec3::new(1.0, 0.0, 0.0);
/// The world Y axis.
pub const Y: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 1.0, 0.0);
/// The world Z axis.
pub const Z: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 0.0, 1.0);

/// A plugin app at 64 Hz with the breakable messages, orphan messages and raw step batches
/// recorded after `Breakables`.
pub fn app_with(settings: JoltSettings) -> App {
    let mut app = support::app(settings);
    collect::<JointBroken>(&mut app);
    collect::<BreakableJointRejected>(&mut app);
    collect::<UnsupportedBreakable>(&mut app);
    collect::<JointOrphaned>(&mut app);
    collect::<StepEvents>(&mut app);
    app
}

/// [`app_with`] the default settings at `substeps`.
pub fn app(substeps: u32) -> App {
    app_with(JoltSettings::default().with_substeps(substeps))
}

/// One update that runs exactly one fixed tick.
pub fn tick(app: &mut App) {
    support::update(app, 1, 1);
}

/// The current `PhysicsStep`.
pub fn step_count(app: &App) -> u64 {
    app.world().resource::<PhysicsStep>().get()
}

/// Breakable joints evaluated by the last executed break pass.
pub fn visited(app: &App) -> usize {
    app.world()
        .resource::<JoltDiagnostics>()
        .breakables_visited()
}

/// Every `JointBroken` so far.
pub fn broken(app: &App) -> Vec<JointBroken> {
    collected::<JointBroken>(app).to_vec()
}

/// Every `BreakableJointRejected` so far.
pub fn rejected(app: &App) -> Vec<BreakableJointRejected> {
    collected::<BreakableJointRejected>(app).to_vec()
}

/// Every `UnsupportedBreakable` so far.
pub fn unsupported(app: &App) -> Vec<UnsupportedBreakable> {
    collected::<UnsupportedBreakable>(app).to_vec()
}

/// A limit set.
pub fn limits(max_force: f32, max_torque: f32, confirm_steps: u16) -> BreakableJoint {
    BreakableJoint {
        max_force,
        max_torque,
        confirm_steps,
    }
}

/// A cube collider of half extent `half`.
pub fn cube(half: f32) -> Collider {
    Collider::cuboid(Vec3::splat(half)).expect("a valid cube")
}

/// `at` as a native point.
pub fn point(at: Vec3) -> RVec3 {
    RVec3::new(at.x as Real, at.y as Real, at.z as Real)
}

/// Spawns a unit cube body of `motion` at `at`.
pub fn unit(app: &mut App, motion: RigidBody, at: Vec3) -> Entity {
    app.world_mut()
        .spawn((motion, cube(0.5), Transform::from_translation(at)))
        .id()
}

/// A hanging rig: a static anchor cube 2 m above a dynamic unit cube (1000 kg, no contact) and a
/// weld at the block's centre.
#[derive(Clone, Copy, Debug)]
pub struct Hang {
    pub anchor: Entity,
    pub block: Entity,
    pub weld: Entity,
}

/// Spawns a [`Hang`] with the block at `origin`. With `block_first` the block is `body1` of the
/// weld, else the anchor is.
pub fn hang_ordered(app: &mut App, origin: Vec3, block_first: bool) -> Hang {
    let anchor = unit(app, RigidBody::Static, origin + Vec3::new(0.0, 2.0, 0.0));
    let block = unit(app, RigidBody::Dynamic, origin);
    let settings = FixedConstraintSettings::new(point(origin), X, Y);
    let joint = if block_first {
        FixedJoint::new(block, anchor, settings)
    } else {
        FixedJoint::new(anchor, block, settings)
    };
    let weld = app.world_mut().spawn(joint).id();
    Hang {
        anchor,
        block,
        weld,
    }
}

/// [`hang_ordered`] with the anchor as `body1`.
pub fn hang(app: &mut App, origin: Vec3) -> Hang {
    hang_ordered(app, origin, false)
}

/// The live native joint of `entity`.
pub fn joint(app: &mut App, entity: Entity) -> AnyConstraintId {
    support::joint_of(app, entity).expect("the joint is live")
}

/// Whether the fixed joint of `weld` is enabled natively.
pub fn enabled(app: &mut App, weld: Entity) -> bool {
    let id = joint(app, weld);
    let typed = id.downcast::<FixedConstraint>().expect("a fixed joint");
    app.world()
        .resource::<JoltWorld>()
        .constraint(typed)
        .expect("a native joint")
        .is_enabled()
}

/// Whether the joint of `entity` (any kind) is enabled natively.
pub fn enabled_any(app: &mut App, entity: Entity) -> bool {
    let id = joint(app, entity);
    let world = app.world().resource::<JoltWorld>();
    fn on<K: oxijolt::ConstraintKind>(world: &JoltWorld, id: AnyConstraintId) -> bool {
        world
            .constraint(id.downcast::<K>().expect("the kind of the id"))
            .expect("a native joint")
            .is_enabled()
    }
    match id.kind() {
        ConstraintType::Fixed => on::<FixedConstraint>(world, id),
        ConstraintType::Point => on::<PointConstraint>(world, id),
        ConstraintType::Distance => on::<DistanceConstraint>(world, id),
        ConstraintType::Hinge => on::<HingeConstraint>(world, id),
        ConstraintType::Slider => on::<SliderConstraint>(world, id),
        ConstraintType::SixDof => on::<SixDofConstraint>(world, id),
        ConstraintType::Gear => on::<GearConstraint>(world, id),
        ConstraintType::RackAndPinion => on::<RackAndPinionConstraint>(world, id),
        ConstraintType::Pulley => on::<PulleyConstraint>(world, id),
        other => panic!("GATE broken: unexpected kind {other:?}"),
    }
}

/// `(position, rotation)` impulses of the fixed joint of `weld`, N·s and N·m·s.
pub fn fixed_impulse(app: &mut App, weld: Entity) -> (Vec3, Vec3) {
    match support::impulse(app, weld) {
        Some(JointImpulse::Fixed { position, rotation }) => (position, rotation),
        other => panic!("GATE broken: not a fixed readout: {other:?}"),
    }
}

/// Whether the body of `entity` is active natively.
pub fn active(app: &mut App, entity: Entity) -> bool {
    let id = support::body_of(app, entity).expect("a live body");
    support::native(app, id).expect("a native body").active
}

/// The executed steps whose raw batch holds a `Deactivated` of the body of `entity`.
pub fn deactivated_at(app: &mut App, entity: Entity) -> Vec<u64> {
    let id = support::body_of(app, entity).expect("a live body");
    collected::<StepEvents>(app)
        .iter()
        .filter(|batch| !batch.is_maintenance())
        .filter(|batch| {
            batch
                .events()
                .activations
                .contains(&ActivationEvent::Deactivated(id))
        })
        .map(StepEvents::step)
        .collect()
}

/// Ticks until the body of `entity` is asleep, at most `cap` ticks; returns the ticks run.
pub fn settle(app: &mut App, entity: Entity, cap: u32) -> u32 {
    for n in 1..=cap {
        tick(app);
        if !active(app, entity) {
            return n;
        }
    }
    panic!("GATE broken: the body never slept in {cap} ticks");
}

/// The solver values every rig of [`nine_rigs`] is created with: `(priority, velocity, position)`.
pub type Solver = (u32, u32, u32);

/// One rig per joint kind, 4 m apart, never touching: `(kind, joint entity)`. Every joint is
/// created with the solver values `solver`.
pub fn nine_rigs(app: &mut App, origin: Vec3, solver: Solver) -> Vec<(ConstraintType, Entity)> {
    macro_rules! with {
        ($settings:expr) => {
            $settings
                .constraint_priority(solver.0)
                .velocity_steps_override(solver.1)
                .position_steps_override(solver.2)
        };
    }
    let at = |x: f32, y: f32| origin + Vec3::new(x, y, 0.0);
    let pair = |app: &mut App, x: f32| {
        (
            unit(app, RigidBody::Static, at(x, 3.0)),
            unit(app, RigidBody::Dynamic, at(x, 1.5)),
        )
    };
    let mut rigs = Vec::new();

    let (a, b) = pair(app, 0.0);
    let s = with!(FixedConstraintSettings::new(point(at(0.0, 1.5)), X, Y));
    let e = app.world_mut().spawn(FixedJoint::new(a, b, s)).id();
    rigs.push((ConstraintType::Fixed, e));

    let (a, b) = pair(app, 4.0);
    let s = with!(PointConstraintSettings::new(point(at(4.0, 2.25))));
    let e = app.world_mut().spawn(PointJoint::new(a, b, s)).id();
    rigs.push((ConstraintType::Point, e));

    let (a, b) = pair(app, 8.0);
    let s = with!(HingeConstraintSettings::new(point(at(8.0, 2.25)), Z, X));
    let e = app.world_mut().spawn(HingeJoint::new(a, b, s)).id();
    rigs.push((ConstraintType::Hinge, e));

    let (a, b) = pair(app, 12.0);
    let s = with!(SliderConstraintSettings::new(point(at(12.0, 1.5)), Y, X).limits(-0.1, 0.1));
    let e = app.world_mut().spawn(SliderJoint::new(a, b, s)).id();
    rigs.push((ConstraintType::Slider, e));

    let (a, b) = pair(app, 16.0);
    let s = with!(DistanceConstraintSettings::new(
        point(at(16.0, 3.0)),
        point(at(16.0, 1.5))
    ));
    let e = app.world_mut().spawn(DistanceJoint::new(a, b, s)).id();
    rigs.push((ConstraintType::Distance, e));

    let (a, b) = pair(app, 20.0);
    let s = [
        SixDofConstraintAxis::TranslationX,
        SixDofConstraintAxis::TranslationY,
        SixDofConstraintAxis::TranslationZ,
        SixDofConstraintAxis::RotationX,
        SixDofConstraintAxis::RotationY,
        SixDofConstraintAxis::RotationZ,
    ]
    .into_iter()
    .fold(
        SixDofConstraintSettings::new(point(at(20.0, 1.5)), X, Y),
        |settings, axis| settings.axis(axis, SixDofAxis::Fixed),
    );
    let e = app.world_mut().spawn(SixDofJoint::new(a, b, with!(s))).id();
    rigs.push((ConstraintType::SixDof, e));

    let b1 = unit(app, RigidBody::Dynamic, at(24.0, 1.5));
    let b2 = unit(app, RigidBody::Dynamic, at(26.0, 1.5));
    let s = with!(PulleyConstraintSettings::new(
        point(at(24.0, 1.5)),
        point(at(24.0, 4.0)),
        point(at(26.0, 1.5)),
        point(at(26.0, 4.0)),
    ));
    let e = app.world_mut().spawn(PulleyJoint::new(b1, b2, s)).id();
    rigs.push((ConstraintType::Pulley, e));

    // Gear: two pendulums on hinges to one anchor.
    let f = unit(app, RigidBody::Static, at(31.0, 3.0));
    let w1 = unit(app, RigidBody::Dynamic, at(29.6, 1.5));
    let w2 = unit(app, RigidBody::Dynamic, at(32.4, 1.5));
    let h1 = app
        .world_mut()
        .spawn(HingeJoint::new(
            f,
            w1,
            HingeConstraintSettings::new(point(at(29.6, 2.25)), Z, X),
        ))
        .id();
    let h2 = app
        .world_mut()
        .spawn(HingeJoint::new(
            f,
            w2,
            HingeConstraintSettings::new(point(at(32.4, 2.25)), Z, X),
        ))
        .id();
    let s = with!(GearConstraintSettings::new(Z, Z, 1.0));
    let e = app
        .world_mut()
        .spawn(GearJoint::new(w1, w2, h1, h2, s))
        .id();
    rigs.push((ConstraintType::Gear, e));

    // Rack and pinion: a pinion on a hinge, a rack on a slider along Z.
    let f = unit(app, RigidBody::Static, at(37.0, 3.0));
    let pinion = unit(app, RigidBody::Dynamic, at(36.0, 1.5));
    let rack = unit(app, RigidBody::Dynamic, at(38.0, 1.5));
    let hinge = app
        .world_mut()
        .spawn(HingeJoint::new(
            f,
            pinion,
            HingeConstraintSettings::new(point(at(36.0, 2.25)), Z, X),
        ))
        .id();
    let slider = app
        .world_mut()
        .spawn(SliderJoint::new(
            f,
            rack,
            SliderConstraintSettings::new(point(at(38.0, 1.5)), Z, X),
        ))
        .id();
    let s = with!(RackAndPinionConstraintSettings::new(Z, Z, 2.0));
    let e = app
        .world_mut()
        .spawn(RackAndPinionJoint::new(pinion, rack, hinge, slider, s))
        .id();
    rigs.push((ConstraintType::RackAndPinion, e));
    rigs
}

/// The native `(priority, velocity steps, position steps)` of the joint of `entity`, any kind.
pub fn solver_of(app: &mut App, entity: Entity) -> Solver {
    let id = joint(app, entity);
    let world = app.world().resource::<JoltWorld>();
    fn on<K: oxijolt::ConstraintKind>(world: &JoltWorld, id: AnyConstraintId) -> Solver {
        let c = world
            .constraint(id.downcast::<K>().expect("the kind of the id"))
            .expect("a native joint");
        (
            c.constraint_priority(),
            c.velocity_steps_override(),
            c.position_steps_override(),
        )
    }
    match id.kind() {
        ConstraintType::Fixed => on::<FixedConstraint>(world, id),
        ConstraintType::Point => on::<PointConstraint>(world, id),
        ConstraintType::Distance => on::<DistanceConstraint>(world, id),
        ConstraintType::Hinge => on::<HingeConstraint>(world, id),
        ConstraintType::Slider => on::<SliderConstraint>(world, id),
        ConstraintType::SixDof => on::<SixDofConstraint>(world, id),
        ConstraintType::Gear => on::<GearConstraint>(world, id),
        ConstraintType::RackAndPinion => on::<RackAndPinionConstraint>(world, id),
        ConstraintType::Pulley => on::<PulleyConstraint>(world, id),
        other => panic!("GATE broken: unexpected kind {other:?}"),
    }
}
