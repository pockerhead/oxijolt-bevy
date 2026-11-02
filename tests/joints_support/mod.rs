//! Shared harness of the joint laws: an app that records every joint message and checks D5 after
//! each update, body spawners, and the coupling rigs (a gear or a rack and pinion on its two
//! references, all hanging from one static anchor).

#![allow(
    dead_code,
    reason = "each joint law uses a subset of the shared helpers"
)]

use bevy::prelude::*;
use oxijolt::{
    AnyConstraintId, GearConstraintSettings, HingeConstraintSettings, RVec3,
    RackAndPinionConstraintSettings, Real, SliderConstraintSettings,
};
use oxijolt_bevy::{
    Collider, GearJoint, HingeJoint, JointCreationError, JointCreationFailed, JointDisabled,
    JointOrphaned, JointRemovalFailed, JoltSettings, RackAndPinionJoint, RigidBody, SliderJoint,
};

use crate::support::{self, assert_d5, collect, collected};

/// The hinge axis of every rig.
pub const Z: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 0.0, 1.0);
/// The normal axis of every rig.
pub const X: oxijolt::Vec3 = oxijolt::Vec3::new(1.0, 0.0, 0.0);
/// The world up axis.
pub const Y: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 1.0, 0.0);

/// A plugin app with the clause-4 probes and every joint message recorded.
pub fn app(settings: JoltSettings) -> App {
    let mut app = support::app(settings);
    support::d5_probes(&mut app);
    collect::<JointOrphaned>(&mut app);
    collect::<JointCreationFailed>(&mut app);
    collect::<JointRemovalFailed>(&mut app);
    app
}

/// One update of `k` timesteps that must run `expected` ticks, then the D5 check.
pub fn step(app: &mut App, k: u32, expected: u64) {
    support::update(app, k, expected);
    assert_d5(app);
}

/// `(entity, joint)` of every `JointOrphaned` so far.
pub fn orphans(app: &App) -> Vec<(Entity, AnyConstraintId)> {
    collected::<JointOrphaned>(app)
        .iter()
        .map(|message| (message.entity, message.joint))
        .collect()
}

/// `(entity, error)` of every `JointCreationFailed` so far.
pub fn creation_failures(app: &App) -> Vec<(Entity, JointCreationError)> {
    collected::<JointCreationFailed>(app)
        .iter()
        .map(|message| (message.entity, message.error))
        .collect()
}

/// Whether `entity` carries `JointDisabled`.
pub fn disabled(app: &App, entity: Entity) -> bool {
    app.world().get::<JointDisabled>(entity).is_some()
}

/// A cube of half extent 0.25 m.
pub fn cube() -> Collider {
    Collider::cuboid(Vec3::splat(0.25)).expect("valid cube")
}

/// Spawns a cube body of `motion` at `at`.
pub fn body(app: &mut App, motion: RigidBody, at: Vec3) -> Entity {
    app.world_mut()
        .spawn((motion, cube(), Transform::from_translation(at)))
        .id()
}

/// `at` as a native point.
pub fn point(at: Vec3) -> RVec3 {
    RVec3::new(at.x as Real, at.y as Real, at.z as Real)
}

/// Which coupling a rig carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Coupling {
    /// A gear on two hinges.
    Gear,
    /// A rack and pinion on a hinge (the pinion) and a slider (the rack).
    RackAndPinion,
}

/// A coupling rig: the static anchor `f`, the coupled dynamic bodies `w1` and `w2`, their
/// references `r1` and `r2` on the anchor (body 2 is the coupled body) and the coupling `c`.
#[derive(Clone, Copy, Debug)]
pub struct Rig {
    pub f: Entity,
    pub w1: Entity,
    pub w2: Entity,
    pub r1: Entity,
    pub r2: Entity,
    pub c: Entity,
}

/// Spawns a rig of `coupling` around `origin`. The coupling is spawned first, so its spawn order
/// precedes its references.
pub fn rig(app: &mut App, coupling: Coupling, origin: Vec3) -> Rig {
    let f = body(app, RigidBody::Static, origin + Vec3::new(0.0, 2.0, 0.0));
    let at1 = origin + Vec3::new(-1.0, 0.0, 0.0);
    let at2 = origin + Vec3::new(1.0, 0.0, 0.0);
    let w1 = body(app, RigidBody::Dynamic, at1);
    let w2 = body(app, RigidBody::Dynamic, at2);
    let c = app.world_mut().spawn_empty().id();
    let r1 = app
        .world_mut()
        .spawn(HingeJoint::new(
            f,
            w1,
            HingeConstraintSettings::new(point(at1), Z, X),
        ))
        .id();
    let r2 = match coupling {
        Coupling::Gear => app
            .world_mut()
            .spawn(HingeJoint::new(
                f,
                w2,
                HingeConstraintSettings::new(point(at2), Z, X),
            ))
            .id(),
        Coupling::RackAndPinion => app
            .world_mut()
            .spawn(SliderJoint::new(
                f,
                w2,
                SliderConstraintSettings::new(point(at2), Z, X),
            ))
            .id(),
    };
    match coupling {
        Coupling::Gear => {
            app.world_mut().entity_mut(c).insert(GearJoint::new(
                w1,
                w2,
                r1,
                r2,
                GearConstraintSettings::new(Z, Z, 2.0),
            ));
        }
        Coupling::RackAndPinion => {
            app.world_mut()
                .entity_mut(c)
                .insert(RackAndPinionJoint::new(
                    w1,
                    w2,
                    r1,
                    r2,
                    RackAndPinionConstraintSettings::new(Z, Z, 2.0),
                ));
        }
    }
    Rig {
        f,
        w1,
        w2,
        r1,
        r2,
        c,
    }
}
