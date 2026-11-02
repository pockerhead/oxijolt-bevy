//! The joint authoring components and the live toggle.
//!
//! Each component names its two body entities and wraps the oxijolt settings of its kind. The
//! couplings ([`GearJoint`], [`RackAndPinionJoint`]) also name the entities of the joints they
//! couple. The native joint is created in [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare)
//! once its bodies (and references) are live: bodies first, then the non-coupling joints, then the
//! couplings, so one `Prepare` can create a whole rig.

use bevy::ecs::component::Component;
use bevy::ecs::entity::Entity;
use oxijolt::{
    ConstraintType, DistanceConstraintSettings, FixedConstraintSettings, GearConstraintSettings,
    HingeConstraintSettings, PointConstraintSettings, PulleyConstraintSettings,
    RackAndPinionConstraintSettings, SixDofConstraintSettings, SliderConstraintSettings,
};

use crate::engine::JointDesc;
use crate::joint_ownership::{joint_added, joint_removed};
use crate::ownership::SpawnOrder;

/// The rules every joint component shares, appended to each component's rustdoc.
macro_rules! joint_rules {
    () => {
        "# Frames, units and lifetime

- Frames follow the settings' [`ConstraintSpace`](oxijolt::ConstraintSpace). World-space frames
  are captured when the native joint is created: a body created in the same `Prepare` is at its
  spawn pose, an existing body at its native pose from before this tick's
  [`SyncToPhysics`](crate::PhysicsSystems::SyncToPhysics). Local frames are relative to each body's
  centre of mass.
- Positions and distances are in metres, angles in radians, as in the oxijolt settings.
- The values are read at creation only. Editing or replacing the component on a live joint does
  not change or rebuild the native joint; it is reported once per change as a
  [`JointLiveChangeUnsupported`](crate::JointLiveChangeUnsupported) message. Remove the component
  and add it again for a new joint.
- One joint kind per entity. Adding a second kind removes the live native joint, and the entity
  then fails with [`JointCreationError::SeveralKinds`](crate::JointCreationError::SeveralKinds).
- The two bodies keep colliding with each other.
- [`JointDisabled`] disables a live joint and holds back the creation of one that has no native
  joint. The impulse readouts are in [`JointImpulses`](crate::JointImpulses).
- Removing the component, despawning the entity or losing a body (or a referenced joint) removes
  the native joint at the next executed `Prepare`. A joint removed because a body or a referenced
  joint went gets [`JointDisabled`] and one [`JointOrphaned`](crate::JointOrphaned) message.

# Errors

A joint that cannot be created gets no native joint and one
[`JointCreationFailed`](crate::JointCreationFailed) message per distinct creation inputs: a body
entity without a live body ([`JointCreationError::MissingBody`](crate::JointCreationError::MissingBody)),
settings oxijolt refuses ([`JointCreationError::Native`](crate::JointCreationError::Native)), and the
other [`JointCreationError`](crate::JointCreationError) cases. It is retried once a body or a
referenced joint appears or goes, or the component or the entity's
[`StableId`](crate::StableId) changes."
    };
}

/// Shared setup of the component examples: an app ticking once per update and a few bodies.
macro_rules! example_setup {
    () => {
        "# use bevy::ecs::system::RunSystemOnce;
# use bevy::prelude::*;
# use bevy::time::TimeUpdateStrategy;
# use oxijolt_bevy::{Collider, JoltEntities, JoltPlugin, JoltSettings, RigidBody};
# fn main() -> Result<(), Box<dyn std::error::Error>> {
# let mut app = App::new();
# app.add_plugins(MinimalPlugins)
#     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
#     .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
# let cube = Collider::cuboid(Vec3::splat(0.25))?;
# let mut body = |motion: RigidBody, at: Vec3| {
#     app.world_mut().spawn((motion, cube.clone(), Transform::from_translation(at))).id()
# };
"
    };
}

/// The end of the component examples: two ticks, then the joint must be live.
macro_rules! example_check {
    () => {
        "app.update(); // the first update only starts the clock
app.update(); // one fixed tick: bodies, then joints, then couplings are created
let live = app
    .world_mut()
    .run_system_once(move |joints: JoltEntities| joints.joint_of(joint).is_some())
    .map_err(|err| err.to_string())?;
assert!(live);
# Ok(())
# }
```"
    };
}

/// Defines a joint component between two bodies.
macro_rules! two_body_joint {
    (
        $(#[$meta:meta])*
        $name:ident, $settings:ty
    ) => {
        $(#[$meta])*
        #[doc = ""]
        #[doc = joint_rules!()]
        #[derive(Component, Clone, Debug, PartialEq)]
        #[require(SpawnOrder)]
        #[component(on_add = joint_added, on_remove = joint_removed)]
        pub struct $name {
            /// Body 1: an entity with a [`RigidBody`](crate::RigidBody).
            pub body1: Entity,
            /// Body 2: an entity with a [`RigidBody`](crate::RigidBody).
            pub body2: Entity,
            /// The native settings, read at creation.
            pub settings: $settings,
        }

        impl $name {
            /// A joint between the bodies of `body1` and `body2`.
            pub fn new(body1: Entity, body2: Entity, settings: $settings) -> Self {
                Self {
                    body1,
                    body2,
                    settings,
                }
            }
        }
    };
}

two_body_joint! {
    /// A fixed (weld) joint: body 2 keeps its position and rotation relative to body 1.
    ///
    /// Its readouts ([`JointImpulse::Fixed`](crate::JointImpulse::Fixed)) are the position and
    /// rotation impulses that hold the weld, the input of a break threshold.
    ///
    /// ```
    #[doc = example_setup!()]
    /// use oxijolt_bevy::FixedJoint;
    /// use oxijolt_bevy::oxijolt::{FixedConstraintSettings, RVec3, Vec3 as JoltVec3};
    ///
    /// let anchor = body(RigidBody::Static, Vec3::new(0.0, 2.0, 0.0));
    /// let block = body(RigidBody::Dynamic, Vec3::new(0.0, 1.5, 0.0));
    /// let settings = FixedConstraintSettings::new(
    ///     RVec3::new(0.0, 1.75, 0.0),
    ///     JoltVec3::new(1.0, 0.0, 0.0),
    ///     JoltVec3::new(0.0, 1.0, 0.0),
    /// );
    /// let joint = app.world_mut().spawn(FixedJoint::new(anchor, block, settings)).id();
    #[doc = example_check!()]
    FixedJoint, FixedConstraintSettings
}

two_body_joint! {
    /// A point (ball) joint: the bodies share one point and rotate freely about it.
    ///
    /// ```
    #[doc = example_setup!()]
    /// use oxijolt_bevy::PointJoint;
    /// use oxijolt_bevy::oxijolt::{PointConstraintSettings, RVec3};
    ///
    /// let anchor = body(RigidBody::Static, Vec3::new(0.0, 2.0, 0.0));
    /// let bob = body(RigidBody::Dynamic, Vec3::new(0.0, 1.5, 0.0));
    /// let settings = PointConstraintSettings::new(RVec3::new(0.0, 1.75, 0.0));
    /// let joint = app.world_mut().spawn(PointJoint::new(anchor, bob, settings)).id();
    #[doc = example_check!()]
    PointJoint, PointConstraintSettings
}

two_body_joint! {
    /// A hinge: the bodies share a point and rotate about one axis, with optional limits, friction
    /// and a motor in the settings.
    ///
    /// A hinge can be coupled by a [`GearJoint`] or a [`RackAndPinionJoint`]; removing it removes
    /// those couplings first and orphans them.
    ///
    /// ```
    #[doc = example_setup!()]
    /// use oxijolt_bevy::HingeJoint;
    /// use oxijolt_bevy::oxijolt::{HingeConstraintSettings, RVec3, Vec3 as JoltVec3};
    ///
    /// let frame = body(RigidBody::Static, Vec3::new(0.0, 2.0, 0.0));
    /// let door = body(RigidBody::Dynamic, Vec3::new(0.5, 2.0, 0.0));
    /// let settings = HingeConstraintSettings::new(
    ///     RVec3::new(0.25, 2.0, 0.0),
    ///     JoltVec3::new(0.0, 1.0, 0.0),
    ///     JoltVec3::new(1.0, 0.0, 0.0),
    /// )
    /// .limits(-1.0, 1.0);
    /// let joint = app.world_mut().spawn(HingeJoint::new(frame, door, settings)).id();
    #[doc = example_check!()]
    HingeJoint, HingeConstraintSettings
}

two_body_joint! {
    /// A slider (prismatic joint): body 2 moves along one axis of body 1 without rotating
    /// relative to it.
    ///
    /// A slider can be coupled by a [`RackAndPinionJoint`]; removing it removes that coupling
    /// first and orphans it.
    ///
    /// ```
    #[doc = example_setup!()]
    /// use oxijolt_bevy::SliderJoint;
    /// use oxijolt_bevy::oxijolt::{RVec3, SliderConstraintSettings, Vec3 as JoltVec3};
    ///
    /// let rail = body(RigidBody::Static, Vec3::new(0.0, 2.0, 0.0));
    /// let carriage = body(RigidBody::Dynamic, Vec3::new(0.0, 1.5, 0.0));
    /// let settings = SliderConstraintSettings::new(
    ///     RVec3::new(0.0, 1.75, 0.0),
    ///     JoltVec3::new(1.0, 0.0, 0.0),
    ///     JoltVec3::new(0.0, 1.0, 0.0),
    /// );
    /// let joint = app.world_mut().spawn(SliderJoint::new(rail, carriage, settings)).id();
    #[doc = example_check!()]
    SliderJoint, SliderConstraintSettings
}

two_body_joint! {
    /// A distance joint: a rod (or, with a range, a rope) between a point on each body.
    ///
    /// ```
    #[doc = example_setup!()]
    /// use oxijolt_bevy::DistanceJoint;
    /// use oxijolt_bevy::oxijolt::{DistanceConstraintSettings, RVec3};
    ///
    /// let anchor = body(RigidBody::Static, Vec3::new(0.0, 3.0, 0.0));
    /// let weight = body(RigidBody::Dynamic, Vec3::new(0.0, 1.0, 0.0));
    /// let settings = DistanceConstraintSettings::new(
    ///     RVec3::new(0.0, 2.75, 0.0),
    ///     RVec3::new(0.0, 1.25, 0.0),
    /// );
    /// let joint = app.world_mut().spawn(DistanceJoint::new(anchor, weight, settings)).id();
    #[doc = example_check!()]
    DistanceJoint, DistanceConstraintSettings
}

two_body_joint! {
    /// A six-DOF joint: each of the three translation and three rotation axes is free, fixed or
    /// limited, as set in the settings.
    ///
    /// ```
    #[doc = example_setup!()]
    /// use oxijolt_bevy::SixDofJoint;
    /// use oxijolt_bevy::oxijolt::{RVec3, SixDofConstraintSettings, Vec3 as JoltVec3};
    ///
    /// let anchor = body(RigidBody::Static, Vec3::new(0.0, 2.0, 0.0));
    /// let part = body(RigidBody::Dynamic, Vec3::new(0.0, 1.5, 0.0));
    /// let settings = SixDofConstraintSettings::new(
    ///     RVec3::new(0.0, 1.75, 0.0),
    ///     JoltVec3::new(1.0, 0.0, 0.0),
    ///     JoltVec3::new(0.0, 1.0, 0.0),
    /// );
    /// let joint = app.world_mut().spawn(SixDofJoint::new(anchor, part, settings)).id();
    #[doc = example_check!()]
    SixDofJoint, SixDofConstraintSettings
}

two_body_joint! {
    /// A pulley: a rope from a point on body 1 over two fixed world points to a point on body 2.
    ///
    /// Both bodies must be dynamic
    /// ([`ConstraintError::NotDynamic`](oxijolt::ConstraintError::NotDynamic) otherwise). A pulley
    /// references no joint, so it is created with the other non-coupling joints.
    ///
    /// ```
    #[doc = example_setup!()]
    /// use oxijolt_bevy::PulleyJoint;
    /// use oxijolt_bevy::oxijolt::{PulleyConstraintSettings, RVec3};
    ///
    /// let left = body(RigidBody::Dynamic, Vec3::new(-1.0, 1.0, 0.0));
    /// let right = body(RigidBody::Dynamic, Vec3::new(1.0, 1.0, 0.0));
    /// let settings = PulleyConstraintSettings::new(
    ///     RVec3::new(-1.0, 1.25, 0.0),
    ///     RVec3::new(-1.0, 3.0, 0.0),
    ///     RVec3::new(1.0, 1.25, 0.0),
    ///     RVec3::new(1.0, 3.0, 0.0),
    /// );
    /// let joint = app.world_mut().spawn(PulleyJoint::new(left, right, settings)).id();
    #[doc = example_check!()]
    PulleyJoint, PulleyConstraintSettings
}

/// A gear coupling two hinges: the rotation of body 2 follows the rotation of body 1 at the
/// settings' ratio.
///
/// `hinge1` and `hinge2` are entities with a [`HingeJoint`]. Each hinge must have the coupled body
/// as its body 2 (`hinge1` holds `body1`, `hinge2` holds `body2`) and its axis in the direction of
/// the gear's axis for that body; both bodies must be dynamic
/// ([`ConstraintError::NotDynamic`](oxijolt::ConstraintError::NotDynamic) otherwise). The plugin
/// sets the native references from these entities and overwrites any references already in
/// `settings`. The gear is created after its hinges, and removed before them: removing a hinge or
/// one of its bodies removes the gear and orphans it.
///
/// ```
#[doc = example_setup!()]
/// use oxijolt_bevy::{GearJoint, HingeJoint};
/// use oxijolt_bevy::oxijolt::{
///     GearConstraintSettings, HingeConstraintSettings, RVec3, Vec3 as JoltVec3,
/// };
///
/// let z = JoltVec3::new(0.0, 0.0, 1.0);
/// let x = JoltVec3::new(1.0, 0.0, 0.0);
/// let frame = body(RigidBody::Static, Vec3::new(0.0, 3.0, 0.0));
/// let wheel1 = body(RigidBody::Dynamic, Vec3::new(-1.0, 1.0, 0.0));
/// let wheel2 = body(RigidBody::Dynamic, Vec3::new(1.0, 1.0, 0.0));
/// // Each hinge holds its wheel as body 2, about the gear's axis.
/// let hinge1 = app
///     .world_mut()
///     .spawn(HingeJoint::new(frame, wheel1, HingeConstraintSettings::new(RVec3::new(-1.0, 1.0, 0.0), z, x)))
///     .id();
/// let hinge2 = app
///     .world_mut()
///     .spawn(HingeJoint::new(frame, wheel2, HingeConstraintSettings::new(RVec3::new(1.0, 1.0, 0.0), z, x)))
///     .id();
/// let gear = GearJoint::new(wheel1, wheel2, hinge1, hinge2, GearConstraintSettings::new(z, z, 2.0));
/// let joint = app.world_mut().spawn(gear).id();
#[doc = example_check!()]
///
#[doc = joint_rules!()]
#[derive(Component, Clone, Debug, PartialEq)]
#[require(SpawnOrder)]
#[component(on_add = joint_added, on_remove = joint_removed)]
pub struct GearJoint {
    /// Body 1, the first gear wheel: a dynamic body.
    pub body1: Entity,
    /// Body 2, the second gear wheel: a dynamic body.
    pub body2: Entity,
    /// The entity of the [`HingeJoint`] that holds `body1` as its body 2.
    pub hinge1: Entity,
    /// The entity of the [`HingeJoint`] that holds `body2` as its body 2.
    pub hinge2: Entity,
    /// The native settings, read at creation; their references are replaced by the plugin.
    pub settings: GearConstraintSettings,
}

impl GearJoint {
    /// A gear between the wheels `body1` and `body2`, held by the hinges of `hinge1` and `hinge2`.
    pub fn new(
        body1: Entity,
        body2: Entity,
        hinge1: Entity,
        hinge2: Entity,
        settings: GearConstraintSettings,
    ) -> Self {
        Self {
            body1,
            body2,
            hinge1,
            hinge2,
            settings,
        }
    }
}

/// A rack and pinion coupling a hinge and a slider: the slide of body 2 (the rack) follows the
/// rotation of body 1 (the pinion) at the settings' ratio, in radians per metre.
///
/// `hinge` is an entity with a [`HingeJoint`] that has the pinion as its body 2, and `slider` an
/// entity with a [`SliderJoint`] that has the rack as its body 2, each with its axis in the
/// direction of the coupling's axis for that body. Both bodies must be dynamic
/// ([`ConstraintError::NotDynamic`](oxijolt::ConstraintError::NotDynamic) otherwise). The plugin sets
/// the native references from these entities and overwrites any references already in `settings`.
/// The coupling is created after its references and removed before them: removing the hinge, the
/// slider or one of their bodies removes it and orphans it.
///
/// ```
#[doc = example_setup!()]
/// use oxijolt_bevy::{HingeJoint, RackAndPinionJoint, SliderJoint};
/// use oxijolt_bevy::oxijolt::{
///     HingeConstraintSettings, RVec3, RackAndPinionConstraintSettings, SliderConstraintSettings,
///     Vec3 as JoltVec3,
/// };
///
/// let (x, y, z) = (
///     JoltVec3::new(1.0, 0.0, 0.0),
///     JoltVec3::new(0.0, 1.0, 0.0),
///     JoltVec3::new(0.0, 0.0, 1.0),
/// );
/// let frame = body(RigidBody::Static, Vec3::new(0.0, 3.0, 0.0));
/// let pinion = body(RigidBody::Dynamic, Vec3::new(0.0, 1.5, 0.0));
/// let rack = body(RigidBody::Dynamic, Vec3::new(0.0, 0.5, 0.0));
/// // The hinge holds the pinion and the slider the rack, each as body 2.
/// let hinge = app
///     .world_mut()
///     .spawn(HingeJoint::new(frame, pinion, HingeConstraintSettings::new(RVec3::new(0.0, 1.5, 0.0), z, x)))
///     .id();
/// let slider = app
///     .world_mut()
///     .spawn(SliderJoint::new(frame, rack, SliderConstraintSettings::new(RVec3::new(0.0, 0.5, 0.0), x, y)))
///     .id();
/// let coupling = RackAndPinionJoint::new(
///     pinion,
///     rack,
///     hinge,
///     slider,
///     RackAndPinionConstraintSettings::new(z, x, 4.0),
/// );
/// let joint = app.world_mut().spawn(coupling).id();
#[doc = example_check!()]
///
#[doc = joint_rules!()]
#[derive(Component, Clone, Debug, PartialEq)]
#[require(SpawnOrder)]
#[component(on_add = joint_added, on_remove = joint_removed)]
pub struct RackAndPinionJoint {
    /// Body 1, the pinion: a dynamic body.
    pub body1: Entity,
    /// Body 2, the rack: a dynamic body.
    pub body2: Entity,
    /// The entity of the [`HingeJoint`] that holds the pinion as its body 2.
    pub hinge: Entity,
    /// The entity of the [`SliderJoint`] that holds the rack as its body 2.
    pub slider: Entity,
    /// The native settings, read at creation; their references are replaced by the plugin.
    pub settings: RackAndPinionConstraintSettings,
}

impl RackAndPinionJoint {
    /// A rack and pinion between the pinion `body1` and the rack `body2`, held by the hinge of
    /// `hinge` and the slider of `slider`.
    pub fn new(
        body1: Entity,
        body2: Entity,
        hinge: Entity,
        slider: Entity,
        settings: RackAndPinionConstraintSettings,
    ) -> Self {
        Self {
            body1,
            body2,
            hinge,
            slider,
            settings,
        }
    }
}

/// Disables the joint of this entity, a live toggle.
///
/// - On an entity whose native joint is live, inserting it disables the native constraint at the
///   next fixed tick's [`Prepare`](crate::PhysicsSystems::Prepare) (on every fixed tick, also one
///   that does not step), and removing it enables the constraint again. Both changes wake the
///   joint's bodies that can move. A disabled constraint is not solved and keeps its last readouts
///   in [`JointImpulses`](crate::JointImpulses).
/// - On an entity without a native joint (never created, failed, or orphaned) it holds back the
///   creation; removing it allows a new creation attempt.
/// - The plugin inserts it on an orphaned joint ([`JointOrphaned`](crate::JointOrphaned)), so the
///   orphan is not recreated against whatever its entities hold next.
/// - The break pass inserts it on a joint that broke ([`JointBroken`](crate::JointBroken)); the
///   native joint is already disabled then, and removing the marker enables it again.
///
/// Toggling it is not an edit of the joint's settings and is not reported. Changes are applied in
/// ascending native constraint id order, never in entity order.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::JointDisabled;
///
/// let mut world = World::new();
/// let joint = world.spawn(JointDisabled).id();
/// world.entity_mut(joint).remove::<JointDisabled>();
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Eq)]
#[component(storage = "SparseSet")]
pub struct JointDisabled;

/// The authoring component of one joint, kept as the value its native joint was created from.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum JointAuthoring {
    Fixed(FixedJoint),
    Point(PointJoint),
    Hinge(HingeJoint),
    Slider(SliderJoint),
    Distance(DistanceJoint),
    SixDof(Box<SixDofJoint>),
    Pulley(PulleyJoint),
    Gear(GearJoint),
    RackAndPinion(RackAndPinionJoint),
}

impl JointAuthoring {
    /// The native kind this component creates.
    pub(crate) fn kind(&self) -> ConstraintType {
        match self {
            Self::Fixed(_) => ConstraintType::Fixed,
            Self::Point(_) => ConstraintType::Point,
            Self::Hinge(_) => ConstraintType::Hinge,
            Self::Slider(_) => ConstraintType::Slider,
            Self::Distance(_) => ConstraintType::Distance,
            Self::SixDof(_) => ConstraintType::SixDof,
            Self::Pulley(_) => ConstraintType::Pulley,
            Self::Gear(_) => ConstraintType::Gear,
            Self::RackAndPinion(_) => ConstraintType::RackAndPinion,
        }
    }

    /// Whether `other` holds the same value, for the live-edit cache. Float `==` alone never
    /// matches a NaN with itself, so the same NaN-holding value written again would read as a new
    /// edit; the `Debug` form (every field, floats in round-trip form, every NaN as `NaN`) treats
    /// it as unchanged and still tells every other float apart.
    pub(crate) fn same_value(&self, other: &Self) -> bool {
        self == other || format!("{self:?}") == format!("{other:?}")
    }

    /// The two body entities.
    pub(crate) fn bodies(&self) -> [Entity; 2] {
        match self {
            Self::Fixed(j) => [j.body1, j.body2],
            Self::Point(j) => [j.body1, j.body2],
            Self::Hinge(j) => [j.body1, j.body2],
            Self::Slider(j) => [j.body1, j.body2],
            Self::Distance(j) => [j.body1, j.body2],
            Self::SixDof(j) => [j.body1, j.body2],
            Self::Pulley(j) => [j.body1, j.body2],
            Self::Gear(j) => [j.body1, j.body2],
            Self::RackAndPinion(j) => [j.body1, j.body2],
        }
    }

    /// The entities of the joints a coupling references; `None` for the other kinds.
    pub(crate) fn references(&self) -> [Option<Entity>; 2] {
        match self {
            Self::Gear(j) => [Some(j.hinge1), Some(j.hinge2)],
            Self::RackAndPinion(j) => [Some(j.hinge), Some(j.slider)],
            _ => [None, None],
        }
    }

    /// The engine's description of the joint, references as owner keys.
    pub(crate) fn desc(&self) -> JointDesc {
        match self {
            Self::Fixed(j) => JointDesc::Fixed(j.settings.clone()),
            Self::Point(j) => JointDesc::Point(j.settings.clone()),
            Self::Hinge(j) => JointDesc::Hinge(j.settings.clone()),
            Self::Slider(j) => JointDesc::Slider(j.settings.clone()),
            Self::Distance(j) => JointDesc::Distance(j.settings.clone()),
            Self::SixDof(j) => JointDesc::SixDof(Box::new(j.settings.clone())),
            Self::Pulley(j) => JointDesc::Pulley(j.settings.clone()),
            Self::Gear(j) => JointDesc::Gear {
                settings: j.settings.clone(),
                hinges: [j.hinge1.to_bits(), j.hinge2.to_bits()],
            },
            Self::RackAndPinion(j) => JointDesc::RackAndPinion {
                settings: j.settings.clone(),
                hinge: j.hinge.to_bits(),
                slider: j.slider.to_bits(),
            },
        }
    }
}
