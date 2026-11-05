//! Queued creation requests.

use std::sync::Arc;

use oxijolt::{
    BodySettings, DistanceConstraintSettings, FixedConstraintSettings, GearConstraintSettings,
    HingeConstraintSettings, PointConstraintSettings, PulleyConstraintSettings,
    RackAndPinionConstraintSettings, Shape, SixDofConstraintSettings, SliderConstraintSettings,
};

use super::compounds::CompoundRevision;
use super::order::{OrderKey, SpawnSeq};

/// A body waiting for creation at the next prepare.
///
/// `spawn` is unique per engine. That is a precondition the caller's counter supplies; the engine
/// does not check it (with equal `(key, spawn)` the stable sort keeps arrival order). The body's
/// `user_data` is overwritten with `owner` at creation. A compound body carries its first revision
/// in `compound`, whose shape is `shape`. `settings.activation` is not used: the batch is added
/// with `Activation::Activate` (a static body is not woken).
#[derive(Debug)]
pub(crate) struct BodyRequest {
    /// The owner key the body is recorded under.
    pub(crate) owner: u64,
    /// The creation order key.
    pub(crate) key: OrderKey,
    /// The spawn sequence, the tie-break within equal keys.
    pub(crate) spawn: SpawnSeq,
    /// The collision shape.
    pub(crate) shape: Arc<Shape>,
    /// The native creation settings.
    pub(crate) settings: BodySettings,
    /// The first compound revision of a compound body; `None` for a leaf body.
    pub(crate) compound: Option<Arc<CompoundRevision>>,
}

/// The kinds of joint the engine creates.
///
/// Reference fields are owner keys, resolved to native ids at prepare. The engine calls
/// `.constraints(..)` itself and overwrites any references already in `settings`, so its
/// reverse-reference table always equals what native got. This is a closed set on purpose: a generic
/// settings path could create a coupling whose references the table never sees.
#[derive(Clone, Debug)]
pub(crate) enum JointDesc {
    /// A fixed (weld) constraint.
    Fixed(FixedConstraintSettings),
    /// A point (ball) constraint.
    Point(PointConstraintSettings),
    /// A distance constraint.
    Distance(DistanceConstraintSettings),
    /// A hinge.
    Hinge(HingeConstraintSettings),
    /// A slider.
    Slider(SliderConstraintSettings),
    /// A six-DOF constraint.
    SixDof(Box<SixDofConstraintSettings>),
    /// A pulley. It references no constraint, so it is not a coupling.
    Pulley(PulleyConstraintSettings),
    /// A gear coupling two hinges.
    Gear {
        /// The native settings, without references.
        settings: GearConstraintSettings,
        /// The owner keys of the two hinges.
        hinges: [u64; 2],
    },
    /// A rack and pinion coupling a hinge and a slider.
    RackAndPinion {
        /// The native settings, without references.
        settings: RackAndPinionConstraintSettings,
        /// The owner key of the hinge.
        hinge: u64,
        /// The owner key of the slider.
        slider: u64,
    },
}

impl JointDesc {
    /// Whether this joint references other joints (gear, rack and pinion), so it is created after
    /// them and removed before them. A pulley references none and is not a coupling.
    pub(crate) fn is_coupling(&self) -> bool {
        matches!(self, Self::Gear { .. } | Self::RackAndPinion { .. })
    }
}

/// A joint waiting for creation at the next prepare.
///
/// `spawn` is unique per engine, as for [`BodyRequest`]; the engine does not check it.
#[derive(Clone, Debug)]
pub(crate) struct JointRequest {
    /// The owner key the joint is recorded under.
    pub(crate) owner: u64,
    /// The creation order key.
    pub(crate) key: OrderKey,
    /// The spawn sequence, the tie-break within equal keys.
    pub(crate) spawn: SpawnSeq,
    /// The owner keys of the two bodies, resolved to live bodies at prepare.
    pub(crate) bodies: [u64; 2],
    /// The joint kind and its settings.
    pub(crate) desc: JointDesc,
}
