//! Breakable fixed joints: the opt-in component, its validation error and its messages.

use std::error::Error;
use std::fmt;

use bevy::ecs::component::Component;
use bevy::ecs::entity::Entity;
use bevy::ecs::message::Message;
use oxijolt::ConstraintType;

use crate::engine::Limits;

/// Makes the [`FixedJoint`](crate::FixedJoint) on the same entity break under load.
///
/// # Force and torque
///
/// Jolt reports the impulse of the last collision step a constraint was solved in. The break pass
/// turns it into a force in N and a torque in N·m by dividing the length of each impulse vector
/// (`total_lambda_position`, `total_lambda_rotation`) by the collision step `dt / substeps`, where
/// `dt` is `Time<Fixed>::timestep()` and `substeps` is
/// [`JoltSettings::substeps`](crate::JoltSettings::substeps); this holds for any substep count.
/// A sample is over the limit when `force > max_force` or `torque > max_torque` (strict).
/// `f32::INFINITY` turns an axis off.
///
/// # Validation
///
/// Each limit must be finite and greater than 0, or `f32::INFINITY`; `confirm_steps` must be at
/// least 1. The value is checked when [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare)
/// first sees it, not at spawn: an invalid value is reported once per distinct value as a
/// [`BreakableJointRejected`] message (the first failing field, in the order `max_force`,
/// `max_torque`, `confirm_steps`) and the joint never breaks until the value is corrected.
///
/// # Scope
///
/// Fixed joints only. On an entity with another joint kind it is reported once per distinct value
/// and kind as an [`UnsupportedBreakable`] message; that joint stays live and enabled. Without any
/// joint kind, or before the native joint exists, it waits silently.
///
/// # Evaluated joints
///
/// A step evaluates a breakable joint if one of its bodies was active immediately before the native
/// step (after `Prepare` and [`SyncToPhysics`](crate::PhysicsSystems::SyncToPhysics), so creation,
/// teleports, impulses and other plugin wakes count), or if the step put one of its bodies to sleep.
/// A sleeping joint keeps an old readout and is not evaluated. A joint whose bodies a collision
/// woke inside the step is not evaluated either, and its count is not touched: its readout may be
/// stale. It is evaluated on the next step, so a break after such a wake comes at most one step
/// later. Disabled joints ([`JointDisabled`](crate::JointDisabled)) are skipped.
///
/// With a collision step of 0.5 s or longer, a body woken inside a step can also fall asleep in
/// it, and its stale sample is then evaluated; such steps are not a supported configuration for
/// destruction.
///
/// # Confirmation
///
/// Each joint keeps `(count, last_step)`. An over-limit sample adds one to the count if the
/// previous evaluated sample was from the previous executed step; otherwise the count restarts at
/// one. An under-limit sample, disabling the joint, or a changed value resets it; inserting an
/// equal value again (bit for bit) keeps it. A new native joint (recreated, or its kind removed
/// and added again) starts at 0. The joint is a candidate once the count reaches `confirm_steps`.
///
/// # Breaking
///
/// Candidates are ranked by `max(force / max_force, torque / max_torque)`, highest first, ties by
/// ascending native constraint id; at most
/// [`JoltSettings::max_breaks_per_step`](crate::JoltSettings::max_breaks_per_step) break per step.
/// A candidate left out stays a candidate only if its next sample is over the limit again. Each
/// broken joint is disabled natively, gets [`JointDisabled`](crate::JointDisabled) and one
/// [`JointBroken`] message. The joint is not removed: that is the caller's choice. Removing
/// `JointDisabled` enables it again with a fresh count.
///
/// # Determinism
///
/// Evaluation runs in ascending native constraint id and never depends on entity order, so the
/// same inputs break the same joints in the same order for any worker count.
///
/// The pass runs in [`PhysicsSystems::Breakables`](crate::PhysicsSystems::Breakables) with the
/// registry as this tick's `Prepare` saw it: removing the component between `Prepare` and the pass
/// takes effect at the next tick.
///
/// ```
/// use oxijolt_bevy::BreakableJoint;
///
/// // Breaks after three consecutive steps above 2 kN; torque never breaks it.
/// let weld = BreakableJoint {
///     max_force: 2_000.0,
///     max_torque: f32::INFINITY,
///     confirm_steps: 3,
/// };
/// assert_eq!(weld.confirm_steps, 3);
/// ```
#[derive(Component, Clone, Copy, Debug, PartialEq)]
pub struct BreakableJoint {
    /// The force limit in N; `f32::INFINITY` for none.
    pub max_force: f32,
    /// The torque limit in N·m; `f32::INFINITY` for none.
    pub max_torque: f32,
    /// Consecutive over-limit steps before the joint breaks, at least 1.
    pub confirm_steps: u16,
}

impl BreakableJoint {
    /// The first invalid field, in the order `max_force`, `max_torque`, `confirm_steps`.
    pub(crate) fn validate(&self) -> Result<(), BreakableJointError> {
        if !valid_limit(self.max_force) {
            return Err(BreakableJointError::MaxForce(self.max_force));
        }
        if !valid_limit(self.max_torque) {
            return Err(BreakableJointError::MaxTorque(self.max_torque));
        }
        if self.confirm_steps == 0 {
            return Err(BreakableJointError::ConfirmSteps);
        }
        Ok(())
    }

    /// Bit equality, so an unchanged NaN reads as unchanged.
    pub(crate) fn same_bits(&self, other: &Self) -> bool {
        self.max_force.to_bits() == other.max_force.to_bits()
            && self.max_torque.to_bits() == other.max_torque.to_bits()
            && self.confirm_steps == other.confirm_steps
    }

    /// The engine's limits of a valid value.
    pub(crate) fn limits(&self) -> Limits {
        Limits {
            max_force: self.max_force,
            max_torque: self.max_torque,
            confirm_steps: self.confirm_steps,
        }
    }
}

/// Finite and greater than 0, or positive infinity.
fn valid_limit(value: f32) -> bool {
    value == f32::INFINITY || (value.is_finite() && value > 0.0)
}

/// Why a [`BreakableJoint`] value was rejected.
///
/// ```
/// use oxijolt_bevy::BreakableJointError;
///
/// let error = BreakableJointError::ConfirmSteps;
/// assert_eq!(error.to_string(), "confirm_steps must be at least 1");
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum BreakableJointError {
    /// `max_force` (N) is NaN, zero, negative or negative infinity.
    MaxForce(f32),
    /// `max_torque` (N·m) is NaN, zero, negative or negative infinity.
    MaxTorque(f32),
    /// `confirm_steps` is 0.
    ConfirmSteps,
}

impl fmt::Display for BreakableJointError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MaxForce(value) => write!(
                f,
                "max_force {value} N must be finite and greater than 0, or infinity"
            ),
            Self::MaxTorque(value) => write!(
                f,
                "max_torque {value} N·m must be finite and greater than 0, or infinity"
            ),
            Self::ConfirmSteps => write!(f, "confirm_steps must be at least 1"),
        }
    }
}

impl Error for BreakableJointError {}

/// A [`BreakableJoint`] sits on an entity whose joint kind cannot break: only fixed joints can.
/// Written in [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare), once per distinct
/// `BreakableJoint` value and kind. The joint stays live and enabled.
#[derive(Message, Clone, Debug, PartialEq)]
pub struct UnsupportedBreakable {
    /// The joint entity.
    pub entity: Entity,
    /// The joint kind on the entity.
    pub kind: ConstraintType,
}

/// A [`BreakableJoint`] value is invalid; the joint does not break until it is corrected. Written
/// in [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare), once per distinct value.
#[derive(Message, Clone, Debug, PartialEq)]
pub struct BreakableJointRejected {
    /// The joint entity.
    pub entity: Entity,
    /// The first invalid field.
    pub error: BreakableJointError,
}

/// A breakable joint broke: it was disabled natively and gets
/// [`JointDisabled`](crate::JointDisabled).
///
/// Written in [`PhysicsSystems::Breakables`](crate::PhysicsSystems::Breakables) in selection order
/// (highest severity first); read it after that set. The `JointDisabled` marker is inserted by a
/// deferred command and is present by the next `Prepare`.
#[derive(Message, Clone, Debug, PartialEq)]
pub struct JointBroken {
    /// The joint entity.
    pub joint: Entity,
    /// The entities of body 1 and body 2.
    pub bodies: [Entity; 2],
    /// The force of the breaking sample in N.
    pub force: f32,
    /// The torque of the breaking sample in N·m.
    pub torque: f32,
    /// The [`PhysicsStep`](crate::PhysicsStep) of the breaking sample.
    pub step: u64,
}
