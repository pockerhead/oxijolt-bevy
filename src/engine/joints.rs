//! Joint records, the live enabled toggle and the impulse readouts of owned joints.

use oxijolt::{
    AnyConstraintId, ConstraintError, ConstraintKind, ConstraintType, DistanceConstraint,
    FixedConstraint, GearConstraint, HingeConstraint, PhysicsWorld, PointConstraint,
    PulleyConstraint, RackAndPinionConstraint, SixDofConstraint, SliderConstraint, Vec3,
};

use super::table::SlotState;
use super::world::Engine;

/// The raw `total_lambda*` readouts of one owned joint, one variant per kind the engine creates.
///
/// Each field is the native getter's value unchanged: the impulse of the last collision step the
/// constraint was solved in, N·s for linear parts and N·m·s for angular parts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum RawJointImpulse {
    /// A fixed constraint.
    Fixed {
        /// `total_lambda_position`.
        position: Vec3,
        /// `total_lambda_rotation`.
        rotation: Vec3,
    },
    /// A point constraint.
    Point {
        /// `total_lambda_position`.
        position: Vec3,
    },
    /// A distance constraint.
    Distance {
        /// `total_lambda_position`.
        position: f32,
    },
    /// A hinge.
    Hinge {
        /// `total_lambda_position`.
        position: Vec3,
        /// `total_lambda_rotation`.
        rotation: [f32; 2],
        /// `total_lambda_motor`.
        motor: f32,
        /// `total_lambda_rotation_limits`.
        rotation_limits: f32,
    },
    /// A slider.
    Slider {
        /// `total_lambda_position`.
        position: [f32; 2],
        /// `total_lambda_motor`.
        motor: f32,
        /// `total_lambda_position_limits`.
        position_limits: f32,
        /// `total_lambda_rotation`.
        rotation: Vec3,
    },
    /// A six-DOF constraint.
    SixDof {
        /// `total_lambda_position`.
        position: Vec3,
        /// `total_lambda_rotation`.
        rotation: Vec3,
        /// `total_lambda_motor_translation`.
        motor_translation: Vec3,
        /// `total_lambda_motor_rotation`.
        motor_rotation: Vec3,
    },
    /// A gear.
    Gear {
        /// `total_lambda`.
        lambda: f32,
    },
    /// A rack and pinion.
    RackAndPinion {
        /// `total_lambda`.
        lambda: f32,
    },
    /// A pulley.
    Pulley {
        /// `total_lambda_position`.
        position: f32,
    },
}

impl Engine {
    /// Every joint record as `(owner, id, live, requested)`, ascending by raw id. `live` is false
    /// while the joint waits for removal; `requested` is true when the joint itself was queued for
    /// removal, false when only the removal closure took it.
    pub(crate) fn joint_records(
        &self,
    ) -> impl Iterator<Item = (u64, AnyConstraintId, bool, bool)> + '_ {
        self.joints.iter().map(|slot| {
            let live = slot.state == SlotState::Live;
            (slot.owner, slot.id, live, slot.requested)
        })
    }

    /// The record of `id` in any state as `(owner, live, requested)`, if the full id matches.
    pub(crate) fn joint_record(&self, id: AnyConstraintId) -> Option<(u64, bool, bool)> {
        self.joints
            .get(id)
            .map(|slot| (slot.owner, slot.state == SlotState::Live, slot.requested))
    }

    /// Enables or disables live owned joints natively, ascending by raw id whatever the order of
    /// `changes`. Ids without a live record are skipped. Each native call wakes the joint's bodies
    /// that can move. A successful disable resets the joint's breakable confirmation. Returns the
    /// calls in the order they were applied.
    ///
    /// # Errors
    ///
    /// Per call, the [`ConstraintError`] of the native lookup when the record's constraint is not
    /// in the world; the native state is then unchanged.
    pub(crate) fn set_joints_enabled(
        &mut self,
        mut changes: Vec<(AnyConstraintId, bool)>,
    ) -> Vec<(AnyConstraintId, bool, Result<(), ConstraintError>)> {
        changes.sort_by_key(|(id, _)| id.to_raw());
        let applied: Vec<_> = changes
            .into_iter()
            .filter(|&(id, _)| self.joints.owner_of(id).is_some())
            .map(|(id, enabled)| (id, enabled, set_enabled(&mut self.world, id, enabled)))
            .collect();
        for (id, enabled, result) in &applied {
            if !enabled && result.is_ok() {
                self.reset_breakable(*id);
            }
        }
        applied
    }

    /// Whether a live owned joint is enabled natively. Pending, stale and foreign ids give `None`.
    pub(crate) fn is_joint_enabled(&self, id: AnyConstraintId) -> Option<bool> {
        self.joints.owner_of(id)?;
        let world = &self.world;
        match id.kind() {
            ConstraintType::Fixed => enabled::<FixedConstraint>(world, id),
            ConstraintType::Point => enabled::<PointConstraint>(world, id),
            ConstraintType::Distance => enabled::<DistanceConstraint>(world, id),
            ConstraintType::Hinge => enabled::<HingeConstraint>(world, id),
            ConstraintType::Slider => enabled::<SliderConstraint>(world, id),
            ConstraintType::SixDof => enabled::<SixDofConstraint>(world, id),
            ConstraintType::Gear => enabled::<GearConstraint>(world, id),
            ConstraintType::RackAndPinion => enabled::<RackAndPinionConstraint>(world, id),
            ConstraintType::Pulley => enabled::<PulleyConstraint>(world, id),
            // The engine creates only the nine kinds above.
            _ => None,
        }
    }

    /// The readouts of a live owned joint. Pending, stale and foreign ids give `None`.
    pub(crate) fn joint_impulse(&self, id: AnyConstraintId) -> Option<RawJointImpulse> {
        self.joints.owner_of(id)?;
        let world = &self.world;
        let impulse = match id.kind() {
            ConstraintType::Fixed => {
                let c = world.constraint(id.downcast::<FixedConstraint>()?).ok()?;
                RawJointImpulse::Fixed {
                    position: c.total_lambda_position(),
                    rotation: c.total_lambda_rotation(),
                }
            }
            ConstraintType::Point => {
                let c = world.constraint(id.downcast::<PointConstraint>()?).ok()?;
                RawJointImpulse::Point {
                    position: c.total_lambda_position(),
                }
            }
            ConstraintType::Distance => {
                let c = world
                    .constraint(id.downcast::<DistanceConstraint>()?)
                    .ok()?;
                RawJointImpulse::Distance {
                    position: c.total_lambda_position(),
                }
            }
            ConstraintType::Hinge => {
                let c = world.constraint(id.downcast::<HingeConstraint>()?).ok()?;
                RawJointImpulse::Hinge {
                    position: c.total_lambda_position(),
                    rotation: c.total_lambda_rotation(),
                    motor: c.total_lambda_motor(),
                    rotation_limits: c.total_lambda_rotation_limits(),
                }
            }
            ConstraintType::Slider => {
                let c = world.constraint(id.downcast::<SliderConstraint>()?).ok()?;
                RawJointImpulse::Slider {
                    position: c.total_lambda_position(),
                    motor: c.total_lambda_motor(),
                    position_limits: c.total_lambda_position_limits(),
                    rotation: c.total_lambda_rotation(),
                }
            }
            ConstraintType::SixDof => {
                let c = world.constraint(id.downcast::<SixDofConstraint>()?).ok()?;
                RawJointImpulse::SixDof {
                    position: c.total_lambda_position(),
                    rotation: c.total_lambda_rotation(),
                    motor_translation: c.total_lambda_motor_translation(),
                    motor_rotation: c.total_lambda_motor_rotation(),
                }
            }
            ConstraintType::Gear => {
                let c = world.constraint(id.downcast::<GearConstraint>()?).ok()?;
                RawJointImpulse::Gear {
                    lambda: c.total_lambda(),
                }
            }
            ConstraintType::RackAndPinion => {
                let c = world
                    .constraint(id.downcast::<RackAndPinionConstraint>()?)
                    .ok()?;
                RawJointImpulse::RackAndPinion {
                    lambda: c.total_lambda(),
                }
            }
            ConstraintType::Pulley => {
                let c = world.constraint(id.downcast::<PulleyConstraint>()?).ok()?;
                RawJointImpulse::Pulley {
                    position: c.total_lambda_position(),
                }
            }
            // The engine creates only the nine kinds above.
            _ => return None,
        };
        Some(impulse)
    }
}

/// Sets the enabled state of `id`, dispatched on its kind.
pub(super) fn set_enabled(
    world: &mut PhysicsWorld,
    id: AnyConstraintId,
    enabled: bool,
) -> Result<(), ConstraintError> {
    match id.kind() {
        ConstraintType::Fixed => set_enabled_as::<FixedConstraint>(world, id, enabled),
        ConstraintType::Point => set_enabled_as::<PointConstraint>(world, id, enabled),
        ConstraintType::Distance => set_enabled_as::<DistanceConstraint>(world, id, enabled),
        ConstraintType::Hinge => set_enabled_as::<HingeConstraint>(world, id, enabled),
        ConstraintType::Slider => set_enabled_as::<SliderConstraint>(world, id, enabled),
        ConstraintType::SixDof => set_enabled_as::<SixDofConstraint>(world, id, enabled),
        ConstraintType::Gear => set_enabled_as::<GearConstraint>(world, id, enabled),
        ConstraintType::RackAndPinion => {
            set_enabled_as::<RackAndPinionConstraint>(world, id, enabled)
        }
        ConstraintType::Pulley => set_enabled_as::<PulleyConstraint>(world, id, enabled),
        // The engine creates only the nine kinds above.
        _ => Err(ConstraintError::NotFound(id)),
    }
}

/// Sets the enabled state of `id` as a constraint of kind `K`.
fn set_enabled_as<K: ConstraintKind>(
    world: &mut PhysicsWorld,
    id: AnyConstraintId,
    enabled: bool,
) -> Result<(), ConstraintError> {
    let typed = id.downcast::<K>().ok_or(ConstraintError::NotFound(id))?;
    world.constraint_mut(typed)?.set_enabled(enabled);
    Ok(())
}

/// Whether `id`, a constraint of kind `K`, is enabled natively.
fn enabled<K: ConstraintKind>(world: &PhysicsWorld, id: AnyConstraintId) -> Option<bool> {
    let constraint = world.constraint(id.downcast::<K>()?).ok()?;
    Some(constraint.is_enabled())
}
