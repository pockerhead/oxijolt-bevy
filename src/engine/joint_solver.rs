//! Per-joint solver values: priority and the velocity and position step overrides.

use oxijolt::{
    AnyConstraintId, ConstraintError, ConstraintKind, ConstraintType, DistanceConstraint,
    FixedConstraint, GearConstraint, HingeConstraint, PhysicsWorld, PointConstraint,
    PulleyConstraint, RackAndPinionConstraint, SixDofConstraint, SliderConstraint,
};

use super::world::Engine;

/// The solver values of one native joint. Jolt keeps both step overrides in 8 bits, so `u8` holds
/// every value it accepts; 0 means the world's step count.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct SolverValues {
    pub(crate) priority: u32,
    pub(crate) velocity: u8,
    pub(crate) position: u8,
}

/// Calls `$body` with `$k` bound to the constraint kind of `$kind`; `$other` for kinds the engine
/// does not create.
macro_rules! dispatch {
    ($kind:expr, $k:ident => $body:expr, _ => $other:expr) => {
        match $kind {
            ConstraintType::Fixed => {
                type $k = FixedConstraint;
                $body
            }
            ConstraintType::Point => {
                type $k = PointConstraint;
                $body
            }
            ConstraintType::Distance => {
                type $k = DistanceConstraint;
                $body
            }
            ConstraintType::Hinge => {
                type $k = HingeConstraint;
                $body
            }
            ConstraintType::Slider => {
                type $k = SliderConstraint;
                $body
            }
            ConstraintType::SixDof => {
                type $k = SixDofConstraint;
                $body
            }
            ConstraintType::Gear => {
                type $k = GearConstraint;
                $body
            }
            ConstraintType::RackAndPinion => {
                type $k = RackAndPinionConstraint;
                $body
            }
            ConstraintType::Pulley => {
                type $k = PulleyConstraint;
                $body
            }
            // The engine creates only the nine kinds above.
            _ => $other,
        }
    };
}

/// A native step override as `u8`; Jolt never holds more than 255.
fn steps(value: u32) -> u8 {
    u8::try_from(value).unwrap_or(u8::MAX)
}

/// The solver values of `id` as a constraint of kind `K`.
fn read<K: ConstraintKind>(world: &PhysicsWorld, id: AnyConstraintId) -> Option<SolverValues> {
    let constraint = world.constraint(id.downcast::<K>()?).ok()?;
    Some(SolverValues {
        priority: constraint.constraint_priority(),
        velocity: steps(constraint.velocity_steps_override()),
        position: steps(constraint.position_steps_override()),
    })
}

/// Writes the values of `wanted` that differ from the native ones (priority, velocity, position)
/// and returns the native values afterwards. Each write wakes the joint's bodies that can move.
fn write<K: ConstraintKind>(
    world: &mut PhysicsWorld,
    id: AnyConstraintId,
    wanted: SolverValues,
) -> Result<SolverValues, ConstraintError> {
    let typed = id.downcast::<K>().ok_or(ConstraintError::NotFound(id))?;
    let mut constraint = world.constraint_mut(typed)?;
    if constraint.constraint_priority() != wanted.priority {
        constraint.set_constraint_priority(wanted.priority);
    }
    if constraint.velocity_steps_override() != u32::from(wanted.velocity) {
        constraint.set_velocity_steps_override(u32::from(wanted.velocity))?;
    }
    if constraint.position_steps_override() != u32::from(wanted.position) {
        constraint.set_position_steps_override(u32::from(wanted.position))?;
    }
    Ok(SolverValues {
        priority: constraint.constraint_priority(),
        velocity: steps(constraint.velocity_steps_override()),
        position: steps(constraint.position_steps_override()),
    })
}

impl Engine {
    /// The native solver values of a live owned joint. Pending, stale and foreign ids give `None`.
    pub(crate) fn solver_values(&self, id: AnyConstraintId) -> Option<SolverValues> {
        self.joints.owner_of(id)?;
        let world = &self.world;
        dispatch!(id.kind(), K => read::<K>(world, id), _ => None)
    }

    /// Applies the wanted solver values to live owned joints, ascending by raw id whatever the
    /// order of `changes`; ids without a live record are skipped. Only the values that differ from
    /// the native ones are written, so an equal value wakes nothing. Returns, per applied joint,
    /// the native values afterwards.
    ///
    /// # Errors
    ///
    /// Per joint, the [`ConstraintError`] of the native lookup; the native values are then
    /// unchanged. A step override cannot be rejected: `u8` never exceeds Jolt's limit of 255.
    pub(crate) fn apply_solver(
        &mut self,
        mut changes: Vec<(AnyConstraintId, SolverValues)>,
    ) -> Vec<(AnyConstraintId, Result<SolverValues, ConstraintError>)> {
        changes.sort_by_key(|(id, _)| id.to_raw());
        changes
            .into_iter()
            .filter(|&(id, _)| self.joints.owner_of(id).is_some())
            .map(|(id, wanted)| {
                let world = &mut self.world;
                let result = dispatch!(
                    id.kind(),
                    K => write::<K>(world, id, wanted),
                    _ => Err(ConstraintError::NotFound(id))
                );
                (id, result)
            })
            .collect()
    }
}
