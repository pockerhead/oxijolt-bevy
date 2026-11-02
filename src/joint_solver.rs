//! Per-joint solver overrides: priority and velocity and position step counts.

use bevy::ecs::component::Component;

/// Solver overrides for the joint on the same entity, any of the nine joint kinds.
///
/// Each `Some` field replaces the native joint's value; `None` keeps the value the native joint had
/// after creation (its settings' own `constraint_priority`, `velocity_steps_override`,
/// `position_steps_override`). The values are applied at creation and live, to the same native
/// joint, at the next [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare). Setting a field
/// back to `None` or removing the component restores the creation value.
///
/// - `priority`: the order of the joint within its island; Jolt solves lower priorities first, so a
///   higher one is more likely to end satisfied. In an island of 128 or more constraints and
///   contacts Jolt keeps this order only among the constraints it solves in the same parallel
///   group.
/// - `velocity_steps_override`, `position_steps_override`: iterations for the joint's island; 0
///   means the world's count. Jolt solves the whole island with the largest count its active
///   joints ask for, so a higher count makes the whole island pay, and a lower one applies only when
///   nothing else in the island asks for more. Jolt keeps them in 8 bits, so every `u8` is valid.
///
/// Changes are applied in ascending native constraint id. Every applied change wakes the joint's
/// bodies that can move; a value equal to the native one is not written again and wakes nothing.
/// The values are not part of oxijolt's `WorldState`.
///
/// ```
/// use oxijolt_bevy::JointSolverOverrides;
///
/// // A load-bearing weld: solved last in its island, with more velocity iterations.
/// let overrides = JointSolverOverrides {
///     priority: Some(10),
///     velocity_steps_override: Some(20),
///     ..Default::default()
/// };
/// assert_eq!(overrides.position_steps_override, None);
/// ```
#[derive(Component, Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct JointSolverOverrides {
    /// The solver priority; `None` for the creation value.
    pub priority: Option<u32>,
    /// The velocity step override, 0 for the world's count; `None` for the creation value.
    pub velocity_steps_override: Option<u8>,
    /// The position step override, 0 for the world's count; `None` for the creation value.
    pub position_steps_override: Option<u8>,
}
