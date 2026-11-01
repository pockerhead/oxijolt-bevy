//! The owner of the `PhysicsWorld`.

use std::collections::BTreeSet;

use oxijolt::{AnyConstraintId, BodyId, PhysicsWorld};

use super::request::{BodyRequest, JointRequest};
use super::table::{BodyTable, ConstraintTable};

/// Holds the one `PhysicsWorld` of an app. Every native object the plugin creates goes through it.
///
/// Native objects are created and removed only in [`prepare`](Engine::prepare); the queue methods
/// only record what the next prepare does.
#[derive(Debug)]
pub(crate) struct Engine {
    /// The native world.
    pub(super) world: PhysicsWorld,
    /// The records of owned bodies.
    pub(super) bodies: BodyTable,
    /// The records of owned constraints and their reverse references.
    pub(super) joints: ConstraintTable,
    /// Bodies waiting for creation, in arrival order.
    pub(super) body_queue: Vec<BodyRequest>,
    /// Joints waiting for creation, in arrival order.
    pub(super) joint_queue: Vec<JointRequest>,
    /// Every body waiting for native removal. A failed one stays here and is retried at every
    /// prepare.
    pub(super) body_removals: BTreeSet<BodyId>,
    /// Every joint waiting for native removal, requested or pulled in by the removal closure. A
    /// failed one stays here and is retried at every prepare.
    pub(super) joint_removals: BTreeSet<AnyConstraintId>,
}

impl Engine {
    /// Takes ownership of an already created world.
    pub(crate) fn new(world: PhysicsWorld) -> Self {
        Self {
            world,
            bodies: BodyTable::default(),
            joints: ConstraintTable::default(),
            body_queue: Vec::new(),
            joint_queue: Vec::new(),
            body_removals: BTreeSet::new(),
            joint_removals: BTreeSet::new(),
        }
    }

    /// Shared access to the owned world.
    pub(crate) fn world(&self) -> &PhysicsWorld {
        &self.world
    }

    /// Mutable access to the world, test-only: fixtures use it to add or remove native objects
    /// behind the engine's back for failure and diagnostic cases.
    #[cfg(test)]
    pub(crate) fn world_mut(&mut self) -> &mut PhysicsWorld {
        &mut self.world
    }
}

#[cfg(test)]
mod tests {
    use oxijolt::{PhysicsWorld, Vec3, WorldError, WorldSettings};

    use super::Engine;

    #[test]
    fn engine_owns_the_configured_world() -> Result<(), WorldError> {
        let gravity = Vec3::new(0.5, -7.25, 0.125);
        let world = PhysicsWorld::new(WorldSettings::default().gravity(gravity))?;
        let engine = Engine::new(world);

        let actual = engine.world().gravity();
        assert_eq!(actual.x.to_bits(), gravity.x.to_bits());
        assert_eq!(actual.y.to_bits(), gravity.y.to_bits());
        assert_eq!(actual.z.to_bits(), gravity.z.to_bits());
        assert_eq!(engine.world().body_count(), 0);
        Ok(())
    }
}
