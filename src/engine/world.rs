//! The owner of the `PhysicsWorld`.

use oxijolt::PhysicsWorld;

/// Holds the one `PhysicsWorld` of an app. Every native object the plugin creates goes through it.
#[derive(Debug)]
pub(crate) struct Engine {
    world: PhysicsWorld,
}

impl Engine {
    /// Takes ownership of an already created world.
    pub(crate) fn new(world: PhysicsWorld) -> Self {
        Self { world }
    }

    /// Shared access to the owned world.
    pub(crate) fn world(&self) -> &PhysicsWorld {
        &self.world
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
