//! The resource that holds the physics world.

use std::ops::Deref;

use bevy::ecs::resource::Resource;
use oxijolt::PhysicsWorld;

use crate::engine::Engine;

/// The physics world of the app, inserted by [`JoltPlugin`](crate::JoltPlugin) when it is built.
///
/// The plugin is the only owner of the world and of every native object in it. This resource gives
/// shared access only: it dereferences to `&`[`PhysicsWorld`], so any read-only oxijolt call (queries,
/// body state, gravity, counts) is available, while creating, removing or editing native objects stays
/// with the plugin. There is no mutable access.
///
/// Units and frame are oxijolt's, which equal Bevy's: meters, seconds and radians in a Y-up,
/// right-handed frame, with no axis conversion.
///
/// Native state can briefly differ from the ECS: a native query may still see an object whose owning
/// entity was removed earlier in the same frame, until the plugin removes the native object.
#[derive(Resource, Debug)]
pub struct JoltWorld {
    engine: Engine,
}

impl JoltWorld {
    pub(crate) fn new(engine: Engine) -> Self {
        Self { engine }
    }
}

impl Deref for JoltWorld {
    type Target = PhysicsWorld;

    fn deref(&self) -> &PhysicsWorld {
        self.engine.world()
    }
}
