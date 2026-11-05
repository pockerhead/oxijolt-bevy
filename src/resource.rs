//! The resource that holds the physics world.

use std::ops::Deref;

use bevy::ecs::resource::Resource;
use oxijolt::PhysicsWorld;

use crate::engine::Engine;
use crate::systems::prepare_budget::BudgetWorld;
use crate::systems::prepare_hulls::HullWorld;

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
///
/// A despawned body, or one whose entity lost its `RigidBody`, stays native until the next executed
/// [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare) and is visible only through this
/// read-only hatch: [`JoltEntities`](crate::JoltEntities) already maps it to `None`.
///
/// A body request deferred by the creation budget
/// ([`JoltSettings::with_creation_budget`](crate::JoltSettings::with_creation_budget)) is not
/// native yet: no query of this world sees it until a later `Prepare` creates it.
#[derive(Resource, Debug)]
pub struct JoltWorld {
    engine: Engine,
    hulls: HullWorld,
    budget: BudgetWorld,
}

impl JoltWorld {
    pub(crate) fn new(engine: Engine) -> Self {
        Self {
            engine,
            hulls: HullWorld::default(),
            budget: BudgetWorld::default(),
        }
    }

    /// The leaf body requests the creation budget deferred.
    pub(crate) fn budget(&self) -> &BudgetWorld {
        &self.budget
    }

    /// Mutable access to the deferred requests, for `Prepare`.
    pub(crate) fn budget_mut(&mut self) -> &mut BudgetWorld {
        &mut self.budget
    }

    /// Which convex hulls this world has waited for, and the body requests that wait.
    pub(crate) fn hulls(&self) -> &HullWorld {
        &self.hulls
    }

    /// Mutable access to the hull state, for `Prepare`.
    pub(crate) fn hulls_mut(&mut self) -> &mut HullWorld {
        &mut self.hulls
    }

    /// The engine that owns the world.
    pub(crate) fn engine(&self) -> &Engine {
        &self.engine
    }

    /// Mutable access to the engine, for the plugin's own systems and hooks.
    pub(crate) fn engine_mut(&mut self) -> &mut Engine {
        &mut self.engine
    }
}

impl Deref for JoltWorld {
    type Target = PhysicsWorld;

    fn deref(&self) -> &PhysicsWorld {
        self.engine.world()
    }
}
