//! The read-only map between native bodies and entities.

use bevy::ecs::entity::Entity;
use bevy::ecs::system::{Query, Res, SystemParam};
use oxijolt::BodyId;

use crate::ownership::BodyHandle;
use crate::resource::JoltWorld;

/// Maps native bodies to their entities and back, for ids that come from queries, events or the
/// [`JoltWorld`] hatch.
///
/// Only live bodies map. A body whose entity was despawned or lost its `RigidBody` maps to `None` at
/// once, although it stays native (and visible through [`JoltWorld`]) until the next executed
/// [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare). An id with a stale sequence (its
/// index was reused), an id from another world and a dead entity also give `None`. Both lookups are
/// O(1) and take no native lock.
///
/// ```
/// use bevy::prelude::*;
/// use bevy::ecs::system::RunSystemOnce;
/// use oxijolt_bevy::{Collider, JoltEntities, JoltPlugin, JoltSettings, RigidBody};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
///     .insert_resource(bevy::time::TimeUpdateStrategy::FixedTimesteps(1));
/// let ball = app
///     .world_mut()
///     .spawn((RigidBody::Dynamic, Collider::sphere(0.5)?))
///     .id();
/// app.update(); // the first update only starts the clock
/// app.update(); // one fixed tick: the body is created
///
/// let mapped = app.world_mut().run_system_once(move |bodies: JoltEntities| {
///     bodies.body_of(ball).and_then(|id| bodies.entity_of(id))
/// })
/// .map_err(|err| err.to_string())?;
/// assert_eq!(mapped, Some(ball));
/// # Ok(())
/// # }
/// ```
#[derive(SystemParam)]
pub struct JoltEntities<'w, 's> {
    world: Res<'w, JoltWorld>,
    handles: Query<'w, 's, &'static BodyHandle>,
}

impl JoltEntities<'_, '_> {
    /// The entity that owns the live body `id`, or `None` (pending removal, stale, foreign or never
    /// created).
    pub fn entity_of(&self, id: BodyId) -> Option<Entity> {
        let owner = self.world.engine().owner_of_body(id)?;
        let entity = Entity::try_from_bits(owner)?;
        let handle = self.handles.get(entity).ok()?;
        (handle.0 == id).then_some(entity)
    }

    /// The live body of `entity`, or `None` (no body yet, removal pending, or a dead entity).
    pub fn body_of(&self, entity: Entity) -> Option<BodyId> {
        let id = self.handles.get(entity).ok()?.0;
        (self.world.engine().owner_of_body(id) == Some(entity.to_bits())).then_some(id)
    }
}
