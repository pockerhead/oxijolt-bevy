//! The read-only map between native bodies and joints and their entities.

use bevy::ecs::entity::Entity;
use bevy::ecs::system::{Query, Res, SystemParam};
#[cfg(feature = "character")]
use oxijolt::CharacterId;
use oxijolt::{AnyConstraintId, BodyId, SubShapeId};

#[cfg(feature = "character")]
use crate::character::components::CharacterHandle;
use crate::joint_ownership::JointHandle;
use crate::ownership::BodyHandle;
use crate::resource::JoltWorld;

/// Maps native bodies and joints to their entities and back, for ids that come from queries, events
/// or the [`JoltWorld`] hatch.
///
/// Only live bodies and joints map. A body whose entity was despawned or lost its `RigidBody`, and a
/// joint whose entity was despawned or lost its joint component, map to `None` at once, although
/// they stay native (and visible through [`JoltWorld`]) until the next executed
/// [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare). So does a joint the removal of a
/// body or a referenced joint took along, while its own removal waits. An id with a stale sequence
/// (its index was reused), an id from another world, an id never created by the plugin and a dead
/// entity also give `None`. The lookups take no native lock.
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
    joints: Query<'w, 's, &'static JointHandle>,
    characters: CharacterHandles<'w, 's>,
}

/// The character handles, with the `character` feature.
#[cfg(feature = "character")]
type CharacterHandles<'w, 's> = Query<'w, 's, &'static CharacterHandle>;

/// Nothing, without the `character` feature.
#[cfg(not(feature = "character"))]
type CharacterHandles<'w, 's> = std::marker::PhantomData<(&'w (), &'s ())>;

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

    /// The live native joint of `entity`, or `None` (no joint yet, removal pending, orphaned, or a
    /// dead entity).
    pub fn joint_of(&self, entity: Entity) -> Option<AnyConstraintId> {
        let id = self.joints.get(entity).ok()?.0;
        (self.world.engine().owner_of_joint(id) == Some(entity.to_bits())).then_some(id)
    }

    /// The collider entity that `sub_shape` of the live body `id` leads to: the compound child for
    /// a compound body, the body's entity for a leaf body. Decoded against the body's current
    /// geometry, so it is valid for ids taken since the last
    /// [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare) (queries, the last step's
    /// contacts). `None` as for [`entity_of`](Self::entity_of), or for an id that leads to no
    /// child of the current geometry. The geometry still holds a child that was despawned or left
    /// the compound until the rebuild lands, and for as long as the root is held
    /// ([`CompoundError::NotRoot`](crate::CompoundError::NotRoot)), so the entity returned may no
    /// longer exist.
    pub fn collider_of(&self, id: BodyId, sub_shape: SubShapeId) -> Option<Entity> {
        self.entity_of(id)?;
        Entity::try_from_bits(self.world.engine().collider_of(id, sub_shape)?)
    }

    /// The entity that owns the live joint `id`, or `None` (pending removal, stale, foreign or
    /// never created).
    pub fn entity_of_joint(&self, id: AnyConstraintId) -> Option<Entity> {
        let owner = self.world.engine().owner_of_joint(id)?;
        let entity = Entity::try_from_bits(owner)?;
        let handle = self.joints.get(entity).ok()?;
        (handle.0 == id).then_some(entity)
    }

    /// The live native character of `entity`, or `None` (no character yet, removal pending, or a
    /// dead entity).
    #[cfg(feature = "character")]
    pub fn character_of(&self, entity: Entity) -> Option<CharacterId> {
        let id = self.characters.get(entity).ok()?.0;
        (self.world.engine().owner_of_character(id) == Some(entity.to_bits())).then_some(id)
    }

    /// The entity that owns the live character `id`, or `None` (pending removal, foreign or never
    /// created). A character's inner body is no body of the plugin: [`entity_of`](Self::entity_of)
    /// gives `None` for it.
    #[cfg(feature = "character")]
    pub fn entity_of_character(&self, id: CharacterId) -> Option<Entity> {
        let owner = self.world.engine().owner_of_character(id)?;
        let entity = Entity::try_from_bits(owner)?;
        let handle = self.characters.get(entity).ok()?;
        (handle.0 == id).then_some(entity)
    }
}
