//! Spatial queries over the committed physics state: ray casts, shape casts and overlaps.

use std::error::Error;
use std::fmt;

use bevy::ecs::entity::{Entities, Entity};
use bevy::ecs::system::{Res, SystemParam};
use bevy::math::{Dir3, Quat, Vec3};
use oxijolt::{BodyId, CollideShape, ObjectLayer, QueryError, RayCast, ShapeCast, SubShapeId};

use crate::components::Collider;
use crate::convert::{
    quat_to_jolt, translation_from_jolt, translation_to_jolt, vec3_from_jolt, vec3_to_jolt,
};
use crate::engine::{Attribution, Engine, QueryScope, dedupe_overlaps, dedupe_rays};
use crate::hulls::ColliderError;
use crate::resource::JoltWorld;

/// Ray casts, shape casts and overlap queries against the bodies the plugin owns.
///
/// # What a query sees
///
/// Queries read the native state the plugin has committed, never the ECS. They see only live
/// bodies: a body whose entity was despawned or lost its `RigidBody` is hidden at once, although it
/// stays native until the next executed [`PhysicsSystems::Prepare`](crate::PhysicsSystems::Prepare);
/// a body that waits for creation is not there yet. Within a fixed tick:
///
/// - in `FixedUpdate`, before `Prepare`: the previous step;
/// - after `Prepare`: the bodies it created and removed and the compound geometries it published;
/// - after [`PhysicsSystems::SyncToPhysics`](crate::PhysicsSystems::SyncToPhysics): teleports and
///   kinematic targets applied for the step;
/// - after [`PhysicsSystems::Step`](crate::PhysicsSystems::Step) and
///   [`PhysicsSystems::SyncFromPhysics`](crate::PhysicsSystems::SyncFromPhysics): the new poses.
///
/// In `Update` with [`PhysicsInterpolation`](crate::PhysicsInterpolation) a query hits the physics
/// poses of the last step, not the eased `Transform`s. A query flushes no `Commands`: an entity
/// spawned by a command that has not been applied has no body yet.
///
/// # Hits
///
/// Every hit names the entity that owns the body and the collider entity it hit: the compound
/// child for a compound body, the body's own entity for a leaf body. Colliders are decoded against
/// the body's current geometry. A child that was despawned but is still part of the geometry
/// (until the rebuild lands) is skipped by every query: [`cast_ray`](Self::cast_ray) and
/// [`cast_shape`](Self::cast_shape) reach the hit behind it. A child that left its parent but still
/// exists is named until the rebuild lands.
///
/// Bodies with [`Sensor`](crate::Sensor) are hit like solid ones; a laser or a ground probe that
/// must pass through sensors puts them on a layer of their own and filters it out with
/// [`SpatialQueryFilter::with_layers`].
///
/// Multi-hit results hold one hit per collider (a body plus, for a compound, its top-level child),
/// sorted by body id, then sub-shape id ([`BodyId::to_raw`], [`SubShapeId::to_raw`]), so the order
/// depends neither on worker count nor on Jolt's traversal. That is not distance order.
///
/// Units and frame are Bevy's and Jolt's: meters, Y-up, right-handed, world space. Query shapes
/// are used at their intrinsic size; no `Transform.scale` is applied.
///
/// # Errors
///
/// Every method returns [`SpatialQueryError`]: an invalid `max_distance`, a hull query shape that
/// cannot be cooked, or oxijolt's own rejection of the inputs (a position that is not finite or beyond `oxijolt::limits::MAX_POSITION`, a rotation that
/// is not a unit quaternion, an object layer the world does not have).
///
/// ```
/// use bevy::prelude::*;
/// use bevy::ecs::system::RunSystemOnce;
/// use oxijolt_bevy::{Collider, JoltPlugin, JoltSettings, RigidBody, SpatialQuery, SpatialQueryFilter};
///
/// # fn main() -> Result<(), Box<dyn std::error::Error>> {
/// let mut app = App::new();
/// app.add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(JoltSettings::default())?)
///     .insert_resource(bevy::time::TimeUpdateStrategy::FixedTimesteps(1));
/// let ground = app
///     .world_mut()
///     .spawn((
///         RigidBody::Static,
///         Collider::cuboid(Vec3::new(5.0, 0.5, 5.0))?,
///         Transform::from_xyz(0.0, -0.5, 0.0),
///     ))
///     .id();
/// app.update(); // the first update only starts the clock
/// app.update(); // one fixed tick: the body is created
///
/// let hit = app
///     .world_mut()
///     .run_system_once(|query: SpatialQuery| {
///         query.cast_ray(Vec3::new(0.0, 2.0, 0.0), Dir3::NEG_Y, 10.0, SpatialQueryFilter::new())
///     })
///     .map_err(|err| err.to_string())??
///     .ok_or("no hit")?;
/// assert_eq!(hit.entity, ground);
/// assert_eq!(hit.collider, ground);
/// assert!((hit.distance - 2.0).abs() < 1e-4);
/// assert!(hit.normal.y > 0.99);
/// # Ok(())
/// # }
/// ```
#[derive(SystemParam)]
pub struct SpatialQuery<'w> {
    world: Res<'w, JoltWorld>,
    entities: &'w Entities,
}

/// Which bodies a [`SpatialQuery`] considers. The default considers every live body.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::SpatialQueryFilter;
/// use oxijolt_bevy::oxijolt::ObjectLayer;
///
/// let terrain = [ObjectLayer::NON_MOVING];
/// let me = Entity::PLACEHOLDER;
/// let filter = SpatialQueryFilter::new().with_layers(&terrain).excluding(std::slice::from_ref(&me));
/// # let _ = filter;
/// ```
#[derive(Clone, Copy, Debug, Default)]
pub struct SpatialQueryFilter<'a> {
    layers: Option<&'a [ObjectLayer]>,
    excluded: &'a [Entity],
}

impl<'a> SpatialQueryFilter<'a> {
    /// A filter that considers every live body.
    pub const fn new() -> Self {
        Self {
            layers: None,
            excluded: &[],
        }
    }

    /// Considers only bodies whose object layer (the value of their
    /// [`CollisionLayer`](crate::CollisionLayer)) is in `layers`. An empty slice selects nothing; a
    /// layer the world does not have makes the query fail with
    /// [`SpatialQueryError::Native`]`(`[`QueryError::UnknownObjectLayer`]`)`. Layers are the way to
    /// skip [`Sensor`](crate::Sensor) bodies, which queries otherwise hit.
    #[must_use]
    pub const fn with_layers(mut self, layers: &'a [ObjectLayer]) -> Self {
        self.layers = Some(layers);
        self
    }

    /// Skips the bodies these entities own, for example the querying entity's own body. An entity
    /// that owns no body (a compound child, a dead or unknown entity) excludes nothing. The cost is
    /// linear in the length of `entities` for every candidate body.
    #[must_use]
    pub const fn excluding(mut self, entities: &'a [Entity]) -> Self {
        self.excluded = entities;
        self
    }
}

/// A ray hit of a [`SpatialQuery`].
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct RayHit {
    /// The entity that owns the hit body.
    pub entity: Entity,
    /// The collider entity that was hit: the compound child, or `entity` for a leaf body.
    pub collider: Entity,
    /// The hit body.
    pub body: BodyId,
    /// Path from the body's shape to the leaf shape that was hit.
    pub sub_shape: SubShapeId,
    /// Distance from the origin to the hit, meters. `0.0` when the origin is inside a convex
    /// shape or exactly on a triangle.
    pub distance: f32,
    /// The hit point in world space, meters (rounded to `f32` with `double-precision`).
    pub point: Vec3,
    /// Outward unit normal of the hit face in world space; [`Vec3::ZERO`] when `distance` is
    /// `0.0` (the origin inside a convex shape or exactly on a triangle), where no face is crossed.
    pub normal: Vec3,
}

/// The closest hit of [`SpatialQuery::cast_shape`].
///
/// If a cast starts overlapping, `distance` is 0 and `penetration_depth` and `normal` are not
/// reliable: the depth may be smaller than the real one, down to 0; the normal may equal the
/// negated cast direction; there may be no hit at all (back-face). For the real depth use
/// [`overlaps()`](SpatialQuery::overlaps).
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct ShapeHit {
    /// The entity that owns the hit body.
    pub entity: Entity,
    /// The collider entity that was hit: the compound child, or `entity` for a leaf body.
    pub collider: Entity,
    /// The hit body.
    pub body: BodyId,
    /// Path from the body's shape to the leaf shape that was hit.
    pub sub_shape: SubShapeId,
    /// Distance the shape moves before it touches the obstacle, meters; `0.0` when it overlaps it
    /// at the start.
    pub distance: f32,
    /// The contact point on the obstacle in world space, meters (rounded to `f32` with
    /// `double-precision`).
    pub point: Vec3,
    /// Outward unit normal of the obstacle in world space, or zero if Jolt reports a zero normal.
    /// Not reliable if the cast starts overlapping (see [`ShapeHit`]).
    pub normal: Vec3,
    /// How far the shape overlaps the obstacle at the hit, meters: positive only for a shape that
    /// overlaps at the start, and then not reliable (see [`ShapeHit`]).
    pub penetration_depth: f32,
}

/// One collider a shape overlaps, from [`SpatialQuery::overlaps`].
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct OverlapHit {
    /// The entity that owns the overlapped body.
    pub entity: Entity,
    /// The collider entity: the compound child, or `entity` for a leaf body.
    pub collider: Entity,
    /// The overlapped body.
    pub body: BodyId,
    /// Path from the body's shape to the leaf shape of the deepest contact with this collider.
    pub sub_shape: SubShapeId,
    /// Deepest point of the query shape inside the collider, world space, meters (rounded to
    /// `f32` with `double-precision`).
    pub point_on_shape: Vec3,
    /// Deepest point of the collider inside the query shape, world space, meters (rounded to
    /// `f32` with `double-precision`).
    pub point_on_body: Vec3,
    /// Outward unit normal of the collider in world space: the query shape separates by moving
    /// `normal * penetration_depth`. Zero when Jolt reports no direction.
    pub normal: Vec3,
    /// How far the shapes overlap, meters, positive.
    pub penetration_depth: f32,
}

/// Why a [`SpatialQuery`] could not answer.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum SpatialQueryError {
    /// `max_distance` is not finite or not above zero; the payload is the value given.
    InvalidMaxDistance(f32),
    /// The query shape is a convex hull that cannot be cooked; the same error
    /// [`Collider::cook`] gives.
    Collider(ColliderError),
    /// oxijolt refused the query: an origin or position that is not finite or out of range, a
    /// rotation that is not a unit quaternion, a direction span out of range, or an unknown object
    /// layer.
    Native(QueryError),
}

impl fmt::Display for SpatialQueryError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidMaxDistance(value) => {
                write!(f, "max distance {value} must be finite and above zero")
            }
            Self::Collider(error) => write!(f, "the query shape cannot be cooked: {error}"),
            Self::Native(error) => write!(f, "oxijolt refused the query: {error}"),
        }
    }
}

impl Error for SpatialQueryError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Collider(error) => Some(error),
            Self::Native(error) => Some(error),
            Self::InvalidMaxDistance(_) => None,
        }
    }
}

impl From<QueryError> for SpatialQueryError {
    fn from(error: QueryError) -> Self {
        Self::Native(error)
    }
}

/// The entities a hit's attribution names.
enum Named {
    /// A live owner and an existing collider.
    Live { entity: Entity, collider: Entity },
    /// A compound child that was despawned.
    DespawnedChild,
}

impl SpatialQuery<'_> {
    /// The first hit of a ray from `origin` along `direction` over at most `max_distance` meters
    /// (finite, above zero), or `None`.
    ///
    /// The hit is the one with the lowest `(distance, body, sub_shape)`, taken from every hit of
    /// the ray, so it is always an element of [`ray_hits`](Self::ray_hits) (not necessarily the
    /// first one, which is in body order). A ray that starts inside a convex shape hits it at
    /// distance `0.0` with a zero normal. Triangle back faces are hit.
    ///
    /// Every finite `max_distance` above zero is accepted, and the distance of a hit stays finite.
    /// From about `1.8e19` m, where the squared length of the ray overflows `f32`, Jolt's own ray
    /// test against spheres misses them; its capsule and cylinder tests use the same squared
    /// length and can miss too. Boxes are still hit.
    ///
    /// # Errors
    ///
    /// [`SpatialQueryError::InvalidMaxDistance`], or [`SpatialQueryError::Native`] for an origin
    /// that is not finite or out of range and for an unknown layer.
    pub fn cast_ray(
        &self,
        origin: Vec3,
        direction: Dir3,
        max_distance: f32,
        filter: SpatialQueryFilter<'_>,
    ) -> Result<Option<RayHit>, SpatialQueryError> {
        let ray = ray(origin, direction, max_distance)?;
        let hits = with_scope(filter, |scope| self.engine().ray_all(&ray, scope))?;
        Ok(hits
            .into_iter()
            .find_map(|(hit, attribution)| match self.name(&attribution)? {
                Named::Live { entity, collider } => Some(ray_hit(&ray, &hit, entity, collider)),
                Named::DespawnedChild => None,
            }))
    }

    /// Every collider a ray from `origin` along `direction` over at most `max_distance` meters
    /// (finite, above zero) hits, one hit per collider (its nearest crossing), sorted by body,
    /// then sub-shape, not by distance.
    ///
    /// A convex shape is hit once where the ray enters it (at `0.0` with a zero normal when the
    /// ray starts inside it); a triangle shape crossed several times keeps its nearest crossing.
    /// A very long ray can miss spheres, as for [`cast_ray`](Self::cast_ray).
    ///
    /// # Errors
    ///
    /// As [`cast_ray`](Self::cast_ray).
    pub fn ray_hits(
        &self,
        origin: Vec3,
        direction: Dir3,
        max_distance: f32,
        filter: SpatialQueryFilter<'_>,
    ) -> Result<Vec<RayHit>, SpatialQueryError> {
        let ray = ray(origin, direction, max_distance)?;
        let hits = with_scope(filter, |scope| self.engine().ray_all(&ray, scope))?;
        Ok(dedupe_rays(hits)
            .into_iter()
            .filter_map(|(hit, attribution)| match self.name(&attribution)? {
                Named::Live { entity, collider } => Some(ray_hit(&ray, &hit, entity, collider)),
                Named::DespawnedChild => None,
            })
            .collect())
    }

    /// The first obstacle that `shape`, with its origin at `position` and `rotation`, hits while
    /// moving along `direction` over at most `max_distance` meters (finite, above zero), or
    /// `None`.
    ///
    /// The hit is taken from every hit of the cast: the nearest one, by distance and, among
    /// obstacles the shape overlaps at the start (distance `0.0`), by Jolt's key, the highest
    /// reported [`ShapeHit::penetration_depth`] first. Exact ties go to the lowest body, then the
    /// lowest sub-shape ([`BodyId::to_raw`], [`SubShapeId::to_raw`]), then the lowest leaf of a
    /// compound query shape, so the hit depends neither on worker count nor on Jolt's traversal; a
    /// long cast through many bodies costs as much as all of its hits. Triangle back faces are
    /// ignored. A convex hull query shape that is not cooked yet is cooked on the calling thread
    /// the first time; call [`Collider::cook`] on a loading thread to keep that out of the frame.
    ///
    /// If a cast starts overlapping, `distance` is 0 and `penetration_depth` and `normal` are not
    /// reliable: the depth may be smaller than the real one, down to 0; the normal may equal the
    /// negated cast direction; there may be no hit at all (back-face). For the real depth use
    /// [`overlaps()`](Self::overlaps).
    ///
    /// # Errors
    ///
    /// [`SpatialQueryError::InvalidMaxDistance`], [`SpatialQueryError::Collider`] for a hull that
    /// cannot be cooked, or [`SpatialQueryError::Native`] for a position, rotation or span out of
    /// range and for an unknown layer.
    pub fn cast_shape(
        &self,
        shape: &Collider,
        position: Vec3,
        rotation: Quat,
        direction: Dir3,
        max_distance: f32,
        filter: SpatialQueryFilter<'_>,
    ) -> Result<Option<ShapeHit>, SpatialQueryError> {
        check_max_distance(max_distance)?;
        let native = shape
            .shape_ref()
            .resolve()
            .map_err(SpatialQueryError::Collider)?;
        let cast = ShapeCast::new(
            &native,
            translation_to_jolt(position),
            quat_to_jolt(rotation),
            vec3_to_jolt(direction * max_distance),
        );
        let hits = with_scope(filter, |scope| self.engine().shape_cast_all(&cast, scope))?;
        Ok(hits
            .into_iter()
            .find_map(|(hit, attribution)| match self.name(&attribution)? {
                Named::Live { entity, collider } => Some(ShapeHit {
                    entity,
                    collider,
                    body: hit.body,
                    sub_shape: hit.sub_shape_id,
                    distance: hit.distance,
                    point: translation_from_jolt(hit.point),
                    normal: vec3_from_jolt(hit.normal),
                    penetration_depth: hit.penetration_depth,
                }),
                Named::DespawnedChild => None,
            }))
    }

    /// Every collider that `shape`, with its origin at `position` and `rotation`, overlaps, one
    /// hit per collider (its deepest contact), sorted by body, then sub-shape.
    ///
    /// Triangle back faces are ignored; touching without overlap is not reported. A hull query
    /// shape is cooked as for [`cast_shape`](Self::cast_shape).
    ///
    /// # Errors
    ///
    /// [`SpatialQueryError::Collider`] for a hull that cannot be cooked, or
    /// [`SpatialQueryError::Native`] for a position or rotation out of range and for an unknown
    /// layer.
    pub fn overlaps(
        &self,
        shape: &Collider,
        position: Vec3,
        rotation: Quat,
        filter: SpatialQueryFilter<'_>,
    ) -> Result<Vec<OverlapHit>, SpatialQueryError> {
        let native = shape
            .shape_ref()
            .resolve()
            .map_err(SpatialQueryError::Collider)?;
        let query = CollideShape::new(
            &native,
            translation_to_jolt(position),
            quat_to_jolt(rotation),
        );
        let hits = with_scope(filter, |scope| self.engine().overlap(&query, scope))?;
        Ok(dedupe_overlaps(hits)
            .into_iter()
            .filter_map(|(hit, attribution)| match self.name(&attribution)? {
                Named::Live { entity, collider } => Some(OverlapHit {
                    entity,
                    collider,
                    body: hit.body,
                    sub_shape: hit.sub_shape_id,
                    point_on_shape: translation_from_jolt(hit.point_on_shape),
                    point_on_body: translation_from_jolt(hit.point_on_body),
                    normal: vec3_from_jolt(hit.normal),
                    penetration_depth: hit.penetration_depth,
                }),
                Named::DespawnedChild => None,
            })
            .collect())
    }

    fn engine(&self) -> &Engine {
        self.world.engine()
    }

    /// The entities of `attribution`; `None` only for owner words that are no entity bits.
    fn name(&self, attribution: &Attribution) -> Option<Named> {
        let entity = Entity::try_from_bits(attribution.owner)?;
        if attribution.collider == attribution.owner {
            return Some(Named::Live {
                entity,
                collider: entity,
            });
        }
        match Entity::try_from_bits(attribution.collider) {
            Some(collider) if self.entities.contains_spawned(collider) => {
                Some(Named::Live { entity, collider })
            }
            _ => Some(Named::DespawnedChild),
        }
    }
}

/// Runs `query` with the engine scope of `filter`.
fn with_scope<R>(filter: SpatialQueryFilter<'_>, query: impl FnOnce(&QueryScope<'_>) -> R) -> R {
    let excluded: Vec<u64> = filter
        .excluded
        .iter()
        .map(|entity| entity.to_bits())
        .collect();
    query(&QueryScope {
        layers: filter.layers,
        excluded_owners: &excluded,
    })
}

fn check_max_distance(max_distance: f32) -> Result<(), SpatialQueryError> {
    if max_distance.is_finite() && max_distance > 0.0 {
        Ok(())
    } else {
        Err(SpatialQueryError::InvalidMaxDistance(max_distance))
    }
}

fn ray(origin: Vec3, direction: Dir3, max_distance: f32) -> Result<RayCast, SpatialQueryError> {
    check_max_distance(max_distance)?;
    Ok(RayCast::new(
        translation_to_jolt(origin),
        vec3_to_jolt(direction * max_distance),
    ))
}

fn ray_hit(ray: &RayCast, hit: &oxijolt::RayCastHit, entity: Entity, collider: Entity) -> RayHit {
    RayHit {
        entity,
        collider,
        body: hit.body,
        sub_shape: hit.sub_shape_id,
        distance: hit.distance,
        point: translation_from_jolt(ray.point_at(hit.fraction)),
        normal: vec3_from_jolt(hit.normal),
    }
}

#[cfg(test)]
#[path = "spatial_query_tests.rs"]
mod tests;
