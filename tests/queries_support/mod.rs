//! Shared helpers of the law-7 query tests: one-shot `SpatialQuery` runs, owned filters and the
//! native witnesses read through the `JoltWorld` hatch.

#![allow(
    dead_code,
    reason = "each law-7 query file uses a subset of the helpers"
)]

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use oxijolt::{BodyId, ObjectLayer, QueryFilter, RVec3, RayCast, Real, Shape, ShapeCast};
use oxijolt_bevy::{
    Collider, JoltWorld, OverlapHit, RayHit, ShapeHit, SpatialQuery, SpatialQueryError,
    SpatialQueryFilter,
};

/// A filter with owned slices, so a query closure can capture it.
#[derive(Clone, Debug, Default)]
pub struct Filter {
    pub layers: Option<Vec<ObjectLayer>>,
    pub excluded: Vec<Entity>,
}

impl Filter {
    pub fn all() -> Self {
        Self::default()
    }

    pub fn layers(layers: &[ObjectLayer]) -> Self {
        Self {
            layers: Some(layers.to_vec()),
            excluded: Vec::new(),
        }
    }

    pub fn excluding(excluded: &[Entity]) -> Self {
        Self {
            layers: None,
            excluded: excluded.to_vec(),
        }
    }

    pub fn get(&self) -> SpatialQueryFilter<'_> {
        let filter = SpatialQueryFilter::new().excluding(&self.excluded);
        match &self.layers {
            Some(layers) => filter.with_layers(layers),
            None => filter,
        }
    }
}

/// Runs `query` once as a system with a `SpatialQuery`.
pub fn query<R: Send + 'static>(
    app: &mut App,
    query: impl Fn(&SpatialQuery) -> R + Send + Sync + 'static,
) -> R {
    app.world_mut()
        .run_system_once(move |spatial: SpatialQuery| query(&spatial))
        .expect("GATE broken: SpatialQuery is available")
}

/// A ray from `origin` along `direction` over `max` meters: the first hit.
pub fn cast_ray(
    app: &mut App,
    origin: Vec3,
    direction: Dir3,
    max: f32,
    filter: &Filter,
) -> Result<Option<RayHit>, SpatialQueryError> {
    let filter = filter.clone();
    query(app, move |q| {
        q.cast_ray(origin, direction, max, filter.get())
    })
}

/// Every collider a ray hits.
pub fn ray_hits(
    app: &mut App,
    origin: Vec3,
    direction: Dir3,
    max: f32,
    filter: &Filter,
) -> Result<Vec<RayHit>, SpatialQueryError> {
    let filter = filter.clone();
    query(app, move |q| {
        q.ray_hits(origin, direction, max, filter.get())
    })
}

/// The closest hit of `shape` (no rotation) moved from `position` along `direction`.
pub fn cast_shape(
    app: &mut App,
    shape: &Collider,
    position: Vec3,
    rotation: Quat,
    direction: Dir3,
    max: f32,
    filter: &Filter,
) -> Result<Option<ShapeHit>, SpatialQueryError> {
    let (shape, filter) = (shape.clone(), filter.clone());
    query(app, move |q| {
        q.cast_shape(&shape, position, rotation, direction, max, filter.get())
    })
}

/// Every collider `shape` at `position` and `rotation` overlaps.
pub fn overlaps(
    app: &mut App,
    shape: &Collider,
    position: Vec3,
    rotation: Quat,
    filter: &Filter,
) -> Result<Vec<OverlapHit>, SpatialQueryError> {
    let (shape, filter) = (shape.clone(), filter.clone());
    query(app, move |q| {
        q.overlaps(&shape, position, rotation, filter.get())
    })
}

/// The collider entities of `hits`, in order.
pub fn colliders<H>(hits: &[H], collider: impl Fn(&H) -> Entity) -> Vec<Entity> {
    hits.iter().map(collider).collect()
}

/// Every native hit of a ray with no filter at all, `(body, sub-shape raw)` in oxijolt's order:
/// the witness that the plugin's filter, not the geometry, hid something.
#[allow(
    clippy::useless_conversion,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
pub fn native_ray_all(app: &App, origin: Vec3, direction: Vec3) -> Vec<(BodyId, u32)> {
    let ray = RayCast::new(
        RVec3::new(
            Real::from(origin.x),
            Real::from(origin.y),
            Real::from(origin.z),
        ),
        oxijolt::Vec3::new(direction.x, direction.y, direction.z),
    );
    app.world()
        .resource::<JoltWorld>()
        .cast_ray_all(&ray, &QueryFilter::new())
        .expect("GATE broken: the witness ray is valid")
        .into_iter()
        .map(|hit| (hit.body, hit.sub_shape_id.to_raw()))
        .collect()
}

/// Every native hit of a sphere of `radius` cast from `origin` by `direction` with no filter at
/// all, `(body, sub-shape raw, fraction)` in oxijolt's order: the witness of what the geometry
/// holds behind and beside the plugin's shape-cast hit.
#[allow(
    clippy::useless_conversion,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
pub fn native_sphere_cast_all(
    app: &App,
    radius: f32,
    origin: Vec3,
    direction: Vec3,
) -> Vec<(BodyId, u32, f32)> {
    let sphere = Shape::new_sphere(radius).expect("GATE broken: the witness sphere is valid");
    let cast = ShapeCast::new(
        &sphere,
        RVec3::new(
            Real::from(origin.x),
            Real::from(origin.y),
            Real::from(origin.z),
        ),
        oxijolt::Quat::IDENTITY,
        oxijolt::Vec3::new(direction.x, direction.y, direction.z),
    );
    app.world()
        .resource::<JoltWorld>()
        .cast_shape_all(&cast, &QueryFilter::new())
        .expect("GATE broken: the witness cast is valid")
        .into_iter()
        .map(|hit| (hit.body, hit.sub_shape_id.to_raw(), hit.fraction))
        .collect()
}

/// The native position of `id`, narrowed to `f32`.
#[allow(
    clippy::unnecessary_cast,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
pub fn native_position(app: &App, id: BodyId) -> Vec3 {
    let p = app
        .world()
        .resource::<JoltWorld>()
        .body(id)
        .expect("GATE broken: the body is native")
        .position();
    Vec3::new(p.x as f32, p.y as f32, p.z as f32)
}

/// Asserts `|a - b| <= tolerance` for every component.
pub fn assert_near(a: Vec3, b: Vec3, tolerance: f32, what: &str) {
    assert!(
        (a - b).abs().max_element() <= tolerance,
        "{what}: {a:?} vs {b:?} (tolerance {tolerance})"
    );
}

/// Asserts `|a - b| <= tolerance`.
pub fn assert_close(a: f32, b: f32, tolerance: f32, what: &str) {
    assert!(
        (a - b).abs() <= tolerance,
        "{what}: {a} vs {b} (tolerance {tolerance})"
    );
}
