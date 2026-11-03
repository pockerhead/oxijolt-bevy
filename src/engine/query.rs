//! Scene queries over the committed native state: every native call gets one filter that keeps
//! only live bodies outside the caller's exclusion list, and every hit is attributed to its body
//! owner and collider through the body's current compound revision.
//!
//! Multi-hit results are reduced to one representative per collider (body plus top-level compound
//! child) by the pure functions [`dedupe_rays`] and [`dedupe_overlaps`], then sorted by
//! `(body, sub_shape)` raw ids, so neither Jolt's arrival order nor the input order decides.

use std::cmp::Ordering;

use oxijolt::{
    BodyId, CollideShape, CollideShapeHit, ObjectLayer, QueryError, QueryFilter, RVec3, RayCast,
    RayCastHit, ShapeCast, ShapeCastHit, SubShapeId, Vec3,
};

use super::world::Engine;

/// What a query considers: optional object layers, and the owners whose bodies it skips.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct QueryScope<'a> {
    /// Only bodies in these layers when `Some`; an empty slice selects nothing.
    pub(crate) layers: Option<&'a [ObjectLayer]>,
    /// The owners whose live bodies are skipped.
    pub(crate) excluded_owners: &'a [u64],
}

/// Who a hit belongs to under the body's current geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Attribution {
    /// The owner of the live body.
    pub(crate) owner: u64,
    /// The owner of the collider: the compound child's, or `owner` for a leaf body.
    pub(crate) collider: u64,
    /// The top-level child index in the compound; `None` for a leaf body.
    pub(crate) child: Option<u32>,
}

/// A native hit with its attribution.
pub(crate) type Attributed<H> = (H, Attribution);

impl Engine {
    /// The body predicate of every query: a live body whose owner is not excluded. It reads only
    /// the body table, never the world, and its answer depends only on the id.
    fn query_filter_keep<'s>(
        &'s self,
        scope: &'s QueryScope<'_>,
    ) -> impl Fn(BodyId) -> bool + Sync + 's {
        move |id| {
            self.bodies
                .owner_of(id)
                .is_some_and(|owner| !scope.excluded_owners.contains(&owner))
        }
    }

    /// Runs `query` with the one native filter of `scope`; every query entry point goes through it.
    fn with_query_filter<R>(
        &self,
        scope: &QueryScope<'_>,
        query: impl FnOnce(&QueryFilter<'_>) -> R,
    ) -> R {
        let keep = self.query_filter_keep(scope);
        let mut filter = QueryFilter::new();
        if let Some(layers) = scope.layers {
            filter = filter.object_layers(layers);
        }
        query(&filter.body_filter(&keep))
    }

    /// The owner and collider of `sub_shape` on the live body `body`, decoded through the body's
    /// current compound revision; `None` for a body that is not live, or a sub-shape that leads to
    /// no child of the current revision.
    pub(crate) fn attribute(&self, body: BodyId, sub_shape: SubShapeId) -> Option<Attribution> {
        let owner = self.bodies.owner_of(body)?;
        match &self.bodies.get(body)?.compound {
            Some(revision) => {
                let (child, collider) = revision.child_of(sub_shape)?;
                Some(Attribution {
                    owner,
                    collider,
                    child: Some(child),
                })
            }
            None => Some(Attribution {
                owner,
                collider: owner,
                child: None,
            }),
        }
    }

    /// The attribution of a hit a native query of this world just returned: as
    /// [`attribute`](Self::attribute), for a body the query filter accepted, so the body is live
    /// and its native shape is its current revision's.
    fn attribute_hit(&self, body: BodyId, sub_shape: SubShapeId) -> Option<Attribution> {
        let attribution = self.attribute(body, sub_shape);
        debug_assert!(
            attribution.is_some(),
            "a query hit on a live body leads to a collider of its current revision"
        );
        attribution
    }

    /// Every hit of `ray` on live, not excluded bodies, in oxijolt's order (fraction, then body
    /// raw id, then sub-shape raw id). A hit at fraction `0.0` (the origin inside a convex shape or
    /// on a triangle) has a zero normal and a zero distance.
    pub(crate) fn ray_all(
        &self,
        ray: &RayCast,
        scope: &QueryScope<'_>,
    ) -> Result<Vec<Attributed<RayCastHit>>, QueryError> {
        let hits = self.with_query_filter(scope, |filter| self.world.cast_ray_all(ray, filter))?;
        Ok(hits
            .into_iter()
            .filter_map(|mut hit| {
                let attribution = self.attribute_hit(hit.body, hit.sub_shape_id)?;
                if hit.fraction == 0.0 {
                    hit.normal = Vec3::ZERO;
                    hit.distance = 0.0;
                }
                Some((hit, attribution))
            })
            .collect())
    }

    /// Every hit of `cast` on live, not excluded bodies, in oxijolt's order: Jolt's closest-hit
    /// key (the fraction, or minus the reported penetration depth at fraction `0.0`, which is not
    /// necessarily the real overlap), then body raw id, then sub-shape raw id, then the query
    /// shape's leaf.
    pub(crate) fn shape_cast_all(
        &self,
        cast: &ShapeCast<'_>,
        scope: &QueryScope<'_>,
    ) -> Result<Vec<Attributed<ShapeCastHit>>, QueryError> {
        let hits =
            self.with_query_filter(scope, |filter| self.world.cast_shape_all(cast, filter))?;
        Ok(hits
            .into_iter()
            .filter_map(|hit| Some((hit, self.attribute_hit(hit.body, hit.sub_shape_id)?)))
            .collect())
    }

    /// Every overlap of `query` with live, not excluded bodies, in Jolt's (unspecified) order.
    pub(crate) fn overlap(
        &self,
        query: &CollideShape<'_>,
        scope: &QueryScope<'_>,
    ) -> Result<Vec<Attributed<CollideShapeHit>>, QueryError> {
        let hits =
            self.with_query_filter(scope, |filter| self.world.collide_shape(query, filter))?;
        Ok(hits
            .into_iter()
            .filter_map(|hit| Some((hit, self.attribute_hit(hit.body, hit.sub_shape_id)?)))
            .collect())
    }
}

/// The collider a hit belongs to: body raw id, then top-level child (`None` first).
fn collider_key(body: BodyId, attribution: &Attribution) -> (u32, Option<u32>) {
    (body.to_raw(), attribution.child)
}

/// D11's output order: body raw id, then the representative's sub-shape raw id.
fn output_order(body: BodyId, sub_shape: SubShapeId) -> (u32, u32) {
    (body.to_raw(), sub_shape.to_raw())
}

/// One ray hit per collider, the nearest crossing (lowest fraction, then lowest sub-shape raw id),
/// sorted by `(body, sub_shape)`. Independent of the input order.
pub(crate) fn dedupe_rays(mut hits: Vec<Attributed<RayCastHit>>) -> Vec<Attributed<RayCastHit>> {
    hits.sort_by(|(a, a_attr), (b, b_attr)| {
        collider_key(a.body, a_attr)
            .cmp(&collider_key(b.body, b_attr))
            .then(a.fraction.total_cmp(&b.fraction))
            .then(a.sub_shape_id.to_raw().cmp(&b.sub_shape_id.to_raw()))
    });
    hits.dedup_by(|(later, later_attr), (kept, kept_attr)| {
        collider_key(later.body, later_attr) == collider_key(kept.body, kept_attr)
    });
    hits.sort_by_key(|(hit, _)| output_order(hit.body, hit.sub_shape_id));
    hits
}

/// One overlap per collider, the deepest (highest penetration depth, then lowest sub-shape raw id,
/// then the contact points and normal by total order), sorted by `(body, sub_shape)`. Independent
/// of the input order.
pub(crate) fn dedupe_overlaps(
    mut hits: Vec<Attributed<CollideShapeHit>>,
) -> Vec<Attributed<CollideShapeHit>> {
    hits.sort_by(|(a, a_attr), (b, b_attr)| {
        collider_key(a.body, a_attr)
            .cmp(&collider_key(b.body, b_attr))
            .then(b.penetration_depth.total_cmp(&a.penetration_depth))
            .then(a.sub_shape_id.to_raw().cmp(&b.sub_shape_id.to_raw()))
            .then(rvec3_order(a.point_on_body, b.point_on_body))
            .then(vec3_order(a.normal, b.normal))
            .then(rvec3_order(a.point_on_shape, b.point_on_shape))
    });
    hits.dedup_by(|(later, later_attr), (kept, kept_attr)| {
        collider_key(later.body, later_attr) == collider_key(kept.body, kept_attr)
    });
    hits.sort_by_key(|(hit, _)| output_order(hit.body, hit.sub_shape_id));
    hits
}

/// A total order of world positions, component by component.
fn rvec3_order(a: RVec3, b: RVec3) -> Ordering {
    a.x.total_cmp(&b.x)
        .then(a.y.total_cmp(&b.y))
        .then(a.z.total_cmp(&b.z))
}

/// A total order of vectors, component by component.
fn vec3_order(a: Vec3, b: Vec3) -> Ordering {
    a.x.total_cmp(&b.x)
        .then(a.y.total_cmp(&b.y))
        .then(a.z.total_cmp(&b.z))
}
