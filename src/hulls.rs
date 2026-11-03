//! Convex hull sources: the points of a hull collider, its cooked native shape, and the typed
//! errors of colliders.
//!
//! A hull [`Collider`](crate::Collider) holds one shared [`HullSource`]. The source cooks at most
//! one native shape that every clone of the collider uses; whether a body may be created from it
//! in a given `JoltWorld` is decided by that world (`systems::prepare_hulls`), never by this cell.

mod thickness;

use std::error::Error;
use std::fmt;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, OnceLock};

use bevy::math::Vec3;
use oxijolt::{ConvexHullError, Shape, ShapeError, limits};

use crate::convert::vec3_to_jolt;

/// Why a [`Collider`](crate::Collider) has no native shape.
///
/// The primitive constructors return a [`ShapeError`] directly; hull colliders, compound children
/// and detaches report this type. Lengths are in meters.
///
/// ```
/// use bevy::math::Vec3;
/// use oxijolt_bevy::oxijolt::{ConvexHullError, ShapeError};
/// use oxijolt_bevy::{Collider, ColliderError};
///
/// let error = Collider::convex_hull(vec![Vec3::ZERO, Vec3::X, Vec3::Y]).unwrap_err();
/// assert_eq!(
///     error,
///     ColliderError::Shape(ShapeError::ConvexHull(ConvexHullError::TooFewPoints))
/// );
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum ColliderError {
    /// oxijolt refused the shape: too few points, points that are not finite or out of
    /// [`limits::MAX_SHAPE_EXTENT`], degenerate (a spot or a line) or coplanar points, a convex
    /// radius that is not finite or negative, or anything else Jolt's builder rejects.
    Shape(ShapeError),
    /// The convex radius given to
    /// [`Collider::convex_hull_with_convex_radius`](crate::Collider::convex_hull_with_convex_radius)
    /// is more than half of the hull's thickness: the smallest width of the input points along
    /// the normals of the hull's face planes (face to farthest vertex). A hull that is thin
    /// between two edges is not seen by this check, since its face widths can be about twice its
    /// true minimal width; Jolt reduces the radius further in its second pass over sharp vertices.
    ConvexRadiusTooLarge {
        /// The convex radius given, meters.
        convex_radius: f32,
        /// The hull's thickness, meters.
        thickness: f32,
    },
}

impl fmt::Display for ColliderError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Shape(error) => write!(f, "oxijolt refused the shape: {error}"),
            Self::ConvexRadiusTooLarge {
                convex_radius,
                thickness,
            } => write!(
                f,
                "a convex radius of {convex_radius} m is more than half of the hull's thickness \
                 of {thickness} m"
            ),
        }
    }
}

impl Error for ColliderError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Shape(error) => Some(error),
            Self::ConvexRadiusTooLarge { .. } => None,
        }
    }
}

impl From<ShapeError> for ColliderError {
    fn from(error: ShapeError) -> Self {
        Self::Shape(error)
    }
}

/// The next source id. Starts at 1; an id is an equality key only, never part of a digest and
/// never a native order.
static NEXT_ID: AtomicU64 = AtomicU64::new(1);

/// The points of one convex hull and the native shape cooked from them, shared by every clone of
/// the collider that holds it.
pub(crate) struct HullSource {
    id: u64,
    points: Arc<[Vec3]>,
    radius: Option<f32>,
    bound: f32,
    cooked: OnceLock<Result<Arc<Shape>, ColliderError>>,
    /// How many times [`cook_pure`](Self::cook_pure) ran, for the crate's tests.
    cook_executions: AtomicU32,
}

impl HullSource {
    /// A source of `points` with an explicit convex radius, if given, after the cheap checks
    /// oxijolt runs first: the point count, finite points within
    /// [`limits::MAX_SHAPE_EXTENT`], and a finite, non-negative radius. Nothing is cooked.
    pub(crate) fn new(points: Arc<[Vec3]>, radius: Option<f32>) -> Result<Self, ColliderError> {
        if points.len() < 4 {
            return Err(ShapeError::ConvexHull(ConvexHullError::TooFewPoints).into());
        }
        if points.len() > i32::MAX as usize {
            return Err(
                ShapeError::InvalidValue("a convex hull has at most i32::MAX points").into(),
            );
        }
        let within = |c: f32| c.abs() <= limits::MAX_SHAPE_EXTENT;
        if !points
            .iter()
            .all(|p| within(p.x) && within(p.y) && within(p.z))
        {
            return Err(ShapeError::InvalidValue(
                "convex hull points must be finite and within limits::MAX_SHAPE_EXTENT",
            )
            .into());
        }
        if let Some(radius) = radius
            && !(radius.is_finite() && radius >= 0.0)
        {
            return Err(
                ShapeError::InvalidValue("convex radius must be finite and not negative").into(),
            );
        }
        Ok(Self {
            id: NEXT_ID.fetch_add(1, Ordering::Relaxed),
            bound: aabb_corner_bound(&points),
            points,
            radius,
            cooked: OnceLock::new(),
            cook_executions: AtomicU32::new(0),
        })
    }

    /// The process-unique id of this source.
    pub(crate) fn id(&self) -> u64 {
        self.id
    }

    /// The number of input points.
    pub(crate) fn point_count(&self) -> usize {
        self.points.len()
    }

    /// A bound, meters, on the distance from the shape origin of any point of the cooked hull
    /// including its convex radius: the norm of the corner of the input points' bounding box
    /// (the hull lies inside that box), rounded up.
    pub(crate) fn bound(&self) -> f32 {
        self.bound
    }

    /// Whether the native shape is already cooked (or its cook already failed).
    pub(crate) fn is_cooked(&self) -> bool {
        self.cooked.get().is_some()
    }

    /// The cooked shape, if the cell holds one.
    pub(crate) fn cooked_shape(&self) -> Option<Arc<Shape>> {
        self.cooked.get()?.as_ref().ok().map(Arc::clone)
    }

    /// How many times this source was cooked, losing duplicates included.
    #[cfg(test)]
    pub(crate) fn cook_executions(&self) -> u32 {
        self.cook_executions.load(Ordering::Relaxed)
    }

    /// Cooks the native shape on this thread: oxijolt's hull, then, for an explicit radius, the
    /// thickness policy. Pure: the same points give the same result on any thread.
    fn cook_pure(&self) -> Result<Shape, ColliderError> {
        self.cook_executions.fetch_add(1, Ordering::Relaxed);
        let points: Vec<oxijolt::Vec3> = self.points.iter().map(|&p| vec3_to_jolt(p)).collect();
        match self.radius {
            None => Ok(Shape::new_convex_hull(&points)?),
            Some(radius) => {
                let shape = Shape::new_convex_hull_with_convex_radius(&points, radius)?;
                thickness::check_radius(&self.points, radius)?;
                Ok(shape)
            }
        }
    }

    /// The cooked shape: the published one when the cell is set, otherwise a cook on this thread
    /// whose result is published unless another thread published first, in which case that one
    /// is returned and this one dropped. Never waits for a cook running elsewhere.
    pub(crate) fn resolve(&self) -> Result<Arc<Shape>, ColliderError> {
        if let Some(cooked) = self.cooked.get() {
            return cooked.clone();
        }
        let _ = self.cooked.set(self.cook_pure().map(Arc::new));
        self.cooked
            .get()
            .expect("the cell was set just above")
            .clone()
    }
}

impl fmt::Debug for HullSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("HullSource")
            .field("id", &self.id)
            .field("points", &self.points.len())
            .field("radius", &self.radius)
            .field("cooked", &self.is_cooked())
            .finish()
    }
}

/// `sqrt(a_x² + a_y² + a_z²)` with `a_j = max |p_j|`, computed in `f64`, widened by a relative
/// `1e-6` and rounded up to the next `f32`.
fn aabb_corner_bound(points: &[Vec3]) -> f32 {
    let mut largest = [0.0_f64; 3];
    for point in points {
        for (axis, component) in largest.iter_mut().zip(point.to_array()) {
            *axis = axis.max(f64::from(component.abs()));
        }
    }
    let corner = largest.iter().map(|a| a * a).sum::<f64>().sqrt();
    ((corner * (1.0 + 1e-6)) as f32).next_up()
}

#[cfg(test)]
mod tests;
