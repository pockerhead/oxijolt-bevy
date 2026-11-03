//! The explicit-radius policy: a convex radius may be at most half of the hull's width over its
//! face planes.

use bevy::math::Vec3;
use oxijolt::ShapeError;

use super::ColliderError;

/// Refuses `radius` when `2 * radius` exceeds the [`thickness`] of `points`; equality passes.
///
/// This is the plugin's rule for an explicit radius, the shape of Jolt's first clamp of the
/// radius (over the hull's face planes), not Jolt's final radius: Jolt reduces the radius further
/// in its second pass over sharp vertices. A cloud that is thin between two edges (a flat
/// tetrahedron) is not seen: its face widths can be about twice its true minimal width. The rule
/// survives scaling: Jolt scales the radius by the smallest absolute scale component, and a
/// diagonal scale shrinks the distance of a vertex from a face plane by no more than that factor.
pub(super) fn check_radius(points: &[Vec3], radius: f32) -> Result<(), ColliderError> {
    let thickness = thickness(points)?;
    if 2.0 * f64::from(radius) > thickness {
        return Err(ColliderError::ConvexRadiusTooLarge {
            convex_radius: radius,
            thickness: thickness as f32,
        });
    }
    Ok(())
}

/// The smallest width of `points` over the hull's face planes, meters: the minimum, over every
/// plane through three non-collinear input points with every input point on one side of it, of
/// the width of the points along that plane's normal (the distance between the two outermost
/// points). Only face normals are candidates, so this is the face-to-vertex width, not the true
/// minimal width: a minimum between two edges is not measured, and the result can exceed it. A
/// plane the tolerance admits with points slightly on both sides (three redundant points near a
/// face) thus measures the whole width, never just the larger side. Computed in `f64`; O(n⁴) in
/// the point count at worst, with an early exit for a plane as soon as points lie on both sides.
pub(super) fn thickness(points: &[Vec3]) -> Result<f64, ColliderError> {
    let points: Vec<[f64; 3]> = points.iter().map(|p| p.to_array().map(f64::from)).collect();
    let largest = points
        .iter()
        .flat_map(|p| p.iter().map(|c| c.abs()))
        .fold(0.0, f64::max);
    let scale = 1.0 + largest;
    let tolerance = 1e-6 * scale;
    let min_normal = 1e-12 * scale * scale;
    let mut best = f64::INFINITY;
    let n = points.len();
    for i in 0..n {
        for j in i + 1..n {
            for k in j + 1..n {
                let normal = cross(sub(points[j], points[i]), sub(points[k], points[i]));
                let length = dot(normal, normal).sqrt();
                if length <= min_normal {
                    continue;
                }
                let normal = normal.map(|c| c / length);
                let (mut low, mut high) = (0.0_f64, 0.0_f64);
                let mut supporting = true;
                for &p in &points {
                    let distance = dot(sub(p, points[i]), normal);
                    low = low.min(distance);
                    high = high.max(distance);
                    if low < -tolerance && high > tolerance {
                        supporting = false;
                        break;
                    }
                }
                if supporting {
                    best = best.min(high - low);
                }
            }
        }
    }
    if best.is_finite() {
        Ok(best)
    } else {
        Err(ColliderError::Shape(ShapeError::InvalidValue(
            "convex hull thickness could not be determined",
        )))
    }
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
