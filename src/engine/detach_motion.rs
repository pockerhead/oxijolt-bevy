//! The motion a detach hands from a moving parent to its outputs and its remainder.
//!
//! A detach from a dynamic or kinematic parent reads the parent's native motion once, before any
//! mutation ([`ParentMotion`]). A new body that can move gets the parent's rigid point velocity
//! at its centre of mass, `v + ω × (c − c0)`, and the parent's angular velocity `ω` unchanged;
//! `c0` is the parent's centre of mass and `v` its velocity there. The remainder of a dynamic
//! parent gets the same rule at its new centre of mass. Units: metres, m/s, rad/s, kg.
//!
//! A point velocity longer than [`MAX_LINEAR_VELOCITY`] is shortened to just under it
//! ([`clamp_linear`]); only vectors above the clamp threshold change, every other one keeps its
//! bits. With a mass override `M` on the parent, a body that inherits mass gets the share
//! `M · s / S` ([`share`]), `s` the native shape mass of its shape and `S` the parent's, clamped
//! to `MIN_MASS..=MAX_MASS`.

use oxijolt::limits::{MAX_LINEAR_VELOCITY, MAX_MASS, MIN_MASS};
use oxijolt::{BodyRef, MotionType, Quat, RVec3, Vec3};

/// The parent's native motion at the start of its detach transaction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct ParentMotion {
    /// The native motion type.
    pub(crate) motion: MotionType,
    /// The centre of mass in world space, metres.
    pub(crate) com: RVec3,
    /// The linear velocity of the centre of mass, m/s.
    pub(crate) linear: Vec3,
    /// The angular velocity, rad/s.
    pub(crate) angular: Vec3,
    /// The body's origin in world space, metres.
    pub(crate) position: RVec3,
    /// The body's rotation.
    pub(crate) rotation: Quat,
}

impl ParentMotion {
    /// The motion of `body` now.
    pub(crate) fn read(body: &BodyRef<'_>) -> Self {
        Self {
            motion: body.motion_type(),
            com: body.center_of_mass_position(),
            linear: body.linear_velocity(),
            angular: body.angular_velocity(),
            position: body.position(),
            rotation: body.rotation(),
        }
    }

    /// The rigid velocity of the parent at `point` (world space, metres): `linear + angular ×
    /// (point − com)`, the offset subtracted in `Real` and narrowed to `f32`, then
    /// [`clamp_linear`]ed.
    #[allow(
        clippy::unnecessary_cast,
        reason = "`Real` is `f32` unless `double-precision` makes it `f64`"
    )]
    pub(crate) fn point_velocity(&self, point: RVec3) -> Vec3 {
        let d = [
            (point.x - self.com.x) as f32,
            (point.y - self.com.y) as f32,
            (point.z - self.com.z) as f32,
        ];
        let (v, w) = (self.linear, self.angular);
        clamp_linear(Vec3::new(
            v.x + (w.y * d[2] - w.z * d[1]),
            v.y + (w.z * d[0] - w.x * d[2]),
            v.z + (w.x * d[1] - w.y * d[0]),
        ))
    }
}

/// `v` shortened below [`MAX_LINEAR_VELOCITY`] when it is longer than `MAX · (1 − 1e-6)`: then
/// it is scaled per component in `f64` to the length `MAX · (1 − 1e-5)`, far enough under the
/// limit that Jolt's own `f32` length accepts it. A shorter vector is returned with its bits
/// unchanged, and so is a non-finite one (its creation then fails with a typed error).
pub(crate) fn clamp_linear(v: Vec3) -> Vec3 {
    let [x, y, z] = [v.x, v.y, v.z].map(f64::from);
    let length = (x * x + y * y + z * z).sqrt();
    let max = f64::from(MAX_LINEAR_VELOCITY);
    if !length.is_finite() || length <= max * (1.0 - 1e-6) {
        return v;
    }
    let factor = max * (1.0 - 1e-5) / length;
    Vec3::new(
        (x * factor) as f32,
        (y * factor) as f32,
        (z * factor) as f32,
    )
}

/// The share of the mass `whole` (kg) that a subset of shape mass `subset` takes of a whole of
/// shape mass `total`: `whole · subset / total` in `f64`, clamped to `MIN_MASS..=MAX_MASS`, then
/// narrowed to `f32`. `None` when the ratio is undefined: `total` not finite and positive,
/// `subset` not finite and non-negative, or `whole` not finite and positive. A zero `subset` is
/// defined and clamps to `MIN_MASS`.
pub(crate) fn share(whole: f32, subset: f32, total: f32) -> Option<f32> {
    let positive = |value: f32| value.is_finite() && value > 0.0;
    if !positive(total) || !positive(whole) || !(subset.is_finite() && subset >= 0.0) {
        return None;
    }
    let share = f64::from(whole) * f64::from(subset) / f64::from(total);
    Some(share.clamp(f64::from(MIN_MASS), f64::from(MAX_MASS)) as f32)
}
