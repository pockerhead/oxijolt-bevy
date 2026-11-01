//! Conversions between Bevy's math types and oxijolt's, through mint.
//!
//! Every conversion copies the fields: no axis remap, no normalization and no narrowing, so a value
//! converted there and back keeps its bits. Both frames are Y-up and right-handed.
//!
//! oxijolt's world positions use [`oxijolt::Real`], `f32` by default and `f64` with
//! `double-precision`. The Bevy type for them follows the actual `Real` (`Vec3` or `DVec3`), so the
//! width cannot disagree with the linked oxijolt even when another crate enables the feature.

use bevy::math::{DVec3, Quat, Vec3};
use oxijolt::Real;

/// Maps oxijolt's `Real` to the Bevy vector of the same width.
pub(crate) trait RealScalar {
    /// The Bevy vector whose components have this width.
    type BevyVec3;

    /// A quiet NaN with a nonzero payload, for bit-exactness tests.
    #[cfg(test)]
    fn quiet_nan_with_payload() -> Self;
}

impl RealScalar for f32 {
    type BevyVec3 = Vec3;

    #[cfg(test)]
    fn quiet_nan_with_payload() -> Self {
        f32::from_bits(0x7fc0_1234)
    }
}

impl RealScalar for f64 {
    type BevyVec3 = DVec3;

    #[cfg(test)]
    fn quiet_nan_with_payload() -> Self {
        f64::from_bits(0x7ff8_0000_0000_1234)
    }
}

/// The Bevy vector for oxijolt world positions (`RVec3`).
pub(crate) type RealVec3 = <Real as RealScalar>::BevyVec3;

/// A Bevy direction, velocity or offset as an oxijolt `Vec3`.
#[cfg_attr(
    not(test),
    expect(dead_code, reason = "used by the sync systems of the next milestone")
)]
pub(crate) fn vec3_to_jolt(value: Vec3) -> oxijolt::Vec3 {
    let mint: mint::Vector3<f32> = value.into();
    mint.into()
}

/// An oxijolt `Vec3` as a Bevy `Vec3`.
#[cfg_attr(
    not(test),
    expect(dead_code, reason = "used by the sync systems of the next milestone")
)]
pub(crate) fn vec3_from_jolt(value: oxijolt::Vec3) -> Vec3 {
    let mint: mint::Vector3<f32> = value.into();
    mint.into()
}

/// A Bevy world position as an oxijolt `RVec3`.
#[cfg_attr(
    not(test),
    expect(dead_code, reason = "used by the sync systems of the next milestone")
)]
pub(crate) fn rvec3_to_jolt(value: RealVec3) -> oxijolt::RVec3 {
    let mint: mint::Vector3<Real> = value.into();
    mint.into()
}

/// An oxijolt `RVec3` as a Bevy world position.
#[cfg_attr(
    not(test),
    expect(dead_code, reason = "used by the sync systems of the next milestone")
)]
pub(crate) fn rvec3_from_jolt(value: oxijolt::RVec3) -> RealVec3 {
    let mint: mint::Vector3<Real> = value.into();
    mint.into()
}

/// A Bevy rotation as an oxijolt `Quat`.
#[cfg_attr(
    not(test),
    expect(dead_code, reason = "used by the sync systems of the next milestone")
)]
pub(crate) fn quat_to_jolt(value: Quat) -> oxijolt::Quat {
    let mint: mint::Quaternion<f32> = value.into();
    mint.into()
}

/// An oxijolt `Quat` as a Bevy rotation.
#[cfg_attr(
    not(test),
    expect(dead_code, reason = "used by the sync systems of the next milestone")
)]
pub(crate) fn quat_from_jolt(value: oxijolt::Quat) -> Quat {
    let mint: mint::Quaternion<f32> = value.into();
    mint.into()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `f32` values whose bits a lossy conversion would change.
    fn awkward_f32() -> [f32; 6] {
        [
            -0.0,
            f32::MIN_POSITIVE / 2.0,
            f32::MAX,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::quiet_nan_with_payload(),
        ]
    }

    /// The same set at the width of `Real`.
    fn awkward_real() -> [Real; 6] {
        [
            -0.0,
            Real::MIN_POSITIVE / 2.0,
            Real::MAX,
            Real::INFINITY,
            Real::NEG_INFINITY,
            Real::quiet_nan_with_payload(),
        ]
    }

    fn assert_vec3_bits(bevy: Vec3, jolt: oxijolt::Vec3) {
        assert_eq!(jolt.x.to_bits(), bevy.x.to_bits());
        assert_eq!(jolt.y.to_bits(), bevy.y.to_bits());
        assert_eq!(jolt.z.to_bits(), bevy.z.to_bits());
    }

    fn assert_rvec3_bits(bevy: RealVec3, jolt: oxijolt::RVec3) {
        assert_eq!(jolt.x.to_bits(), bevy.x.to_bits());
        assert_eq!(jolt.y.to_bits(), bevy.y.to_bits());
        assert_eq!(jolt.z.to_bits(), bevy.z.to_bits());
    }

    fn assert_quat_bits(bevy: Quat, jolt: oxijolt::Quat) {
        assert_eq!(jolt.x.to_bits(), bevy.x.to_bits());
        assert_eq!(jolt.y.to_bits(), bevy.y.to_bits());
        assert_eq!(jolt.z.to_bits(), bevy.z.to_bits());
        assert_eq!(jolt.w.to_bits(), bevy.w.to_bits());
    }

    fn check_vec3(value: Vec3) {
        let jolt = vec3_to_jolt(value);
        assert_vec3_bits(value, jolt);
        let back = vec3_from_jolt(jolt);
        assert_vec3_bits(back, jolt);
    }

    fn check_rvec3(value: RealVec3) {
        let jolt = rvec3_to_jolt(value);
        assert_rvec3_bits(value, jolt);
        let back = rvec3_from_jolt(jolt);
        assert_rvec3_bits(back, jolt);
    }

    fn check_quat(value: Quat) {
        let jolt = quat_to_jolt(value);
        assert_quat_bits(value, jolt);
        let back = quat_from_jolt(jolt);
        assert_quat_bits(back, jolt);
    }

    #[test]
    fn vec3_fields_and_round_trip() {
        check_vec3(Vec3::new(1.0, 2.0, 3.0));
        check_vec3(Vec3::new(-0.5, 7.25, -1e-3));
    }

    #[test]
    fn rvec3_fields_and_round_trip() {
        check_rvec3(RealVec3::new(1.0, 2.0, 3.0));
        check_rvec3(RealVec3::new(-0.5, 7.25, -1e-3));
    }

    #[test]
    fn quat_fields_and_round_trip() {
        let value = Quat::from_xyzw(1.0, 2.0, 3.0, 4.0);
        let mint: mint::Quaternion<f32> = quat_to_jolt(value).into();
        assert_eq!(mint.v.x.to_bits(), value.x.to_bits());
        assert_eq!(mint.v.y.to_bits(), value.y.to_bits());
        assert_eq!(mint.v.z.to_bits(), value.z.to_bits());
        assert_eq!(mint.s.to_bits(), value.w.to_bits());
        check_quat(value);
        check_quat(Quat::from_xyzw(0.0, 0.0, 0.0, 1.0));
    }

    #[test]
    fn awkward_bits_survive() {
        let values = awkward_f32();
        for (i, &a) in values.iter().enumerate() {
            let b = values[(i + 1) % values.len()];
            let c = values[(i + 2) % values.len()];
            let d = values[(i + 3) % values.len()];
            check_vec3(Vec3::new(a, b, c));
            check_quat(Quat::from_xyzw(a, b, c, d));
        }
        let reals = awkward_real();
        for (i, &a) in reals.iter().enumerate() {
            let b = reals[(i + 1) % reals.len()];
            let c = reals[(i + 2) % reals.len()];
            check_rvec3(RealVec3::new(a, b, c));
        }
    }

    #[cfg(feature = "double-precision")]
    #[test]
    fn real_is_f64_with_double_precision() {
        assert_eq!(size_of::<Real>(), 8);
    }
}
