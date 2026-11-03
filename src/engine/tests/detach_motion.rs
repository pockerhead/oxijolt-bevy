//! The helpers of a detach from a moving parent: mass shares, their clamps and undefined ratios,
//! and the linear velocity clamp, which only touches vectors above its threshold and gives
//! vectors Jolt accepts.

use oxijolt::limits::{MAX_LINEAR_VELOCITY, MAX_MASS, MIN_MASS};
use oxijolt::{BodySettings, PhysicsWorld, Shape, Vec3, WorldSettings};

use super::support::TestResult;
use crate::engine::detach_motion::{clamp_linear, share};

/// The next representable `f32` above `value` (positive, finite).
fn ulp_up(value: f32) -> f32 {
    f32::from_bits(value.to_bits() + 1)
}

/// The next representable `f32` below `value` (positive, finite).
fn ulp_down(value: f32) -> f32 {
    f32::from_bits(value.to_bits() - 1)
}

#[test]
fn shares_of_a_partition_sum_to_the_whole() {
    let parts = [0.3_f32, 1.7, 12.5, 0.01, 85.49];
    let total: f32 = parts.iter().sum();
    let whole = 4321.0_f32;
    let sum: f64 = parts
        .iter()
        .map(|&part| f64::from(share(whole, part, total).expect("a defined share")))
        .sum();
    let relative = (sum - f64::from(whole)).abs() / f64::from(whole);
    assert!(relative <= 1e-6, "sum {sum} of whole {whole}: {relative}");
}

#[test]
fn shares_clamp_at_the_mass_limits() {
    assert_eq!(share(2.0e6, 3.0, 3.0), Some(MAX_MASS));
    assert_eq!(share(1.0e-3, 1.0, 2.0), Some(MIN_MASS));
    // A zero subset is a defined share and clamps to the floor.
    assert_eq!(share(5.0, 0.0, 2.0), Some(MIN_MASS));
}

#[test]
fn the_share_clamp_boundary_is_bit_exact() {
    // Samples produced by `share` itself: the limit is kept, one ulp beyond it is clamped and one
    // ulp inside it is kept.
    let at_max = share(MAX_MASS, 1.0, 1.0).expect("defined");
    assert_eq!(at_max.to_bits(), MAX_MASS.to_bits());
    let beyond_max = share(ulp_up(MAX_MASS), 1.0, 1.0).expect("defined");
    assert_eq!(beyond_max.to_bits(), MAX_MASS.to_bits());
    let inside_max = share(ulp_down(MAX_MASS), 1.0, 1.0).expect("defined");
    assert_eq!(inside_max.to_bits(), ulp_down(MAX_MASS).to_bits());

    let at_min = share(MIN_MASS, 1.0, 1.0).expect("defined");
    assert_eq!(at_min.to_bits(), MIN_MASS.to_bits());
    let beyond_min = share(ulp_down(MIN_MASS), 1.0, 1.0).expect("defined");
    assert_eq!(beyond_min.to_bits(), MIN_MASS.to_bits());
    let inside_min = share(ulp_up(MIN_MASS), 1.0, 1.0).expect("defined");
    assert_eq!(inside_min.to_bits(), ulp_up(MIN_MASS).to_bits());
}

#[test]
fn an_undefined_ratio_has_no_share() {
    for total in [0.0, -0.0, f32::NAN, f32::INFINITY, -1.0] {
        assert_eq!(share(1.0, 0.5, total), None, "total {total}");
    }
    for subset in [-1.0, f32::NAN, f32::INFINITY] {
        assert_eq!(share(1.0, subset, 2.0), None, "subset {subset}");
    }
    for whole in [0.0, -1.0, f32::NAN, f32::INFINITY] {
        assert_eq!(share(whole, 1.0, 2.0), None, "whole {whole}");
    }
}

fn bits(v: Vec3) -> [u32; 3] {
    [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()]
}

fn length(v: Vec3) -> f64 {
    let [x, y, z] = [v.x, v.y, v.z].map(f64::from);
    (x * x + y * y + z * z).sqrt()
}

#[test]
fn the_linear_clamp_keeps_slower_vectors_bit_identical() {
    let threshold = f64::from(MAX_LINEAR_VELOCITY) * (1.0 - 1e-6);
    for v in [
        Vec3::ZERO,
        Vec3::new(-0.0, 0.0, -0.0),
        Vec3::new(3.0, 1.0, 0.0),
        Vec3::new(0.0, -499.0, 0.0),
        Vec3::new(1e-30, -2.5, 7.0),
        Vec3::new(288.0, 288.0, 288.0),
    ] {
        assert!(
            length(v) <= threshold,
            "GATE broken: {v:?} is above the threshold"
        );
        assert_eq!(bits(clamp_linear(v)), bits(v), "{v:?}");
    }
    let nan = clamp_linear(Vec3::new(f32::NAN, 0.0, 0.0));
    assert!(nan.x.is_nan());
}

#[test]
fn clamped_vectors_are_accepted_natively() -> TestResult {
    let max = MAX_LINEAR_VELOCITY;
    let diagonal = 1.0 / 3.0_f32.sqrt();
    let mut world = PhysicsWorld::new(WorldSettings::default().gravity(Vec3::ZERO))?;
    let cube = Shape::new_box(Vec3::new(0.5, 0.5, 0.5))?;
    for size in [600.0, max * (1.0 - 1e-7)] {
        for direction in [
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(diagonal, diagonal, -diagonal),
        ] {
            let v = Vec3::new(direction.x * size, direction.y * size, direction.z * size);
            let clamped = clamp_linear(v);
            assert!(length(clamped) < f64::from(max), "{v:?} -> {clamped:?}");
            let id =
                world.create_body(&cube, &BodySettings::new_dynamic().linear_velocity(clamped))?;
            world.body_mut(id)?.set_linear_velocity(clamped)?;
            world.remove_body(id)?;
        }
    }
    Ok(())
}
