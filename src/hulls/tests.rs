use std::sync::Arc;
use std::thread;

use bevy::math::{Quat, Vec3};
use bevy::tasks::{TaskPoolBuilder, block_on};

use super::thickness::{check_radius, thickness};
use super::{ColliderError, HullSource};

/// The corners of an axis-aligned box of half extents `half` around `centre`.
fn corners(half: Vec3, centre: Vec3) -> Vec<Vec3> {
    let mut points = Vec::new();
    for x in [-1.0, 1.0] {
        for y in [-1.0, 1.0] {
            for z in [-1.0, 1.0] {
                points.push(centre + half * Vec3::new(x, y, z));
            }
        }
    }
    points
}

/// A deterministic cloud of `n` points on a squashed sphere.
fn cloud(n: usize) -> Vec<Vec3> {
    (0..n)
        .map(|i| {
            let t = i as f32 * 2.399_963;
            let y = 1.0 - 2.0 * (i as f32 + 0.5) / n as f32;
            let r = (1.0 - y * y).sqrt();
            Vec3::new(r * t.cos() * 0.8, y * 0.5, r * t.sin() * 1.2)
        })
        .collect()
}

fn source(points: Vec<Vec3>, radius: Option<f32>) -> Arc<HullSource> {
    Arc::new(HullSource::new(points.into(), radius).expect("the cheap checks pass"))
}

fn bytes(source: &HullSource) -> Vec<u8> {
    source
        .resolve()
        .expect("the hull builds")
        .save_binary_state()
        .expect("the shape saves")
}

#[test]
fn hull_resolve_publishes_one_arc() {
    let hull = source(cloud(24), None);
    let threads: Vec<_> = (0..2)
        .map(|_| {
            let hull = Arc::clone(&hull);
            thread::spawn(move || hull.resolve().expect("the hull builds"))
        })
        .collect();
    let shapes: Vec<_> = threads
        .into_iter()
        .map(|t| t.join().expect("no panic"))
        .collect();
    assert!(Arc::ptr_eq(&shapes[0], &shapes[1]), "one published Arc");
    let main = hull.resolve().expect("the hull builds");
    assert!(Arc::ptr_eq(&main, &shapes[0]), "later calls take the cell");
    assert_eq!(
        shapes[0].save_binary_state().expect("saves"),
        shapes[1].save_binary_state().expect("saves")
    );
    let executions = hull.cook_executions();
    assert!(
        (1..=2).contains(&executions),
        "{executions} cooks of one source"
    );
    let _ = hull.resolve();
    assert_eq!(
        hull.cook_executions(),
        executions,
        "a set cell cooks nothing"
    );
}

#[test]
fn hull_bytes_equal_across_threads_and_order() {
    let pool = TaskPoolBuilder::new().num_threads(2).build();
    let points = cloud(32);
    let on_pool = |hull: Arc<HullSource>| block_on(pool.spawn(async move { bytes(&hull) }));

    let (main_first, pool_second) = (source(points.clone(), None), source(points.clone(), None));
    let a = bytes(&main_first);
    let b = on_pool(pool_second);
    let (pool_first, main_second) = (source(points.clone(), None), source(points.clone(), None));
    let c = on_pool(pool_first);
    let d = bytes(&main_second);
    assert_eq!(a, b, "main thread, then pool");
    assert_eq!(c, d, "pool, then main thread");
    assert_eq!(a, c, "both orders");

    let mut moved = points;
    moved[0].x = moved[0].x.next_up();
    assert_ne!(
        a,
        bytes(&source(moved, None)),
        "the bytes see one ulp of input"
    );
}

/// The largest radius the policy must accept for `points`, from the thickness it computes: the
/// largest `f32` whose double does not exceed it.
fn largest_passing(points: &[Vec3]) -> f32 {
    let t = thickness(points).expect("a supporting plane");
    let mut r = (t / 2.0) as f32;
    while 2.0 * f64::from(r) > t {
        r = r.next_down();
    }
    while 2.0 * f64::from(r.next_up()) <= t {
        r = r.next_up();
    }
    r
}

#[test]
fn thickness_equality_passes_next_up_fails() {
    // Through the cook: the unit cube, width exactly 1.
    let cube = corners(Vec3::splat(0.5), Vec3::ZERO);
    assert_eq!(thickness(&cube), Ok(1.0));
    assert!(
        source(cube.clone(), Some(0.5)).resolve().is_ok(),
        "2r == thickness passes"
    );
    let over = 0.5_f32.next_up();
    assert_eq!(
        source(cube.clone(), Some(over)).resolve().err(),
        Some(ColliderError::ConvexRadiusTooLarge {
            convex_radius: over,
            thickness: 1.0
        })
    );

    // Rotated, offset, with interior points: the width stays 1 within rounding, and the operator
    // is pinned at the computed value, which need not be an f32.
    let rotation = Quat::from_euler(bevy::math::EulerRot::XYZ, 0.3, -0.7, 1.1);
    let rotated: Vec<Vec3> = cube.iter().map(|&p| rotation * p).collect();
    let offset: Vec<Vec3> = cube
        .iter()
        .map(|&p| p + Vec3::new(7.0, -3.0, 11.0))
        .collect();
    let mut interior = cube.clone();
    interior.extend([Vec3::ZERO, Vec3::splat(0.25), Vec3::new(-0.1, 0.3, 0.2)]);
    let thin = corners(Vec3::new(0.5, 0.5, 0.05), Vec3::ZERO);
    for (name, points, width) in [
        ("rotated", &rotated, 1.0),
        ("offset", &offset, 1.0),
        ("interior", &interior, 1.0),
        ("thin", &thin, f64::from(0.05_f32) * 2.0),
    ] {
        let t = thickness(points).expect("a supporting plane");
        assert!((t - width).abs() < 1e-6, "{name}: thickness {t}");
        let r = largest_passing(points);
        assert_eq!(
            check_radius(points, r),
            Ok(()),
            "{name}: 2r <= thickness passes"
        );
        assert!(
            matches!(
                check_radius(points, r.next_up()),
                Err(ColliderError::ConvexRadiusTooLarge { .. })
            ),
            "{name}: one ulp more fails"
        );
    }
    let t = thickness(&rotated).expect("a supporting plane");
    assert_ne!(
        f64::from(t as f32),
        t,
        "GATE broken: the rotated width is an f32"
    );
}

#[test]
fn default_radius_keeps_native_clamp() {
    // 2 cm thick: below twice Jolt's default radius of 0.05 m.
    let thin = corners(Vec3::new(0.5, 0.5, 0.01), Vec3::ZERO);
    assert!(
        source(thin.clone(), None).resolve().is_ok(),
        "the default radius is Jolt's to clamp"
    );
    assert!(matches!(
        source(thin, Some(0.05)).resolve(),
        Err(ColliderError::ConvexRadiusTooLarge { .. })
    ));
}
