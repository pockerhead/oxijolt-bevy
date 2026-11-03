//! Law 7, shape casts that start overlapping (App): `SpatialQuery::cast_shape` casts with Jolt's
//! default `return_deepest_point(false)`, and its contract only says that the depth and normal
//! of a start overlap are not reliable (and that there may be no hit). Each test pins what Jolt
//! reports in one scene, next to what `SpatialQuery::overlaps` reports at the same pose. The
//! scenes are observations, not rules: a nearby pose can behave differently.
//!
//! Depths are pinned to the values sampled from this build (default and `double-precision` agree
//! bit for bit) within `SAMPLE_TOLERANCE`; "no hit", distance 0, depth 0 and the sweep normals are
//! exact.

mod compounds_support;
mod queries_support;
mod support;

use bevy::prelude::*;
use oxijolt_bevy::{Collider, RigidBody};

use compounds_support::{cube, until_body};
use queries_support::{Filter, assert_close, cast_shape, overlaps};

const LATENCY: u32 = 4;

/// Slack around a sampled depth: far below the gaps between the depths pinned here (0.15 m and
/// more, and the 0.49 m between a near-zero reported depth and its real overlap), above the
/// last-bit drift of Jolt's solvers between compilers.
const SAMPLE_TOLERANCE: f32 = 1e-6;

/// A static unit box (half extent 0.5) centred at `(x, 0, 0)`.
fn spawn_box(app: &mut App, x: f32) -> Entity {
    spawn_static(app, cube(0.5), x)
}

/// A static `collider` centred at `(x, 0, 0)`.
fn spawn_static(app: &mut App, collider: Collider, x: f32) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Static,
            collider,
            Transform::from_xyz(x, 0.0, 0.0),
        ))
        .id()
}

#[test]
fn law7_query_shape_cast_box_inside_a_box_gives_no_hit() {
    // An axis-aligned unit box at the origin cast along +X into a unit box at x = 0.6: they overlap
    // by 0.4 m at the start and the overlap grows along the cast.
    let mut app = compounds_support::app(LATENCY, false);
    let target = spawn_box(&mut app, 0.6);
    until_body(&mut app, target, LATENCY + 4);

    let hit = cast_shape(
        &mut app,
        &cube(0.5),
        Vec3::ZERO,
        Quat::IDENTITY,
        Dir3::X,
        5.0,
        &Filter::all(),
    )
    .expect("valid cast");
    assert_eq!(
        hit, None,
        "an axis-aligned box cast starting inside a box has no hit"
    );

    // Contrast: `overlaps` at the same pose reports the real depth.
    let hits = overlaps(
        &mut app,
        &cube(0.5),
        Vec3::ZERO,
        Quat::IDENTITY,
        &Filter::all(),
    )
    .expect("valid overlap");
    let [overlap] = hits[..] else {
        panic!("one overlap with the target: {hits:?}");
    };
    assert_eq!(overlap.entity, target);
    assert_close(
        overlap.penetration_depth,
        0.399_999_98,
        SAMPLE_TOLERANCE,
        "the real overlap",
    );

    // Witness: the same box cast from behind the target hits it, so only the start overlap is lost.
    let from_behind = cast_shape(
        &mut app,
        &cube(0.5),
        Vec3::new(-2.0, 0.0, 0.0),
        Quat::IDENTITY,
        Dir3::X,
        5.0,
        &Filter::all(),
    )
    .expect("valid cast");
    assert!(
        from_behind.is_some_and(|hit| hit.entity == target && hit.distance > 0.0),
        "GATE broken: the target is not hit from behind: {from_behind:?}"
    );
}

#[test]
fn law7_query_shape_cast_sphere_centre_inside_a_box_ranks_below_a_shallow_overlap() {
    // A sphere of radius 0.25 at the origin cast along +X. The core box at x = 0.3 holds its centre
    // (real depth 0.45); the shell box at x = 0.6 overlaps only its rim (real depth 0.15). Either
    // spawn order: the shell box wins with its real depth, the core box reports depth 0.
    let radius = 0.25;
    for core_first in [false, true] {
        let mut app = compounds_support::app(LATENCY, false);
        let (core, shell) = if core_first {
            let core = spawn_box(&mut app, 0.3);
            (core, spawn_box(&mut app, 0.6))
        } else {
            let shell = spawn_box(&mut app, 0.6);
            (spawn_box(&mut app, 0.3), shell)
        };
        let core_id = until_body(&mut app, core, LATENCY + 4);
        let shell_id = until_body(&mut app, shell, LATENCY + 4);
        let sphere = Collider::sphere(radius).expect("valid sphere");
        let cast = |app: &mut App, filter: &Filter| {
            cast_shape(
                app,
                &sphere,
                Vec3::ZERO,
                Quat::IDENTITY,
                Dir3::X,
                5.0,
                filter,
            )
            .expect("valid cast")
            .expect("a hit")
        };

        let hit = cast(&mut app, &Filter::all());
        assert_eq!(
            (hit.entity, hit.body, hit.distance),
            (shell, shell_id, 0.0),
            "core first {core_first}: the shallow overlap wins"
        );
        assert_close(
            hit.penetration_depth,
            0.149_999_98,
            SAMPLE_TOLERANCE,
            "the shell box's reported depth",
        );

        let hit = cast(&mut app, &Filter::excluding(&[shell]));
        assert_eq!(
            (hit.entity, hit.body, hit.distance, hit.penetration_depth),
            (core, core_id, 0.0, 0.0),
            "core first {core_first}: the box holding the centre reports depth 0"
        );

        // Contrast: `overlaps` at the same pose reports the real depths, the core box deeper.
        let hits = overlaps(
            &mut app,
            &sphere,
            Vec3::ZERO,
            Quat::IDENTITY,
            &Filter::all(),
        )
        .expect("valid overlap");
        let depth_of = |entity: Entity| {
            let found: Vec<_> = hits.iter().filter(|hit| hit.entity == entity).collect();
            let [hit] = found[..] else {
                panic!("one overlap per box: {hits:?}");
            };
            hit.penetration_depth
        };
        assert_eq!(hits.len(), 2, "both boxes overlap: {hits:?}");
        assert_close(
            depth_of(core),
            0.45,
            SAMPLE_TOLERANCE,
            "the core box's real depth",
        );
        assert_close(
            depth_of(shell),
            0.149_999_96,
            SAMPLE_TOLERANCE,
            "the shell box's real depth",
        );
    }
}

#[test]
fn law7_query_shape_cast_rotated_box_inside_a_box_hits_with_a_near_zero_depth() {
    // The box scene above with the query box rotated 0.2 rad about Z: the same start overlap moving
    // further in, but the cast hits the target at distance 0 with a near-zero reported depth, while
    // the real overlap is about 0.49 m. A box inside a box does not always give no hit.
    let mut app = compounds_support::app(LATENCY, false);
    let target = spawn_box(&mut app, 0.6);
    until_body(&mut app, target, LATENCY + 4);
    let rotation = Quat::from_rotation_z(0.2);

    let hit = cast_shape(
        &mut app,
        &cube(0.5),
        Vec3::ZERO,
        rotation,
        Dir3::X,
        5.0,
        &Filter::all(),
    )
    .expect("valid cast")
    .expect("the rotated box hits the target");
    assert_eq!((hit.entity, hit.distance), (target, 0.0), "a start overlap");
    assert_close(
        hit.penetration_depth,
        1.192_092_9e-7,
        SAMPLE_TOLERANCE,
        "the reported depth",
    );

    // Contrast: `overlaps` at the same pose reports the real depth.
    let hits = overlaps(&mut app, &cube(0.5), Vec3::ZERO, rotation, &Filter::all())
        .expect("valid overlap");
    let [overlap] = hits[..] else {
        panic!("one overlap with the target: {hits:?}");
    };
    assert_eq!(overlap.entity, target);
    assert_close(
        overlap.penetration_depth,
        0.489_367_93,
        SAMPLE_TOLERANCE,
        "the real overlap",
    );
}

#[test]
fn law7_query_shape_cast_sphere_0_6_off_a_larger_sphere_centre_moving_towards_it() {
    // A sphere of radius 0.25 at the origin cast along +X; a sphere of radius 1 centred at x = 0.6
    // holds the query sphere's centre. In this scene the reported depth equals the analytic
    // overlap, 1 + 0.25 - 0.6 = 0.65 m (compare the concentric scene below, which reports 0).
    let mut app = compounds_support::app(LATENCY, false);
    let target = spawn_static(&mut app, Collider::sphere(1.0).expect("valid sphere"), 0.6);
    until_body(&mut app, target, LATENCY + 4);
    let sphere = Collider::sphere(0.25).expect("valid sphere");

    let hit = cast_shape(
        &mut app,
        &sphere,
        Vec3::ZERO,
        Quat::IDENTITY,
        Dir3::X,
        5.0,
        &Filter::all(),
    )
    .expect("valid cast")
    .expect("a hit");
    assert_eq!((hit.entity, hit.distance), (target, 0.0), "a start overlap");
    assert_close(
        hit.penetration_depth,
        0.65,
        SAMPLE_TOLERANCE,
        "the reported depth",
    );

    let hits = overlaps(
        &mut app,
        &sphere,
        Vec3::ZERO,
        Quat::IDENTITY,
        &Filter::all(),
    )
    .expect("valid overlap");
    let [overlap] = hits[..] else {
        panic!("one overlap with the target: {hits:?}");
    };
    assert_eq!(overlap.entity, target);
    assert_close(
        overlap.penetration_depth,
        0.65,
        SAMPLE_TOLERANCE,
        "the real overlap",
    );
}

#[test]
fn law7_query_shape_cast_sphere_centre_inside_a_box_normal_follows_the_sweep() {
    // A sphere of radius 0.25 at the origin inside the unit box at x = 0.3 (faces at x = -0.2 and
    // x = 0.8), cast along +X (further in) and along -X (out through the near face). Jolt finds no
    // contact direction and takes the cast direction, so both casts hit at distance 0 with depth 0
    // and the normal is minus the cast direction: moving out does not drop the hit.
    let mut app = compounds_support::app(LATENCY, false);
    let target = spawn_box(&mut app, 0.3);
    until_body(&mut app, target, LATENCY + 4);
    let sphere = Collider::sphere(0.25).expect("valid sphere");

    for direction in [Dir3::X, Dir3::NEG_X] {
        let hit = cast_shape(
            &mut app,
            &sphere,
            Vec3::ZERO,
            Quat::IDENTITY,
            direction,
            5.0,
            &Filter::all(),
        )
        .expect("valid cast")
        .expect("a hit in either direction");
        assert_eq!(
            (hit.entity, hit.distance, hit.penetration_depth, hit.normal),
            (target, 0.0, 0.0, -Vec3::from(direction)),
            "direction {direction:?}: a start overlap whose normal is minus the cast direction"
        );
    }

    // Contrast: `overlaps` at the same pose reports the real depth, 0.25 + 0.5 - 0.3 = 0.45 m.
    let hits = overlaps(
        &mut app,
        &sphere,
        Vec3::ZERO,
        Quat::IDENTITY,
        &Filter::all(),
    )
    .expect("valid overlap");
    let [overlap] = hits[..] else {
        panic!("one overlap with the target: {hits:?}");
    };
    assert_eq!(overlap.entity, target);
    assert_close(
        overlap.penetration_depth,
        0.45,
        SAMPLE_TOLERANCE,
        "the real overlap",
    );
}

#[test]
fn law7_query_shape_cast_sphere_concentric_with_a_larger_sphere() {
    // A sphere of radius 0.25 at the origin cast along +X inside a sphere of radius 1 also centred
    // at the origin (analytic overlap 1.25 m). Observed: a hit at distance 0 with depth 0 and the
    // normal minus the cast direction; `overlaps` at the same pose reports 1.2064496 m.
    let mut app = compounds_support::app(LATENCY, false);
    let target = spawn_static(&mut app, Collider::sphere(1.0).expect("valid sphere"), 0.0);
    until_body(&mut app, target, LATENCY + 4);
    let sphere = Collider::sphere(0.25).expect("valid sphere");

    let hit = cast_shape(
        &mut app,
        &sphere,
        Vec3::ZERO,
        Quat::IDENTITY,
        Dir3::X,
        5.0,
        &Filter::all(),
    )
    .expect("valid cast")
    .expect("a hit");
    assert_eq!(
        (hit.entity, hit.distance, hit.penetration_depth, hit.normal),
        (target, 0.0, 0.0, Vec3::NEG_X),
        "the concentric start overlap"
    );

    let hits = overlaps(
        &mut app,
        &sphere,
        Vec3::ZERO,
        Quat::IDENTITY,
        &Filter::all(),
    )
    .expect("valid overlap");
    let [overlap] = hits[..] else {
        panic!("one overlap with the target: {hits:?}");
    };
    assert_eq!(overlap.entity, target);
    assert_close(
        overlap.penetration_depth,
        1.206_449_6,
        SAMPLE_TOLERANCE,
        "the overlap depth",
    );
}

#[test]
fn law7_query_shape_cast_sphere_0_01_off_a_larger_sphere_centre_moving_away() {
    // The concentric scene with the query sphere at x = 0.01, cast along +X (away from the target's
    // centre). Observed: no hit at all, while `overlaps` reports the analytic 1.25 - 0.01 = 1.24 m.
    let mut app = compounds_support::app(LATENCY, false);
    let target = spawn_static(&mut app, Collider::sphere(1.0).expect("valid sphere"), 0.0);
    until_body(&mut app, target, LATENCY + 4);
    let sphere = Collider::sphere(0.25).expect("valid sphere");
    let position = Vec3::new(0.01, 0.0, 0.0);

    let hit = cast_shape(
        &mut app,
        &sphere,
        position,
        Quat::IDENTITY,
        Dir3::X,
        5.0,
        &Filter::all(),
    )
    .expect("valid cast");
    assert_eq!(hit, None, "the start overlap gives no hit");

    let hits = overlaps(&mut app, &sphere, position, Quat::IDENTITY, &Filter::all())
        .expect("valid overlap");
    let [overlap] = hits[..] else {
        panic!("one overlap with the target: {hits:?}");
    };
    assert_eq!(overlap.entity, target);
    assert_close(
        overlap.penetration_depth,
        1.24,
        SAMPLE_TOLERANCE,
        "the overlap depth",
    );
}
