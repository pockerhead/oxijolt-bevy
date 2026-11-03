//! Law 7, queries on compound, hull and scaled geometry (App): hits name the compound child
//! through the committed geometry (a despawned child is skipped by every query, which reaches the
//! child behind it, until the rebuild lands; a living leaver is named until then; a detached
//! child names its own body; a pending revision is not visible), children of one compound stay
//! distinct colliders with exact ties going to the lowest sub-shape, overlaps keep the deepest
//! contact per collider, rays starting inside convex leaves report a zero normal, hits lie on the
//! committed surfaces of scaled, mirrored and hull leaves and children, and hull query shapes are
//! placed at their pose and fail with the cook error. `JoltEntities::collider_of` gives `None` for a
//! sub-shape id that leads to no child, and for one invalidated by a rebuild.
//!
//! Witnesses that read the code under test or the native world run after each verdict.

mod compounds_support;
mod queries_support;
mod support;

use bevy::prelude::*;
use oxijolt_bevy::{Collider, DetachCollider, JoltWorld, RigidBody, SpatialQueryError};

use compounds_support::{collider_of, cube, rebuilds, spawn_compound, tick, until_body};
use queries_support::{
    Filter, assert_close, assert_near, cast_ray, cast_shape, native_ray_all,
    native_sphere_cast_all, overlaps, ray_hits,
};

/// The origin of the probe rays and sphere casts: from x = -5 along +X over 20 m.
const ORIGIN: Vec3 = Vec3::new(-5.0, 0.0, 0.0);

/// Build latency of the compound geometry: long enough to observe the window before a rebuild.
const LATENCY: u32 = 4;

const RAY_TOLERANCE: f32 = 1e-4;

fn app() -> App {
    compounds_support::app(LATENCY, false)
}

fn sphere() -> Collider {
    Collider::sphere(0.25).expect("valid sphere")
}

/// A slab over x in [-2, 5] around the +X line: overlaps every probe target on it.
fn slab() -> (Collider, Vec3) {
    (
        Collider::cuboid(Vec3::new(3.5, 0.4, 0.4)).expect("valid slab"),
        Vec3::new(1.5, 0.0, 0.0),
    )
}

/// A static compound at the origin with a front child at x = 0 and a rear child at x = 3.
fn front_and_rear(app: &mut App) -> (Entity, Entity, Entity) {
    let (parent, children) = spawn_compound(
        app,
        RigidBody::Static,
        Transform::IDENTITY,
        vec![
            (cube(0.5), Transform::from_xyz(0.0, 0.0, 0.0)),
            (cube(0.5), Transform::from_xyz(3.0, 0.0, 0.0)),
        ],
    );
    until_body(app, parent, LATENCY + 4);
    (parent, children[0], children[1])
}

/// Ticks until the committed geometry publications grow, at most `limit` ticks; checks `during`
/// before every tick while they have not.
fn until_rebuild(app: &mut App, limit: u32, mut during: impl FnMut(&mut App)) {
    let before = rebuilds(app);
    for _ in 0..limit {
        if rebuilds(app) > before {
            return;
        }
        during(app);
        tick(app);
    }
    assert!(rebuilds(app) > before, "GATE broken: no rebuild landed");
}

/// `(entity, collider)` of every ray hit along +X from [`ORIGIN`].
fn ray_names(app: &mut App, filter: &Filter) -> Vec<(Entity, Entity)> {
    ray_hits(app, ORIGIN, Dir3::X, 20.0, filter)
        .expect("valid ray")
        .iter()
        .map(|hit| (hit.entity, hit.collider))
        .collect()
}

fn first_name(app: &mut App, filter: &Filter) -> Option<(Entity, Entity)> {
    cast_ray(app, ORIGIN, Dir3::X, 20.0, filter)
        .expect("valid ray")
        .map(|hit| (hit.entity, hit.collider))
}

fn overlap_names(app: &mut App) -> Vec<(Entity, Entity)> {
    let (shape, at) = slab();
    overlaps(app, &shape, at, Quat::IDENTITY, &Filter::all())
        .expect("valid overlap")
        .iter()
        .map(|hit| (hit.entity, hit.collider))
        .collect()
}

fn sphere_cast(app: &mut App, y: f32) -> Result<Option<(Entity, Entity)>, SpatialQueryError> {
    let origin = Vec3::new(-5.0, y, 0.0);
    cast_shape(
        app,
        &sphere(),
        origin,
        Quat::IDENTITY,
        Dir3::X,
        20.0,
        &Filter::all(),
    )
    .map(|hit| hit.map(|hit| (hit.entity, hit.collider)))
}

#[test]
fn law7_query_despawned_compound_child_is_skipped_until_the_rebuild() {
    let mut app = app();
    let (parent, front, rear) = front_and_rear(&mut app);
    let all = Filter::all();
    assert_eq!(
        sphere_cast(&mut app, 0.0),
        Ok(Some((parent, front))),
        "a live child cast"
    );
    assert_eq!(sphere_cast(&mut app, 5.0), Ok(None), "a cast that misses");

    app.world_mut().entity_mut(front).despawn();
    let mut windows = 0;
    until_rebuild(&mut app, LATENCY + 4, |app| {
        windows += 1;
        assert_eq!(
            ray_names(app, &all),
            [(parent, rear)],
            "ray_hits skips the dead child"
        );
        assert_eq!(
            first_name(app, &all),
            Some((parent, rear)),
            "cast_ray reaches the rear"
        );
        assert_eq!(
            overlap_names(app),
            [(parent, rear)],
            "overlaps skips the dead child"
        );
        assert_eq!(
            sphere_cast(app, 0.0),
            Ok(Some((parent, rear))),
            "cast_shape skips the dead child and reaches the rear"
        );
        // Witness: the native geometry still holds the dead child.
        let id = support::body_of(app, parent).expect("the parent is live");
        let native: Vec<_> = native_ray_all(app, ORIGIN, Vec3::X * 20.0);
        assert!(
            native.len() == 2 && native.iter().all(|(body, _)| *body == id),
            "GATE broken: native hits {native:?}"
        );
        // Witness: the native cast hits the dead child first, then the rear.
        let cast = native_sphere_cast_all(app, 0.25, ORIGIN, Vec3::X * 20.0);
        assert!(
            cast.len() == 2 && cast.iter().all(|&(body, _, _)| body == id) && cast[0].2 < cast[1].2,
            "GATE broken: native cast hits {cast:?}"
        );
    });
    assert!(windows >= 1, "GATE broken: no window before the rebuild");
    assert_eq!(
        sphere_cast(&mut app, 0.0),
        Ok(Some((parent, rear))),
        "after the rebuild"
    );
    assert_eq!(ray_names(&mut app, &all), [(parent, rear)]);
    assert_eq!(
        native_ray_all(&app, ORIGIN, Vec3::X * 20.0).len(),
        1,
        "rebuilt geometry"
    );
}

#[test]
fn law7_query_living_leaver_is_named_until_the_rebuild() {
    let mut app = app();
    let (parent, front, rear) = front_and_rear(&mut app);
    // A child owns no body: excluding it excludes nothing.
    assert_eq!(
        ray_names(&mut app, &Filter::excluding(&[front, rear])),
        [(parent, front), (parent, rear)]
    );
    assert_eq!(ray_names(&mut app, &Filter::excluding(&[parent])), []);

    app.world_mut().entity_mut(front).remove::<ChildOf>();
    let mut windows = 0;
    until_rebuild(&mut app, LATENCY + 4, |app| {
        windows += 1;
        assert_eq!(
            first_name(app, &Filter::all()),
            Some((parent, front)),
            "still named"
        );
    });
    assert!(windows >= 1, "GATE broken: no window before the rebuild");
    assert_eq!(
        ray_names(&mut app, &Filter::all()),
        [(parent, rear)],
        "after the rebuild"
    );
}

#[test]
fn law7_query_detached_child_names_its_new_body() {
    let mut app = app();
    let (parent, front, rear) = front_and_rear(&mut app);
    app.world_mut()
        .commands()
        .entity(front)
        .queue(DetachCollider {
            motion: RigidBody::Static,
        });
    let detached = until_body(&mut app, front, LATENCY + 4);
    let parent_body = support::body_of(&mut app, parent).expect("the parent is live");
    assert!(
        parent_body.to_raw() < detached.to_raw(),
        "GATE broken: creation order"
    );
    assert_eq!(
        ray_names(&mut app, &Filter::all()),
        [(parent, rear), (front, front)],
        "body order"
    );
    assert_eq!(first_name(&mut app, &Filter::all()), Some((front, front)));
    assert_eq!(
        ray_names(&mut app, &Filter::excluding(&[front])),
        [(parent, rear)],
        "the detached child now owns a body"
    );
}

#[test]
fn law7_query_pending_revision_shows_the_old_geometry() {
    let mut app = app();
    let (parent, front, _) = front_and_rear(&mut app);
    let added = app
        .world_mut()
        .spawn((
            cube(0.5),
            Transform::from_xyz(-2.0, 0.0, 0.0),
            ChildOf(parent),
        ))
        .id();
    let mut windows = 0;
    until_rebuild(&mut app, LATENCY + 4, |app| {
        windows += 1;
        assert_eq!(
            first_name(app, &Filter::all()),
            Some((parent, front)),
            "old geometry"
        );
    });
    assert!(windows >= 1, "GATE broken: no window before the rebuild");
    let hit = cast_ray(&mut app, ORIGIN, Dir3::X, 20.0, &Filter::all())
        .expect("valid ray")
        .expect("a hit");
    assert_eq!((hit.entity, hit.collider), (parent, added), "the new child");
    assert_close(hit.distance, 2.5, RAY_TOLERANCE, "its face");
}

#[test]
fn law7_query_children_tie_goes_to_the_lowest_sub_shape() {
    let short = cube(0.5);
    let tall = Collider::cuboid(Vec3::new(0.5, 1.0, 0.5)).expect("valid box");
    for tall_first in [false, true] {
        let mut app = app();
        let at = Transform::from_xyz(2.0, 0.0, 0.0);
        let colliders = if tall_first {
            vec![(tall.clone(), at), (short.clone(), at)]
        } else {
            vec![(short.clone(), at), (tall.clone(), at)]
        };
        let (parent, children) =
            spawn_compound(&mut app, RigidBody::Static, Transform::IDENTITY, colliders);
        until_body(&mut app, parent, LATENCY + 4);
        let hits = ray_hits(&mut app, ORIGIN, Dir3::X, 20.0, &Filter::all()).expect("valid ray");
        let mut names: Vec<Entity> = hits.iter().map(|hit| hit.collider).collect();
        assert!(
            hits.windows(2)
                .all(|w| w[0].sub_shape.to_raw() < w[1].sub_shape.to_raw()),
            "tall first {tall_first}: sub-shape order"
        );
        names.sort();
        let mut expected = children.clone();
        expected.sort();
        assert_eq!(names, expected, "tall first {tall_first}: two colliders");
        let first = cast_ray(&mut app, ORIGIN, Dir3::X, 20.0, &Filter::all())
            .expect("valid ray")
            .expect("a hit");
        assert_eq!(
            Some(&first),
            hits.first(),
            "tall first {tall_first}: the lowest sub-shape"
        );
        // Witness: the tie is exact.
        assert_eq!(hits[0].distance.to_bits(), hits[1].distance.to_bits());
    }
}

#[test]
fn law7_query_shape_cast_children_tie_goes_to_the_lowest_sub_shape() {
    let short = cube(0.5);
    let tall = Collider::cuboid(Vec3::new(0.5, 1.0, 0.5)).expect("valid box");
    for tall_first in [false, true] {
        let mut app = app();
        let at = Transform::from_xyz(2.0, 0.0, 0.0);
        let colliders = if tall_first {
            vec![(tall.clone(), at), (short.clone(), at)]
        } else {
            vec![(short.clone(), at), (tall.clone(), at)]
        };
        let (parent, _) =
            spawn_compound(&mut app, RigidBody::Static, Transform::IDENTITY, colliders);
        let id = until_body(&mut app, parent, LATENCY + 4);
        let hit = cast_shape(
            &mut app,
            &sphere(),
            ORIGIN,
            Quat::IDENTITY,
            Dir3::X,
            20.0,
            &Filter::all(),
        )
        .expect("valid cast")
        .expect("a hit");
        let names = ray_hits(&mut app, ORIGIN, Dir3::X, 20.0, &Filter::all()).expect("valid ray");
        let lowest = names
            .iter()
            .min_by_key(|hit| hit.sub_shape.to_raw())
            .expect("two ray hits");
        assert_eq!(
            (hit.entity, hit.collider, hit.sub_shape),
            (parent, lowest.collider, lowest.sub_shape),
            "tall first {tall_first}: the lowest sub-shape wins the cast tie"
        );
        assert_close(hit.distance, 6.25, 1e-3, "the front face");
        // Witness: two children of one body tie exactly at the front.
        let native = native_sphere_cast_all(&app, 0.25, ORIGIN, Vec3::X * 20.0);
        assert!(
            native.len() == 2
                && native.iter().all(|&(body, _, _)| body == id)
                && native[0].2.to_bits() == native[1].2.to_bits()
                && native[0].1 != native[1].1,
            "GATE broken: native cast hits {native:?}"
        );
    }
}

#[test]
fn law7_query_shape_cast_start_overlaps_go_deepest_first() {
    // Two static boxes in front of a sphere at the origin, both overlapping it at the start: the
    // shallow one (depth 0.1) and the deep one (depth 0.2). Either spawn order: the deep one wins,
    // whatever the body order. The sphere's centre stays outside both boxes, and in this scene the
    // reported depths are the real ones; `law_queries_start_overlaps.rs` pins cases where they are not.
    let radius = 0.25;
    for deep_first in [false, true] {
        let mut app = app();
        let spawn = |app: &mut App, x: f32| {
            app.world_mut()
                .spawn((
                    RigidBody::Static,
                    cube(0.5),
                    Transform::from_xyz(x, 0.0, 0.0),
                ))
                .id()
        };
        let (deep, shallow) = if deep_first {
            let deep = spawn(&mut app, 0.55);
            (deep, spawn(&mut app, 0.65))
        } else {
            let shallow = spawn(&mut app, 0.65);
            (spawn(&mut app, 0.55), shallow)
        };
        let deep_id = until_body(&mut app, deep, LATENCY + 4);
        let shallow_id = until_body(&mut app, shallow, LATENCY + 4);
        let hit = cast_shape(
            &mut app,
            &Collider::sphere(radius).expect("valid sphere"),
            Vec3::ZERO,
            Quat::IDENTITY,
            Dir3::X,
            5.0,
            &Filter::all(),
        )
        .expect("valid cast")
        .expect("a hit");
        assert_eq!(
            (hit.entity, hit.body),
            (deep, deep_id),
            "deep first {deep_first}: the deepest start overlap wins"
        );
        assert_eq!(hit.distance, 0.0, "a start overlap is at distance 0");
        assert_close(hit.penetration_depth, 0.2, 1e-3, "the deep box's depth");
        // Witness: both boxes are native start overlaps, and the body order alone would pick the
        // shallow one in one of the two spawn orders.
        let native = native_sphere_cast_all(&app, radius, Vec3::ZERO, Vec3::X * 5.0);
        let mut bodies: Vec<_> = native.iter().map(|&(body, _, _)| body).collect();
        bodies.sort_by_key(|id| id.to_raw());
        let mut expected = vec![deep_id, shallow_id];
        expected.sort_by_key(|id| id.to_raw());
        assert!(
            native.iter().all(|&(_, _, fraction)| fraction == 0.0) && bodies == expected,
            "GATE broken: native cast hits {native:?}"
        );
    }
}

/// A static ground box whose top face is at y = 0 over x, z in [-5, 5].
fn spawn_ground(app: &mut App) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(5.0, 0.5, 5.0)).expect("valid ground"),
            Transform::from_xyz(0.0, -0.5, 0.0),
        ))
        .id()
}

#[test]
fn law7_query_overlap_is_the_deepest_contact_per_collider() {
    let mut app = app();
    let ground = spawn_ground(&mut app);
    let (parent, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        Transform::from_xyz(0.0, 3.0, 0.0),
        vec![
            (cube(0.5), Transform::from_xyz(-0.6, 0.0, 0.0)),
            (cube(0.5), Transform::from_xyz(0.6, 0.0, 0.0)),
        ],
    );
    until_body(&mut app, parent, LATENCY + 4);
    tick(&mut app);

    // Box on box: a unit box whose bottom is 0.2 m below the ground's top.
    let hits = overlaps(
        &mut app,
        &cube(0.5),
        Vec3::new(1.0, 0.3, -2.0),
        Quat::IDENTITY,
        &Filter::all(),
    )
    .expect("valid overlap");
    let [hit] = hits[..] else {
        panic!("one hit on the ground: {hits:?}");
    };
    assert_eq!((hit.entity, hit.collider), (ground, ground));
    assert_close(hit.penetration_depth, 0.2, 1e-3, "depth");
    // Jolt's penetration solver tilts the axis by about 0.8 degrees on this box pair.
    assert_near(
        hit.normal,
        Vec3::Y,
        2e-2,
        "normal: the shape separates upward",
    );
    assert_close(hit.point_on_body.y, 0.0, 1e-3, "ground contact on its top");
    assert_close(
        hit.point_on_shape.y,
        -0.2,
        1e-3,
        "shape contact on its bottom",
    );
    for p in [hit.point_on_body, hit.point_on_shape] {
        assert!(
            (0.5..=1.5).contains(&p.x) && (-2.5..=-1.5).contains(&p.z),
            "contact under the box: {p:?}"
        );
    }

    // Two children of one compound: two colliders; the query box reaches 0.6 m into the left
    // child and 0.2 m into the right one.
    let hits = overlaps(
        &mut app,
        &cube(0.5),
        Vec3::new(-0.2, 3.0, 0.0),
        Quat::IDENTITY,
        &Filter::all(),
    )
    .expect("valid overlap");
    assert_eq!(
        hits.iter()
            .map(|hit| (hit.entity, hit.collider))
            .collect::<Vec<_>>(),
        children
            .iter()
            .map(|&child| (parent, child))
            .collect::<Vec<_>>(),
        "one hit per child, in sub-shape order"
    );
    assert!(hits[0].sub_shape.to_raw() < hits[1].sub_shape.to_raw());
    assert_close(hits[0].penetration_depth, 0.6, 1e-3, "left child depth");
    assert_close(hits[1].penetration_depth, 0.2, 1e-3, "right child depth");
}

/// The 8 corners of a box of half extents `half` around `centre`.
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

fn hull_box(half: Vec3, centre: Vec3) -> Collider {
    Collider::convex_hull(corners(half, centre)).expect("the cheap checks pass")
}

#[test]
fn law7_query_rays_inside_convex_leaves_have_zero_normal() {
    let mut app = app();
    let leaves: Vec<(&str, Entity, Vec3)> = [
        ("box", cube(0.5), Vec3::ONE, Vec3::new(0.0, 0.0, -6.0)),
        (
            "hull",
            hull_box(Vec3::splat(0.5), Vec3::ZERO),
            Vec3::ONE,
            Vec3::new(0.0, 0.0, -3.0),
        ),
        (
            "scaled box",
            cube(0.5),
            Vec3::new(2.0, 1.0, 0.5),
            Vec3::new(0.0, 0.0, 0.0),
        ),
        (
            "mirrored hull",
            hull_box(Vec3::splat(0.5), Vec3::new(0.2, 0.0, 0.0)),
            Vec3::new(-1.5, 1.0, 1.0),
            Vec3::new(0.0, 0.0, 3.0),
        ),
    ]
    .into_iter()
    .map(|(name, collider, scale, at)| {
        let entity = app
            .world_mut()
            .spawn((
                RigidBody::Static,
                collider,
                Transform::from_translation(at).with_scale(scale),
            ))
            .id();
        (name, entity, at)
    })
    .collect();
    for &(_, entity, _) in &leaves {
        until_body(&mut app, entity, LATENCY + 4);
    }
    for (name, entity, at) in leaves {
        for direction in [Dir3::X, Dir3::NEG_Y, Dir3::Z] {
            let hit = cast_ray(&mut app, at, direction, 2.0, &Filter::all())
                .expect("valid ray")
                .unwrap_or_else(|| panic!("{name}: no hit"));
            assert_eq!(hit.entity, entity, "{name}");
            assert_eq!(
                (hit.distance.to_bits(), hit.normal),
                (0.0f32.to_bits(), Vec3::ZERO),
                "{name} {direction:?}: zero distance and normal"
            );
            assert_near(hit.point, at, 1e-5, "the origin");
            let hits = ray_hits(&mut app, at, direction, 2.0, &Filter::all()).expect("valid ray");
            assert_eq!(hits, [hit], "{name} {direction:?}: ray_hits");
        }
    }
}

#[test]
fn law7_query_hits_lie_on_scaled_mirrored_and_hull_surfaces() {
    let mut app = app();
    // (name, collider, scale, position, the face x the ray from x = -5 at the position's z meets)
    let leaves = [
        (
            "scaled box",
            cube(0.5),
            Vec3::new(2.0, 1.0, 1.0),
            Vec3::new(3.0, 0.0, -6.0),
            2.0,
        ),
        (
            "mirrored box",
            cube(0.5),
            Vec3::new(-2.0, 1.0, 1.0),
            Vec3::new(3.0, 0.0, -3.0),
            2.0,
        ),
        // The hull's points sit at x in [0, 1]; mirrored by -2 they span [-2, 0] around x = 3.
        (
            "mirrored hull",
            hull_box(Vec3::splat(0.5), Vec3::new(0.5, 0.0, 0.0)),
            Vec3::new(-2.0, 1.0, 1.0),
            Vec3::new(3.0, 0.0, 0.0),
            1.0,
        ),
    ];
    let mut expected = Vec::new();
    for (name, collider, scale, at, face) in leaves {
        let entity = app
            .world_mut()
            .spawn((
                RigidBody::Static,
                collider,
                Transform::from_translation(at).with_scale(scale),
            ))
            .id();
        expected.push((name, entity, entity, at.z, face, -Vec3::X));
    }
    // A compound with a scaled box child and a hull child, at z = 3 and z = 6.
    let (parent, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        Transform::from_xyz(1.0, 0.0, 0.0),
        vec![
            (
                cube(0.5),
                Transform::from_xyz(2.0, 0.0, 3.0).with_scale(Vec3::new(3.0, 1.0, 1.0)),
            ),
            (
                hull_box(Vec3::new(0.25, 0.5, 0.5), Vec3::ZERO),
                Transform::from_xyz(2.0, 0.0, 6.0),
            ),
        ],
    );
    expected.push(("scaled child", parent, children[0], 3.0, 1.5, -Vec3::X));
    expected.push(("hull child", parent, children[1], 6.0, 2.75, -Vec3::X));
    for &(_, entity, ..) in &expected {
        until_body(&mut app, entity, LATENCY + 4);
    }
    for (name, entity, collider, z, face, normal) in expected {
        let origin = Vec3::new(-5.0, 0.0, z);
        let hit = cast_ray(&mut app, origin, Dir3::X, 20.0, &Filter::all())
            .expect("valid ray")
            .unwrap_or_else(|| panic!("{name}: no hit"));
        assert_eq!((hit.entity, hit.collider), (entity, collider), "{name}");
        assert_close(hit.distance, face + 5.0, RAY_TOLERANCE, name);
        assert_near(hit.point, Vec3::new(face, 0.0, z), RAY_TOLERANCE, name);
        assert_near(hit.normal, normal, 1e-4, name);
    }
}

#[test]
fn law7_query_rotated_offset_hull_query_shape_is_placed_at_its_pose() {
    let mut app = app();
    // The hull's points: a unit box around (1, 0, 0) of the shape origin, so its centre of mass is
    // off the origin. Turned a quarter about +Y it sits around (0, 0, -1) of the pose.
    let shape = hull_box(Vec3::splat(0.5), Vec3::new(1.0, 0.0, 0.0));
    let turn = Quat::from_rotation_y(std::f32::consts::FRAC_PI_2);
    let pose = Vec3::new(0.0, 2.0, 0.0);
    // The target (top at y = 0) under the turned hull and beyond its footprint, and a taller decoy
    // under where an unturned hull would be.
    let target = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            cube(1.0),
            Transform::from_xyz(0.0, -1.0, -1.0),
        ))
        .id();
    let decoy = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            cube(0.4),
            Transform::from_xyz(1.0, -0.2, 0.0),
        ))
        .id();
    for entity in [target, decoy] {
        until_body(&mut app, entity, LATENCY + 4);
    }
    let all = Filter::all();
    let hit = cast_shape(&mut app, &shape, pose, turn, Dir3::NEG_Y, 10.0, &all)
        .expect("valid cast")
        .expect("a hit");
    assert_eq!(hit.entity, target, "the turned hull falls on the target");
    assert_close(hit.distance, 1.5, 1e-3, "bottom face 0.5 m below the pose");
    assert_close(hit.point.y, 0.0, 1e-3, "contact on the target's top");
    assert!(
        (-0.5..=0.5).contains(&hit.point.x) && (-1.5..=-0.5).contains(&hit.point.z),
        "contact under the turned hull: {:?}",
        hit.point
    );
    assert_near(hit.normal, Vec3::Y, 1e-3, "the target's top normal");

    let sunk = Vec3::new(0.0, 0.4, 0.0);
    let hits = overlaps(&mut app, &shape, sunk, turn, &all).expect("valid overlap");
    let [over] = hits[..] else {
        panic!("only the target overlaps: {hits:?}");
    };
    assert_eq!(over.entity, target);
    assert_close(over.penetration_depth, 0.1, 1e-3, "sunk 0.1 m");
    assert_near(over.normal, Vec3::Y, 2e-2, "separates upward");
}

#[test]
fn law7_query_failed_hull_query_shape_gives_the_cook_error() {
    let mut app = app();
    spawn_ground(&mut app);
    tick(&mut app);
    let plane: Vec<Vec3> = (0..9)
        .map(|i| Vec3::new((i % 3) as f32, 0.5, (i / 3) as f32))
        .collect();
    let shape = Collider::convex_hull(plane).expect("the cheap checks pass");
    let all = Filter::all();
    let cast = cast_shape(
        &mut app,
        &shape,
        Vec3::Y,
        Quat::IDENTITY,
        Dir3::NEG_Y,
        5.0,
        &all,
    );
    let over = overlaps(&mut app, &shape, Vec3::Y, Quat::IDENTITY, &all);
    let error = shape
        .cook()
        .expect_err("GATE broken: a coplanar cloud cooks");
    assert_eq!(cast, Err(SpatialQueryError::Collider(error)));
    assert_eq!(over, Err(SpatialQueryError::Collider(error)));
    assert!(std::error::Error::source(&SpatialQueryError::Collider(error)).is_some());
}

#[test]
fn law7_query_uncooked_hull_query_shape_matches_a_cooked_one() {
    let mut app = app();
    spawn_ground(&mut app);
    tick(&mut app);
    let points = corners(Vec3::new(0.3, 0.2, 0.4), Vec3::new(0.1, 0.0, 0.0));
    let fresh = Collider::convex_hull(points.clone()).expect("the cheap checks pass");
    let cooked = Collider::convex_hull(points).expect("the cheap checks pass");
    cooked.cook().expect("the hull builds");
    let all = Filter::all();
    let turn = Quat::from_rotation_z(0.3);
    let from_fresh = cast_shape(&mut app, &fresh, Vec3::Y, turn, Dir3::NEG_Y, 5.0, &all);
    let from_cooked = cast_shape(&mut app, &cooked, Vec3::Y, turn, Dir3::NEG_Y, 5.0, &all);
    assert!(matches!(from_fresh, Ok(Some(_))), "{from_fresh:?}");
    assert_eq!(from_fresh, from_cooked, "the same shape either way");
    let again = cast_shape(&mut app, &fresh, Vec3::Y, turn, Dir3::NEG_Y, 5.0, &all);
    assert_eq!(again, from_fresh, "the second query takes the cooked shape");
}

/// The native compound child index that `sub_shape` of `id` leads to, read through the
/// `JoltWorld` hatch.
fn native_child(app: &App, id: oxijolt::BodyId, sub_shape: oxijolt::SubShapeId) -> Option<u32> {
    app.world()
        .resource::<JoltWorld>()
        .compound_sub_shape(id, sub_shape)
        .expect("GATE broken: the body is native")
        .map(|child| child.index)
}

/// A static compound of three cubes at x = 0, 3, 6, and a leaf cube at x = 9.
fn three_children_and_a_leaf(app: &mut App) -> (Entity, Vec<Entity>, Entity) {
    let (parent, children) = spawn_compound(
        app,
        RigidBody::Static,
        Transform::IDENTITY,
        (0..3)
            .map(|i| (cube(0.5), Transform::from_xyz(3.0 * i as f32, 0.0, 0.0)))
            .collect(),
    );
    let leaf = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            cube(0.5),
            Transform::from_xyz(9.0, 0.0, 0.0),
        ))
        .id();
    until_body(app, parent, LATENCY + 4);
    until_body(app, leaf, LATENCY + 4);
    (parent, children, leaf)
}

#[test]
fn law7_query_collider_of_rejects_a_sub_shape_of_no_child() {
    let mut app = app();
    let (parent, children, leaf) = three_children_and_a_leaf(&mut app);
    let hits = ray_hits(&mut app, ORIGIN, Dir3::X, 20.0, &Filter::all()).expect("valid ray");
    let compound = support::body_of(&mut app, parent).expect("the parent is live");
    let from_leaf = hits
        .iter()
        .find(|hit| hit.entity == leaf)
        .expect("GATE broken: the ray hits the leaf")
        .sub_shape;
    let from_child = hits
        .iter()
        .find(|hit| hit.collider == children[0])
        .expect("GATE broken: the ray hits the first child")
        .sub_shape;
    assert_eq!(
        collider_of(&mut app, compound, from_leaf),
        None,
        "a leaf's sub-shape on a compound"
    );
    assert_eq!(
        collider_of(&mut app, compound, from_child),
        Some(children[0]),
        "a child's own sub-shape"
    );
    // Witness: the leaf's id leads to no child of the native compound.
    assert_eq!(native_child(&app, compound, from_leaf), None, "GATE broken");
}

#[test]
fn law7_query_collider_of_rejects_a_sub_shape_invalidated_by_a_rebuild() {
    let mut app = app();
    let (parent, mut children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        Transform::IDENTITY,
        (0..4)
            .map(|i| (cube(0.5), Transform::from_xyz(3.0 * i as f32, 0.0, 0.0)))
            .collect(),
    );
    let compound = until_body(&mut app, parent, LATENCY + 4);
    let hits = ray_hits(&mut app, ORIGIN, Dir3::X, 20.0, &Filter::all()).expect("valid ray");
    // The last of four children: its index is out of range once the compound has three.
    let last = hits
        .iter()
        .find(|hit| native_child(&app, compound, hit.sub_shape) == Some(3))
        .expect("GATE broken: no hit on child index 3");
    let (stale, doomed) = (last.sub_shape, last.collider);
    let kept = hits
        .iter()
        .find(|hit| hit.collider != doomed)
        .expect("GATE broken: a second child is hit");
    let (kept_id, kept_collider) = (kept.sub_shape, kept.collider);
    assert_eq!(collider_of(&mut app, compound, stale), Some(doomed));

    children.retain(|child| *child != doomed);
    app.world_mut().entity_mut(doomed).despawn();
    until_rebuild(&mut app, LATENCY + 4, |_| {});
    assert_eq!(
        support::body_of(&mut app, parent),
        Some(compound),
        "GATE broken: the rebuild kept the body"
    );
    assert_eq!(
        collider_of(&mut app, compound, stale),
        None,
        "an id from the old geometry"
    );
    let still = collider_of(&mut app, compound, kept_id);
    assert!(
        still.is_some_and(|collider| children.contains(&collider)),
        "a valid id of the new geometry: {still:?} (was {kept_collider})"
    );
    // Witness: the stale id leads to no child of the rebuilt native compound.
    assert_eq!(native_child(&app, compound, stale), None, "GATE broken");
}
