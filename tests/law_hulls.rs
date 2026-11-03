//! Convex hull colliders: the typed errors of the constructors and of the cook, the first-use
//! latency of a hull in a world and the immediate creation of later clones, a paused world, mass
//! and inertia from the native shape, and hull children of compounds (their latency, their
//! errors, and the readiness their build gives).

mod hulls_support;
mod support;

use bevy::prelude::*;
use oxijolt::{ConvexHullError, Shape, ShapeError};
use oxijolt_bevy::{
    BodyCreationError, Collider, ColliderError, CompoundError, CompoundRebuildFailed, JoltWorld,
    PhysicsPaused, RigidBody,
};

use hulls_support::{app, cloud, creation_step, diagnostics, failures, hull, step, tick, ticks};

fn shape_error(error: ShapeError) -> ColliderError {
    ColliderError::Shape(error)
}

#[test]
fn law_hulls_constructor_errors_are_typed() {
    let three = vec![Vec3::ZERO, Vec3::X, Vec3::Y];
    assert_eq!(
        Collider::convex_hull(three).err(),
        Some(shape_error(ShapeError::ConvexHull(
            ConvexHullError::TooFewPoints
        )))
    );
    let mut points = cloud(8, Vec3::ZERO, 0.0);
    points[3].y = f32::NAN;
    assert!(matches!(
        Collider::convex_hull(points).err(),
        Some(ColliderError::Shape(ShapeError::InvalidValue(_)))
    ));
    let mut points = cloud(8, Vec3::ZERO, 0.0);
    points[5].x = f32::INFINITY;
    assert!(matches!(
        Collider::convex_hull(points).err(),
        Some(ColliderError::Shape(ShapeError::InvalidValue(_)))
    ));
    let far = cloud(
        8,
        Vec3::new(oxijolt::limits::MAX_SHAPE_EXTENT, 0.0, 0.0),
        0.0,
    );
    assert!(matches!(
        Collider::convex_hull(far).err(),
        Some(ColliderError::Shape(ShapeError::InvalidValue(_)))
    ));
    for radius in [-0.01, f32::NAN, f32::INFINITY] {
        assert!(
            matches!(
                Collider::convex_hull_with_convex_radius(cloud(8, Vec3::ZERO, 0.0), radius).err(),
                Some(ColliderError::Shape(ShapeError::InvalidValue(_)))
            ),
            "radius {radius}"
        );
    }
}

#[test]
fn law_hulls_radius_equality_ignores_redundant_points() {
    // A unit cube at x = 0 and x = 1000, with three points strictly inside it, closer to the
    // bottom face than the thickness tolerance: the hull and its width (exactly 1 m) do not
    // change, so neither does the verdict at 2r == 1.
    for (offset, inset) in [(0.0, 0.000_001), (1000.0, 0.0005)] {
        let mut cube = Vec::new();
        for x in [-0.5, 0.5] {
            for y in [-0.5, 0.5] {
                for z in [-0.5, 0.5] {
                    cube.push(Vec3::new(x + offset, y, z));
                }
            }
        }
        let mut redundant = cube.clone();
        redundant.extend([
            Vec3::new(offset - 0.25, -0.5 + inset, -0.25),
            Vec3::new(offset + 0.25, -0.5 + inset, -0.25),
            Vec3::new(offset - 0.25, -0.5 + inset, 0.25),
        ]);
        let over = 0.5_f32.next_up();
        for (name, points) in [("cube", cube), ("redundant", redundant)] {
            assert_eq!(
                Collider::convex_hull_with_convex_radius(points.clone(), 0.5)
                    .unwrap()
                    .cook(),
                Ok(()),
                "x = {offset}, {name}: 2r == thickness passes"
            );
            assert_eq!(
                Collider::convex_hull_with_convex_radius(points, over)
                    .unwrap()
                    .cook(),
                Err(ColliderError::ConvexRadiusTooLarge {
                    convex_radius: over,
                    thickness: 1.0,
                }),
                "x = {offset}, {name}: one ulp more fails at the true width"
            );
        }
    }
}

#[test]
fn law_hulls_radius_rule_measures_face_widths_only() {
    // A flat tetrahedron: thin between its two edges (true width 0.1 m), but every face is
    // steep, so the rule's thickness (the width over the face planes) is larger.
    let tetrahedron = vec![
        Vec3::new(1.0, 0.0, 0.05),
        Vec3::new(-1.0, 0.0, 0.05),
        Vec3::new(0.0, 1.0, -0.05),
        Vec3::new(0.0, -1.0, -0.05),
    ];
    let cook = |radius: f32| {
        Collider::convex_hull_with_convex_radius(tetrahedron.clone(), radius)
            .unwrap()
            .cook()
    };
    let reported = match cook(1.0) {
        Err(ColliderError::ConvexRadiusTooLarge { thickness, .. }) => thickness,
        other => panic!("GATE broken: a 1 m radius passed: {other:?}"),
    };
    // Sampled from the rule: the thickness it reports (the face-to-vertex width 0.2 / sqrt(1.01))
    // and the largest radius it accepts.
    let thickness = f32::from_bits(0x3e4b_c89b);
    let largest = f32::from_bits(0x3dcb_c89b);
    assert_eq!(
        reported.to_bits(),
        thickness.to_bits(),
        "the reported thickness"
    );
    assert!((f64::from(thickness) - 0.2 / 1.01_f64.sqrt()).abs() < 1e-7);
    assert_eq!(cook(largest), Ok(()), "2r at the face width passes");
    assert_eq!(
        cook(largest.next_up()),
        Err(ColliderError::ConvexRadiusTooLarge {
            convex_radius: largest.next_up(),
            thickness,
        }),
        "one ulp more fails"
    );
    // The edge-thin direction is not seen: a radius above half the true width (0.05 m) passes.
    assert_eq!(cook(0.06), Ok(()), "the edge-to-edge width is not measured");
}

/// The colliders whose cook fails, with the error each must give.
fn failing_cooks() -> Vec<(&'static str, Collider, ColliderError)> {
    let duplicate = vec![Vec3::new(1.0, 2.0, 3.0); 6];
    let line: Vec<Vec3> = (0..6)
        .map(|i| Vec3::new(i as f32 * 0.3, 0.0, 0.0))
        .collect();
    let plane: Vec<Vec3> = (0..9)
        .map(|i| Vec3::new((i % 3) as f32, 0.5, (i / 3) as f32))
        .collect();
    let mut cube = Vec::new();
    for x in [-0.5, 0.5] {
        for y in [-0.5, 0.5] {
            for z in [-0.5, 0.5] {
                cube.push(Vec3::new(x, y, z));
            }
        }
    }
    let over = 0.5_f32.next_up();
    let degenerate = shape_error(ShapeError::ConvexHull(ConvexHullError::Degenerate));
    vec![
        (
            "duplicate",
            Collider::convex_hull(duplicate).unwrap(),
            degenerate,
        ),
        (
            "collinear",
            Collider::convex_hull(line).unwrap(),
            degenerate,
        ),
        (
            "coplanar",
            Collider::convex_hull(plane).unwrap(),
            shape_error(ShapeError::ConvexHull(ConvexHullError::Coplanar)),
        ),
        (
            "radius",
            Collider::convex_hull_with_convex_radius(cube, over).unwrap(),
            ColliderError::ConvexRadiusTooLarge {
                convex_radius: over,
                thickness: 1.0,
            },
        ),
    ]
}

#[test]
fn law_hulls_cook_errors_reach_the_body_once() {
    let mut app = app(2);
    let cases = failing_cooks();
    let first_sight = step(&app);
    let entities: Vec<Entity> = cases
        .iter()
        .map(|(_, collider, _)| {
            app.world_mut()
                .spawn((RigidBody::Dynamic, collider.clone()))
                .id()
        })
        .collect();
    tick(&mut app);
    for &entity in &entities {
        assert!(
            failures(&app, entity).is_empty(),
            "nothing before the wait ends"
        );
    }
    ticks(&mut app, 8);
    for ((name, collider, error), &entity) in cases.iter().zip(&entities) {
        assert_eq!(
            failures(&app, entity),
            vec![BodyCreationError::Collider(*error)],
            "{name}: one failure, no retry"
        );
        assert_eq!(
            collider.cook(),
            Err(*error),
            "{name}: cook gives the same error"
        );
        assert_eq!(support::body_of(&mut app, entity), None, "{name}");
    }
    assert_eq!(step(&app), first_sight + 9);

    // A changed input is a new request with its own single outcome.
    let (_, _, error) = cases[0];
    app.world_mut()
        .entity_mut(entities[0])
        .insert(Transform::from_xyz(0.0, 3.0, 0.0));
    ticks(&mut app, 4);
    assert_eq!(
        failures(&app, entities[0]),
        vec![BodyCreationError::Collider(error); 2],
        "the retry fails at once: the hull is ready in this world"
    );
}

#[test]
fn law_hulls_leaf_appears_at_first_sight_plus_latency() {
    for latency in [1, 3] {
        for precooked in [false, true] {
            let what = format!("latency {latency}, cooked before: {precooked}");
            let mut app = app(latency);
            ticks(&mut app, 2);
            let shape = hull(16, 0.4);
            if precooked {
                shape.cook().expect("the hull builds");
            }
            let first = app
                .world_mut()
                .spawn((
                    RigidBody::Dynamic,
                    shape.clone(),
                    Transform::from_xyz(0.0, 0.0, 0.0),
                ))
                .id();
            let first_sight = step(&app);
            assert_eq!(
                creation_step(&mut app, first, 10),
                Some(first_sight + u64::from(latency)),
                "{what}: the first body"
            );
            assert_eq!(diagnostics(&app).hull_cooks(), 1, "{what}");

            ticks(&mut app, 2);
            let clone = app
                .world_mut()
                .spawn((
                    RigidBody::Dynamic,
                    shape.clone(),
                    Transform::from_xyz(5.0, 0.0, 0.0),
                ))
                .id();
            let now = step(&app);
            assert_eq!(
                creation_step(&mut app, clone, 1),
                Some(now),
                "{what}: a clone after readiness is created in the same Prepare"
            );
            assert_eq!(
                diagnostics(&app).hull_cooks(),
                1,
                "{what}: no new wait for a clone"
            );
            assert!(failures(&app, first).is_empty() && failures(&app, clone).is_empty());
        }
    }
}

#[test]
fn law_hulls_a_paused_world_waits_but_still_invalidates() {
    let mut app = app(1);
    tick(&mut app);
    app.world_mut().resource_mut::<PhysicsPaused>().0 = true;
    let shape = hull(12, 0.0);
    let kept = app
        .world_mut()
        .spawn((RigidBody::Dynamic, shape.clone()))
        .id();
    let dropped = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            shape,
            Transform::from_xyz(3.0, 0.0, 0.0),
        ))
        .id();
    let paused_at = step(&app);
    ticks(&mut app, 5);
    assert_eq!(
        step(&app),
        paused_at,
        "GATE broken: the paused world stepped"
    );
    assert_eq!(
        support::body_of(&mut app, kept),
        None,
        "a paused world advances nothing"
    );
    app.world_mut().entity_mut(dropped).despawn();
    tick(&mut app);
    assert_eq!(
        failures(&app, dropped),
        vec![BodyCreationError::RequestInvalidated],
        "delivered at the paused Prepare"
    );
    app.world_mut().resource_mut::<PhysicsPaused>().0 = false;
    assert_eq!(creation_step(&mut app, kept, 4), Some(paused_at + 1));
    assert!(failures(&app, kept).is_empty());
}

/// `m⁻¹` of a symmetric 3x3 matrix in `f64`.
fn inverse(m: [[f32; 3]; 3]) -> [[f64; 3]; 3] {
    let a = m.map(|row| row.map(f64::from));
    let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    let mut inv = [[0.0; 3]; 3];
    for (i, row) in inv.iter_mut().enumerate() {
        for (j, value) in row.iter_mut().enumerate() {
            let (r0, r1) = ((j + 1) % 3, (j + 2) % 3);
            let (c0, c1) = ((i + 1) % 3, (i + 2) % 3);
            *value = (a[r0][c0] * a[r1][c1] - a[r0][c1] * a[r1][c0]) / det;
        }
    }
    inv
}

#[test]
fn law_hulls_mass_and_inertia_come_from_the_shape() {
    let mut app = app(1);
    // An asymmetric cloud away from the origin: the centre of mass is off the origin.
    let points = cloud(20, Vec3::new(0.7, -0.3, 0.4), 0.9);
    let native = Shape::new_convex_hull(&points.iter().map(|&p| p.into()).collect::<Vec<_>>())
        .expect("the hull builds")
        .mass_properties();
    let collider = Collider::convex_hull(points).expect("the cheap checks pass");
    // Apart, so no contact turns the dynamic body.
    let rows = [RigidBody::Dynamic, RigidBody::Static, RigidBody::Kinematic]
        .into_iter()
        .zip([0.0, 10.0, 20.0])
        .map(|(motion, x)| {
            let at = Transform::from_xyz(x, 0.0, 0.0);
            (
                motion,
                app.world_mut().spawn((motion, collider.clone(), at)).id(),
            )
        })
        .collect::<Vec<_>>();
    ticks(&mut app, 2);
    for (motion, entity) in rows {
        let id = support::body_of(&mut app, entity).expect("created");
        let world = app.world().resource::<JoltWorld>();
        let body = world.body(id).expect("live");
        match motion {
            RigidBody::Dynamic => {
                let mass = body.mass().expect("a dynamic mass");
                assert!(
                    (mass - native.mass).abs() <= 1e-5 * native.mass,
                    "mass {mass} vs native {}",
                    native.mass
                );
                assert!(
                    native.mass > 100.0,
                    "GATE broken: a light hull hides the scale"
                );
                let got = body.inverse_inertia().expect("a dynamic inverse inertia");
                let want = inverse(native.inertia);
                let size = want.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
                for i in 0..3 {
                    for j in 0..3 {
                        let off = (f64::from(got[i][j]) - want[i][j]).abs();
                        assert!(
                            off <= 1e-4 * size,
                            "inverse inertia [{i}][{j}]: {got:?} vs {want:?}"
                        );
                    }
                }
            }
            _ => {
                assert_eq!(body.mass(), None, "{motion:?}: infinite mass");
                assert_eq!(body.inverse_inertia(), None, "{motion:?}");
            }
        }
    }
}

/// The step of the `Prepare` that published the next compound geometry (the step before the
/// tick's own step ran), within `limit` ticks.
fn publication_step(app: &mut App, limit: u32) -> Option<u64> {
    let before = diagnostics(app).compound_rebuilds();
    for _ in 0..limit {
        let now = step(app);
        tick(app);
        if diagnostics(app).compound_rebuilds() > before {
            return Some(now);
        }
    }
    None
}

#[test]
fn law_hulls_compound_children_appear_at_request_plus_latency() {
    for latency in [1, 3] {
        let what = format!("latency {latency}");
        let mut app = app(latency);
        support::collect::<CompoundRebuildFailed>(&mut app);
        ticks(&mut app, 2);
        let shared = hull(16, 0.4);
        let root = app
            .world_mut()
            .spawn((RigidBody::Static, Transform::from_xyz(0.0, 0.0, 0.0)))
            .id();
        for (k, collider) in [shared.clone(), hull(10, 1.0), shared.clone()]
            .into_iter()
            .enumerate()
        {
            app.world_mut().spawn((
                collider,
                Transform::from_xyz(3.0 * k as f32, 0.0, 0.0),
                ChildOf(root),
            ));
        }
        let first_sight = step(&app);
        assert_eq!(
            creation_step(&mut app, root, 10),
            Some(first_sight + u64::from(latency)),
            "{what}: the compound body of hull children"
        );
        assert_eq!(diagnostics(&app).hull_cooks(), 2, "{what}: two sources");

        // The build made its hulls ready in this world: a leaf clone is created at once.
        let leaf = app
            .world_mut()
            .spawn((
                RigidBody::Dynamic,
                shared.clone(),
                Transform::from_xyz(0.0, 10.0, 0.0),
            ))
            .id();
        let now = step(&app);
        assert_eq!(
            creation_step(&mut app, leaf, 1),
            Some(now),
            "{what}: a leaf of a hull a compound build cooked"
        );
        assert_eq!(diagnostics(&app).hull_cooks(), 2, "{what}");

        // A new hull child of the live compound is published at its request + latency.
        ticks(&mut app, 2);
        app.world_mut().spawn((
            hull(20, 2.0),
            Transform::from_xyz(0.0, 0.0, 4.0),
            ChildOf(root),
        ));
        let request = step(&app);
        assert_eq!(
            publication_step(&mut app, 10),
            Some(request + u64::from(latency)),
            "{what}: the new hull child"
        );
        assert_eq!(diagnostics(&app).hull_cooks(), 3, "{what}");
        assert_eq!(
            support::collected::<CompoundRebuildFailed>(&app),
            &[],
            "{what}"
        );
    }
}

#[test]
fn law_hulls_compound_child_errors_are_typed() {
    let mut app = app(1);
    support::collect::<CompoundRebuildFailed>(&mut app);
    let root = app
        .world_mut()
        .spawn((RigidBody::Static, Transform::from_xyz(0.0, 0.0, 0.0)))
        .id();
    app.world_mut().spawn((
        hull(12, 0.0),
        Transform::from_xyz(0.0, 0.0, 0.0),
        ChildOf(root),
    ));
    creation_step(&mut app, root, 4).expect("the compound body");
    let rebuilds = diagnostics(&app).compound_rebuilds();
    let mut expected = Vec::new();
    for (k, (name, collider, error)) in failing_cooks().into_iter().enumerate() {
        let child = app
            .world_mut()
            .spawn((
                collider,
                Transform::from_xyz(3.0 + 3.0 * k as f32, 0.0, 0.0),
                ChildOf(root),
            ))
            .id();
        ticks(&mut app, 3);
        expected.push((root, CompoundError::Child { child, error }));
        let got: Vec<_> = support::collected::<CompoundRebuildFailed>(&app)
            .iter()
            .map(|failed| (failed.parent, failed.error.clone()))
            .collect();
        assert_eq!(
            got, expected,
            "{name}: one report, the whole geometry refused"
        );
        app.world_mut().despawn(child);
        ticks(&mut app, 3);
    }
    assert_eq!(
        diagnostics(&app).compound_rebuilds(),
        rebuilds,
        "the body keeps its geometry: without the failing child it is the published one again"
    );
}
