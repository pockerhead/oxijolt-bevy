//! Law 8: compound colliders and detach. A `Collider` without `RigidBody` whose `ChildOf` is a
//! body is a child of that body's compound shape, ordered by `(StableId, spawn order)`; scaled
//! leaves are accepted and scaled compound roots refused; a build overtaken before its
//! eligibility tick is dropped; a parent publishes at most one geometry per tick; detach places
//! the new body at the child's world pose (with zero velocities and the mass of its own shape from
//! a static parent); a failed detach commits nothing; a detach from a moving parent, awake or
//! asleep, commits in its first eligible `Prepare` and wakes it (velocities, masses and momentum
//! of moving parents are in `law_compounds_moving.rs`); constrained parents are refused with typed
//! errors. Every case is observed through the public API: rays and `JoltEntities::collider_of` for
//! the native geometry, typed messages for refusals.
//!
//! Lifecycle, collider identity in events and joints to detached bodies are in
//! `law_compounds_lifecycle.rs`.

mod compounds_support;
mod support;

use bevy::prelude::*;
use oxijolt::{BodyError, FixedConstraintSettings, MotionType, ShapeError};
use oxijolt_bevy::{
    BodyCreationError, BodyCreationFailed, BodyInputError, BodyInputRejected, Collider,
    ColliderError, CompoundError, CompoundRebuildFailed, ConstraintBlocker, DetachCollider,
    DetachError, DetachFailed, DetachIsland, FixedJoint, JointDisabled, JoltEntities, JoltWorld,
    Mass, PhysicsSystems, RigidBody, StableId,
};

use compounds_support::{
    app, body_count, collider_below, cube, distance, extent, point, ray, rebuilds, spawn_compound,
    step, tick, ticks, until_body, world_point,
};

fn detach(app: &mut App, child: Entity, motion: RigidBody) {
    app.world_mut()
        .commands()
        .entity(child)
        .queue(DetachCollider { motion });
}

fn detach_island(app: &mut App, destination: Entity, children: Vec<Entity>, motion: RigidBody) {
    app.world_mut()
        .commands()
        .entity(destination)
        .queue(DetachIsland { children, motion });
}

fn failures(app: &App) -> Vec<DetachFailed> {
    support::collected::<DetachFailed>(app).to_vec()
}

fn rebuild_failures(app: &App) -> Vec<CompoundRebuildFailed> {
    support::collected::<CompoundRebuildFailed>(app).to_vec()
}

fn at(x: f32, y: f32, z: f32) -> Transform {
    Transform::from_xyz(x, y, z)
}

/// The compound child index and collider of the child above `(x, 0, z)`.
fn slot_below(app: &mut App, x: f64, z: f64) -> (Option<u32>, Option<Entity>) {
    let hit = ray(app, [x, 10.0, z], Vec3::new(0.0, -20.0, 0.0)).expect("a child is below");
    (hit.index, hit.collider)
}

/// Spawns five cubes at x = 0, 2, .., 8 in `arrival` order; children 0..3 carry the labels 30, 10
/// and 20, children 3 and 4 none. Returns the `(index, collider is the child)` of each child,
/// by child.
fn ordered_table(arrival: [usize; 5]) -> Vec<(u32, bool)> {
    let mut app = app(1, false);
    let root = app
        .world_mut()
        .spawn((RigidBody::Static, at(0.0, 0.0, 0.0)))
        .id();
    let labels = [Some(30), Some(10), Some(20), None, None];
    let mut children = [Entity::PLACEHOLDER; 5];
    for k in arrival {
        let mut child =
            app.world_mut()
                .spawn((cube(0.25), at(2.0 * k as f32, 0.0, 0.0), ChildOf(root)));
        if let Some(label) = labels[k] {
            child.insert(StableId(label));
        }
        children[k] = child.id();
    }
    until_body(&mut app, root, 4);
    (0..5)
        .map(|k| {
            let (index, collider) = slot_below(&mut app, 2.0 * k as f64, 0.0);
            (
                index.expect("GATE broken: the hit names no compound child"),
                collider == Some(children[k]),
            )
        })
        .collect()
}

#[test]
fn law_8_children_are_ordered_by_stable_id_then_spawn_order() {
    let forward = ordered_table([0, 1, 2, 3, 4]);
    let permuted = ordered_table([4, 2, 0, 3, 1]);
    for table in [&forward, &permuted] {
        assert!(
            table.iter().all(|&(_, named)| named),
            "every sub-shape decodes to its child: {table:?}"
        );
    }
    let indices = |table: &[(u32, bool)]| table.iter().map(|&(i, _)| i).collect::<Vec<_>>();
    // Labels 10, 20, 30 first, then the unlabelled children in spawn order.
    assert_eq!(indices(&forward), [2, 0, 1, 3, 4]);
    assert_eq!(indices(&permuted), [2, 0, 1, 4, 3]);
}

#[test]
fn law_8_a_scaled_leaf_child_is_accepted_and_invalid_scales_refuse_the_geometry() {
    let mut app = app(1, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (
                cube(0.25),
                at(0.0, 0.0, 0.0).with_scale(Vec3::new(2.0, 1.0, 3.0)),
            ),
            (cube(0.25), at(5.0, 0.0, 5.0)),
        ],
    );
    until_body(&mut app, root, 4);
    let extents = |app: &mut App| {
        [Vec3::X, Vec3::Y, Vec3::Z, -Vec3::X]
            .map(|axis| extent(app, [0.0, 0.0, 0.0], axis).expect("the scaled child is hit"))
    };
    let analytic = [0.5, 0.25, 0.75, 0.5];
    let measured = extents(&mut app);
    for (m, a) in measured.iter().zip(analytic) {
        assert!(
            (m - a).abs() < 1e-5,
            "extents {measured:?}, analytic {analytic:?}"
        );
    }
    assert_eq!(collider_below(&mut app, 0.0, 0.0), Some(children[0]));

    let scaled = children[0];
    let mut expected = Vec::new();
    for (collider, scale) in [
        (cube(0.25), Vec3::ZERO),
        (cube(0.25), Vec3::new(f32::NAN, 1.0, 1.0)),
        (
            Collider::sphere(0.25).expect("valid sphere"),
            Vec3::new(1.0, 2.0, 1.0),
        ),
    ] {
        let mut entity = app.world_mut().entity_mut(scaled);
        entity.insert(collider);
        entity.get_mut::<Transform>().expect("a transform").scale = scale;
        ticks(&mut app, 3);
        expected.push(scale);
        let failed = rebuild_failures(&app);
        assert_eq!(
            failed.len(),
            expected.len(),
            "one report per refusal: {failed:?}"
        );
        let last = failed.last().expect("a report");
        assert_eq!(last.parent, root);
        assert!(
            matches!(last.error, CompoundError::Child { child, error: ColliderError::Shape(ShapeError::InvalidValue(_)) } if child == scaled),
            "{last:?}"
        );
        assert_eq!(extents(&mut app), measured, "the old geometry is kept");
    }
    assert_eq!(rebuilds(&app), 0);
}

#[test]
fn law_8_a_scaled_compound_root_is_refused_at_creation_and_live() {
    let mut app = app(1, false);
    let (root, _) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0).with_scale(Vec3::splat(2.0)),
        vec![
            (cube(0.25), at(1.0, 0.0, 0.0)),
            (cube(0.25), at(-1.0, 0.0, 0.0)),
        ],
    );
    ticks(&mut app, 3);
    assert_eq!(support::body_of(&mut app, root), None);
    let failed = support::collected::<BodyCreationFailed>(&app);
    assert_eq!(failed.len(), 1, "{failed:?}");
    assert_eq!(failed[0].entity, root);
    assert!(
        matches!(failed[0].error, BodyCreationError::UnsupportedScale(s) if s == Vec3::splat(2.0)),
        "{:?}",
        failed[0].error
    );

    app.world_mut()
        .get_mut::<Transform>(root)
        .expect("a transform")
        .scale = Vec3::ONE;
    let id = until_body(&mut app, root, 4);
    app.world_mut()
        .get_mut::<Transform>(root)
        .expect("a transform")
        .scale = Vec3::splat(3.0);
    tick(&mut app);
    let rejected = support::collected::<BodyInputRejected>(&app);
    assert_eq!(rejected.len(), 1, "{rejected:?}");
    assert_eq!((rejected[0].entity, rejected[0].body), (root, id));
    assert!(
        matches!(rejected[0].error, BodyInputError::UnsupportedScale(s) if s == Vec3::splat(3.0)),
        "{:?}",
        rejected[0].error
    );
}

#[test]
fn law_8_a_build_overtaken_before_its_eligibility_tick_is_dropped() {
    let mut app = app(3, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.25), at(0.0, 0.0, 0.0)),
            (cube(0.25), at(3.0, 0.0, 0.0)),
        ],
    );
    until_body(&mut app, root, 6);
    let top = |app: &mut App| {
        ray(app, [0.0, 10.0, 0.0], Vec3::new(0.0, -20.0, 0.0))
            .map(|hit| 10.0 - f64::from(hit.distance))
            .expect("child A is hit")
    };
    let close = |a: f64, b: f64| (a - b).abs() < 1e-5;
    assert!(close(top(&mut app), 0.25));
    let set_y = |app: &mut App, y: f32| {
        app.world_mut()
            .get_mut::<Transform>(children[0])
            .expect("a transform")
            .translation
            .y = y;
    };
    // Edit A: its build is requested in the next Prepare, at the current step, and is eligible
    // three steps later.
    set_y(&mut app, 1.0);
    let eligible = step(&app) + 3;
    while step(&app) < eligible {
        tick(&mut app);
        assert!(close(top(&mut app), 0.25), "A's build is not due yet");
    }
    // The next Prepare is A's eligibility tick; edit B is scanned before admission.
    set_y(&mut app, 2.0);
    tick(&mut app);
    assert!(
        close(top(&mut app), 0.25),
        "the overtaken build is not applied"
    );
    for _ in 0..2 {
        tick(&mut app);
        assert!(close(top(&mut app), 0.25), "B's build is not due yet");
    }
    tick(&mut app);
    assert!(
        close(top(&mut app), 2.25),
        "B's geometry three steps after B"
    );
    // Witnesses, after the verdict.
    assert_eq!(
        compounds_support::diagnostics(&app).stale_compound_builds(),
        1
    );
    assert_eq!(rebuilds(&app), 1);
}

#[test]
fn law_8_a_parent_publishes_at_most_one_geometry_per_tick() {
    let mut app = app(1, false);
    let locals: Vec<_> = (0..8)
        .map(|k| (cube(0.25), at(2.0 * k as f32, 0.0, 0.0)))
        .collect();
    let (root, children) = spawn_compound(&mut app, RigidBody::Static, at(0.0, 0.0, 0.0), locals);
    until_body(&mut app, root, 4);
    let start = rebuilds(&app);
    // Five child edits and two detach commands in one tick.
    for &child in &children[..5] {
        app.world_mut()
            .get_mut::<Transform>(child)
            .expect("a transform")
            .translation
            .y = 0.5;
    }
    detach(&mut app, children[5], RigidBody::Dynamic);
    detach(&mut app, children[6], RigidBody::Dynamic);
    let mut previous = start;
    for _ in 0..10 {
        tick(&mut app);
        let now = rebuilds(&app);
        assert!(
            now - previous <= 1,
            "{} publications in one tick",
            now - previous
        );
        previous = now;
    }
    assert!(failures(&app).is_empty(), "{:?}", failures(&app));
    assert_eq!(
        rebuilds(&app) - start,
        1,
        "the edits and both detaches publish once"
    );
    for &child in &children[5..7] {
        assert!(
            support::body_of(&mut app, child).is_some(),
            "{child} detached"
        );
    }
    // The parent's geometry is the final membership.
    let parent = support::body_of(&mut app, root).expect("the parent");
    for (k, &child) in children.iter().enumerate() {
        let hit = ray(
            &mut app,
            [2.0 * k as f64, 10.0, 0.0],
            Vec3::new(0.0, -20.0, 0.0),
        )
        .expect("a child is below");
        let expected_top = if k < 5 { 0.75 } else { 0.25 };
        assert!((10.0 - f64::from(hit.distance) - expected_top).abs() < 1e-5);
        assert_eq!(hit.collider, Some(child));
        assert_eq!(hit.body == parent, !(5..7).contains(&k), "child {k}");
    }
}

/// The native state of a body read after `Prepare` and before `Step`, at the tick its entity
/// first had a body.
#[derive(Clone, Copy, Debug)]
struct BeforeStep {
    position: [f64; 3],
    rotation: Quat,
    linear: oxijolt::Vec3,
    angular: oxijolt::Vec3,
    mass: Option<f32>,
    motion: MotionType,
}

#[derive(Resource, Default)]
struct Watched(Vec<(Entity, Option<BeforeStep>)>);

fn record_before_step(bodies: JoltEntities, world: Res<JoltWorld>, mut watched: ResMut<Watched>) {
    for (entity, seen) in &mut watched.0 {
        if seen.is_some() {
            continue;
        }
        let Some(body) = bodies.body_of(*entity).and_then(|id| world.body(id).ok()) else {
            continue;
        };
        let q = body.rotation();
        *seen = Some(BeforeStep {
            position: point(body.position()),
            rotation: Quat::from_xyzw(q.x, q.y, q.z, q.w),
            linear: body.linear_velocity(),
            angular: body.angular_velocity(),
            mass: body.mass(),
            motion: body.motion_type(),
        });
    }
}

fn same_rotation(a: Quat, b: Quat) -> bool {
    let d = a.dot(b).abs();
    (1.0 - d).abs() < 1e-5
}

#[test]
fn law_8_detach_places_the_body_at_the_child_pose_at_rest_with_its_own_mass() {
    let mut app = app(1, true);
    app.init_resource::<Watched>().add_systems(
        FixedPostUpdate,
        record_before_step
            .after(PhysicsSystems::Prepare)
            .before(PhysicsSystems::SyncToPhysics),
    );
    let parent = Transform::from_xyz(1.0, 2.0, 3.0).with_rotation(Quat::from_euler(
        EulerRot::XYZ,
        0.3,
        0.7,
        -0.2,
    ));
    let single = at(1.0, 0.5, 0.0).with_rotation(Quat::from_rotation_x(0.3));
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        parent,
        vec![
            (cube(0.25), single),
            (cube(0.25), at(-1.5, 0.0, 0.0)),
            (
                cube(0.25),
                at(0.0, 0.0, 1.5).with_scale(Vec3::new(1.0, 2.0, 1.0)),
            ),
            (cube(0.25), at(0.0, 0.0, 2.5)),
            (cube(0.25), at(0.0, 1.5, 2.5)),
        ],
    );
    until_body(&mut app, root, 4);
    let destination = app.world_mut().spawn(Mass(50.0)).id();
    app.world_mut()
        .resource_mut::<Watched>()
        .0
        .extend([(children[0], None), (destination, None)]);
    detach(&mut app, children[0], RigidBody::Dynamic);
    detach_island(
        &mut app,
        destination,
        vec![children[2], children[3], children[4]],
        RigidBody::Dynamic,
    );
    ticks(&mut app, 6);
    assert!(failures(&app).is_empty(), "{:?}", failures(&app));
    let watched = app.world().resource::<Watched>().0.clone();
    let [(_, Some(leaf)), (_, Some(island))] = watched[..] else {
        panic!("both detaches ran: {watched:?}");
    };

    let t = single.translation;
    let expected = world_point(&parent, [t.x, t.y, t.z].map(f64::from));
    let off = distance(leaf.position, expected);
    assert!(
        off < 1e-5,
        "the detached body is {off} m from the child's world pose"
    );
    assert!(same_rotation(
        leaf.rotation,
        parent.rotation * single.rotation
    ));
    let off = distance(
        island.position,
        [
            parent.translation.x,
            parent.translation.y,
            parent.translation.z,
        ]
        .map(f64::from),
    );
    assert!(off < 1e-5, "the island is {off} m from the parent pose");
    assert!(same_rotation(island.rotation, parent.rotation));
    for state in [leaf, island] {
        assert_eq!(state.linear, oxijolt::Vec3::ZERO);
        assert_eq!(state.angular, oxijolt::Vec3::ZERO);
        assert_eq!(state.motion, MotionType::Dynamic);
    }
    let analytic = 1000.0 * 0.5f32.powi(3);
    let mass = leaf.mass.expect("a dynamic body has a mass");
    assert!(
        ((mass - analytic) / analytic).abs() < 1e-5,
        "{mass} kg vs {analytic} kg"
    );
    assert_eq!(island.mass, Some(50.0), "the destination's Mass overrides");

    // The remainder stays a static body with the other child.
    let parent_id = support::body_of(&mut app, root).expect("the parent");
    let world = app.world().resource::<JoltWorld>();
    assert_eq!(
        world.body(parent_id).map(|b| b.motion_type()).ok(),
        Some(MotionType::Static)
    );
    assert_eq!(
        app.world().get::<ChildOf>(children[1]).map(ChildOf::parent),
        Some(root)
    );
    for &child in &children[2..] {
        assert_eq!(
            app.world().get::<ChildOf>(child).map(ChildOf::parent),
            Some(destination)
        );
    }
}

#[test]
fn law_8_a_failed_detach_commits_nothing() {
    let mut app = app(1, true);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.5), at(0.0, 0.0, 0.0)),
            // 5.2e-4 kg at Jolt's density: below `limits::MIN_MASS` for a dynamic body.
            (
                Collider::sphere(0.005).expect("valid sphere"),
                at(3.0, 0.0, 0.0),
            ),
            (cube(0.5), at(-3.0, 0.0, 0.0)),
        ],
    );
    let sleeper = app
        .world_mut()
        .spawn((RigidBody::Dynamic, cube(0.25), at(0.0, 0.76, 0.0)))
        .id();
    until_body(&mut app, root, 4);
    let sleeper_id = until_body(&mut app, sleeper, 4);
    let mut slept = false;
    for _ in 0..300 {
        tick(&mut app);
        if support::native(&app, sleeper_id).is_some_and(|state| !state.active) {
            slept = true;
            break;
        }
    }
    assert!(slept, "GATE broken: the neighbour never fell asleep");
    let probe = |app: &mut App| {
        [3.0, 0.0, -3.0].map(|x| ray(app, [x, 10.0, 0.0], Vec3::new(0.0, -20.0, 0.0)))
    };
    let before = probe(&mut app);
    let (count, published) = (body_count(&app), rebuilds(&app));

    detach(&mut app, children[1], RigidBody::Dynamic);
    ticks(&mut app, 3);
    let failed = failures(&app);
    assert_eq!(failed.len(), 1, "{failed:?}");
    assert_eq!(
        (failed[0].target, failed[0].parent),
        (children[1], Some(root))
    );
    assert!(
        matches!(
            failed[0].error,
            DetachError::Native(BodyError::InvalidValue(_))
        ),
        "{:?}",
        failed[0].error
    );
    assert_eq!(
        probe(&mut app),
        before,
        "the parent's geometry is unchanged"
    );
    assert_eq!(body_count(&app), count);
    assert_eq!(rebuilds(&app), published);
    assert!(support::native(&app, sleeper_id).is_some_and(|state| !state.active));
    assert_eq!(
        app.world().get::<ChildOf>(children[1]).map(ChildOf::parent),
        Some(root)
    );
    assert_eq!(support::body_of(&mut app, children[1]), None);

    detach(&mut app, children[2], RigidBody::Dynamic);
    ticks(&mut app, 3);
    assert_eq!(failures(&app).len(), 1);
    assert!(support::body_of(&mut app, children[2]).is_some());
    assert_eq!(rebuilds(&app), published + 1);
}

/// A compound of motion type `motion` with three cube children, its body created.
fn moving_parent(app: &mut App, motion: RigidBody) -> (Entity, Vec<Entity>) {
    let (root, children) = spawn_compound(
        app,
        motion,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.25), at(1.0, 0.0, 0.0)),
            (cube(0.25), at(-1.0, 0.0, 0.0)),
            (cube(0.25), at(0.0, 0.0, 1.0)),
        ],
    );
    until_body(app, root, 4);
    (root, children)
}

/// Queues a collider detach of `children[0]` and an island detach of `children[1]` into a new
/// destination; returns the destination and the ticks until both are bodies (at most 6).
fn detach_two(app: &mut App, children: &[Entity]) -> (Entity, u32) {
    let destination = app.world_mut().spawn_empty().id();
    detach(app, children[0], RigidBody::Dynamic);
    detach_island(app, destination, vec![children[1]], RigidBody::Dynamic);
    for n in 1..=6 {
        tick(app);
        let done = [children[0], destination].map(|e| support::body_of(app, e).is_some());
        assert_eq!(done[0], done[1], "both commit in one Prepare");
        if done[0] {
            return (destination, n);
        }
    }
    panic!("the detaches never committed: {:?}", failures(app));
}

#[test]
fn law_8_detach_from_a_moving_parent_commits_in_the_first_eligible_prepare() {
    // The first eligible `Prepare` of a static parent of the same geometry.
    let eligible = {
        let mut app = app(1, false);
        let (_, children) = moving_parent(&mut app, RigidBody::Static);
        let (_, n) = detach_two(&mut app, &children);
        assert_eq!(failures(&app), [], "GATE broken: the static twin");
        n
    };
    for motion in [RigidBody::Dynamic, RigidBody::Kinematic] {
        for asleep in [false, true] {
            let mut app = app(1, false);
            let (root, children) = moving_parent(&mut app, motion);
            let id = support::body_of(&mut app, root).expect("the parent");
            if asleep {
                let mut slept = false;
                for _ in 0..200 {
                    tick(&mut app);
                    if support::native(&app, id).is_some_and(|state| !state.active) {
                        slept = true;
                        break;
                    }
                }
                assert!(
                    slept,
                    "GATE broken: the {motion:?} parent never fell asleep"
                );
            }
            let state = support::native(&app, id).expect("the parent");
            assert_eq!(state.linear, oxijolt::Vec3::ZERO);
            assert_eq!(state.active, !asleep, "GATE broken: {motion:?} sleep state");
            let what = format!("{motion:?}, asleep {asleep}");
            let (destination, n) = detach_two(&mut app, &children);
            assert_eq!(
                n, eligible,
                "{what}: committed in the first eligible Prepare"
            );
            assert_eq!(failures(&app), [], "{what}");
            for (target, x) in [(children[0], 1.0), (destination, -1.0)] {
                let body = support::body_of(&mut app, target);
                assert_eq!(
                    ray(&mut app, [x, 10.0, 0.0], Vec3::new(0.0, -20.0, 0.0)).map(|h| h.body),
                    body,
                    "{what}"
                );
            }
            assert_eq!(rebuilds(&app), 1, "{what}: one publication");
            let native = match motion {
                RigidBody::Kinematic => MotionType::Kinematic,
                _ => MotionType::Dynamic,
            };
            let parent = app
                .world()
                .resource::<JoltWorld>()
                .body(id)
                .map(|body| (body.motion_type(), body.is_active()));
            assert_eq!(parent, Ok((native, true)), "{what}: woken, motion kept");
            assert_eq!(
                collider_below(&mut app, 0.0, 1.0),
                Some(children[2]),
                "{what}"
            );
            ticks(&mut app, 3);
            assert_eq!(failures(&app), [], "{what}: nothing else is reported");
            let diagnostics = compounds_support::diagnostics(&app);
            assert_eq!(
                (
                    diagnostics.stale_compound_builds(),
                    diagnostics.late_compound_builds()
                ),
                (0, 0)
            );
        }
    }
}

#[test]
fn law_8_constraints_block_rebuilds_and_detaches_with_their_list() {
    let mut app = app(1, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.25), at(0.0, 0.0, 0.0)),
            (cube(0.25), at(2.0, 0.0, 0.0)),
            (cube(0.25), at(4.0, 0.0, 0.0)),
        ],
    );
    let ball = |app: &mut App, x: f32| {
        app.world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::sphere(0.25).expect("valid sphere"),
                at(x, 1.0, 0.0),
            ))
            .id()
    };
    let (b1, b2) = (ball(&mut app, 0.0), ball(&mut app, 2.0));
    let weld = |x: f32| {
        FixedConstraintSettings::new(
            oxijolt::RVec3::new(x as oxijolt::Real, 1.0, 0.0),
            oxijolt::Vec3::new(1.0, 0.0, 0.0),
            oxijolt::Vec3::new(0.0, 1.0, 0.0),
        )
    };
    // The parent as body1 of one joint and as body2 of another, disabled once created.
    let j1 = app
        .world_mut()
        .spawn(FixedJoint::new(root, b1, weld(0.0)))
        .id();
    let j2 = app
        .world_mut()
        .spawn(FixedJoint::new(b2, root, weld(2.0)))
        .id();
    support::collect::<oxijolt_bevy::JointCreationFailed>(&mut app);
    until_body(&mut app, root, 4);
    ticks(&mut app, 3);
    let jf = support::collected::<oxijolt_bevy::JointCreationFailed>(&app).to_vec();
    let ids = [j1, j2].map(|j| {
        support::joint_of(&mut app, j).unwrap_or_else(|| panic!("GATE broken: no joint {jf:?}"))
    });
    // A disabled joint blocks too.
    app.world_mut().entity_mut(j2).insert(JointDisabled);
    tick(&mut app);
    let mut blockers = vec![
        ConstraintBlocker {
            id: ids[0],
            joint: Some(j1),
        },
        ConstraintBlocker {
            id: ids[1],
            joint: Some(j2),
        },
    ];
    blockers.sort_by_key(|b| b.id.to_raw());

    app.world_mut()
        .get_mut::<Transform>(children[0])
        .expect("a transform")
        .translation
        .y = 0.5;
    let destination = app.world_mut().spawn_empty().id();
    detach(&mut app, children[1], RigidBody::Dynamic);
    detach_island(&mut app, destination, vec![children[2]], RigidBody::Dynamic);
    ticks(&mut app, 3);
    let failed = rebuild_failures(&app);
    assert_eq!(failed.len(), 1, "reported once: {failed:?}");
    assert_eq!(failed[0].parent, root);
    assert_eq!(
        failed[0].error,
        CompoundError::UsedByConstraint(blockers.clone())
    );
    let refused = failures(&app);
    let targets: Vec<_> = refused.iter().map(|f| f.target).collect();
    assert_eq!(targets, [children[1], destination]);
    for f in &refused {
        assert_eq!(f.error, DetachError::UsedByConstraint(blockers.clone()));
    }
    // From below: the balls are above.
    let bottom = |app: &mut App| {
        ray(app, [0.0, -10.0, 0.0], Vec3::new(0.0, 20.0, 0.0))
            .map(|hit| f64::from(hit.distance) - 10.0)
    };
    assert!(
        bottom(&mut app).is_some_and(|b| (b + 0.25).abs() < 1e-5),
        "old geometry"
    );

    // Removing the joints lets the rebuild retry on its own.
    app.world_mut().despawn(j1);
    app.world_mut().despawn(j2);
    ticks(&mut app, 2);
    assert!(
        bottom(&mut app).is_some_and(|b| (b - 0.25).abs() < 1e-5),
        "the edit is published"
    );
    assert_eq!(rebuilds(&app), 1);
    // A new weld, removed in the same update the commands are queued again: they run.
    let j3 = app
        .world_mut()
        .spawn(FixedJoint::new(root, b1, weld(0.0)))
        .id();
    tick(&mut app);
    assert!(
        support::joint_of(&mut app, j3).is_some(),
        "GATE broken: no third weld"
    );
    app.world_mut().despawn(j3);
    detach(&mut app, children[1], RigidBody::Dynamic);
    detach_island(&mut app, destination, vec![children[2]], RigidBody::Dynamic);
    ticks(&mut app, 6);
    assert_eq!(failures(&app).len(), 2, "{:?}", failures(&app));
    assert!(support::body_of(&mut app, children[1]).is_some());
    assert!(support::body_of(&mut app, destination).is_some());
    assert!(
        support::native_joints(&app).is_empty(),
        "no joint is recreated"
    );
}

/// Every detach refusal and rebuild failure not produced by the tests above, through the public
/// API.
#[test]
fn law_8_every_refusal_is_typed() {
    let mut app = app(1, false);
    let (a, ac) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.25), at(0.0, 0.0, 0.0)),
            (cube(0.25), at(1.0, 0.0, 0.0)),
            (cube(0.25), at(2.0, 0.0, 0.0).with_scale(Vec3::splat(2.0))),
            (cube(0.25), at(3.0, 0.0, 0.0)),
        ],
    );
    let (b, bc) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 10.0),
        vec![(cube(0.25), at(0.0, 0.0, 0.0))],
    );
    let leaf = app
        .world_mut()
        .spawn((RigidBody::Dynamic, cube(0.25), at(0.0, 5.0, 0.0)))
        .id();
    // A leaf body created scaled, which gains a child afterwards.
    let scaled_leaf = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            cube(0.25),
            at(0.0, 0.0, -10.0).with_scale(Vec3::splat(2.0)),
        ))
        .id();
    until_body(&mut app, a, 4);
    until_body(&mut app, b, 4);
    until_body(&mut app, scaled_leaf, 4);
    let scaled_child = app
        .world_mut()
        .spawn((cube(0.25), at(1.0, 0.0, 0.0), ChildOf(scaled_leaf)))
        .id();
    let gone = app.world_mut().spawn_empty().id();
    app.world_mut().despawn(gone);
    let busy = app.world_mut().spawn(RigidBody::Static).id();
    let empty = [0; 5].map(|_| app.world_mut().spawn_empty().id());

    detach(&mut app, leaf, RigidBody::Dynamic);
    detach_island(&mut app, empty[0], vec![ac[0], bc[0]], RigidBody::Dynamic);
    detach_island(&mut app, empty[1], vec![], RigidBody::Dynamic);
    detach_island(&mut app, empty[2], vec![ac[1], ac[1]], RigidBody::Dynamic);
    detach_island(&mut app, busy, vec![ac[1]], RigidBody::Dynamic);
    detach(&mut app, gone, RigidBody::Dynamic);
    detach(&mut app, ac[2], RigidBody::Dynamic);
    detach(&mut app, ac[1], RigidBody::Dynamic);
    detach_island(&mut app, empty[3], vec![ac[1], ac[3]], RigidBody::Dynamic);
    detach(&mut app, bc[0], RigidBody::Dynamic);
    detach(&mut app, scaled_child, RigidBody::Dynamic);
    ticks(&mut app, 4);
    let mut failed = failures(&app);
    failed.sort_by_key(|f| f.target);
    let mut expected = vec![
        (leaf, DetachError::NotCompoundChild(leaf)),
        (empty[0], DetachError::MixedParents),
        (empty[1], DetachError::EmptySelection),
        (empty[2], DetachError::DuplicateChild(ac[1])),
        (busy, DetachError::DestinationNotEmpty),
        (gone, DetachError::TargetGone(gone)),
        (scaled_child, DetachError::ScaledRoot),
        (empty[3], DetachError::Overlap(ac[1])),
        (bc[0], DetachError::EmptyParent),
    ];
    expected.sort_by_key(|(target, _)| *target);
    let got: Vec<_> = failed.iter().map(|f| (f.target, f.error.clone())).collect();
    assert_eq!(got, expected);
    assert!(
        support::body_of(&mut app, ac[1]).is_some(),
        "the valid detach ran"
    );
    assert!(
        support::body_of(&mut app, ac[2]).is_some(),
        "a scaled child detaches"
    );
    assert_eq!(
        app.world().get::<Transform>(ac[2]).map(|t| t.scale),
        Some(Vec3::splat(2.0)),
        "the detached body keeps the child's scale"
    );

    // A child whose shape cannot be built refuses the island holding it.
    app.world_mut()
        .get_mut::<Transform>(ac[3])
        .expect("a transform")
        .scale = Vec3::ZERO;
    detach_island(&mut app, empty[4], vec![ac[3]], RigidBody::Dynamic);
    ticks(&mut app, 5);
    let last = failures(&app).last().cloned().expect("a refusal");
    assert_eq!(last.target, empty[4]);
    assert!(
        matches!(last.error, DetachError::Child { child, error: ColliderError::Shape(ShapeError::InvalidValue(_)) } if child == ac[3]),
        "{last:?}"
    );

    // Rebuild failures: a missing Transform, a child outside the compound's extent, a dynamic
    // compound below the minimum mass (two spheres of 2.7e-4 kg), and the last child
    // gone.
    let c = support::collected::<CompoundRebuildFailed>(&app).len();
    app.world_mut()
        .get_mut::<Transform>(ac[3])
        .expect("a transform")
        .scale = Vec3::ONE;
    app.world_mut().entity_mut(ac[0]).remove::<Transform>();
    ticks(&mut app, 3);
    let failed = rebuild_failures(&app);
    assert_eq!(failed[c..].len(), 1, "{failed:?}");
    assert_eq!(failed[c].error, CompoundError::MissingTransform(ac[0]));
    app.world_mut()
        .entity_mut(ac[0])
        .insert(at(3000.0, 0.0, 0.0));
    ticks(&mut app, 3);
    let failed = rebuild_failures(&app);
    assert!(
        matches!(
            failed.last().map(|f| &f.error),
            Some(CompoundError::Compound(ShapeError::InvalidValue(_)))
        ),
        "{failed:?}"
    );

    let (d, dc) = spawn_compound(
        &mut app,
        RigidBody::Dynamic,
        at(0.0, 0.0, -10.0),
        vec![
            (cube(0.25), at(0.0, 0.0, 0.0)),
            (cube(0.25), at(1.0, 0.0, 0.0)),
        ],
    );
    until_body(&mut app, d, 4);
    for &child in &dc {
        app.world_mut()
            .entity_mut(child)
            .insert(Collider::sphere(0.004).expect("valid sphere"));
    }
    ticks(&mut app, 3);
    let failed = rebuild_failures(&app);
    let last = failed.last().expect("a failure");
    assert_eq!(last.parent, d);
    assert!(
        matches!(
            last.error,
            CompoundError::Native(BodyError::InvalidValue(_))
        ),
        "{last:?}"
    );

    app.world_mut().despawn(bc[0]);
    ticks(&mut app, 3);
    let failed = rebuild_failures(&app);
    let last = failed.last().expect("a failure");
    assert_eq!((last.parent, &last.error), (b, &CompoundError::EmptyParent));
    assert!(
        support::body_of(&mut app, b).is_some(),
        "the empty parent keeps its body"
    );
    assert!(
        ray(&mut app, [0.0, 10.0, 10.0], Vec3::new(0.0, -20.0, 0.0)).is_some(),
        "and its last geometry"
    );
}
