//! Law 7, queries (App): `SpatialQuery` reads the committed native state at every phase of a
//! fixed tick (before `Prepare` the previous step, after `Prepare` its creations and removals,
//! after `SyncToPhysics` its teleports, after `SyncFromPhysics` the new poses, in `Update` the
//! physics pose of an interpolated body), hides dead and pending bodies at once, applies layer and
//! exclusion filters on every entry point, names static, kinematic and dynamic bodies, orders
//! multi-hit results by body and breaks exact ray and shape-cast ties by body (for every job
//! system), types every input error, and keeps a near ray hit's distance finite for every accepted
//! `max_distance`. Sensors are hit and skipped by layer; excluding an entity of another generation
//! excludes nothing.
//!
//! Witnesses that read the code under test or the native world run after each verdict.

mod queries_support;
mod support;

use std::time::Duration;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{BodyId, ObjectLayer, QueryError, WorldSettings};
use oxijolt_bevy::{
    Collider, CollisionLayer, JobSystemChoice, JoltSettings, JoltWorld, LinearVelocity,
    PhysicsInterpolation, PhysicsSystems, RigidBody, Sensor, SpatialQuery, SpatialQueryError,
    SpatialQueryFilter,
};

use queries_support::{
    Filter, assert_close, cast_ray, cast_shape, native_position, native_ray_all,
    native_sphere_cast_all, overlaps, ray_hits,
};

/// The origin of every probe ray: from x = -5 along +X over 20 m.
const ORIGIN: Vec3 = Vec3::new(-5.0, 0.0, 0.0);

/// Distance tolerance against analytic box faces (rays see sharp faces whatever the convex
/// radius).
const RAY_TOLERANCE: f32 = 1e-4;

fn zero_gravity() -> JoltSettings {
    JoltSettings::new(WorldSettings::default().gravity(oxijolt::Vec3::ZERO))
}

fn app() -> App {
    support::app(zero_gravity())
}

fn tick(app: &mut App) {
    support::update(app, 1, 1);
}

fn cube(half: f32) -> Collider {
    Collider::cuboid(Vec3::splat(half)).expect("valid cube")
}

fn spawn_box(app: &mut App, motion: RigidBody, at: Vec3) -> Entity {
    app.world_mut()
        .spawn((motion, cube(0.5), Transform::from_translation(at)))
        .id()
}

fn body(app: &mut App, entity: Entity) -> BodyId {
    support::body_of(app, entity).expect("GATE broken: the body is live")
}

/// What a phase probe saw: `(phase, [(entity, distance)])` of `ray_hits` from [`ORIGIN`].
#[derive(Resource, Default)]
struct Seen(Vec<(&'static str, Vec<(Entity, f32)>)>);

impl Seen {
    fn of(&self, phase: &str) -> Vec<Vec<(Entity, f32)>> {
        self.0
            .iter()
            .filter(|(p, _)| *p == phase)
            .map(|(_, hits)| hits.clone())
            .collect()
    }
}

/// Native hits (no filter) a pre-`Prepare` probe saw, per tick.
#[derive(Resource, Default)]
struct NativeSeen(Vec<usize>);

fn rays(query: &SpatialQuery) -> Vec<(Entity, f32)> {
    query
        .ray_hits(ORIGIN, Dir3::X, 20.0, SpatialQueryFilter::new())
        .expect("GATE broken: the probe ray is valid")
        .iter()
        .map(|hit| (hit.entity, hit.distance))
        .collect()
}

/// Marks the kinematic body the freshness test drives.
#[derive(Component)]
struct Driven;

/// Moves the kinematic target 0.25 m along +X per tick.
fn drive(mut driven: Query<&mut Transform, With<Driven>>) {
    for mut transform in &mut driven {
        transform.translation.x += 0.25;
    }
}

#[test]
fn law7_query_fixed_update_sees_the_previous_step_and_sync_from_the_new_one() {
    let mut app = app();
    app.init_resource::<Seen>().add_systems(
        FixedUpdate,
        (
            (|q: SpatialQuery, mut seen: ResMut<Seen>| seen.0.push(("pre", rays(&q)))),
            drive,
        )
            .chain(),
    );
    app.add_systems(
        FixedPostUpdate,
        (|q: SpatialQuery, mut seen: ResMut<Seen>| seen.0.push(("post", rays(&q))))
            .after(PhysicsSystems::SyncFromPhysics),
    );
    let target = app
        .world_mut()
        .spawn((
            RigidBody::Kinematic,
            cube(0.5),
            Transform::from_xyz(2.0, 0.0, 0.0),
            Driven,
        ))
        .id();
    for _ in 0..5 {
        tick(&mut app);
    }
    let seen = app.world().resource::<Seen>();
    let (pre, post) = (seen.of("pre"), seen.of("post"));
    assert_eq!(
        (pre.len(), post.len()),
        (5, 5),
        "GATE broken: probes per tick"
    );
    // Tick n drives the target to x = 2 + 0.25 n; its body is created in tick 1's Prepare at the
    // Transform of that tick (2.25) and then moved toward the next target in every step.
    assert!(pre[0].is_empty(), "tick 1 before Prepare: no body yet");
    for n in 1..5 {
        assert_eq!(
            pre[n],
            post[n - 1],
            "tick {}: FixedUpdate sees the previous step",
            n + 1
        );
        let [(entity, distance)] = post[n][..] else {
            panic!("tick {}: one hit after the step: {:?}", n + 1, post[n]);
        };
        assert_eq!(entity, target);
        let x = 2.0 + 0.25 * (n as f32 + 1.0);
        assert_close(distance, x - 0.5 + 5.0, RAY_TOLERANCE, "the stepped pose");
        assert_ne!(pre[n], post[n], "tick {}: the step moved the target", n + 1);
    }
}

#[test]
fn law7_query_after_prepare_sees_created_and_removed_bodies() {
    let mut app = app();
    app.init_resource::<Seen>()
        .init_resource::<NativeSeen>()
        .add_systems(
            FixedUpdate,
            |q: SpatialQuery,
             world: Res<JoltWorld>,
             mut seen: ResMut<Seen>,
             mut native: ResMut<NativeSeen>| {
                seen.0.push(("pre", rays(&q)));
                let ray = oxijolt::RayCast::new(
                    oxijolt::RVec3::new(-5.0, 0.0, 0.0),
                    oxijolt::Vec3::new(20.0, 0.0, 0.0),
                );
                let hits = world
                    .cast_ray_all(&ray, &oxijolt::QueryFilter::new())
                    .expect("GATE broken: the witness ray is valid");
                native.0.push(hits.len());
            },
        )
        .add_systems(
            FixedPostUpdate,
            (|q: SpatialQuery, mut seen: ResMut<Seen>| seen.0.push(("prepared", rays(&q))))
                .after(PhysicsSystems::Prepare)
                .before(PhysicsSystems::SyncToPhysics),
        );
    let old = spawn_box(&mut app, RigidBody::Static, Vec3::new(2.0, 0.0, 0.0));
    tick(&mut app);
    let old_body = body(&mut app, old);
    let new = spawn_box(&mut app, RigidBody::Static, Vec3::new(0.0, 0.0, 0.0));
    app.world_mut().entity_mut(old).despawn();
    tick(&mut app);

    let seen = app.world().resource::<Seen>();
    let (pre, prepared) = (seen.of("pre"), seen.of("prepared"));
    assert_eq!(
        (pre.len(), prepared.len()),
        (2, 2),
        "GATE broken: probes per tick"
    );
    assert_eq!(
        prepared[0].iter().map(|h| h.0).collect::<Vec<_>>(),
        [old],
        "tick 1: Prepare created the first box"
    );
    assert!(
        pre[1].is_empty(),
        "tick 2 before Prepare: new not created, old dead"
    );
    assert_eq!(
        prepared[1].iter().map(|h| h.0).collect::<Vec<_>>(),
        [new],
        "tick 2 after Prepare: the created box, not the removed one"
    );
    assert_close(prepared[1][0].1, 4.5, RAY_TOLERANCE, "the new box's face");
    // Witnesses: the dead box was still native before Prepare, and Prepare removed it.
    let native = &app.world().resource::<NativeSeen>().0;
    assert_eq!(
        native[1], 1,
        "tick 2 before Prepare: the dead box is still native"
    );
    assert!(!support::is_native(&app, old_body), "Prepare removed it");
}

#[test]
fn law7_query_after_sync_to_physics_sees_a_teleport() {
    let mut app = app();
    app.init_resource::<Seen>().add_systems(
        FixedPostUpdate,
        (
            (|q: SpatialQuery, mut seen: ResMut<Seen>| seen.0.push(("prepared", rays(&q))))
                .after(PhysicsSystems::Prepare)
                .before(PhysicsSystems::SyncToPhysics),
            (|q: SpatialQuery, mut seen: ResMut<Seen>| seen.0.push(("synced", rays(&q))))
                .after(PhysicsSystems::SyncToPhysics)
                .before(PhysicsSystems::Step),
        ),
    );
    let target = spawn_box(&mut app, RigidBody::Static, Vec3::new(2.0, 0.0, 0.0));
    tick(&mut app);
    app.world_mut()
        .get_mut::<Transform>(target)
        .expect("GATE broken: the box has a Transform")
        .translation
        .x = 3.0;
    tick(&mut app);
    let seen = app.world().resource::<Seen>();
    let (prepared, synced) = (seen.of("prepared"), seen.of("synced"));
    assert_eq!(
        (prepared.len(), synced.len()),
        (2, 2),
        "GATE broken: probes per tick"
    );
    let distance = |hits: &[(Entity, f32)]| match hits {
        [(entity, distance)] if *entity == target => *distance,
        other => panic!("one hit on the target expected: {other:?}"),
    };
    assert_close(
        distance(&prepared[1]),
        6.5,
        RAY_TOLERANCE,
        "before SyncToPhysics",
    );
    assert_close(
        distance(&synced[1]),
        7.5,
        RAY_TOLERANCE,
        "after SyncToPhysics",
    );
}

#[test]
fn law7_query_paused_frame_hides_a_despawned_body() {
    let mut app = app();
    let target = spawn_box(&mut app, RigidBody::Static, Vec3::new(2.0, 0.0, 0.0));
    tick(&mut app);
    let id = body(&mut app, target);
    app.world_mut().resource_mut::<Time<Virtual>>().pause();
    app.world_mut().entity_mut(target).despawn();
    support::update(&mut app, 1, 0);
    let sphere = Collider::sphere(0.25).expect("valid sphere");
    let all = Filter::all();
    assert_eq!(cast_ray(&mut app, ORIGIN, Dir3::X, 20.0, &all), Ok(None));
    assert_eq!(
        ray_hits(&mut app, ORIGIN, Dir3::X, 20.0, &all),
        Ok(Vec::new())
    );
    assert_eq!(
        cast_shape(
            &mut app,
            &sphere,
            ORIGIN,
            Quat::IDENTITY,
            Dir3::X,
            20.0,
            &all
        ),
        Ok(None)
    );
    let big = cube(3.0);
    assert_eq!(
        overlaps(
            &mut app,
            &big,
            Vec3::new(2.0, 0.0, 0.0),
            Quat::IDENTITY,
            &all
        ),
        Ok(Vec::new())
    );
    // Witness: the geometry is still native in the paused frame.
    assert!(support::is_native(&app, id), "no Prepare ran");
    assert_eq!(native_ray_all(&app, ORIGIN, Vec3::X * 20.0).len(), 1);
}

/// The four entry points, reduced to the entities they name in result order.
#[derive(Clone, Copy, Debug)]
enum Op {
    CastRay,
    RayHits,
    CastShape,
    Overlaps,
}

const OPS: [Op; 4] = [Op::CastRay, Op::RayHits, Op::CastShape, Op::Overlaps];

impl Op {
    /// Runs the op along the +X line at height `y`: rays and the sphere cast from x = -5, the
    /// overlap box over x in [-1.5, 4.5].
    fn run(self, app: &mut App, y: f32, filter: &Filter) -> Result<Vec<Entity>, SpatialQueryError> {
        let origin = Vec3::new(-5.0, y, 0.0);
        let sphere = Collider::sphere(0.25).expect("valid sphere");
        let slab = Collider::cuboid(Vec3::new(3.0, 0.4, 0.4)).expect("valid slab");
        Ok(match self {
            Op::CastRay => cast_ray(app, origin, Dir3::X, 20.0, filter)?
                .map(|hit| hit.entity)
                .into_iter()
                .collect(),
            Op::RayHits => ray_hits(app, origin, Dir3::X, 20.0, filter)?
                .iter()
                .map(|hit| hit.entity)
                .collect(),
            Op::CastShape => {
                cast_shape(app, &sphere, origin, Quat::IDENTITY, Dir3::X, 20.0, filter)?
                    .map(|hit| hit.entity)
                    .into_iter()
                    .collect()
            }
            Op::Overlaps => overlaps(app, &slab, Vec3::new(1.5, y, 0.0), Quat::IDENTITY, filter)?
                .iter()
                .map(|hit| hit.entity)
                .collect(),
        })
    }

    /// What the op names when `visible` (front first along +X) are the selected bodies:
    /// the nearest for the single-hit ops, all in body order for the multi-hit ops.
    fn expected(self, visible: &[(Entity, BodyId)]) -> Vec<Entity> {
        match self {
            Op::CastRay | Op::CastShape => visible.iter().take(1).map(|v| v.0).collect(),
            Op::RayHits | Op::Overlaps => {
                let mut sorted = visible.to_vec();
                sorted.sort_by_key(|v| v.1.to_raw());
                sorted.iter().map(|v| v.0).collect()
            }
        }
    }
}

/// A filter row: name, ray height, filter and the bodies it selects, front first.
type Case = (&'static str, f32, Filter, Vec<(Entity, BodyId)>);

#[test]
fn law7_query_filters_apply_to_every_entrypoint() {
    let mut app = app();
    // The rear box is created first, so body order and distance order differ.
    let rear = spawn_box(&mut app, RigidBody::Static, Vec3::new(3.0, 0.0, 0.0));
    tick(&mut app);
    let front = spawn_box(&mut app, RigidBody::Kinematic, Vec3::new(0.0, 0.0, 0.0));
    tick(&mut app);
    let (f, r) = ((front, body(&mut app, front)), (rear, body(&mut app, rear)));
    assert!(r.1.to_raw() < f.1.to_raw(), "GATE broken: creation order");

    let cases: [Case; 8] = [
        ("all", 0.0, Filter::all(), vec![f, r]),
        (
            "static layer",
            0.0,
            Filter::layers(&[ObjectLayer::NON_MOVING]),
            vec![r],
        ),
        (
            "moving layer",
            0.0,
            Filter::layers(&[ObjectLayer::MOVING]),
            vec![f],
        ),
        ("no layer", 0.0, Filter::layers(&[]), vec![]),
        ("front excluded", 0.0, Filter::excluding(&[front]), vec![r]),
        (
            "both excluded",
            0.0,
            Filter::excluding(&[rear, front]),
            vec![],
        ),
        (
            "layer and exclusion",
            0.0,
            Filter {
                layers: Some(vec![ObjectLayer::NON_MOVING, ObjectLayer::MOVING]),
                excluded: vec![rear],
            },
            vec![f],
        ),
        ("miss", 5.0, Filter::all(), vec![]),
    ];
    for (name, y, filter, visible) in &cases {
        for op in OPS {
            assert_eq!(
                op.run(&mut app, *y, filter),
                Ok(op.expected(visible)),
                "{name}: {op:?}"
            );
        }
    }

    // Hidden at once, before any Prepare: RigidBody removal, then despawn.
    app.world_mut().entity_mut(front).remove::<RigidBody>();
    for op in OPS {
        assert_eq!(
            op.run(&mut app, 0.0, &Filter::all()),
            Ok(op.expected(&[r])),
            "front lost its RigidBody: {op:?}"
        );
    }
    app.world_mut().entity_mut(rear).despawn();
    for op in OPS {
        assert_eq!(
            op.run(&mut app, 0.0, &Filter::all()),
            Ok(Vec::new()),
            "rear despawned: {op:?}"
        );
    }
    // Witness: both are still native (no tick ran).
    assert!(support::is_native(&app, f.1) && support::is_native(&app, r.1));
}

#[test]
fn law7_query_hits_name_static_kinematic_and_dynamic_bodies() {
    let mut app = app();
    let motions = [RigidBody::Static, RigidBody::Kinematic, RigidBody::Dynamic];
    let targets: Vec<(RigidBody, f32, Entity)> = motions
        .into_iter()
        .zip([-3.0, 0.0, 3.0])
        .map(|(motion, z)| {
            (
                motion,
                z,
                spawn_box(&mut app, motion, Vec3::new(2.0, 0.0, z)),
            )
        })
        .collect();
    tick(&mut app);
    let sphere = Collider::sphere(0.25).expect("valid sphere");
    for (motion, z, entity) in targets {
        let id = body(&mut app, entity);
        let origin = Vec3::new(-5.0, 0.0, z);
        let all = Filter::all();
        let hit = cast_ray(&mut app, origin, Dir3::X, 20.0, &all)
            .expect("valid ray")
            .unwrap_or_else(|| panic!("{motion:?}: no ray hit"));
        assert_eq!(
            (hit.entity, hit.collider, hit.body),
            (entity, entity, id),
            "{motion:?} ray"
        );
        assert_close(hit.distance, 6.5, RAY_TOLERANCE, "ray distance");
        let hits = ray_hits(&mut app, origin, Dir3::X, 20.0, &all).expect("valid ray");
        assert_eq!(
            hits.iter()
                .map(|h| (h.entity, h.collider, h.body))
                .collect::<Vec<_>>(),
            [(entity, entity, id)],
            "{motion:?} ray_hits"
        );
        let cast = cast_shape(
            &mut app,
            &sphere,
            origin,
            Quat::IDENTITY,
            Dir3::X,
            20.0,
            &all,
        )
        .expect("valid cast")
        .unwrap_or_else(|| panic!("{motion:?}: no cast hit"));
        assert_eq!(
            (cast.entity, cast.collider, cast.body),
            (entity, entity, id),
            "{motion:?} cast"
        );
        let over = overlaps(
            &mut app,
            &sphere,
            Vec3::new(2.0, 0.0, z),
            Quat::IDENTITY,
            &all,
        )
        .expect("valid overlap");
        assert_eq!(
            over.iter()
                .map(|h| (h.entity, h.collider, h.body))
                .collect::<Vec<_>>(),
            [(entity, entity, id)],
            "{motion:?} overlaps"
        );
    }
}

#[test]
fn law7_query_ray_hits_are_in_body_order_and_cast_ray_is_the_nearest() {
    let mut app = app();
    let far = spawn_box(&mut app, RigidBody::Static, Vec3::new(4.0, 0.0, 0.0));
    tick(&mut app);
    let near = spawn_box(&mut app, RigidBody::Static, Vec3::new(0.0, 0.0, 0.0));
    tick(&mut app);
    let (far_id, near_id) = (body(&mut app, far), body(&mut app, near));
    assert!(
        far_id.to_raw() < near_id.to_raw(),
        "GATE broken: creation order"
    );
    let all = Filter::all();
    let hits = ray_hits(&mut app, ORIGIN, Dir3::X, 20.0, &all).expect("valid ray");
    assert_eq!(
        hits.iter().map(|h| h.entity).collect::<Vec<_>>(),
        [far, near],
        "body order, not distance order"
    );
    let first = cast_ray(&mut app, ORIGIN, Dir3::X, 20.0, &all)
        .expect("valid ray")
        .expect("a hit");
    assert_eq!(first.entity, near, "the nearest");
    assert_eq!(
        Some(&first),
        hits.iter().find(|h| h.entity == near),
        "an element of ray_hits"
    );
    assert_close(first.distance, 4.5, RAY_TOLERANCE, "near face");
    assert_close(hits[0].distance, 8.5, RAY_TOLERANCE, "far face");
}

#[test]
fn law7_query_equal_distance_ties_go_to_the_lowest_body() {
    for tall_first in [false, true] {
        let mut app = app();
        let short = Collider::cuboid(Vec3::splat(0.5)).expect("valid box");
        let tall = Collider::cuboid(Vec3::new(0.5, 1.0, 0.5)).expect("valid box");
        let at = Transform::from_xyz(2.0, 0.0, 0.0);
        let spawn = |app: &mut App, collider: &Collider| {
            app.world_mut()
                .spawn((RigidBody::Static, collider.clone(), at))
                .id()
        };
        let (first, second) = if tall_first {
            let t = spawn(&mut app, &tall);
            (t, spawn(&mut app, &short))
        } else {
            let s = spawn(&mut app, &short);
            (s, spawn(&mut app, &tall))
        };
        tick(&mut app);
        let (first_id, second_id) = (body(&mut app, first), body(&mut app, second));
        assert!(
            first_id.to_raw() < second_id.to_raw(),
            "GATE broken: creation order"
        );
        let all = Filter::all();
        let hit = cast_ray(&mut app, ORIGIN, Dir3::X, 20.0, &all)
            .expect("valid ray")
            .expect("a hit");
        assert_eq!(
            hit.entity, first,
            "tall first {tall_first}: the lowest body wins the tie"
        );
        let hits = ray_hits(&mut app, ORIGIN, Dir3::X, 20.0, &all).expect("valid ray");
        assert_eq!(
            hits.iter().map(|h| h.entity).collect::<Vec<_>>(),
            [first, second],
            "tall first {tall_first}"
        );
        // Witness: the tie is exact.
        assert_eq!(hits[0].distance.to_bits(), hits[1].distance.to_bits());
    }
}

#[test]
fn law7_query_shape_cast_ties_go_to_the_lowest_body_for_every_job_system() {
    let jobs = [
        JobSystemChoice::JoltPool { workers: 1 },
        JobSystemChoice::JoltPool { workers: 4 },
        JobSystemChoice::SingleThreaded,
        JobSystemChoice::BevyCompute,
    ];
    for jobs in jobs {
        let mut app = support::app(zero_gravity().with_jobs(jobs));
        // A temporary body takes index 0; `late`, created after it is gone, reuses that index with
        // a higher sequence, so index order and raw order disagree.
        let temporary = spawn_box(&mut app, RigidBody::Static, Vec3::new(0.0, 50.0, 0.0));
        tick(&mut app);
        let at = Vec3::new(2.0, 0.0, 0.0);
        let first = spawn_box(&mut app, RigidBody::Static, at);
        let second = spawn_box(&mut app, RigidBody::Static, at);
        tick(&mut app);
        app.world_mut().entity_mut(temporary).despawn();
        tick(&mut app);
        let late = spawn_box(&mut app, RigidBody::Static, at);
        tick(&mut app);
        let ids = [first, second, late].map(|entity| body(&mut app, entity));
        assert!(
            ids[0].to_raw() < ids[1].to_raw()
                && ids[1].to_raw() < ids[2].to_raw()
                && ids[2].index() < ids[0].index(),
            "GATE broken: {jobs:?}: body ids {ids:?}"
        );
        let sphere = Collider::sphere(0.25).expect("valid sphere");
        let hit = cast_shape(
            &mut app,
            &sphere,
            ORIGIN,
            Quat::IDENTITY,
            Dir3::X,
            20.0,
            &Filter::all(),
        )
        .expect("valid cast")
        .expect("a hit");
        assert_eq!(
            (hit.entity, hit.body),
            (first, ids[0]),
            "{jobs:?}: the lowest body wins the tie"
        );
        assert_close(hit.distance, 6.25, 1e-3, "the front face");
        // Witness: the three coincident boxes tie exactly at the front.
        let native = native_sphere_cast_all(&app, 0.25, ORIGIN, Vec3::X * 20.0);
        let mut tied: Vec<BodyId> = native
            .iter()
            .filter(|&&(_, _, fraction)| fraction.to_bits() == native[0].2.to_bits())
            .map(|&(body, _, _)| body)
            .collect();
        tied.sort_by_key(|id| id.to_raw());
        assert_eq!(tied, ids, "GATE broken: {jobs:?}: native hits {native:?}");
    }
}

#[test]
fn law7_query_invalid_max_distance_is_rejected_everywhere() {
    let mut app = app();
    spawn_box(&mut app, RigidBody::Static, Vec3::new(2.0, 0.0, 0.0));
    tick(&mut app);
    let sphere = Collider::sphere(0.25).expect("valid sphere");
    let all = Filter::all();
    for max in [0.0, -0.0, -1.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let bits = |result: Result<(), SpatialQueryError>| match result {
            Err(SpatialQueryError::InvalidMaxDistance(value)) => value.to_bits(),
            other => panic!("max {max}: {other:?}"),
        };
        let ray = bits(cast_ray(&mut app, ORIGIN, Dir3::X, max, &all).map(|_| ()));
        let all_hits = bits(ray_hits(&mut app, ORIGIN, Dir3::X, max, &all).map(|_| ()));
        let cast = bits(
            cast_shape(
                &mut app,
                &sphere,
                ORIGIN,
                Quat::IDENTITY,
                Dir3::X,
                max,
                &all,
            )
            .map(|_| ()),
        );
        assert_eq!([ray, all_hits, cast], [max.to_bits(); 3], "max {max}");
    }
    // The smallest valid distance is accepted.
    assert_eq!(
        cast_ray(&mut app, ORIGIN, Dir3::X, f32::MIN_POSITIVE, &all),
        Ok(None)
    );
}

#[test]
fn law7_query_native_errors_are_typed() {
    let mut app = app();
    spawn_box(&mut app, RigidBody::Static, Vec3::new(2.0, 0.0, 0.0));
    tick(&mut app);
    let sphere = Collider::sphere(0.25).expect("valid sphere");
    let all = Filter::all();
    let native = |result: Result<(), SpatialQueryError>, what: &str| match result {
        Err(SpatialQueryError::Native(QueryError::InvalidValue(_))) => {}
        other => panic!("{what}: {other:?}"),
    };
    for bad in [f32::NAN, f32::INFINITY, 1e30] {
        let origin = Vec3::new(bad, 0.0, 0.0);
        native(
            cast_ray(&mut app, origin, Dir3::X, 1.0, &all).map(|_| ()),
            "cast_ray origin",
        );
        native(
            ray_hits(&mut app, origin, Dir3::X, 1.0, &all).map(|_| ()),
            "ray_hits origin",
        );
        native(
            cast_shape(
                &mut app,
                &sphere,
                origin,
                Quat::IDENTITY,
                Dir3::X,
                1.0,
                &all,
            )
            .map(|_| ()),
            "cast_shape position",
        );
        native(
            overlaps(&mut app, &sphere, origin, Quat::IDENTITY, &all).map(|_| ()),
            "overlaps position",
        );
    }
    let skewed = Quat::from_xyzw(0.5, 0.0, 0.0, 0.5);
    native(
        cast_shape(&mut app, &sphere, ORIGIN, skewed, Dir3::X, 1.0, &all).map(|_| ()),
        "cast_shape rotation",
    );
    native(
        overlaps(&mut app, &sphere, ORIGIN, skewed, &all).map(|_| ()),
        "overlaps rotation",
    );

    let unknown = ObjectLayer::new(7);
    let filter = Filter::layers(&[ObjectLayer::NON_MOVING, unknown]);
    for op in OPS {
        assert_eq!(
            op.run(&mut app, 0.0, &filter),
            Err(SpatialQueryError::Native(QueryError::UnknownObjectLayer(
                unknown
            ))),
            "{op:?}"
        );
    }
    // The errors chain to their source.
    let error = SpatialQueryError::Native(QueryError::UnknownObjectLayer(unknown));
    assert!(std::error::Error::source(&error).is_some());
    assert!(!error.to_string().is_empty());
}

#[test]
fn law7_query_interpolated_body_is_hit_at_its_physics_pose() {
    let mut app = app();
    let target = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube(0.5),
            Transform::from_xyz(0.0, 0.0, 0.0),
            LinearVelocity(Vec3::new(2.0, 0.0, 0.0)),
            PhysicsInterpolation,
        ))
        .id();
    let step = Duration::from_nanos(15_625_000);
    for (frame, ticks) in [(step * 3 / 2, 1), (step, 1), (step, 1)] {
        app.insert_resource(TimeUpdateStrategy::ManualDuration(frame));
        let before = support::ticks(&app);
        app.update();
        assert_eq!(
            support::ticks(&app) - before,
            ticks,
            "GATE broken: ticks of a frame"
        );
    }
    let id = body(&mut app, target);
    let native_x = native_position(&app, id).x;
    let hit = cast_ray(&mut app, ORIGIN, Dir3::X, 20.0, &Filter::all())
        .expect("valid ray")
        .expect("a hit");
    assert_eq!(hit.entity, target);
    assert_close(
        hit.distance,
        native_x - 0.5 + 5.0,
        RAY_TOLERANCE,
        "the physics pose",
    );
    // Witness: the rendered Transform is eased, so it is not the physics pose.
    let rendered = app
        .world()
        .get::<Transform>(target)
        .expect("a Transform")
        .translation
        .x;
    assert!(
        (rendered - native_x).abs() > 1e-3,
        "GATE broken: the Transform is not eased ({rendered} vs {native_x})"
    );
}

#[test]
fn law7_query_near_hit_distance_is_finite_for_any_max_distance() {
    let mut app = app();
    let target = spawn_box(&mut app, RigidBody::Static, Vec3::new(10.0, 0.0, 0.0));
    tick(&mut app);
    // From 2.5 m above the box's top face (y = 0.5), straight down.
    let origin = Vec3::new(10.0, 3.0, 0.0);
    let all = Filter::all();
    // 5 m and 1e10 m are controls; from about 1.8e19 m the squared span overflows `f32`.
    for max in [5.0, 1e10, 1e20, 1e30, f32::MAX] {
        let first = cast_ray(&mut app, origin, Dir3::NEG_Y, max, &all)
            .expect("valid ray")
            .expect("a hit");
        let hits = ray_hits(&mut app, origin, Dir3::NEG_Y, max, &all).expect("valid ray");
        let [every] = hits[..] else {
            panic!("max {max}: one hit expected, got {hits:?}");
        };
        for (what, hit) in [("cast_ray", first), ("ray_hits", every)] {
            assert_eq!(hit.entity, target, "{what} max {max}");
            assert_close(
                hit.distance,
                2.5,
                RAY_TOLERANCE,
                &format!("{what} max {max}"),
            );
            assert_close(
                hit.distance,
                origin.y - hit.point.y,
                RAY_TOLERANCE,
                &format!("{what} max {max}: distance to the point"),
            );
        }
    }
}

#[test]
fn law7_query_sensors_are_hit_and_skipped_by_layer() {
    let mut app = app();
    let ground = spawn_box(&mut app, RigidBody::Static, Vec3::ZERO);
    let sensor = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Sensor,
            CollisionLayer(ObjectLayer::MOVING),
            cube(0.5),
            Transform::from_xyz(0.0, 2.0, 0.0),
        ))
        .id();
    tick(&mut app);
    let origin = Vec3::new(0.0, 5.0, 0.0);
    let first = |app: &mut App, filter: &Filter| {
        cast_ray(app, origin, Dir3::NEG_Y, 10.0, filter)
            .expect("valid ray")
            .map(|hit| hit.entity)
    };
    assert_eq!(
        first(&mut app, &Filter::all()),
        Some(sensor),
        "a sensor is hit"
    );
    assert_eq!(
        first(&mut app, &Filter::layers(&[ObjectLayer::NON_MOVING])),
        Some(ground),
        "the sensor's layer filtered out"
    );
    let all: Vec<Entity> = ray_hits(&mut app, origin, Dir3::NEG_Y, 10.0, &Filter::all())
        .expect("valid ray")
        .iter()
        .map(|hit| hit.entity)
        .collect();
    assert!(all.contains(&sensor) && all.contains(&ground), "{all:?}");
}

#[test]
fn law7_query_exclusion_of_another_generation_excludes_nothing() {
    let mut app = app();
    let live = spawn_box(&mut app, RigidBody::Static, Vec3::new(2.0, 0.0, 0.0));
    tick(&mut app);
    body(&mut app, live);
    // The entity the live body's index names after one despawn and respawn: same index, next
    // generation (Bevy does not hand the freed index back on demand, so it is built from bits).
    let other =
        Entity::try_from_bits(live.to_bits() + (1 << 32)).expect("GATE broken: a valid entity");
    assert!(
        other.index() == live.index() && other != live,
        "GATE broken: {other} is not {live}'s index with another generation"
    );
    let filter = Filter::excluding(&[other]);
    let first = cast_ray(&mut app, ORIGIN, Dir3::X, 20.0, &filter)
        .expect("valid ray")
        .map(|hit| hit.entity);
    assert_eq!(
        first,
        Some(live),
        "cast_ray: another generation excludes nothing"
    );
    let hits: Vec<Entity> = ray_hits(&mut app, ORIGIN, Dir3::X, 20.0, &filter)
        .expect("valid ray")
        .iter()
        .map(|hit| hit.entity)
        .collect();
    assert_eq!(
        hits,
        [live],
        "ray_hits: another generation excludes nothing"
    );
    let excluded =
        cast_ray(&mut app, ORIGIN, Dir3::X, 20.0, &Filter::excluding(&[live])).expect("valid ray");
    assert_eq!(excluded, None, "control: the live entity is excluded");
}
