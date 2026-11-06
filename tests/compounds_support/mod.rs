//! Shared helpers of the law-8 tests: an app with a chosen compound build latency, compound
//! spawning, ray probes of the native geometry and the collider lookup.

#![allow(dead_code, reason = "each law-8 file uses a subset of the helpers")]

pub mod continuous;
pub mod moving;

use std::num::NonZeroU32;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use oxijolt::{BodyId, QueryFilter, RVec3, RayCast, Real, SubShapeId, WorldSettings};
use oxijolt_bevy::{
    BodyCreationFailed, BodyInputRejected, Collider, CompoundRebuildFailed, DetachFailed,
    JoltDiagnostics, JoltEntities, JoltSettings, JoltWorld, PhysicsStep, RigidBody,
};

use crate::support;

/// The settings of a law-8 app: no gravity unless asked, the given build latency.
pub fn settings(latency: u32, gravity: bool) -> JoltSettings {
    let world = if gravity {
        WorldSettings::default()
    } else {
        WorldSettings::default().gravity(oxijolt::Vec3::ZERO)
    };
    JoltSettings::new(world)
        .with_compound_latency(NonZeroU32::new(latency).expect("GATE broken: zero latency"))
}

/// The settings of a law-8 app on `world` with the given build latency and collision steps.
pub fn settings_with_world(world: WorldSettings, latency: u32, substeps: u32) -> JoltSettings {
    JoltSettings::new(world)
        .with_compound_latency(NonZeroU32::new(latency).expect("GATE broken: zero latency"))
        .with_substeps(substeps)
}

/// A law-8 app collecting the compound and creation messages.
pub fn app(latency: u32, gravity: bool) -> App {
    app_from_settings(settings(latency, gravity))
}

/// [`app`] with `substeps` collision steps per tick.
pub fn app_with(latency: u32, gravity: bool, substeps: u32) -> App {
    app_from_settings(settings(latency, gravity).with_substeps(substeps))
}

/// A law-8 app on `settings`, collecting the compound and creation messages.
pub fn app_from_settings(settings: JoltSettings) -> App {
    let mut app = support::app(settings);
    support::collect::<DetachFailed>(&mut app);
    support::collect::<CompoundRebuildFailed>(&mut app);
    support::collect::<BodyCreationFailed>(&mut app);
    support::collect::<BodyInputRejected>(&mut app);
    app
}

/// One update that must run exactly one tick.
pub fn tick(app: &mut App) {
    support::update(app, 1, 1);
}

/// `n` single-tick updates.
pub fn ticks(app: &mut App, n: u32) {
    for _ in 0..n {
        tick(app);
    }
}

/// The physics steps run so far.
pub fn step(app: &App) -> u64 {
    app.world().resource::<PhysicsStep>().get()
}

pub fn diagnostics(app: &App) -> &JoltDiagnostics {
    app.world().resource::<JoltDiagnostics>()
}

/// Committed geometry publications so far.
pub fn rebuilds(app: &App) -> u64 {
    diagnostics(app).compound_rebuilds()
}

/// A cube collider of half extent `half`.
pub fn cube(half: f32) -> Collider {
    Collider::cuboid(Vec3::splat(half)).expect("valid cube")
}

/// Spawns a root of motion type `motion` at `root` and one child per `(collider, local)`.
pub fn spawn_compound(
    app: &mut App,
    motion: RigidBody,
    root: Transform,
    children: Vec<(Collider, Transform)>,
) -> (Entity, Vec<Entity>) {
    let world = app.world_mut();
    let parent = world.spawn((motion, root)).id();
    let spawned = children
        .into_iter()
        .map(|(collider, local)| world.spawn((collider, local, ChildOf(parent))).id())
        .collect();
    (parent, spawned)
}

/// Ticks until `entity` has a live body, at most `limit` ticks.
pub fn until_body(app: &mut App, entity: Entity, limit: u32) -> BodyId {
    for _ in 0..limit {
        if let Some(id) = support::body_of(app, entity) {
            return id;
        }
        tick(app);
    }
    support::body_of(app, entity).expect("GATE broken: the body never appeared")
}

/// What a ray hit: the body's entity, the collider entity its sub-shape leads to, the compound
/// child index and the distance from the origin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub body: BodyId,
    pub entity: Option<Entity>,
    pub collider: Option<Entity>,
    pub index: Option<u32>,
    pub distance: f32,
}

/// The collider entity `sub_shape` of the live body `id` leads to.
pub fn collider_of(app: &mut App, id: BodyId, sub_shape: SubShapeId) -> Option<Entity> {
    app.world_mut()
        .run_system_once(move |bodies: JoltEntities| bodies.collider_of(id, sub_shape))
        .expect("JoltEntities is available")
}

/// The closest hit of a ray from `origin` along `direction` (its length is the ray's length).
pub fn ray(app: &mut App, origin: [f64; 3], direction: Vec3) -> Option<Hit> {
    let cast = RayCast::new(
        RVec3::new(origin[0] as Real, origin[1] as Real, origin[2] as Real),
        oxijolt::Vec3::new(direction.x, direction.y, direction.z),
    );
    let hit = app
        .world()
        .resource::<JoltWorld>()
        .cast_ray(&cast, &QueryFilter::new())
        .expect("GATE broken: the probe ray is valid")?;
    let entity = support::entity_of(app, hit.body);
    let collider = collider_of(app, hit.body, hit.sub_shape_id);
    Some(Hit {
        body: hit.body,
        entity,
        collider,
        index: hit.compound_child.map(|child| child.index),
        distance: hit.distance,
    })
}

/// The collider a vertical ray from 10 m above `(x, z)` hits first.
pub fn collider_below(app: &mut App, x: f64, z: f64) -> Option<Entity> {
    ray(app, [x, 10.0, z], Vec3::new(0.0, -20.0, 0.0)).and_then(|hit| hit.collider)
}

/// The surface along `direction` (unit axis) of the body at `centre`: the distance from `centre`
/// to the first hit of a ray cast from 10 m outside back toward `centre`.
pub fn extent(app: &mut App, centre: [f64; 3], axis: Vec3) -> Option<f64> {
    let origin = [0, 1, 2].map(|i| centre[i] + 10.0 * f64::from(axis[i]));
    ray(app, origin, -axis * 20.0).map(|hit| 10.0 - f64::from(hit.distance))
}

/// The number of bodies in the native world.
pub fn body_count(app: &App) -> u32 {
    app.world().resource::<JoltWorld>().body_count()
}

/// Rotates `v` by the unit quaternion `q`, in `f64`, by the rotation matrix of `q`.
pub fn rotate(q: Quat, v: [f64; 3]) -> [f64; 3] {
    let [x, y, z, w] = [q.x, q.y, q.z, q.w].map(f64::from);
    let m = [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ],
        [
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ],
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ];
    [0, 1, 2].map(|i| m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2])
}

/// `parent * local` applied to the point `p` of the local frame, in `f64`.
pub fn world_point(parent: &Transform, local: [f64; 3]) -> [f64; 3] {
    let t = parent.translation;
    let r = rotate(parent.rotation, local);
    [
        f64::from(t.x) + r[0],
        f64::from(t.y) + r[1],
        f64::from(t.z) + r[2],
    ]
}

/// The distance between two points, in `f64`.
pub fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}

/// A native position as `f64`.
#[allow(
    clippy::useless_conversion,
    reason = "`Real` is already `f64` with double-precision"
)]
pub fn point(p: RVec3) -> [f64; 3] {
    [p.x, p.y, p.z].map(f64::from)
}
