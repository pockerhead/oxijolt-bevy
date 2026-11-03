//! Shared harness of law 9: frames of exact durations, an independent oracle that records the
//! native pose of every tracked body after each tick and keeps its own `(prev, curr)` history,
//! probes of native poses inside the physics sets, and `Transform` change counters.

#![allow(dead_code, reason = "each law-9 test uses a subset of the helpers")]

use std::collections::BTreeMap;
use std::time::Duration;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{BodyId, RVec3, WorldSettings};
use oxijolt_bevy::{
    Collider, JoltEntities, JoltSettings, JoltWorld, PhysicsPaused, PhysicsStep, PhysicsSystems,
};

use crate::support;

pub mod scenes;

/// The 64 Hz timestep in nanoseconds, exact.
pub const STEP_NS: u64 = 15_625_000;

/// A translation and a rotation.
pub type Pose = (Vec3, Quat);

/// The bits of a [`Pose`].
pub type PoseBits = ([u32; 3], [u32; 4]);

pub fn bits((translation, rotation): Pose) -> PoseBits {
    (
        translation.to_array().map(f32::to_bits),
        rotation.to_array().map(f32::to_bits),
    )
}

/// `num / den` timesteps in nanoseconds, rounded down.
pub fn steps(num: u64, den: u64) -> u64 {
    STEP_NS * num / den
}

pub fn zero_gravity() -> JoltSettings {
    JoltSettings::new(WorldSettings::default().gravity(oxijolt::Vec3::ZERO))
}

pub fn sphere() -> Collider {
    Collider::sphere(0.5).expect("valid radius")
}

pub fn cube(half: f32) -> Collider {
    Collider::cuboid(Vec3::splat(half)).expect("valid half extent")
}

/// The law-9 app on `plugins`: the oracle, the probes and the change counter installed.
pub fn app_from(plugins: impl PluginGroup, settings: JoltSettings) -> App {
    let mut app = support::app_from(plugins, settings);
    app.init_resource::<Oracle>()
        .init_resource::<Probes>()
        .init_resource::<Changes>()
        .add_systems(
            FixedPostUpdate,
            (
                probe_after_prepare
                    .after(PhysicsSystems::Prepare)
                    .before(PhysicsSystems::SyncToPhysics),
                probe_after_sync_to
                    .after(PhysicsSystems::SyncToPhysics)
                    .before(PhysicsSystems::Step),
                observe.after(PhysicsSystems::SyncFromPhysics),
            ),
        )
        .add_systems(Last, count_changes);
    app
}

/// [`app_from`] on `MinimalPlugins`.
pub fn app(settings: JoltSettings) -> App {
    app_from(MinimalPlugins, settings)
}

/// One update that advances real time by `ns`; asserts the number of ticks Bevy's fixed clock
/// must run at its current timestep and returns it.
pub fn frame(app: &mut App, ns: u64) -> u64 {
    assert!(ns <= 250_000_000, "GATE broken: frame above max_delta");
    let paused = app.world().resource::<Time<Virtual>>().is_paused();
    let fixed = app.world().resource::<Time<Fixed>>();
    let (overstep, timestep) = (
        fixed.overstep().as_nanos() as u64,
        fixed.timestep().as_nanos() as u64,
    );
    let expected = if paused {
        0
    } else {
        (overstep + ns) / timestep
    };
    app.insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_nanos(ns)));
    let before = support::ticks(app);
    app.update();
    let ran = support::ticks(app) - before;
    assert_eq!(ran, expected, "GATE broken: ticks of a frame of {ns} ns");
    ran
}

/// A duration script mixing zero-tick, one-tick and multi-tick frames at several fractions.
pub fn mixed_script() -> Vec<u64> {
    vec![
        steps(1, 3),
        steps(1, 3),
        steps(1, 3),
        steps(1, 2),
        0,
        steps(7, 4),
        0,
        steps(1, 2),
        steps(5, 2),
        steps(1, 8),
        steps(3, 1),
        steps(1, 3),
    ]
}

pub fn set_physics_paused(app: &mut App, paused: bool) {
    app.world_mut().resource_mut::<PhysicsPaused>().0 = paused;
}

pub fn set_virtual_paused(app: &mut App, paused: bool) {
    let mut time = app.world_mut().resource_mut::<Time<Virtual>>();
    if paused {
        time.pause();
    } else {
        time.unpause();
    }
}

/// The fraction of a timestep Bevy's fixed clock holds over.
pub fn alpha(app: &App) -> f32 {
    app.world().resource::<Time<Fixed>>().overstep_fraction()
}

pub fn physics_step(app: &App) -> u64 {
    app.world().resource::<PhysicsStep>().get()
}

/// The pose the `Transform` of `entity` holds now.
pub fn rendered(app: &App, entity: Entity) -> Pose {
    let transform = app.world().get::<Transform>(entity).expect("Transform");
    (transform.translation, transform.rotation)
}

pub fn rendered_bits(app: &App, entity: Entity) -> PoseBits {
    bits(rendered(app, entity))
}

/// A native position rounded to the `f32` a `Transform` holds.
#[allow(
    clippy::unnecessary_cast,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
pub fn narrow(position: RVec3) -> Vec3 {
    Vec3::new(position.x as f32, position.y as f32, position.z as f32)
}

pub fn narrow_rotation(rotation: oxijolt::Quat) -> Quat {
    Quat::from_xyzw(rotation.x, rotation.y, rotation.z, rotation.w)
}

/// The native pose of the body of `entity`, through the `JoltWorld` hatch.
pub fn native_pose(app: &mut App, entity: Entity) -> Pose {
    let id = support::body_of(app, entity).expect("GATE broken: no body");
    let state = support::native(app, id).expect("GATE broken: the body is not native");
    (narrow(state.position), narrow_rotation(state.rotation))
}

/// The oracle's blend: `prev + (curr - prev) * alpha` and the shortest-path slerp.
pub fn blend(prev: Pose, curr: Pose, alpha: f32) -> Pose {
    (
        prev.0 + (curr.0 - prev.0) * alpha,
        prev.1.slerp(curr.1, alpha),
    )
}

/// Asserts that two poses agree to rounding (translation per axis, rotation per component up to
/// the quaternion sign).
pub fn assert_near(actual: Pose, expected: Pose, what: &str) {
    let scale = expected.0.abs().max_element().max(1.0);
    let translation = (actual.0 - expected.0).abs().max_element();
    assert!(
        translation <= 1e-5 * scale,
        "{what}: translation {} vs {} (error {translation})",
        actual.0,
        expected.0
    );
    let aligned = if actual.1.dot(expected.1) < 0.0 {
        -actual.1
    } else {
        actual.1
    };
    let rotation = (Vec4::from(aligned) - Vec4::from(expected.1))
        .abs()
        .max_element();
    assert!(
        rotation <= 1e-5,
        "{what}: rotation {:?} vs {:?} (error {rotation})",
        actual.1,
        expected.1
    );
}

/// The native record of one body after one tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NativeBits {
    pub position: [u64; 3],
    pub rotation: [u32; 4],
    pub linear: [u32; 3],
    pub angular: [u32; 3],
    pub active: bool,
}

/// The oracle's history of one entity.
#[derive(Clone, Copy, Debug, Default)]
pub struct Track {
    pub body: Option<BodyId>,
    pub prev: Pose,
    pub curr: Pose,
    reset: bool,
}

/// One tick of one tracked entity: whether the tick stepped, its native pose and activity.
#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub executed: bool,
    pub pose: Pose,
    pub active: bool,
}

/// The independent oracle: native poses per tick of the tracked entities, and its own history.
#[derive(Resource, Default)]
pub struct Oracle {
    tracked: Vec<Entity>,
    last_step: u64,
    pub tracks: BTreeMap<Entity, Track>,
    pub log: Vec<(Entity, Option<NativeBits>)>,
    pub samples: BTreeMap<Entity, Vec<Sample>>,
}

#[allow(
    clippy::useless_conversion,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
fn wide_bits(position: RVec3) -> [u64; 3] {
    [position.x, position.y, position.z].map(|v| f64::from(v).to_bits())
}

fn observe(
    jolt: Res<JoltWorld>,
    step: Res<PhysicsStep>,
    bodies: JoltEntities,
    mut oracle: ResMut<Oracle>,
) {
    let executed = step.get() != oracle.last_step;
    oracle.last_step = step.get();
    let tracked = oracle.tracked.clone();
    for entity in tracked {
        let native = bodies.body_of(entity).and_then(|id| {
            let body = jolt.body(id).ok()?;
            let (position, rotation) = (body.position(), body.rotation());
            let (linear, angular) = (body.linear_velocity(), body.angular_velocity());
            let record = NativeBits {
                position: wide_bits(position),
                rotation: [rotation.x, rotation.y, rotation.z, rotation.w].map(f32::to_bits),
                linear: [linear.x, linear.y, linear.z].map(f32::to_bits),
                angular: [angular.x, angular.y, angular.z].map(f32::to_bits),
                active: body.is_active(),
            };
            Some((id, record, (narrow(position), narrow_rotation(rotation))))
        });
        oracle
            .log
            .push((entity, native.map(|(_, record, _)| record)));
        let track = oracle.tracks.entry(entity).or_default();
        let Some((id, record, pose)) = native else {
            track.body = None;
            continue;
        };
        if track.body != Some(id) || track.reset {
            *track = Track {
                body: Some(id),
                prev: pose,
                curr: pose,
                reset: false,
            };
        } else if executed {
            track.prev = track.curr;
            track.curr = pose;
        }
        oracle.samples.entry(entity).or_default().push(Sample {
            executed,
            pose,
            active: record.active,
        });
    }
}

/// Asserts two per-tick native logs are equal, naming the first record that differs.
pub fn assert_same_log(on: &Oracle, off: &Oracle, what: &str) {
    let first = on.log.iter().zip(&off.log).position(|(a, b)| a != b);
    if let Some(i) = first {
        panic!(
            "{what}: record {i} differs: {:?} vs {:?}",
            on.log[i], off.log[i]
        );
    }
    assert_eq!(on.log.len(), off.log.len(), "{what}: record counts differ");
    assert!(!on.log.is_empty(), "GATE broken: no native records");
}

/// Makes the oracle record `entity` from the next tick on.
pub fn track(app: &mut App, entity: Entity) {
    app.world_mut()
        .resource_mut::<Oracle>()
        .tracked
        .push(entity);
}

/// Tells the oracle that a pose write to `entity` is accepted in the next tick: its history
/// restarts there.
pub fn expect_reset(app: &mut App, entity: Entity) {
    app.world_mut()
        .resource_mut::<Oracle>()
        .tracks
        .entry(entity)
        .or_default()
        .reset = true;
}

pub fn oracle(app: &App) -> &Oracle {
    app.world().resource::<Oracle>()
}

/// The oracle's expected render of `entity` at the clock's current fraction.
pub fn expected(app: &App, entity: Entity) -> Pose {
    let track = oracle(app).tracks[&entity];
    assert!(track.body.is_some(), "GATE broken: the oracle has no body");
    blend(track.prev, track.curr, alpha(app))
}

/// Asserts the render of `entity` equals the oracle's.
pub fn assert_render(app: &App, entity: Entity, what: &str) {
    assert_near(rendered(app, entity), expected(app, entity), what);
}

/// Native poses read right after `Prepare` and right after `SyncToPhysics`, per tick.
#[derive(Resource, Default)]
pub struct Probes {
    pub after_prepare: BTreeMap<Entity, PoseBits>,
    pub after_sync_to: BTreeMap<Entity, PoseBits>,
}

fn native_bits_of(jolt: &JoltWorld, bodies: &JoltEntities, entity: Entity) -> Option<PoseBits> {
    let body = jolt.body(bodies.body_of(entity)?).ok()?;
    Some(bits((
        narrow(body.position()),
        narrow_rotation(body.rotation()),
    )))
}

fn probe_after_prepare(
    jolt: Res<JoltWorld>,
    bodies: JoltEntities,
    oracle: Res<Oracle>,
    mut probes: ResMut<Probes>,
) {
    for &entity in &oracle.tracked {
        if let Some(pose) = native_bits_of(&jolt, &bodies, entity) {
            probes.after_prepare.insert(entity, pose);
        }
    }
}

fn probe_after_sync_to(
    jolt: Res<JoltWorld>,
    bodies: JoltEntities,
    oracle: Res<Oracle>,
    mut probes: ResMut<Probes>,
) {
    for &entity in &oracle.tracked {
        if let Some(pose) = native_bits_of(&jolt, &bodies, entity) {
            probes.after_sync_to.insert(entity, pose);
        }
    }
}

pub fn probes(app: &App) -> &Probes {
    app.world().resource::<Probes>()
}

pub fn clear_probes(app: &mut App) {
    let mut probes = app.world_mut().resource_mut::<Probes>();
    probes.after_prepare.clear();
    probes.after_sync_to.clear();
}

/// Frames in which each entity's `Transform` changed, counted in `Last`.
#[derive(Resource, Default)]
pub struct Changes(pub BTreeMap<Entity, u64>);

fn count_changes(changed: Query<Entity, Changed<Transform>>, mut changes: ResMut<Changes>) {
    for entity in &changed {
        *changes.0.entry(entity).or_default() += 1;
    }
}

pub fn changes(app: &App, entity: Entity) -> u64 {
    app.world()
        .resource::<Changes>()
        .0
        .get(&entity)
        .copied()
        .unwrap_or(0)
}

pub fn clear_changes(app: &mut App) {
    app.world_mut().resource_mut::<Changes>().0.clear();
}
