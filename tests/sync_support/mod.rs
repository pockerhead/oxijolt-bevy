//! Shared scenes of the sync laws: cubes resting on a ground or floating, sleep, native probes.

#![allow(dead_code, reason = "each law uses a subset of the shared helpers")]

use bevy::prelude::*;
use oxijolt::{BodyId, RVec3, Real, WorldSettings};
use oxijolt_bevy::{
    BodyInputError, BodyInputRejected, Collider, JoltSettings, PhysicsPaused, RigidBody,
};

use crate::properties_support::three_layers;
use crate::support::{self, body_of, collect, collected, native, update};

/// The half extent of every cube, m; a cube weighs 125 kg at Jolt's default density.
pub const HALF: f32 = 0.25;

/// The mass of one cube, kg.
pub const CUBE_MASS: f32 = 125.0;

pub fn cube() -> Collider {
    Collider::cuboid(Vec3::splat(HALF)).expect("valid cube")
}

pub fn gravity_app() -> App {
    let mut app = support::app(JoltSettings::default());
    collect::<BodyInputRejected>(&mut app);
    app
}

pub fn zero_gravity() -> WorldSettings {
    WorldSettings::default().gravity(oxijolt::Vec3::ZERO)
}

pub fn floating_app(settings: impl FnOnce(JoltSettings) -> JoltSettings) -> App {
    let mut app = support::app(settings(
        JoltSettings::new(zero_gravity()).with_layers(three_layers()),
    ));
    collect::<BodyInputRejected>(&mut app);
    app
}

pub fn ground(app: &mut App) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(40.0, 0.5, 40.0)).expect("valid ground"),
            Transform::from_xyz(0.0, -0.5, 0.0),
        ))
        .id()
}

/// A cube at `at` with `extra`.
pub fn spawn(app: &mut App, motion: RigidBody, at: Vec3, extra: impl Bundle) -> Entity {
    app.world_mut()
        .spawn((motion, cube(), Transform::from_translation(at), extra))
        .id()
}

/// `n` static cubes away from every scene. They keep the awake bodies of a scene under half of
/// the owned bodies, so `sync_to_physics` gathers candidates instead of walking every body.
pub fn ballast(app: &mut App, n: usize) -> Vec<Entity> {
    (0..n)
        .map(|k| {
            let at = Vec3::new(100.0 + 2.0 * k as f32, 50.0, 0.0);
            spawn(app, RigidBody::Static, at, ())
        })
        .collect()
}

/// A dynamic cube resting on the ground at `x`.
pub fn rester(app: &mut App, x: f32, extra: impl Bundle) -> Entity {
    spawn(app, RigidBody::Dynamic, Vec3::new(x, HALF, 0.0), extra)
}

pub fn id(app: &mut App, entity: Entity) -> BodyId {
    body_of(app, entity).expect("GATE broken: the body was not created")
}

pub fn awake(app: &App, id: BodyId) -> bool {
    native(app, id)
        .expect("GATE broken: the body is not native")
        .active
}

/// Ticks until every body of `entities` is asleep in Jolt, then two more ticks, so the readback
/// of the sleep tick is behind; returns their ids.
pub fn sleep(app: &mut App, entities: &[Entity]) -> Vec<BodyId> {
    for _ in 0..600 {
        update(app, 1, 1);
        let ids: Vec<Option<BodyId>> = entities.iter().map(|&e| body_of(app, e)).collect();
        if ids
            .iter()
            .all(|id| id.is_some_and(|id| native(app, id).is_some_and(|state| !state.active)))
        {
            update(app, 1, 1);
            update(app, 1, 1);
            let ids: Vec<BodyId> = ids.into_iter().flatten().collect();
            for &id in &ids {
                assert!(!awake(app, id), "GATE broken: not asleep");
            }
            return ids;
        }
    }
    let awake: Vec<bool> = entities
        .iter()
        .map(|&e| body_of(app, e).is_some_and(|id| native(app, id).is_some_and(|s| s.active)))
        .collect();
    panic!("GATE broken: not asleep: awake {awake:?}");
}

pub fn rejections_of(app: &App, entity: Entity) -> Vec<BodyInputError> {
    collected::<BodyInputRejected>(app)
        .iter()
        .filter(|rejected| rejected.entity == entity)
        .map(|rejected| rejected.error)
        .collect()
}

pub fn transform_mut(app: &mut App, entity: Entity) -> Mut<'_, Transform> {
    app.world_mut()
        .get_mut::<Transform>(entity)
        .expect("GATE broken: no Transform")
}

pub fn position(app: &App, id: BodyId) -> RVec3 {
    native(app, id).expect("GATE broken: not native").position
}

pub fn real(value: f32) -> Real {
    value as Real
}

pub fn paused(app: &mut App, paused: bool) {
    app.insert_resource(PhysicsPaused(paused));
}
