//! Shared harness of the property laws: a zero-gravity app with recorded diagnostics, a cube
//! spawner, a three-layer table and a native readback of every property field.

#![allow(
    dead_code,
    reason = "each property law uses a subset of the shared helpers"
)]

use bevy::prelude::*;
use oxijolt::{
    BodyId, BodyRef, BroadPhaseLayer, CollisionLayers, GroupFilterTable, GroupFilterTableBuilder,
    MotionQuality, ObjectLayer, WorldSettings,
};
use oxijolt_bevy::{
    BodyCreationError, BodyCreationFailed, BodyInputError, BodyInputRejected, Collider,
    JoltSettings, JoltWorld, RigidBody,
};

use crate::support::{self, body_of, collect, collected};

/// The half extent of every cube, in meters.
pub const HALF: f32 = 0.5;

/// Object layer 2 of [`three_layers`]: collides with the ground and moving layers.
pub const THIRD: ObjectLayer = ObjectLayer::new(2);

/// Three object layers on two broad-phase layers; every pair collides.
pub fn three_layers() -> CollisionLayers {
    let mut layers = CollisionLayers::new(2);
    let ground = layers.add_object_layer(BroadPhaseLayer::NON_MOVING);
    let moving = layers.add_object_layer(BroadPhaseLayer::MOVING);
    let third = layers.add_object_layer(BroadPhaseLayer::MOVING);
    layers
        .enable_collision(ground, moving)
        .enable_collision(moving, moving)
        .enable_collision(ground, third)
        .enable_collision(moving, third)
        .enable_collision(third, third);
    layers
}

/// A group table of two sub groups that do not collide with each other.
pub fn group_table() -> GroupFilterTable {
    let mut builder = GroupFilterTableBuilder::new(2).expect("two sub groups");
    builder.disable_collision(0, 1).expect("sub groups 0 and 1");
    builder.build()
}

/// A plugin app at 64 Hz with `world` and `layers` that records every `BodyInputRejected` and
/// `BodyCreationFailed`.
pub fn app_with(world: WorldSettings, layers: CollisionLayers) -> App {
    let mut app = support::app(JoltSettings::new(world).with_layers(layers));
    collect::<BodyInputRejected>(&mut app);
    collect::<BodyCreationFailed>(&mut app);
    app
}

/// [`app_with`] without gravity and with [`three_layers`].
pub fn app() -> App {
    app_with(
        WorldSettings::default().gravity(oxijolt::Vec3::ZERO),
        three_layers(),
    )
}

/// A cube of half extent [`HALF`] at `at` with `extra`.
pub fn cube(app: &mut App, motion: RigidBody, at: Vec3, extra: impl Bundle) -> Entity {
    let collider = Collider::cuboid(Vec3::splat(HALF)).expect("valid extents");
    app.world_mut()
        .spawn((motion, collider, Transform::from_translation(at), extra))
        .id()
}

/// The live body of `entity`; a missing one is GATE broken.
pub fn created(app: &mut App, entity: Entity) -> BodyId {
    body_of(app, entity).expect("GATE broken: the body was not created")
}

/// The error of every `BodyInputRejected` so far.
pub fn rejections(app: &App) -> Vec<BodyInputError> {
    collected::<BodyInputRejected>(app)
        .iter()
        .map(|rejected| rejected.error)
        .collect()
}

/// The error of every `BodyCreationFailed` of `entity` so far.
pub fn creation_errors(app: &App, entity: Entity) -> Vec<BodyCreationError> {
    collected::<BodyCreationFailed>(app)
        .iter()
        .filter(|failed| failed.entity == entity)
        .map(|failed| failed.error)
        .collect()
}

/// Runs `read` on the native body `id`.
pub fn read<R>(app: &App, id: BodyId, read: impl FnOnce(&BodyRef<'_>) -> R) -> R {
    let world = app.world().resource::<JoltWorld>();
    let body = world.body(id).expect("GATE broken: the body is not native");
    read(&body)
}

/// Every property field Jolt holds for one body. Floats as bits, so NaN compares by bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Props {
    pub friction: u32,
    pub restitution: u32,
    pub layer: ObjectLayer,
    pub gravity: Option<u32>,
    pub linear_damping: Option<u32>,
    pub angular_damping: Option<u32>,
    pub quality: Option<MotionQuality>,
    pub sensor: bool,
    pub no_group: bool,
    pub mass: Option<u32>,
}

impl Props {
    /// The fields of `body`.
    pub fn of(body: &BodyRef<'_>) -> Self {
        Self {
            friction: body.friction().to_bits(),
            restitution: body.restitution().to_bits(),
            layer: body.object_layer(),
            gravity: body.gravity_factor().map(f32::to_bits),
            linear_damping: body.linear_damping().map(f32::to_bits),
            angular_damping: body.angular_damping().map(f32::to_bits),
            quality: body.motion_quality(),
            sensor: body.is_sensor(),
            no_group: body.collision_group_is(None),
            mass: body.mass().map(f32::to_bits),
        }
    }
}

/// The property fields of the native body `id`.
pub fn props(app: &App, id: BodyId) -> Props {
    let world = app.world().resource::<JoltWorld>();
    Props::of(&world.body(id).expect("GATE broken: the body is not native"))
}

/// Whether the native body `id` is awake.
pub fn awake(app: &App, id: BodyId) -> bool {
    read(app, id, |body| body.is_active())
}

/// The identity of a body as the app sees it: the handle, the `JoltEntities` mapping both ways and
/// the native body count.
pub fn identity(app: &mut App, entity: Entity) -> (Option<BodyId>, Option<Entity>, u32) {
    let id = body_of(app, entity);
    let back = id.and_then(|id| crate::support::entity_of(app, id));
    let count = app.world().resource::<JoltWorld>().body_count();
    (id, back, count)
}
