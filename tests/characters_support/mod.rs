//! Shared harness of the character laws: an app with the character messages collected, a capsule
//! character with its position at its feet, rounded scenery, and readers of the public outputs.

#![allow(dead_code, reason = "each character law uses a subset of the helpers")]

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use oxijolt::{CharacterId, CollisionLayers, ObjectLayer};
use oxijolt_bevy::{
    CharacterController, CharacterCreationFailed, CharacterInputRejected,
    CharacterLiveChangeUnsupported, CharacterStatus, CharacterVelocity, Collider, JoltEntities,
    JoltPlugin, JoltSettings, RigidBody, ownership_report,
};

use crate::support::{self, collect, collected};

/// The capsule's half height and radius, metres.
pub const HALF_HEIGHT: f32 = 0.5;
pub const RADIUS: f32 = 0.3;
/// The default character padding, metres (Jolt's).
pub const PADDING: f32 = 0.02;

/// A capsule controller whose position is at the bottom of the capsule.
pub fn controller() -> CharacterController {
    CharacterController::default().with_shape_offset(Vec3::new(0.0, HALF_HEIGHT + RADIUS, 0.0))
}

pub fn capsule() -> Collider {
    Collider::capsule(HALF_HEIGHT, RADIUS).expect("valid capsule")
}

/// An app built the way users build it, with every character message collected.
pub fn app(settings: JoltSettings) -> App {
    let mut app = support::app(settings);
    collect::<CharacterCreationFailed>(&mut app);
    collect::<CharacterInputRejected>(&mut app);
    collect::<CharacterLiveChangeUnsupported>(&mut app);
    app
}

/// [`app`] with a ground slab whose top is at y = 0.
pub fn scene(settings: JoltSettings) -> (App, Entity) {
    let mut app = app(settings);
    let ground = slab(
        &mut app,
        Vec3::new(0.0, -0.5, 0.0),
        Vec3::new(30.0, 0.5, 30.0),
    );
    (app, ground)
}

/// A static box (Jolt's default convex radius rounds its edges) of `half` extents at `center`.
pub fn slab(app: &mut App, center: Vec3, half: Vec3) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(half).expect("valid box"),
            Transform::from_translation(center),
        ))
        .id()
}

/// A static ramp rising along +x at `angle` radians, its top surface through the origin of
/// `foot` at its lower end; `length` along the slope, `width` along z.
pub fn ramp(app: &mut App, foot: Vec3, angle: f32, length: f32) -> Entity {
    let half = Vec3::new(length / 2.0, 0.25, 3.0);
    let rotation = Quat::from_rotation_z(angle);
    // The top face centre is at foot + rotation * (length / 2, 0, 0); the box centre is half a
    // thickness below it along the rotated up.
    let top_center = foot + rotation * Vec3::new(length / 2.0, 0.0, 0.0);
    let center = top_center - rotation * Vec3::new(0.0, half.y, 0.0);
    app.world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(half).expect("valid box"),
            Transform::from_translation(center).with_rotation(rotation),
        ))
        .id()
}

/// Spawns a character with its feet at `at`, plus `extra`.
pub fn spawn_character(app: &mut App, at: Vec3, extra: impl Bundle) -> Entity {
    app.world_mut()
        .spawn((
            controller(),
            capsule(),
            Transform::from_translation(at),
            extra,
        ))
        .id()
}

pub fn status(app: &App, entity: Entity) -> CharacterStatus {
    app.world()
        .get::<CharacterStatus>(entity)
        .expect("GATE broken: the character has no status")
        .clone()
}

pub fn position(app: &App, entity: Entity) -> Vec3 {
    app.world()
        .get::<Transform>(entity)
        .expect("GATE broken: no Transform")
        .translation
}

pub fn set_velocity(app: &mut App, entity: Entity, velocity: Vec3) {
    app.world_mut()
        .get_mut::<CharacterVelocity>(entity)
        .expect("GATE broken: no CharacterVelocity")
        .0 = velocity;
}

pub fn character_of(app: &mut App, entity: Entity) -> Option<CharacterId> {
    app.world_mut()
        .run_system_once(move |entities: JoltEntities| entities.character_of(entity))
        .expect("JoltEntities is available")
}

pub fn rejections(app: &App) -> Vec<CharacterInputRejected> {
    collected::<CharacterInputRejected>(app).to_vec()
}

pub fn changes(app: &App) -> Vec<CharacterLiveChangeUnsupported> {
    collected::<CharacterLiveChangeUnsupported>(app).to_vec()
}

pub fn consistent(app: &mut App) -> bool {
    ownership_report(app.world_mut())
        .expect("GATE broken: no JoltWorld")
        .is_consistent()
}

/// A layer table with four object layers in their own broad-phase layers: ground, a wall the
/// character passes, a wall that blocks it, and debris; every pair collides.
pub struct Layers {
    pub table: CollisionLayers,
    pub ground: ObjectLayer,
    pub pass: ObjectLayer,
    pub block: ObjectLayer,
    pub debris: ObjectLayer,
}

pub fn layers() -> Layers {
    let mut table = CollisionLayers::new(2);
    let ground = table.add_object_layer(oxijolt::BroadPhaseLayer::new(0));
    let pass = table.add_object_layer(oxijolt::BroadPhaseLayer::new(0));
    let block = table.add_object_layer(oxijolt::BroadPhaseLayer::new(0));
    let debris = table.add_object_layer(oxijolt::BroadPhaseLayer::new(1));
    let all = [ground, pass, block, debris];
    for a in all {
        for b in all {
            table.enable_collision(a, b);
        }
    }
    Layers {
        table,
        ground,
        pass,
        block,
        debris,
    }
}

/// The plugin builds with the given settings (sanity for law files that build their own).
pub fn plugin_builds(settings: JoltSettings) -> bool {
    JoltPlugin::new(settings).is_ok()
}

/// A scripted walker: each fixed tick its velocity is `horizontal` plus a vertical part that
/// follows Jolt's character sample: the ground's vertical velocity when standing (`OnGround`),
/// the last vertical velocity otherwise, plus `gravity * dt`.
#[derive(Component, Clone, Copy, Debug)]
pub struct Walk {
    pub horizontal: Vec3,
    pub gravity: f32,
}

impl Walk {
    pub fn new(horizontal: Vec3) -> Self {
        Self {
            horizontal,
            gravity: -9.81,
        }
    }
}

fn walk(mut walkers: Query<(&Walk, &CharacterStatus, &mut CharacterVelocity)>) {
    for (walk, status, mut velocity) in &mut walkers {
        let vertical = if status.ground_state() == oxijolt::GroundState::OnGround {
            status.ground_velocity().y
        } else {
            velocity.0.y
        };
        velocity.0 = walk.horizontal + Vec3::Y * (vertical + walk.gravity * support::DT);
    }
}

/// Installs the [`Walk`] controller in `FixedUpdate`.
pub fn install_walk(app: &mut App) {
    app.add_systems(FixedUpdate, walk);
}
