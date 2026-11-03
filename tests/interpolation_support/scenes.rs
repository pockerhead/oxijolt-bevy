//! The scenes and inputs of law 9: body spawning, kinematic drivers and queued `FixedUpdate`
//! writes, and the populations several tests share.

use bevy::prelude::*;
use oxijolt::BodyId;
use oxijolt_bevy::{AngularVelocity, LinearVelocity, PhysicsInterpolation, RigidBody, Teleport};

use super::{
    Pose, STEP_NS, bits, cube, frame, native_pose, rendered_bits, sphere, track, zero_gravity,
};
use crate::support;

pub fn spawn(app: &mut App, motion: RigidBody, at: Transform, extra: impl Bundle) -> Entity {
    app.world_mut().spawn((motion, sphere(), at, extra)).id()
}

pub fn moving(linear: Vec3, angular: Vec3) -> (LinearVelocity, AngularVelocity) {
    (LinearVelocity(linear), AngularVelocity(angular))
}

pub fn set_transform(app: &mut App, entity: Entity, pose: Pose) {
    let mut transform = app
        .world_mut()
        .get_mut::<Transform>(entity)
        .expect("Transform");
    transform.translation = pose.0;
    transform.rotation = pose.1;
}

pub fn body(app: &mut App, entity: Entity) -> BodyId {
    support::body_of(app, entity).expect("GATE broken: no body")
}

/// Whether the render of `entity` differs from its native pose in bits.
pub fn eased_now(app: &mut App, entity: Entity) -> bool {
    rendered_bits(app, entity) != bits(native_pose(app, entity))
}

/// Single-tick frames that leave the clock's overstep at half a timestep.
pub fn settle_half(app: &mut App, frames: u32) {
    let overstep = app.world().resource::<Time<Fixed>>().overstep().as_nanos() as u64;
    let to_half = (STEP_NS / 2 + STEP_NS - overstep % STEP_NS) % STEP_NS;
    frame(app, STEP_NS + to_half);
    for _ in 1..frames {
        frame(app, STEP_NS);
    }
}

/// Kinematic bodies driven toward a target that moves with every tick, in `FixedUpdate`.
#[derive(Resource, Default)]
pub struct Driven {
    pub entities: Vec<Entity>,
    tick: u32,
    pub enabled: bool,
}

fn drive(mut driven: ResMut<Driven>, mut transforms: Query<&mut Transform>) {
    if !driven.enabled {
        return;
    }
    driven.tick += 1;
    let t = driven.tick as f32;
    for (i, &entity) in driven.entities.iter().enumerate() {
        if let Ok(mut transform) = transforms.get_mut(entity) {
            transform.translation = Vec3::new(4.0 + 0.03 * t, 1.0 + 3.0 * i as f32, 0.0);
            transform.rotation = Quat::from_rotation_y(0.05 * t);
        }
    }
}

/// `FixedUpdate` writes queued for the next tick: a pose, with or without `Teleport`.
#[derive(Resource, Default)]
pub struct FixedWrites(pub Vec<(Entity, Option<Pose>, bool)>);

fn apply_fixed_writes(
    mut writes: ResMut<FixedWrites>,
    mut transforms: Query<&mut Transform>,
    mut commands: Commands,
) {
    for (entity, pose, teleport) in writes.0.drain(..) {
        if let (Some(pose), Ok(mut transform)) = (pose, transforms.get_mut(entity)) {
            transform.translation = pose.0;
            transform.rotation = pose.1;
        }
        if teleport {
            commands.entity(entity).insert(Teleport);
        }
    }
}

pub fn install_fixed_inputs(app: &mut App) {
    app.init_resource::<Driven>()
        .init_resource::<FixedWrites>()
        .add_systems(FixedUpdate, (drive, apply_fixed_writes).chain());
}

pub fn queue_fixed_write(app: &mut App, entity: Entity, pose: Option<Pose>, teleport: bool) {
    app.world_mut()
        .resource_mut::<FixedWrites>()
        .0
        .push((entity, pose, teleport));
}

/// The population of the "never reach Jolt" law: a moving and spinning dynamic body, a kinematic
/// body driven by `FixedUpdate` targets, a static body and a moving compound root.
pub fn reference_population(app: &mut App, interpolate: bool) -> Vec<Entity> {
    install_fixed_inputs(app);
    let dynamic = spawn(
        app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.0, 5.0, 0.0),
        moving(Vec3::new(1.0, 0.5, 0.0), Vec3::new(0.5, 2.0, 1.0)),
    );
    let kinematic = spawn(
        app,
        RigidBody::Kinematic,
        Transform::from_xyz(4.0, 1.0, 0.0),
        (),
    );
    let fixed = spawn(
        app,
        RigidBody::Static,
        Transform::from_xyz(-4.0, 0.0, 0.0),
        (),
    );
    let root = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Transform::from_xyz(0.0, -5.0, 0.0),
            moving(Vec3::new(0.5, 0.0, 0.3), Vec3::new(0.0, 1.5, 0.0)),
        ))
        .id();
    for x in [-0.6, 0.6] {
        app.world_mut()
            .spawn((cube(0.25), Transform::from_xyz(x, 0.0, 0.0), ChildOf(root)));
    }
    let mut driven = app.world_mut().resource_mut::<Driven>();
    driven.entities.push(kinematic);
    driven.enabled = true;
    let population = vec![dynamic, kinematic, fixed, root];
    for &entity in &population {
        track(app, entity);
        if interpolate {
            app.world_mut()
                .entity_mut(entity)
                .insert(PhysicsInterpolation);
        }
    }
    population
}

/// A moving and a spinning body, both interpolated and tracked, at a nontrivial blend.
pub fn blending_pair() -> (App, [Entity; 2]) {
    let mut app = super::app(zero_gravity());
    let mover = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(0.0, 0.0, 0.0),
        (
            moving(Vec3::new(2.0, 1.0, 0.0), Vec3::ZERO),
            PhysicsInterpolation,
        ),
    );
    let spinner = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::from_xyz(5.0, 0.0, 0.0),
        (
            moving(Vec3::ZERO, Vec3::new(0.0, 4.0, 0.0)),
            PhysicsInterpolation,
        ),
    );
    track(&mut app, mover);
    track(&mut app, spinner);
    settle_half(&mut app, 4);
    (app, [mover, spinner])
}

/// A moving interpolated body at a frame whose render `E` differs from its native pose `C`.
pub fn eased_body(app: &mut App, at: Vec3) -> Entity {
    let entity = spawn(
        app,
        RigidBody::Dynamic,
        Transform::from_translation(at),
        (
            moving(Vec3::new(2.0, 1.0, 0.0), Vec3::new(0.0, 3.0, 0.0)),
            PhysicsInterpolation,
        ),
    );
    track(app, entity);
    entity
}
