//! `kinematic_and_teleport`: a kinematic paddle driven along a per-tick target path through a row
//! of cubes, a `Transform` write on a resting cube, a kinematic `(Transform, Teleport)` and a
//! `Teleport` alone to the pose the plugin last wrote.

use bevy::prelude::*;
use oxijolt_bevy::{
    Collider, JoltEntities, JoltWorld, PhysicsStep, PhysicsSystems, RigidBody, Teleport,
};

use super::{GROUND, cube, row, spawn_ground};
use crate::determinism::record::{Label, Recording, body_by_label, native_pose, transform_pose};
use crate::determinism::{Jobs, Report, Request};

const BOXES: u32 = 6;
const PADDLE: u32 = 10;
const MOVED: u32 = 20;
const SLEEPER: u32 = 30;

const MOVE_TICK: u64 = 60;
const PADDLE_TELEPORT_TICK: u64 = 90;
const SLEEPER_TELEPORT_TICK: u64 = 120;

/// Paddle speed along x, m/s, at 64 Hz.
const SPEED: f32 = 2.0;
/// The lane the paddle teleports to, z in meters.
const SECOND_LANE: f32 = 4.0;

fn path(tick: u64, lane: f32) -> Vec3 {
    Vec3::new(-2.0 + SPEED * tick as f32 / 64.0, 0.5, lane)
}

pub fn install(app: &mut App) {
    let world = app.world_mut();
    spawn_ground(world);
    for i in 0..BOXES {
        world.spawn((
            RigidBody::Dynamic,
            cube(),
            Transform::from_xyz(1.5 * i as f32, 0.5, 0.0),
            Label(1 + i),
        ));
    }
    world.spawn((
        RigidBody::Kinematic,
        Collider::cuboid(Vec3::new(0.25, 0.5, 1.5)).expect("valid paddle"),
        Transform::from_translation(path(0, 0.0)),
        Label(PADDLE),
    ));
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        Transform::from_xyz(-4.0, 0.5, -4.0),
        Label(MOVED),
    ));
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        Transform::from_xyz(4.0, 0.5, -4.0),
        Label(SLEEPER),
    ));
    app.add_systems(FixedUpdate, (drive, marker_probe))
        .add_systems(
            FixedPostUpdate,
            (
                pose_probe
                    .after(PhysicsSystems::SyncToPhysics)
                    .before(PhysicsSystems::Step),
                contact_probe
                    .after(PhysicsSystems::SyncFromPhysics)
                    .before(PhysicsSystems::Events),
            ),
        );
}

/// The scripted inputs; records each written pose as a `written` probe.
fn drive(
    mut commands: Commands,
    mut bodies: Query<(Entity, &Label, &mut Transform)>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let tick = step.get() + 1;
    for (entity, label, mut transform) in &mut bodies {
        match label.0 {
            PADDLE if tick == PADDLE_TELEPORT_TICK => {
                let pose = Transform::from_translation(path(tick, SECOND_LANE));
                recording.probe(tick, PADDLE, "written", transform_pose(&pose));
                commands.entity(entity).insert((pose, Teleport));
            }
            PADDLE => {
                let lane = if tick > PADDLE_TELEPORT_TICK {
                    SECOND_LANE
                } else {
                    0.0
                };
                transform.translation = path(tick, lane);
            }
            MOVED if tick == MOVE_TICK => {
                *transform = Transform::from_xyz(-4.0, 0.5, -6.0);
                recording.probe(tick, MOVED, "written", transform_pose(&transform));
            }
            SLEEPER if tick == SLEEPER_TELEPORT_TICK => {
                recording.probe(tick, SLEEPER, "written", transform_pose(&transform));
                commands.entity(entity).insert(Teleport);
            }
            _ => {}
        }
    }
}

/// Whether the teleported bodies still carry the marker one tick later.
fn marker_probe(
    bodies: Query<(&Label, Has<Teleport>)>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let tick = step.get() + 1;
    for (label, has) in &bodies {
        let probed = (label.0 == PADDLE && tick == PADDLE_TELEPORT_TICK + 1)
            || (label.0 == SLEEPER && tick == SLEEPER_TELEPORT_TICK + 1);
        if probed {
            recording.probe(tick, label.0, "marker", vec![u64::from(has)]);
        }
    }
}

/// The native pose of each written body right after `SyncToPhysics`.
fn pose_probe(
    labelled: Query<(Entity, &Label)>,
    bodies: JoltEntities,
    world: Res<JoltWorld>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let tick = step.get() + 1;
    for (label, at) in [
        (MOVED, MOVE_TICK),
        (PADDLE, PADDLE_TELEPORT_TICK),
        (SLEEPER, SLEEPER_TELEPORT_TICK),
    ] {
        if tick == at
            && let Some(id) = body_by_label(&labelled, &bodies, label)
        {
            recording.probe(tick, label, "native", native_pose(&world, id));
        }
    }
}

/// Records the lowest box label the paddle touched in this tick's step, if any.
fn contact_probe(
    labelled: Query<(Entity, &Label)>,
    bodies: JoltEntities,
    world: Res<JoltWorld>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let Some(paddle) = body_by_label(&labelled, &bodies, PADDLE) else {
        return;
    };
    for label in 1..=BOXES {
        let Some(id) = body_by_label(&labelled, &bodies, label) else {
            continue;
        };
        if matches!(world.were_bodies_in_contact(paddle, id), Ok(true)) {
            recording.meta.contacts.push((step.get(), PADDLE, label));
            return;
        }
    }
}

pub fn expected(_step: u64) -> Vec<u32> {
    let mut labels: Vec<u32> = (1..=BOXES).collect();
    labels.extend([GROUND, PADDLE, MOVED, SLEEPER]);
    labels
}

pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    let reference = row(rows, Jobs::Pool1, 1)?;
    let meta = &reference.meta;
    if meta.contacts.is_empty() {
        return Err("the paddle never touched a box".to_owned());
    }
    for (label, at) in [
        (MOVED, MOVE_TICK),
        (PADDLE, PADDLE_TELEPORT_TICK),
        (SLEEPER, SLEEPER_TELEPORT_TICK),
    ] {
        let written = meta.probe(at, label, "written")?;
        let native = meta.probe(at, label, "native")?;
        if written != native {
            return Err(format!(
                "label {label} at {at}: native pose {native:016x?}, written {written:016x?}"
            ));
        }
    }
    for (label, at) in [
        (PADDLE, PADDLE_TELEPORT_TICK + 1),
        (SLEEPER, SLEEPER_TELEPORT_TICK + 1),
    ] {
        if meta.probe(at, label, "marker")? != [0] {
            return Err(format!("label {label} still has Teleport at {at}"));
        }
    }
    Ok(())
}
