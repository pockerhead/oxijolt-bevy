//! Compound colliders and detach, headless.
//!
//! - A static building is one body: its blocks are `Collider` children (`ChildOf`) of a
//!   `RigidBody::Static` root, one compound shape built off the main thread. The root has
//!   `FixedChildPoses`, so while nothing changes `Prepare` examines none of its blocks.
//! - A ball dropped on the roof reports `CollisionStart` with `collider1`/`collider2` naming the
//!   block it hit, not only the building.
//! - `DetachCollider` turns one block into its own dynamic body at the block's world pose;
//!   `DetachIsland` turns three blocks into one new compound body.
//! - A weld (a `FixedJoint`) to the building blocks every shape change: the detach is refused with
//!   `DetachError::UsedByConstraint` naming the weld. The caller removes its weld, detaches, and
//!   adds a weld again; the plugin never removes or recreates joints itself.
//! - Detach from a moving body is refused with `DetachError::MovingParent`.
//!
//! Exits with an error unless every step behaves as described.

use std::error::Error;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::oxijolt::{FixedConstraintSettings, RVec3, Real, Vec3 as JoltVec3};
use oxijolt_bevy::{
    Collider, CollisionEventsEnabled, CollisionStart, DetachCollider, DetachError, DetachFailed,
    DetachIsland, FixedChildPoses, FixedJoint, JoltDiagnostics, JoltPlugin, JoltSettings,
    PhysicsSystems, RigidBody,
};

/// Half extent of a block, m.
const HALF: f32 = 0.25;
const COLUMNS: usize = 4;
const FLOORS: usize = 6;

/// Every `CollisionStart` and `DetachFailed` seen.
#[derive(Resource, Default)]
struct Seen {
    starts: Vec<CollisionStart>,
    refusals: Vec<DetachFailed>,
}

fn collect(
    mut starts: MessageReader<CollisionStart>,
    mut refusals: MessageReader<DetachFailed>,
    mut seen: ResMut<Seen>,
) {
    seen.starts.extend(starts.read().cloned());
    for refusal in refusals.read() {
        println!("detach of {} refused: {}", refusal.target, refusal.error);
        seen.refusals.push(refusal.clone());
    }
}

fn run(app: &mut App, updates: usize) {
    for _ in 0..updates {
        app.update();
    }
}

fn weld(building: Entity, sign: Entity, x: f32) -> FixedJoint {
    let settings = FixedConstraintSettings::new(
        RVec3::new(x as Real, 2.0, 0.0),
        JoltVec3::new(1.0, 0.0, 0.0),
        JoltVec3::new(0.0, 1.0, 0.0),
    );
    FixedJoint::new(building, sign, settings)
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default())?)
        .insert_resource(Time::<Fixed>::from_hz(64.0))
        // Four fixed ticks (64 Hz) per update, independent of the wall clock.
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(4))
        .init_resource::<Seen>()
        .add_systems(FixedPostUpdate, collect.after(PhysicsSystems::Breakables));

    let block = Collider::cuboid(Vec3::splat(HALF))?;
    let world = app.world_mut();
    world.spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(20.0, 0.5, 20.0))?,
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));
    let building = world
        .spawn((
            RigidBody::Static,
            FixedChildPoses,
            Transform::from_xyz(0.0, 0.0, 0.0),
        ))
        .id();
    let mut blocks = Vec::new();
    for floor in 0..FLOORS {
        for column in 0..COLUMNS {
            let at = Vec3::new(
                (column as f32 - 1.5) * 2.0 * HALF,
                HALF + floor as f32 * 2.0 * HALF,
                0.0,
            );
            let block = world
                .spawn((
                    block.clone(),
                    Transform::from_translation(at),
                    ChildOf(building),
                ))
                .id();
            blocks.push(block);
        }
    }
    let roof = FLOORS as f32 * 2.0 * HALF;
    let ball = world
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.2)?,
            Transform::from_xyz(-0.25, roof + 1.0, 0.0),
            CollisionEventsEnabled,
        ))
        .id();

    app.update(); // the first update only starts the clock
    run(&mut app, 10);
    let scanned = app
        .world()
        .resource::<JoltDiagnostics>()
        .compound_children_scanned();
    if scanned != 0 {
        return Err(format!("Prepare examined {scanned} blocks of an unchanged building").into());
    }
    let hit = app
        .world()
        .resource::<Seen>()
        .starts
        .iter()
        .find(|start| start.entity1 == ball || start.entity2 == ball)
        .map(|start| [start.collider1, start.collider2])
        .ok_or("the ball never hit the building")?;
    let block_hit = hit
        .into_iter()
        .find(|collider| blocks.contains(collider))
        .ok_or("the CollisionStart names no block")?;
    println!("the ball hit block {block_hit} of building {building}");

    // One block falls out of the top floor, three blocks below it leave as one piece.
    let top = blocks[(FLOORS - 1) * COLUMNS];
    let island: Vec<Entity> = blocks[(FLOORS - 2) * COLUMNS + 1..(FLOORS - 1) * COLUMNS].to_vec();
    let piece = app.world_mut().spawn_empty().id();
    let before = app
        .world()
        .resource::<JoltDiagnostics>()
        .compound_rebuilds();
    let mut commands = app.world_mut().commands();
    commands.entity(top).queue(DetachCollider {
        motion: RigidBody::Dynamic,
    });
    commands.entity(piece).queue(DetachIsland {
        children: island.clone(),
        motion: RigidBody::Dynamic,
    });
    run(&mut app, 2);
    if app.world().get::<RigidBody>(top) != Some(&RigidBody::Dynamic)
        || app.world().get::<ChildOf>(top).is_some()
    {
        return Err("the top block did not become a body".into());
    }
    for &child in &island {
        if app.world().get::<ChildOf>(child).map(ChildOf::parent) != Some(piece) {
            return Err("an island block is not a child of the new piece".into());
        }
    }
    // Both commands ran as one batch: the building published its remainder once.
    let published = app
        .world()
        .resource::<JoltDiagnostics>()
        .compound_rebuilds()
        - before;
    if published != 1 {
        return Err(format!("expected one publication for both detaches, got {published}").into());
    }
    println!(
        "detached block {top} and a piece {piece} of {} blocks in one batch",
        island.len()
    );

    // A sign welded to the building: the weld blocks the next detach.
    let sign = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(Vec3::splat(0.2))?,
            Transform::from_xyz(1.5, 2.0, 0.0),
        ))
        .id();
    let welded = app.world_mut().spawn(weld(building, sign, 1.5)).id();
    run(&mut app, 1);
    let next = blocks[(FLOORS - 1) * COLUMNS + 1];
    app.world_mut()
        .commands()
        .entity(next)
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    run(&mut app, 1);
    let blockers = match app.world().resource::<Seen>().refusals.last() {
        Some(DetachFailed {
            error: DetachError::UsedByConstraint(blockers),
            ..
        }) => blockers.clone(),
        other => return Err(format!("expected a refusal by the weld, got {other:?}").into()),
    };
    if blockers.iter().map(|b| b.joint).collect::<Vec<_>>() != [Some(welded)] {
        return Err(format!("the refusal names {blockers:?}, not the weld").into());
    }

    // The caller's flow: remove its weld, detach, add a weld again.
    app.world_mut().despawn(welded);
    app.world_mut()
        .commands()
        .entity(next)
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    run(&mut app, 2);
    if app.world().get::<ChildOf>(next).is_some() {
        return Err("the detach after removing the weld did not run".into());
    }
    let second_sign = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(Vec3::splat(0.2))?,
            Transform::from_xyz(-1.5, 2.0, 0.0),
        ))
        .id();
    app.world_mut().spawn(weld(building, second_sign, -1.5));
    run(&mut app, 1);
    println!("weld removed, block {next} detached, weld added again");

    // A moving compound refuses detach until oxijolt exposes the centre of mass.
    let crate_body = app
        .world_mut()
        .spawn((RigidBody::Dynamic, Transform::from_xyz(5.0, 1.0, 0.0)))
        .id();
    let lid = app
        .world_mut()
        .spawn((
            block.clone(),
            Transform::from_xyz(0.0, HALF, 0.0),
            ChildOf(crate_body),
        ))
        .id();
    app.world_mut().spawn((
        block,
        Transform::from_xyz(0.0, -HALF, 0.0),
        ChildOf(crate_body),
    ));
    run(&mut app, 1);
    app.world_mut()
        .commands()
        .entity(lid)
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    run(&mut app, 1);
    match app.world().resource::<Seen>().refusals.last() {
        Some(DetachFailed {
            error: DetachError::MovingParent(RigidBody::Dynamic),
            ..
        }) => {}
        other => return Err(format!("expected a moving-parent refusal, got {other:?}").into()),
    }
    let rebuilds = app
        .world()
        .resource::<JoltDiagnostics>()
        .compound_rebuilds();
    println!("{rebuilds} geometry publications in total");
    if rebuilds != 2 {
        return Err(format!("expected 2 publications, got {rebuilds}").into());
    }
    Ok(())
}
