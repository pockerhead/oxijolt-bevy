//! Controls, headless: both pauses, a teleport, a kinematic target, a persistent force and an
//! impulse that waits through a pause.

use std::error::Error;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::{
    Collider, ExternalForce, ExternalImpulse, JoltPlugin, JoltSettings, JoltWorld, LinearVelocity,
    PhysicsPaused, PhysicsStep, RigidBody, Teleport,
};

fn main() -> Result<(), Box<dyn Error>> {
    let mut app = App::new();
    // No gravity, so every motion below comes from a control.
    let settings = JoltSettings::new(
        oxijolt_bevy::oxijolt::WorldSettings::default().gravity(oxijolt_bevy::oxijolt::Vec3::ZERO),
    );
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings)?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(4));

    let pushed = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5)?,
            Transform::from_xyz(0.0, 0.0, 0.0),
            ExternalForce(Vec3::new(1000.0, 0.0, 0.0)), // N, applied once per executed step
        ))
        .id();
    let kicked = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5)?,
            Transform::from_xyz(0.0, 5.0, 0.0),
            ExternalImpulse::default(),
        ))
        .id();
    let platform = app
        .world_mut()
        .spawn((
            RigidBody::Kinematic,
            Collider::cuboid(Vec3::new(1.0, 0.1, 1.0))?,
            Transform::from_xyz(0.0, -5.0, 0.0),
        ))
        .id();

    app.update(); // the first update only starts the clock
    app.update(); // four steps: the bodies exist, the force has pushed once per step
    report(&app, "after 4 steps", pushed, kicked, platform)?;

    // PhysicsPaused: the fixed clock runs, the simulation does not. The impulse is kept.
    app.insert_resource(PhysicsPaused(true));
    app.world_mut()
        .entity_mut(kicked)
        .insert(ExternalImpulse(Vec3::new(0.0, 500.0, 0.0))); // N·s
    app.update();
    report(&app, "PhysicsPaused", pushed, kicked, platform)?;

    // A teleport still reaches Jolt while paused.
    app.world_mut()
        .entity_mut(pushed)
        .insert((Transform::from_xyz(-10.0, 0.0, 0.0), Teleport));
    app.update();
    report(&app, "teleport while paused", pushed, kicked, platform)?;
    app.insert_resource(PhysicsPaused(false));

    // A paused Time<Virtual> runs no fixed tick at all.
    app.world_mut().resource_mut::<Time<Virtual>>().pause();
    app.update();
    report(&app, "Time<Virtual> paused", pushed, kicked, platform)?;
    app.world_mut().resource_mut::<Time<Virtual>>().unpause();

    // The kinematic platform is driven toward its Transform; its velocity is an output. One step
    // per update from here, so the platform's velocity is visible while it moves.
    app.insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    app.world_mut()
        .entity_mut(platform)
        .insert(Transform::from_xyz(2.0, -5.0, 0.0));
    app.update(); // the impulse is applied in this step, then zeroed
    report(&app, "resumed, one step", pushed, kicked, platform)?;
    app.update(); // the platform reached its target and stops
    report(&app, "one more step", pushed, kicked, platform)?;
    Ok(())
}

fn report(
    app: &App,
    label: &str,
    pushed: Entity,
    kicked: Entity,
    platform: Entity,
) -> Result<(), Box<dyn Error>> {
    let world = app.world();
    let step = world.resource::<PhysicsStep>().get();
    let x = world
        .get::<Transform>(pushed)
        .ok_or("no Transform")?
        .translation
        .x;
    let kick = world.get::<ExternalImpulse>(kicked).ok_or("no impulse")?.0;
    let up = world
        .get::<LinearVelocity>(kicked)
        .ok_or("no velocity")?
        .0
        .y;
    let platform_x = world
        .get::<Transform>(platform)
        .ok_or("no Transform")?
        .translation
        .x;
    let platform_v = world
        .get::<LinearVelocity>(platform)
        .ok_or("no velocity")?
        .0
        .x;
    let bodies = world.resource::<JoltWorld>().body_count();
    println!(
        "{label}: step {step}, bodies {bodies}, pushed x = {x:.4} m, kicked impulse = {kick}, \
         kicked vy = {up:.3} m/s, platform x = {platform_x:.3} m, vx = {platform_v:.3} m/s"
    );
    Ok(())
}
