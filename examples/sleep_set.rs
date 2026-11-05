//! Sleep requests, headless: a pile held awake by a spinning sphere on top is put to sleep with one
//! `SleepBodies` request, stays asleep, and is woken again by a ball dropped on it.

use std::error::Error;

use bevy::ecs::message::{MessageCursor, Messages};
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::{
    AngularVelocity, Collider, Damping, JoltPlugin, JoltSettings, JoltWorld, LinearVelocity,
    PhysicsStep, RigidBody, SleepBodies, SleepOutcome,
};

fn main() -> Result<(), Box<dyn Error>> {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default())?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));

    let ground = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(5.0, 0.5, 5.0))?,
            Transform::from_xyz(0.0, -0.5, 0.0),
        ))
        .id();
    // Three cubes in a row, one on the middle one, and a sphere spinning about +Y on top. Its
    // contact point does not slide, so it never falls asleep and holds the whole island awake.
    let mut pile = Vec::new();
    for at in [
        Vec3::new(-1.0, 0.5, 0.0),
        Vec3::new(0.0, 0.5, 0.0),
        Vec3::new(1.0, 0.5, 0.0),
        Vec3::new(0.0, 1.5, 0.0),
    ] {
        let cube = (
            RigidBody::Dynamic,
            Collider::cuboid(Vec3::splat(0.5))?,
            Transform::from_translation(at),
        );
        pile.push(app.world_mut().spawn(cube).id());
    }
    let spinner = (
        RigidBody::Dynamic,
        Collider::sphere(0.5)?,
        Transform::from_xyz(0.0, 2.5, 0.0),
        AngularVelocity(Vec3::new(0.0, 5.0, 0.0)), // rad/s
        Damping::ZERO,
    );
    pile.push(app.world_mut().spawn(spinner).id());

    let mut outcomes = app
        .world()
        .resource::<Messages<SleepOutcome>>()
        .get_cursor();
    app.update(); // the first update only starts the clock
    run(&mut app, 120);
    report(&app, &mut outcomes, "two seconds in, held awake");

    // A request that names the static ground is refused as a whole: nothing goes to sleep.
    let mut refused = pile.clone();
    refused.push(ground);
    request(&mut app, refused);
    run(&mut app, 1);
    report(&app, &mut outcomes, "request with the ground");

    // The whole island: put to sleep before this tick's step, velocities zeroed.
    request(&mut app, pile.clone());
    run(&mut app, 1);
    report(&app, &mut outcomes, "request for the pile");
    run(&mut app, 120);
    report(&app, &mut outcomes, "two seconds later");

    // A contact with an awake body wakes the island again.
    app.world_mut().spawn((
        RigidBody::Dynamic,
        Collider::sphere(0.25)?,
        Transform::from_xyz(-1.0, 1.3, 0.0),
        LinearVelocity(Vec3::new(0.0, -2.0, 0.0)), // m/s
    ));
    run(&mut app, 5);
    report(&app, &mut outcomes, "a ball dropped on the pile");
    Ok(())
}

fn request(app: &mut App, bodies: Vec<Entity>) {
    app.world_mut().commands().queue(SleepBodies { bodies });
    app.world_mut().flush();
}

/// `ticks` updates of one fixed tick each.
fn run(app: &mut App, ticks: usize) {
    for _ in 0..ticks {
        app.update();
    }
}

fn report(app: &App, outcomes: &mut MessageCursor<SleepOutcome>, label: &str) {
    let world = app.world();
    let step = world.resource::<PhysicsStep>().get();
    let awake = world.resource::<JoltWorld>().active_body_poses().len();
    println!("{label}: step {step}, awake bodies {awake}");
    for outcome in outcomes.read(world.resource::<Messages<SleepOutcome>>()) {
        match &outcome.result {
            Ok(()) => println!(
                "  outcome: {} bodies asleep, {} despawned",
                outcome.bodies.len(),
                outcome.despawned.len()
            ),
            Err(err) => println!("  outcome: {err}"),
        }
    }
}
