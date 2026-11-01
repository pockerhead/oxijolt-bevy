//! Bodies, headless: a static ground and a few dynamic primitives fall for 64 fixed ticks, then the
//! example maps entities to bodies, despawns one and checks the plugin's ownership records.

use std::error::Error;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::{
    Collider, JoltEntities, JoltPlugin, JoltSettings, PhysicsStep, RigidBody, ownership_report,
};

fn main() -> Result<(), Box<dyn Error>> {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default())?)
        // Eight fixed ticks (64 Hz) per update, independent of the wall clock.
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(8));

    app.world_mut().spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(20.0, 0.5, 20.0))?,
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));
    let bodies = [
        ("sphere", Collider::sphere(0.5)?, -3.0),
        ("cuboid", Collider::cuboid(Vec3::splat(0.5))?, -1.0),
        ("capsule", Collider::capsule(0.5, 0.3)?, 1.0),
        ("cylinder", Collider::cylinder(0.5, 0.4)?, 3.0),
    ]
    .map(|(name, collider, x)| {
        let entity = app
            .world_mut()
            .spawn((
                Name::new(name),
                RigidBody::Dynamic,
                collider,
                Transform::from_xyz(x, 4.0, 0.0),
            ))
            .id();
        (name, entity)
    });

    app.update(); // the first update only starts the clock
    for _ in 0..8 {
        app.update(); // 8 updates of 8 ticks: 64 steps, one second
    }
    let steps = app.world().resource::<PhysicsStep>().get();
    println!("{steps} physics steps");

    for (name, entity) in bodies {
        let y = app
            .world()
            .get::<Transform>(entity)
            .ok_or("no Transform")?
            .translation
            .y;
        println!("{name}: y = {y:.3} m");
    }

    let (_, sphere) = bodies[0];
    let mapped = app
        .world_mut()
        .run_system_once(move |map: JoltEntities| {
            map.body_of(sphere).map(|id| (id, map.entity_of(id)))
        })
        .map_err(|error| error.to_string())?;
    let (sphere_body, back) = mapped.ok_or("the sphere has no body")?;
    println!("sphere -> {sphere_body:?} -> {back:?}");

    // A despawned body stops mapping at once; its native body is removed at the next Prepare.
    app.world_mut().despawn(sphere);
    let after = app
        .world_mut()
        .run_system_once(move |map: JoltEntities| map.entity_of(sphere_body))
        .map_err(|error| error.to_string())?;
    println!("after despawn, before the next tick: entity_of = {after:?}");

    let pending = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    println!(
        "pending removals: {}, settled: {}",
        pending.pending_bodies.len(),
        pending.is_settled()
    );
    app.update();
    let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    println!("after the next tick, settled: {}", report.is_settled());
    Ok(())
}
