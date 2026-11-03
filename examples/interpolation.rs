//! Interpolation, headless: two identical bodies move and spin in zero gravity at 64 physics ticks
//! per second, rendered at 160 frames per second (2.5 frames per tick). The body with
//! `PhysicsInterpolation` shows an eased pose every frame; the other one jumps once per tick. The
//! example prints, per frame, the ticks that ran, the render fraction, both rendered positions and
//! the native position, which is the same for both: interpolation never changes physics.
//! Translation is in metres.

use std::error::Error;
use std::time::Duration;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::WorldSettings;
use oxijolt_bevy::{
    AngularVelocity, Collider, JoltEntities, JoltPlugin, JoltSettings, JoltWorld, LinearVelocity,
    PhysicsInterpolation, PhysicsStep, RigidBody,
};

fn main() -> Result<(), Box<dyn Error>> {
    let settings = JoltSettings::new(WorldSettings::default().gravity(oxijolt::Vec3::ZERO));
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings)?)
        // 64 Hz physics; each update advances the clock by 6.25 ms, 2.5 updates per tick.
        .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_micros(
            6250,
        )));

    let spawn = |app: &mut App, z: f32, interpolated: bool| -> Result<Entity, Box<dyn Error>> {
        let mut entity = app.world_mut().spawn((
            RigidBody::Dynamic,
            Collider::cuboid(Vec3::splat(0.25))?,
            Transform::from_xyz(0.0, 1.0, z),
            LinearVelocity(Vec3::new(2.0, 0.0, 0.0)),
            AngularVelocity(Vec3::new(0.0, 3.0, 0.0)),
        ));
        if interpolated {
            entity.insert(PhysicsInterpolation);
        }
        Ok(entity.id())
    };
    let eased = spawn(&mut app, 0.0, true)?;
    let plain = spawn(&mut app, 2.0, false)?;

    app.update(); // the first update only starts the clock
    println!("frame | steps | fraction | eased x | plain x | native x (both)");
    for frame in 1..=15 {
        app.update();
        let steps = app.world().resource::<PhysicsStep>().get();
        let fraction = app.world().resource::<Time<Fixed>>().overstep_fraction();
        let x = |entity: Entity| {
            app.world()
                .get::<Transform>(entity)
                .map_or(f32::NAN, |transform| transform.translation.x)
        };
        let (eased_x, plain_x) = (x(eased), x(plain));
        let native = app
            .world_mut()
            .run_system_once(move |map: JoltEntities, world: Res<JoltWorld>| {
                let native_x = |entity| {
                    map.body_of(entity)
                        .and_then(|id| world.body(id).ok())
                        .map(|body| body.position().x)
                };
                (native_x(eased), native_x(plain))
            })
            .map_err(|error| error.to_string())?;
        let (Some(native_eased), Some(native_plain)) = native else {
            // bodies are created in the first physics tick
            println!("{frame:5} | {steps:5} | {fraction:8.2} | no body yet");
            continue;
        };
        if native_eased != native_plain {
            return Err("the two bodies diverged natively".into());
        }
        println!(
            "{frame:5} | {steps:5} | {fraction:8.2} | {eased_x:7.4} | {plain_x:7.4} | {native_eased:.4}"
        );
    }
    Ok(())
}
