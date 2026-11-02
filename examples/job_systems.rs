//! Job systems, headless: the same pile of 100 cubes runs on the job system named by the first
//! argument, `jolt-pool` (the default), `bevy-compute` or `single-threaded`, and the example prints
//! the step count, the mean cube height and the duration of the last native step.
//!
//! ```text
//! cargo run --example job_systems -- bevy-compute
//! ```
//!
//! Results are bit-identical for every choice; only the threads that run Jolt's jobs differ.
//! `BevyCompute` runs them on Bevy's `ComputeTaskPool`, which `TaskPoolPlugin` (part of
//! `MinimalPlugins` and `DefaultPlugins`) creates, so add those plugins before `JoltPlugin::new`.
//! `DefaultPlugins` enables Bevy's `multi_threaded` feature. A crate that depends on Bevy with
//! `default-features = false` must add `multi_threaded` itself, or `BevyCompute` runs every job on
//! the stepping thread.

use std::error::Error;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::{
    Collider, JobSystemChoice, JoltDiagnostics, JoltPlugin, JoltSettings, PhysicsStep, RigidBody,
};

fn main() -> Result<(), Box<dyn Error>> {
    let name = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "jolt-pool".to_owned());
    let choice = match name.as_str() {
        // Jolt's own pool with `available_parallelism - 1` workers.
        "jolt-pool" => JobSystemChoice::default(),
        "bevy-compute" => JobSystemChoice::BevyCompute,
        "single-threaded" => JobSystemChoice::SingleThreaded,
        other => {
            return Err(format!(
                "unknown job system {other:?}: use jolt-pool, bevy-compute or single-threaded"
            )
            .into());
        }
    };

    let mut app = App::new();
    // `MinimalPlugins` first: `BevyCompute` needs the compute pool that `TaskPoolPlugin` creates.
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default().with_jobs(choice))?)
        // Four fixed ticks (64 Hz) per update, independent of the wall clock.
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(4));

    app.world_mut().spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(20.0, 0.5, 20.0))?,
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));
    let mut cubes = Vec::new();
    for layer in 0..4 {
        for row in 0..5 {
            for column in 0..5 {
                let position = Vec3::new(
                    1.2 * column as f32 - 2.4,
                    1.0 + 1.2 * layer as f32,
                    1.2 * row as f32 - 2.4,
                );
                let cube = app.world_mut().spawn((
                    RigidBody::Dynamic,
                    Collider::cuboid(Vec3::splat(0.5))?,
                    Transform::from_translation(position),
                ));
                cubes.push(cube.id());
            }
        }
    }

    app.update(); // the first update only starts the clock
    for _ in 0..30 {
        app.update(); // 30 updates of 4 ticks: 120 steps
    }

    let heights = cubes
        .iter()
        .map(|&cube| app.world().get::<Transform>(cube).map(|t| t.translation.y))
        .collect::<Option<Vec<f32>>>()
        .ok_or("a cube lost its Transform")?;
    let mean = heights.iter().sum::<f32>() / heights.len() as f32;
    let steps = app.world().resource::<PhysicsStep>().get();
    let last_step = app
        .world()
        .resource::<JoltDiagnostics>()
        .last_step_duration();
    println!("job system: {choice:?}");
    println!("{steps} physics steps, {} cubes", cubes.len());
    println!("mean cube height: {mean:.4} m");
    println!("last step: {last_step:?}");
    Ok(())
}
