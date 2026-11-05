//! The creation budget, headless: a burst of 200 boxes spawned in one update under
//! `JoltSettings::with_creation_budget(50)` gets its bodies 50 per `Prepare`, in spawn order. After
//! each tick the example prints how many requests still wait
//! (`JoltDiagnostics::deferred_body_creations`), whether the last box waits
//! (`JoltEntities::creation_deferred`) and whether the ownership report is settled: it is on every
//! tick, a waiting request is not native yet and owns nothing.
//!
//! Exits with an error unless the burst drains 50, 50, 50, 50, settled throughout.

use std::error::Error;
use std::num::NonZeroU32;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::{
    Collider, JoltDiagnostics, JoltEntities, JoltPlugin, JoltSettings, RigidBody, ownership_report,
};

const BURST: usize = 200;
const BUDGET: u32 = 50;

fn main() -> Result<(), Box<dyn Error>> {
    let budget = NonZeroU32::new(BUDGET).ok_or("zero budget")?;
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(
            JoltSettings::default().with_creation_budget(budget),
        )?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    app.update(); // starts the clock; no tick

    let cube = Collider::cuboid(Vec3::splat(0.25))?;
    let boxes: Vec<Entity> = (0..BURST)
        .map(|i| {
            let at = Vec3::new((i % 20) as f32, 5.0, (i / 20) as f32);
            app.world_mut()
                .spawn((
                    RigidBody::Dynamic,
                    cube.clone(),
                    Transform::from_translation(at),
                ))
                .id()
        })
        .collect();
    let last = boxes[BURST - 1];

    let mut waiting = Vec::new();
    for tick in 1..=5 {
        app.update();
        let deferred = app
            .world()
            .resource::<JoltDiagnostics>()
            .deferred_body_creations();
        let last_waits = app
            .world_mut()
            .run_system_once(move |bodies: JoltEntities| bodies.creation_deferred(last))
            .map_err(|e| e.to_string())?;
        let settled = ownership_report(app.world_mut())
            .ok_or("no JoltWorld")?
            .is_settled();
        println!(
            "tick {tick}: {deferred} requests wait, last box waits: {last_waits}, settled: {settled}"
        );
        waiting.push((deferred, settled));
    }

    let expected = [(150, true), (100, true), (50, true), (0, true), (0, true)];
    if waiting != expected {
        return Err(format!("drain {waiting:?}, expected {expected:?}").into());
    }
    let created = app
        .world_mut()
        .run_system_once(move |bodies: JoltEntities| {
            boxes
                .iter()
                .filter(|&&e| bodies.body_of(e).is_some())
                .count()
        })
        .map_err(|e| e.to_string())?;
    if created != BURST {
        return Err(format!("{created} bodies, expected {BURST}").into());
    }
    println!("all {BURST} boxes have their bodies");
    Ok(())
}
