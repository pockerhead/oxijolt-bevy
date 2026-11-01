//! Plugin construction and the world resource, composed the way users compose them.

use std::error::Error;

use bevy::ecs::schedule::{InternedScheduleLabel, LogLevel, ScheduleBuildSettings, ScheduleLabel};
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{PhysicsWorld, WorldError, WorldSettings};
use oxijolt_bevy::{JoltInitError, JoltPlugin, JoltSettings, JoltWorld, PhysicsStep};

/// Exactly representable and finite, so the world accepts it unchanged.
const GRAVITY: oxijolt::Vec3 = oxijolt::Vec3::new(0.5, -7.25, 0.125);

#[test]
fn minimal_app_exposes_configured_world() -> Result<(), Box<dyn Error>> {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::new(
            WorldSettings::default().gravity(GRAVITY),
        ))?);
    for _ in 0..3 {
        app.update();
    }

    let world: &PhysicsWorld = app.world().resource::<JoltWorld>();
    let gravity = world.gravity();
    assert_eq!(gravity.x.to_bits(), GRAVITY.x.to_bits());
    assert_eq!(gravity.y.to_bits(), GRAVITY.y.to_bits());
    assert_eq!(gravity.z.to_bits(), GRAVITY.z.to_bits());
    assert_eq!(world.body_count(), 0);
    Ok(())
}

#[test]
fn invalid_settings_give_typed_error() {
    let result = JoltPlugin::new(JoltSettings::new(WorldSettings::default().max_bodies(0)));
    let Err(error) = result else {
        panic!("max_bodies(0) was accepted");
    };
    let JoltInitError::World(WorldError::InvalidValue(message)) = error else {
        panic!("unexpected error: {error:?}");
    };
    assert!(message.contains("max_bodies"), "message: {message}");

    let source = error.source().expect("JoltInitError::World has a source");
    let inner = source
        .downcast_ref::<WorldError>()
        .expect("the source is the WorldError");
    assert_eq!(*inner, WorldError::InvalidValue(message));
}

#[test]
fn second_build_keeps_world_in_first_app() -> Result<(), JoltInitError> {
    let plugin = JoltPlugin::new(JoltSettings::default())?;

    let mut first = App::new();
    plugin.build(&mut first);
    let mut second = App::new();
    plugin.build(&mut second);

    assert!(first.world().contains_resource::<JoltWorld>());
    assert!(!second.world().contains_resource::<JoltWorld>());
    Ok(())
}

/// The plugin alone, with no user systems, builds every schedule with ambiguity detection at
/// `Error` and keeps running with it through fixed ticks.
#[test]
fn plugin_alone_has_no_schedule_ambiguities() -> Result<(), JoltInitError> {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default())?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(2));
    app.finish();
    app.cleanup();
    app.configure_schedules(ScheduleBuildSettings {
        ambiguity_detection: LogLevel::Error,
        ..default()
    });

    let world = app.world_mut();
    let labels: Vec<InternedScheduleLabel> = world
        .resource::<Schedules>()
        .iter()
        .map(|(_, schedule)| schedule.label())
        .collect();
    for plugin_schedule in [First.intern(), FixedPostUpdate.intern()] {
        assert!(
            labels.contains(&plugin_schedule),
            "GATE broken: schedule {plugin_schedule:?} does not exist"
        );
    }
    let mut errors = Vec::new();
    for label in labels {
        world.schedule_scope(label, |world, schedule| {
            if let Err(error) = schedule.initialize(world) {
                errors.push(format!(
                    "{label:?}: {}",
                    error.to_string(schedule.graph(), world)
                ));
            }
        });
    }
    assert!(errors.is_empty(), "schedule build errors:\n{errors:#?}");

    for _ in 0..3 {
        app.update();
    }
    // The first update advances no time; the next two run two fixed ticks each.
    assert_eq!(app.world().resource::<PhysicsStep>().get(), 4);
    Ok(())
}

#[test]
#[should_panic(expected = "plugin was already added in application")]
fn second_plugin_in_one_app_panics() {
    let first = JoltPlugin::new(JoltSettings::default()).expect("default settings are valid");
    let second = JoltPlugin::new(JoltSettings::default()).expect("default settings are valid");
    App::new()
        .add_plugins(MinimalPlugins)
        .add_plugins(first)
        .add_plugins(second);
}
