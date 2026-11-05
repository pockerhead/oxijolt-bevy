//! Plugin construction and the world resource, composed the way users compose them.

use std::error::Error;

use bevy::ecs::message::Messages;
use bevy::ecs::schedule::{InternedScheduleLabel, LogLevel, ScheduleBuildSettings, ScheduleLabel};
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{
    BodyError, BroadPhaseLayer, CollisionLayers, ObjectLayer, PhysicsWorld, WorldError,
    WorldSettings,
};
use oxijolt_bevy::{
    BodyCreationError, BodyCreationFailed, Collider, CollisionLayer, JobSystemChoice,
    JoltInitError, JoltPlugin, JoltSettings, JoltWorld, PhysicsStep, RigidBody,
};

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
    for plugin_schedule in [
        First.intern(),
        FixedPostUpdate.intern(),
        RunFixedMainLoop.intern(),
    ] {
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

/// The pre-step systems read the inputs they also write through change filters; their queries
/// must initialize and run without an access conflict (Bevy panics with B0001 otherwise).
#[test]
fn sync_systems_initialize_without_access_conflicts() -> Result<(), JoltInitError> {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default())?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    app.world_mut().spawn((
        RigidBody::Dynamic,
        Collider::cuboid(Vec3::splat(0.5)).expect("valid cube"),
        Transform::default(),
    ));
    app.update();
    app.update();
    assert_eq!(app.world().resource::<PhysicsStep>().get(), 1);
    assert_eq!(app.world().resource::<JoltWorld>().body_count(), 1);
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

/// Three object layers on two broad-phase layers; every pair collides.
fn three_layers() -> CollisionLayers {
    let mut layers = CollisionLayers::new(2);
    let ground = layers.add_object_layer(BroadPhaseLayer::NON_MOVING);
    let moving = layers.add_object_layer(BroadPhaseLayer::MOVING);
    let third = layers.add_object_layer(BroadPhaseLayer::MOVING);
    layers
        .enable_collision(ground, moving)
        .enable_collision(moving, moving)
        .enable_collision(ground, third)
        .enable_collision(moving, third);
    layers
}

#[test]
fn settings_getters_return_what_the_builders_set() -> Result<(), Box<dyn Error>> {
    let default = JoltSettings::default();
    assert_eq!(default.jobs(), JobSystemChoice::default());
    assert_eq!(default.substeps(), 1);
    assert_eq!(default.layers(), &CollisionLayers::default());
    assert_eq!(default.max_breaks_per_step(), u32::MAX);

    let settings = JoltSettings::new(WorldSettings::default().gravity(GRAVITY))
        .with_jobs(JobSystemChoice::SingleThreaded)
        .with_substeps(3)
        .with_layers(three_layers())
        .with_max_breaks_per_step(4);
    assert_eq!(settings.jobs(), JobSystemChoice::SingleThreaded);
    assert_eq!(settings.max_breaks_per_step(), 4);
    assert_eq!(
        JoltSettings::default()
            .with_max_breaks_per_step(0)
            .max_breaks_per_step(),
        0
    );
    assert_eq!(settings.substeps(), 3);
    assert_eq!(settings.layers(), &three_layers());
    assert_eq!(settings.layers().object_layer_count(), 3);
    // The base world settings come back as given: a world built from them has their gravity.
    let world = PhysicsWorld::new(settings.world().clone())?;
    assert_eq!(world.gravity().y.to_bits(), GRAVITY.y.to_bits());

    let pool = settings.with_jobs(JobSystemChoice::JoltPool { workers: 3 });
    assert_eq!(pool.jobs(), JobSystemChoice::JoltPool { workers: 3 });
    Ok(())
}

/// Spawns one dynamic sphere in `layer` and runs one fixed tick; returns the native body count
/// and the creation failures.
fn create_in_layer(
    settings: JoltSettings,
    layer: ObjectLayer,
) -> Result<(u32, Vec<BodyCreationError>), JoltInitError> {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings)?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    app.world_mut().spawn((
        RigidBody::Dynamic,
        Collider::sphere(0.5).expect("a valid sphere"),
        CollisionLayer(layer),
    ));
    app.update(); // the first update only starts the clock
    app.update(); // one fixed tick: the body is created or refused
    assert_eq!(
        app.world().resource::<PhysicsStep>().get(),
        1,
        "GATE broken: one fixed tick expected"
    );
    let messages = app.world().resource::<Messages<BodyCreationFailed>>();
    let failures = messages
        .get_cursor()
        .read(messages)
        .map(|failed| failed.error)
        .collect();
    Ok((app.world().resource::<JoltWorld>().body_count(), failures))
}

#[test]
fn layers_setting_replaces_world_layers() -> Result<(), JoltInitError> {
    let third = ObjectLayer::new(2);
    let world = WorldSettings::default().layers(three_layers());

    // The plugin's default table replaces the world's three-layer table.
    let (count, failures) = create_in_layer(JoltSettings::new(world.clone()), third)?;
    assert_eq!(count, 0);
    assert_eq!(
        failures,
        [BodyCreationError::Native(BodyError::UnknownObjectLayer(
            third
        ))]
    );

    let (count, failures) =
        create_in_layer(JoltSettings::new(world).with_layers(three_layers()), third)?;
    assert_eq!(count, 1);
    assert!(failures.is_empty(), "{failures:?}");
    Ok(())
}

#[test]
fn invalid_layer_tables_give_typed_init_errors() {
    let no_object_layers = CollisionLayers::new(2);

    let mut missing_pair_layer = CollisionLayers::new(1);
    let only = missing_pair_layer.add_object_layer(BroadPhaseLayer::new(0));
    missing_pair_layer.enable_collision(only, ObjectLayer::new(1));

    let mut missing_broad_phase = CollisionLayers::new(1);
    missing_broad_phase.add_object_layer(BroadPhaseLayer::new(1));

    for (name, layers) in [
        ("no object layers", no_object_layers),
        ("pair names a missing layer", missing_pair_layer),
        ("missing broad-phase layer", missing_broad_phase),
    ] {
        let result = JoltPlugin::new(JoltSettings::default().with_layers(layers));
        assert!(
            matches!(
                result,
                Err(JoltInitError::World(WorldError::InvalidLayers(_)))
            ),
            "{name}: {result:?}"
        );
    }
}
