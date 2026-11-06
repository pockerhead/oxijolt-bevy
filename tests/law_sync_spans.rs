//! What the pre- and post-step systems tell a tracing subscriber: one span per plugin system of
//! the pre- and post-step windows, one span per `Prepare` phase nested in `oxijolt_bevy_prepare`,
//! and no error for body entities that are gone. One process-wide subscriber records closed span names and `ERROR`
//! events per thread; every app here runs its schedules on the test's own thread.

mod support;

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::{Mutex, OnceLock};
use std::thread::ThreadId;

use bevy::ecs::entity_disabling::Disabled;
use bevy::ecs::schedule::Schedules;
use bevy::ecs::schedule::SingleThreadedExecutor;
use bevy::log::tracing::span::{Attributes, Id};
use bevy::log::tracing::{Event, Level, Subscriber};
use bevy::log::tracing_subscriber::layer::{Context, Layer, SubscriberExt};
use bevy::log::tracing_subscriber::registry::LookupSpan;
use bevy::prelude::*;
use oxijolt_bevy::{
    Collider, DetachIsland, Friction, InlineCompoundBuilds, JoltSettings, RigidBody,
};
use support::{body_of, update};

/// What one thread saw.
#[derive(Default, Clone)]
struct Seen {
    /// Names of the spans closed on the thread.
    closed: BTreeSet<String>,
    /// `ERROR` events with an `oxijolt_bevy` target, as their target and fields.
    errors: Vec<String>,
    /// For each span name opened on the thread, the names of its ancestors.
    ancestors: BTreeMap<String, BTreeSet<String>>,
}

fn seen() -> &'static Mutex<HashMap<ThreadId, Seen>> {
    static SEEN: OnceLock<Mutex<HashMap<ThreadId, Seen>>> = OnceLock::new();
    SEEN.get_or_init(Mutex::default)
}

struct Capture;

impl<S: Subscriber + for<'a> LookupSpan<'a>> Layer<S> for Capture {
    fn on_new_span(&self, _: &Attributes<'_>, id: &Id, ctx: Context<'_, S>) {
        if let Some(span) = ctx.span(id) {
            let thread = std::thread::current().id();
            let mut seen = seen().lock().expect("capture");
            let ancestors = seen
                .entry(thread)
                .or_default()
                .ancestors
                .entry(span.name().to_owned())
                .or_default();
            ancestors.extend(span.scope().skip(1).map(|a| a.name().to_owned()));
        }
    }

    fn on_close(&self, id: Id, ctx: Context<'_, S>) {
        if let Some(span) = ctx.span(&id) {
            let thread = std::thread::current().id();
            let mut seen = seen().lock().expect("capture");
            seen.entry(thread)
                .or_default()
                .closed
                .insert(span.name().to_owned());
        }
    }

    fn on_event(&self, event: &Event<'_>, _: Context<'_, S>) {
        let meta = event.metadata();
        if *meta.level() == Level::ERROR && meta.target().starts_with("oxijolt_bevy") {
            let thread = std::thread::current().id();
            let mut seen = seen().lock().expect("capture");
            seen.entry(thread)
                .or_default()
                .errors
                .push(format!("{}: {:?}", meta.target(), event));
        }
    }
}

/// Installs the process-wide subscriber once; a scoped one misses callsites whose interest other
/// tests of this binary cached first.
fn install_subscriber() {
    static INSTALLED: OnceLock<()> = OnceLock::new();
    INSTALLED.get_or_init(|| {
        let subscriber = bevy::log::tracing_subscriber::registry().with(Capture);
        bevy::log::tracing::subscriber::set_global_default(subscriber)
            .expect("GATE broken: another subscriber is installed");
    });
}

/// Forgets what this thread saw so far.
fn reset() {
    seen()
        .lock()
        .expect("capture")
        .remove(&std::thread::current().id());
}

/// What this thread saw since the last [`reset`].
fn this_thread() -> Seen {
    seen()
        .lock()
        .expect("capture")
        .get(&std::thread::current().id())
        .cloned()
        .unwrap_or_default()
}

/// A plugin app whose every schedule runs on this thread.
fn app() -> App {
    install_subscriber();
    let mut app = support::app(JoltSettings::default());
    for (_, schedule) in app.world_mut().resource_mut::<Schedules>().iter_mut() {
        schedule.set_executor(SingleThreadedExecutor::new());
    }
    app
}

fn cube(app: &mut App, x: f32, extra: impl Bundle) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(Vec3::splat(0.25)).expect("valid cube"),
            Transform::from_xyz(x, 0.0, 0.0),
            extra,
        ))
        .id()
}

#[test]
fn every_pre_and_post_step_system_has_its_span() {
    let mut app = app();
    cube(&mut app, 0.0, ());
    #[cfg(feature = "character")]
    app.world_mut().spawn((
        oxijolt_bevy::CharacterController::default(),
        Collider::capsule(0.5, 0.3).expect("valid capsule"),
        Transform::from_xyz(3.0, 0.0, 0.0),
    ));
    reset();
    update(&mut app, 1, 1);
    let mut names = vec![
        "oxijolt_bevy_sleep_bodies",
        "oxijolt_bevy_sync_properties",
        "oxijolt_bevy_sync_to",
        "oxijolt_bevy_step",
        "oxijolt_bevy_sync_from",
        "oxijolt_bevy_events",
        "oxijolt_bevy_breakables",
    ];
    if cfg!(feature = "character") {
        names.extend([
            "oxijolt_bevy_characters_sync",
            "oxijolt_bevy_characters_update",
            "oxijolt_bevy_characters_ground_velocity",
        ]);
    }
    let closed = this_thread().closed;
    let missing: Vec<&str> = names
        .into_iter()
        .filter(|name| !closed.contains(*name))
        .collect();
    assert_eq!(missing, Vec::<&str>::new(), "closed spans: {closed:?}");
}

#[test]
fn stale_recheck_entries_log_nothing() {
    let mut app = app();
    let with_friction = cube(&mut app, 0.0, Friction(0.7));
    let disabled = cube(&mut app, 2.0, ());
    // Static bodies, so that the two awake cubes, read back on the tick before they go, stay under
    // half of the owned bodies: the stale entries go through the candidates, not the full walk.
    for x in [10.0, 12.0, 14.0, 16.0, 18.0] {
        app.world_mut().spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::splat(0.25)).expect("valid cube"),
            Transform::from_xyz(x, 0.0, 0.0),
        ));
    }
    update(&mut app, 1, 1);
    assert!(
        body_of(&mut app, with_friction).is_some() && body_of(&mut app, disabled).is_some(),
        "GATE broken: bodies not created"
    );
    app.world_mut().entity_mut(disabled).insert(Disabled);
    update(&mut app, 1, 1);

    let world = app.world_mut();
    world.despawn(with_friction);
    world.entity_mut(disabled).remove::<Disabled>();
    world.despawn(disabled);
    reset();
    for _ in 0..3 {
        update(&mut app, 1, 1);
    }
    let seen = this_thread();
    assert!(
        seen.closed.contains("oxijolt_bevy_prepare"),
        "GATE broken: the subscriber saw no plugin span on this thread"
    );
    assert_eq!(seen.errors, Vec::<String>::new());
}

/// With most bodies awake `sync_to_physics` walks every live body, a disabled one too; it reports
/// nothing for it.
#[test]
fn a_full_walk_logs_nothing_for_a_disabled_body() {
    let mut app = app();
    for x in [0.0, 2.0, 4.0] {
        cube(&mut app, x, ());
    }
    let hidden = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::splat(0.25)).expect("valid cube"),
            Transform::from_xyz(10.0, 0.0, 0.0),
        ))
        .id();
    update(&mut app, 1, 1);
    assert!(
        body_of(&mut app, hidden).is_some(),
        "GATE broken: body not created"
    );
    app.world_mut().entity_mut(hidden).insert(Disabled);
    reset();
    for _ in 0..3 {
        update(&mut app, 1, 1);
    }
    let seen = this_thread();
    assert!(
        seen.closed.contains("oxijolt_bevy_sync_to"),
        "GATE broken: the subscriber saw no plugin span on this thread"
    );
    assert_eq!(seen.errors, Vec::<String>::new());
}

/// One `Prepare` that creates a leaf, removes a leaf and commits a detach from an inline static
/// compound opens every phase span, nested under `oxijolt_bevy_prepare`.
#[test]
fn prepare_phases_have_spans() {
    let mut app = app();
    let removed = cube(&mut app, 0.0, ());
    let parent = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Transform::from_xyz(20.0, 0.0, 0.0),
            InlineCompoundBuilds,
        ))
        .id();
    let children: Vec<Entity> = (0..3)
        .map(|i| {
            app.world_mut()
                .spawn((
                    Collider::cuboid(Vec3::splat(0.25)).expect("valid cube"),
                    Transform::from_xyz(0.0, 0.0, i as f32),
                    ChildOf(parent),
                ))
                .id()
        })
        .collect();
    update(&mut app, 1, 1);
    assert!(
        body_of(&mut app, removed).is_some() && body_of(&mut app, parent).is_some(),
        "GATE broken: bodies not created"
    );

    app.world_mut().despawn(removed);
    let created = cube(&mut app, 5.0, ());
    let destination = app.world_mut().spawn_empty().id();
    app.world_mut()
        .commands()
        .entity(destination)
        .queue(DetachIsland {
            children: children[..2].to_vec(),
            motion: RigidBody::Static,
        });
    reset();
    update(&mut app, 1, 1);
    assert!(
        body_of(&mut app, created).is_some() && body_of(&mut app, destination).is_some(),
        "GATE broken: the leaf or the detach did not land in this Prepare"
    );

    let seen = this_thread();
    let names = [
        "oxijolt_bevy_prepare_compounds",
        "oxijolt_bevy_prepare_compounds_scan",
        "oxijolt_bevy_prepare_compounds_validate",
        "oxijolt_bevy_prepare_compounds_request",
        "oxijolt_bevy_prepare_compounds_admit",
        "oxijolt_bevy_prepare_compounds_reconcile",
        "oxijolt_bevy_prepare_ledgers",
        "oxijolt_bevy_prepare_gather",
        "oxijolt_bevy_prepare_records",
        "oxijolt_bevy_prepare_joints_gather",
        "oxijolt_bevy_prepare_native",
        "oxijolt_bevy_prepare_apply",
        "oxijolt_bevy_prepare_compound_outcomes",
        "oxijolt_bevy_prepare_detach_apply",
        "oxijolt_bevy_prepare_outcomes",
        "oxijolt_bevy_prepare_joints_apply",
        "oxijolt_bevy_prepare_messages",
    ];
    let missing: Vec<&str> = names
        .into_iter()
        .filter(|name| !seen.closed.contains(*name))
        .collect();
    assert_eq!(
        missing,
        Vec::<&str>::new(),
        "closed spans: {:?}",
        seen.closed
    );
    for name in [
        "oxijolt_bevy_prepare_detach_apply",
        "oxijolt_bevy_prepare_compounds_scan",
    ] {
        let ancestors = seen.ancestors.get(name);
        assert!(
            ancestors.is_some_and(|a| a.contains("oxijolt_bevy_prepare")),
            "{name} ancestors: {ancestors:?}"
        );
    }
}
