//! The creation budget and the broad-phase optimize policy through the plugin. Without a budget
//! every leaf candidate is created in one `Prepare` and rejections keep their query order. With a
//! budget of `n`, one `Prepare` creates at most `n` leaf bodies in `(StableId, spawn)` order (never
//! `Entity` order), the rest waits and is visible through `JoltEntities::creation_deferred` and
//! `JoltDiagnostics::deferred_body_creations`, drains `n` per `Prepare` (also under
//! `PhysicsPaused`, not under a paused `Time<Virtual>`), and rejections use no budget. Compound
//! roots and detach outputs are never budgeted; a deferred leaf merged into an inline static root
//! never gets a body. The optimize interval and threshold run as configured, and the
//! `body_profile` debug event reports creation, removal and every `Prepare` that optimized.
//!
//! The inputs that can change while a request waits are in `law_body_budget_lifecycle.rs`.

mod compounds_support;
mod support;

use std::collections::BTreeMap;
use std::num::NonZeroU32;
use std::sync::{Arc, Mutex};

use bevy::ecs::schedule::SingleThreadedExecutor;
use bevy::ecs::system::RunSystemOnce;
use bevy::log::tracing::field::{Field, Visit};
use bevy::log::tracing::{Event, Subscriber};
use bevy::log::tracing_subscriber::layer::{Context, Layer, SubscriberExt};
use bevy::log::tracing_subscriber::registry::LookupSpan;
use bevy::prelude::*;
use oxijolt::{BodyId, WorldSettings};
use oxijolt_bevy::{
    BodyCreationError, BodyCreationFailed, DetachCollider, DetachIsland, InlineCompoundBuilds,
    JoltDiagnostics, JoltEntities, JoltSettings, LinearVelocity, PhysicsPaused, RigidBody,
    StableId,
};

use compounds_support::{collider_below, cube};

fn nz(value: u32) -> NonZeroU32 {
    NonZeroU32::new(value).expect("GATE broken: zero")
}

/// Weightless settings, so nothing moves unless pushed.
fn settings() -> JoltSettings {
    JoltSettings::new(WorldSettings::default().gravity(oxijolt::Vec3::ZERO))
}

fn budgeted(n: u32) -> JoltSettings {
    settings().with_creation_budget(nz(n))
}

/// A law app on `settings`, collecting creation failures.
fn app(settings: JoltSettings) -> App {
    let mut app = support::app(settings);
    support::collect::<BodyCreationFailed>(&mut app);
    app
}

fn tick(app: &mut App) {
    support::update(app, 1, 1);
}

fn diagnostics(app: &App) -> &JoltDiagnostics {
    app.world().resource::<JoltDiagnostics>()
}

fn deferred(app: &mut App, entity: Entity) -> bool {
    app.world_mut()
        .run_system_once(move |bodies: JoltEntities| bodies.creation_deferred(entity))
        .expect("JoltEntities is available")
}

fn failures(app: &App) -> Vec<(Entity, BodyCreationError)> {
    support::collected::<BodyCreationFailed>(app)
        .iter()
        .map(|failure| (failure.entity, failure.error))
        .collect()
}

/// A dynamic unit cube at `(x, 0, z)`, far enough from its neighbours not to touch them.
fn spawn_box(app: &mut App, x: f32, z: f32) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube(0.5),
            Transform::from_xyz(x, 0.0, z),
        ))
        .id()
}

fn spawn_boxes(app: &mut App, n: usize) -> Vec<Entity> {
    (0..n)
        .map(|i| spawn_box(app, 3.0 * i as f32, 0.0))
        .collect()
}

fn bodies(app: &mut App, entities: &[Entity]) -> Vec<Option<BodyId>> {
    entities
        .iter()
        .map(|&entity| support::body_of(app, entity))
        .collect()
}

fn created(app: &mut App, entities: &[Entity]) -> usize {
    bodies(app, entities).iter().flatten().count()
}

#[test]
fn budget_off_creates_every_candidate_in_one_prepare() {
    let mut app = app(settings());
    let boxes = spawn_boxes(&mut app, 50);
    // Rejections in spawn (key) order: missing, child, scale_first, scale_second.
    let missing = spawn_box(&mut app, 0.0, 10.0);
    let parent = app.world_mut().spawn(Transform::IDENTITY).id();
    let child = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube(0.5),
            Transform::from_xyz(3.0, 0.0, 10.0),
            ChildOf(parent),
        ))
        .id();
    let zero = Transform::from_xyz(6.0, 0.0, 10.0).with_scale(Vec3::ZERO);
    let scale_first = app
        .world_mut()
        .spawn((RigidBody::Dynamic, cube(0.5), zero))
        .id();
    let scale_second = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube(0.5),
            zero.with_translation(Vec3::Z * 13.0),
        ))
        .id();
    app.world_mut()
        .entity_mut(missing)
        .remove::<LinearVelocity>();
    // Out of the boxes' table and back: `scale_first` now sits after `scale_second` in that table,
    // so any query visits `scale_second` first (rows of one table keep their order), against
    // their key order. Both are rejected in `attempt`, after the checks that need no shape.
    app.world_mut()
        .entity_mut(scale_first)
        .insert(Name::new("moved"))
        .remove::<Name>();
    let rejected = [missing, child, scale_first, scale_second];

    tick(&mut app);
    assert_eq!(created(&mut app, &boxes), 50, "every box in one Prepare");
    assert_eq!(diagnostics(&app).deferred_body_creations(), 0);
    for &entity in boxes.iter().chain(&rejected) {
        assert!(!deferred(&mut app, entity));
    }
    let seen: Vec<Entity> = failures(&app).iter().map(|&(entity, _)| entity).collect();
    let mut sorted = seen.clone();
    sorted.sort_unstable();
    let mut expected = rejected.to_vec();
    expected.sort_unstable();
    assert_eq!(sorted, expected, "one message per rejection: {seen:?}");
    let at = |entity: Entity| seen.iter().position(|&e| e == entity);
    assert!(
        at(scale_second) < at(scale_first),
        "rejections in query order, not key order: {seen:?}"
    );
    let errors: BTreeMap<Entity, BodyCreationError> = failures(&app).into_iter().collect();
    assert_eq!(errors[&child], BodyCreationError::NotRoot);
    assert!(matches!(
        errors[&missing],
        BodyCreationError::MissingComponents {
            linear_velocity: true,
            ..
        }
    ));
    for entity in [scale_first, scale_second] {
        assert!(
            matches!(errors[&entity], BodyCreationError::InvalidScale { .. }),
            "{:?}",
            errors[&entity]
        );
    }
}

#[test]
fn creation_budget_admits_exactly_n_in_key_order() {
    // n candidates: nothing waits.
    let mut exact = app(budgeted(4));
    let four = spawn_boxes(&mut exact, 4);
    tick(&mut exact);
    assert_eq!(created(&mut exact, &four), 4);
    assert_eq!(diagnostics(&exact).deferred_body_creations(), 0);

    // n + 1: the highest (key, spawn) waits; StableId rows come first.
    let mut over = app(budgeted(4));
    let five = spawn_boxes(&mut over, 5);
    over.world_mut().entity_mut(five[3]).insert(StableId(7));
    over.world_mut().entity_mut(five[4]).insert(StableId(3));
    tick(&mut over);
    let ids = bodies(&mut over, &five);
    assert_eq!(ids[2], None, "the last Spawn key waits: {ids:?}");
    assert!(deferred(&mut over, five[2]));
    assert_eq!(diagnostics(&over).deferred_body_creations(), 1);
    // Native creation order is the admission order: StableId(3), StableId(7), then spawn order.
    let index = |i: usize| ids[i].expect("created").index();
    assert!(index(4) < index(3) && index(3) < index(0) && index(0) < index(1));
    tick(&mut over);
    assert!(support::body_of(&mut over, five[2]).is_some());
    assert_eq!(diagnostics(&over).deferred_body_creations(), 0);
    assert_eq!(failures(&over), []);
}

#[test]
fn creation_budget_order_is_not_entity_order() {
    let mut app = app(budgeted(3));
    // Pre-spawned slots handed out in reverse: label i (spawned i-th) gets slot 5 - i.
    let mut slots: Vec<Entity> = (0..6).map(|_| app.world_mut().spawn_empty().id()).collect();
    slots.sort_unstable();
    let labels: Vec<Entity> = (0..6).map(|i| slots[5 - i]).collect();
    for (i, &entity) in labels.iter().enumerate() {
        app.world_mut().entity_mut(entity).insert((
            RigidBody::Dynamic,
            cube(0.5),
            Transform::from_xyz(3.0 * i as f32, 0.0, 0.0),
        ));
    }
    assert!(
        labels.windows(2).all(|w| w[0] > w[1]),
        "GATE broken: entity order follows spawn order: {labels:?}"
    );
    tick(&mut app);
    let first: Vec<bool> = bodies(&mut app, &labels)
        .iter()
        .map(Option::is_some)
        .collect();
    assert_eq!(first, [true, true, true, false, false, false]);
    tick(&mut app);
    assert_eq!(created(&mut app, &labels), 6);
}

/// Carried and new requests are admitted together by `(StableId, spawn)`, not by age: a newcomer
/// with a `StableId` overtakes a carried `Spawn`-keyed request, a later-spawned newcomer does not.
#[test]
fn newcomers_and_carried_requests_share_key_order() {
    let mut app = app(budgeted(1));
    let first = spawn_box(&mut app, 0.0, 0.0);
    let carried = spawn_box(&mut app, 3.0, 0.0);
    tick(&mut app);
    assert!(support::body_of(&mut app, first).is_some());
    assert!(
        deferred(&mut app, carried),
        "GATE broken: the second box is not carried"
    );

    let keyed = spawn_box(&mut app, 6.0, 0.0);
    app.world_mut().entity_mut(keyed).insert(StableId(1));
    let later = spawn_box(&mut app, 9.0, 0.0);
    let waiting = [keyed, carried, later];
    let created_now = |app: &mut App| -> Vec<bool> {
        bodies(app, &waiting).iter().map(Option::is_some).collect()
    };

    tick(&mut app);
    assert_eq!(
        created_now(&mut app),
        [true, false, false],
        "StableId first"
    );
    assert_eq!(diagnostics(&app).deferred_body_creations(), 2);
    tick(&mut app);
    assert_eq!(
        created_now(&mut app),
        [true, true, false],
        "then spawn order"
    );
    tick(&mut app);
    assert_eq!(created_now(&mut app), [true, true, true]);
    assert_eq!(failures(&app), []);
}

/// Ten boxes under a budget of three: after each `Prepare` the created count, the deferred count
/// and the per-entity flags.
fn assert_drains(app: &mut App, boxes: &[Entity], step: impl Fn(&mut App)) {
    for expected in [3, 6, 9, 10] {
        step(app);
        let ids = bodies(app, boxes);
        assert_eq!(ids.iter().flatten().count(), expected);
        assert_eq!(diagnostics(app).deferred_body_creations(), 10 - expected);
        for (i, &entity) in boxes.iter().enumerate() {
            assert_eq!(deferred(app, entity), ids[i].is_none(), "box {i}");
        }
        // Spawn order, no StableId: always a prefix.
        assert!(ids[..expected].iter().all(Option::is_some));
    }
}

#[test]
fn deferred_creation_drains_n_per_prepare_and_is_visible() {
    let mut app = app(budgeted(3));
    let boxes = spawn_boxes(&mut app, 10);
    assert_drains(&mut app, &boxes, tick);
    assert_eq!(failures(&app), []);
}

#[test]
fn deferred_creation_drains_under_physics_paused() {
    let mut app = app(budgeted(3));
    app.insert_resource(PhysicsPaused(true));
    let boxes = spawn_boxes(&mut app, 10);
    let prepares = diagnostics(&app).prepares();
    assert_drains(&mut app, &boxes, tick);
    assert_eq!(diagnostics(&app).prepares(), prepares + 4);
}

fn set_virtual_paused(app: &mut App, paused: bool) {
    let mut time = app.world_mut().resource_mut::<Time<Virtual>>();
    if paused {
        time.pause();
    } else {
        time.unpause();
    }
}

#[test]
fn virtual_pause_keeps_deferred() {
    let mut app = app(budgeted(3));
    let boxes = spawn_boxes(&mut app, 10);
    tick(&mut app);
    assert_eq!(diagnostics(&app).deferred_body_creations(), 7);
    set_virtual_paused(&mut app, true);
    for _ in 0..5 {
        support::update(&mut app, 1, 0);
        assert_eq!(diagnostics(&app).deferred_body_creations(), 7);
        assert_eq!(created(&mut app, &boxes), 3);
    }
    set_virtual_paused(&mut app, false);
    tick(&mut app);
    assert_eq!(created(&mut app, &boxes), 6);
    assert_eq!(diagnostics(&app).deferred_body_creations(), 4);
}

#[test]
fn rejection_does_not_consume_budget() {
    let mut app = app(budgeted(2));
    // Spawned first, so sorted first: rejected when its shape is scaled, in phase 2.
    let zero = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube(0.5),
            Transform::from_xyz(0.0, 0.0, 10.0).with_scale(Vec3::ZERO),
        ))
        .id();
    let boxes = spawn_boxes(&mut app, 3);
    tick(&mut app);
    assert_eq!(bodies(&mut app, &boxes)[..2].iter().flatten().count(), 2);
    assert!(deferred(&mut app, boxes[2]));
    let seen = failures(&app);
    assert_eq!(seen.len(), 1, "{seen:?}");
    assert!(
        seen[0].0 == zero && matches!(seen[0].1, BodyCreationError::InvalidScale { .. }),
        "{seen:?}"
    );
    assert!(!deferred(&mut app, zero));
}

fn detach(app: &mut App, child: Entity, motion: RigidBody) {
    app.world_mut()
        .commands()
        .entity(child)
        .queue(DetachCollider { motion });
}

/// A static inline root at `(x, 0, 0)` with `n` cube children of half extent 0.2 in a row along z.
fn inline_parent(app: &mut App, x: f32, n: usize) -> (Entity, Vec<Entity>) {
    let world = app.world_mut();
    let parent = world
        .spawn((
            RigidBody::Static,
            Transform::from_xyz(x, 0.0, 0.0),
            InlineCompoundBuilds,
        ))
        .id();
    let children = (0..n)
        .map(|i| {
            world
                .spawn((
                    cube(0.2),
                    Transform::from_xyz(0.0, 0.0, i as f32),
                    ChildOf(parent),
                ))
                .id()
        })
        .collect();
    (parent, children)
}

#[test]
fn creation_budget_skips_compound_roots_and_detaches() {
    let mut app = app(budgeted(1));
    // 64 detaches, an island of two, and one child the parent keeps.
    let (parent, children) = inline_parent(&mut app, -20.0, 67);
    tick(&mut app);
    assert!(support::body_of(&mut app, parent).is_some(), "GATE broken");

    // One flush: a new inline root, 64 detaches, one island and three leaves.
    let (root, members) = inline_parent(&mut app, -40.0, 2);
    for &child in &children[..64] {
        detach(&mut app, child, RigidBody::Dynamic);
    }
    let destination = app.world_mut().spawn_empty().id();
    app.world_mut()
        .commands()
        .entity(destination)
        .queue(DetachIsland {
            children: children[64..66].to_vec(),
            motion: RigidBody::Static,
        });
    let leaves = spawn_boxes(&mut app, 3);
    tick(&mut app);
    assert!(support::body_of(&mut app, root).is_some(), "the root");
    assert_eq!(created(&mut app, &children[..64]), 64, "every detach");
    assert!(
        support::body_of(&mut app, destination).is_some(),
        "the island"
    );
    assert_eq!(created(&mut app, &members), 0, "members have no own body");
    assert_eq!(created(&mut app, &leaves), 1, "one leaf");
    assert_eq!(diagnostics(&app).deferred_body_creations(), 2);
    tick(&mut app);
    assert_eq!(created(&mut app, &leaves), 2);
    tick(&mut app);
    assert_eq!(created(&mut app, &leaves), 3);
    assert_eq!(failures(&app), []);
}

#[test]
fn creation_budget_with_inline_leaf_to_child_has_no_overlap() {
    let mut app = app(budgeted(1));
    let (root, _) = inline_parent(&mut app, -20.0, 1);
    let blockers = spawn_boxes(&mut app, 3);
    let leaf = spawn_box(&mut app, 0.0, 10.0);
    tick(&mut app);
    assert!(support::body_of(&mut app, root).is_some(), "GATE broken");
    assert!(
        deferred(&mut app, leaf),
        "GATE broken: the leaf does not wait"
    );

    // The game's rest merge: the leaf becomes a child of the static root in one flush.
    app.world_mut()
        .entity_mut(leaf)
        .remove::<RigidBody>()
        .insert((ChildOf(root), Transform::from_xyz(0.0, 0.0, 5.0)));
    for _ in 0..6 {
        tick(&mut app);
        assert_eq!(
            support::body_of(&mut app, leaf),
            None,
            "the leaf has a body"
        );
        assert!(!deferred(&mut app, leaf));
    }
    assert_eq!(created(&mut app, &blockers), 3, "GATE broken");
    assert_eq!(
        failures(&app),
        [(leaf, BodyCreationError::RequestInvalidated)]
    );
    assert_eq!(
        collider_below(&mut app, -20.0, 5.0),
        Some(leaf),
        "published"
    );
}

#[test]
fn optimize_interval_runs_through_the_plugin() {
    let mut app = app(settings().with_broad_phase_optimize_interval(nz(2)));
    let mut seen = Vec::new();
    for i in 0..6 {
        app.world_mut().spawn((
            RigidBody::Static,
            cube(0.5),
            Transform::from_xyz(3.0 * i as f32, 0.0, 0.0),
        ));
        tick(&mut app);
        seen.push(diagnostics(&app).broad_phase_optimizations());
    }
    // A static every tick: the first optimizes, then every second one, dirt kept between.
    assert_eq!(seen, [1, 1, 2, 2, 3, 3]);
}

#[test]
fn optimize_threshold_runs_through_the_plugin() {
    let mut app = app(settings().with_broad_phase_optimize_after_bodies(nz(5)));
    let mut x = 0.0;
    let mut burst = |app: &mut App, n: usize| {
        for _ in 0..n {
            spawn_box(app, x, 0.0);
            x += 3.0;
        }
        tick(app);
        diagnostics(app).broad_phase_optimizations()
    };
    assert_eq!(burst(&mut app, 4), 0, "4 dynamic bodies");
    assert_eq!(burst(&mut app, 5), 1, "5 dynamic bodies");
    assert_eq!(burst(&mut app, 0), 1, "nothing");
}

/// Runs `script` (per tick: statics spawned, dynamics spawned) with an optimize interval of 3 and
/// a threshold of 5, and returns whether each tick optimized.
fn optimize_schedule(script: &[(usize, usize)]) -> Vec<bool> {
    let mut app = app(settings()
        .with_broad_phase_optimize_interval(nz(3))
        .with_broad_phase_optimize_after_bodies(nz(5)));
    let mut x = 0.0;
    let mut out = Vec::new();
    for &(statics, dynamics) in script {
        for _ in 0..statics {
            app.world_mut().spawn((
                RigidBody::Static,
                cube(0.5),
                Transform::from_xyz(x, 0.0, 0.0),
            ));
            x += 3.0;
        }
        for _ in 0..dynamics {
            spawn_box(&mut app, x, 0.0);
            x += 3.0;
        }
        let before = diagnostics(&app).broad_phase_optimizations();
        tick(&mut app);
        out.push(diagnostics(&app).broad_phase_optimizations() - before == 1);
    }
    out
}

/// Tick 0 optimizes for a static. Tick 1 adds a static and 5 dynamic bodies before the interval
/// is reached: the threshold optimizes and clears the static dirt, so the quiet ticks after it
/// never optimize.
#[test]
fn threshold_optimize_clears_the_static_dirt() {
    let got = optimize_schedule(&[(1, 0), (1, 5), (0, 0), (0, 0), (0, 0), (0, 0)]);
    assert_eq!(got, [true, true, false, false, false, false]);
}

/// Tick 0 optimizes for a static; tick 3 optimizes by threshold (dynamic bodies only). A static
/// at tick 4 waits the interval counted from tick 3, so it is optimized at tick 6, not at once.
#[test]
fn threshold_optimize_restarts_the_interval() {
    let got = optimize_schedule(&[
        (1, 0),
        (0, 0),
        (0, 0),
        (0, 5),
        (1, 0),
        (0, 0),
        (0, 0),
        (0, 0),
    ]);
    assert_eq!(got, [true, false, false, true, false, false, true, false]);
}

/// The fields of each `body_profile` event seen on one thread.
#[derive(Default)]
struct Captured(Vec<BTreeMap<String, u64>>);

struct Capture {
    thread: std::thread::ThreadId,
    seen: Arc<Mutex<Captured>>,
}

struct Fields(BTreeMap<String, u64>);

impl Visit for Fields {
    fn record_u64(&mut self, field: &Field, value: u64) {
        self.0.insert(field.name().to_owned(), value);
    }

    fn record_i64(&mut self, field: &Field, value: i64) {
        self.0.insert(
            field.name().to_owned(),
            u64::try_from(value).unwrap_or(u64::MAX),
        );
    }

    fn record_bool(&mut self, field: &Field, value: bool) {
        self.0.insert(field.name().to_owned(), u64::from(value));
    }

    fn record_debug(&mut self, _: &Field, _: &dyn std::fmt::Debug) {}
}

impl<S: Subscriber + for<'a> LookupSpan<'a>> Layer<S> for Capture {
    fn on_event(&self, event: &Event<'_>, _: Context<'_, S>) {
        if event.metadata().target() == "oxijolt_bevy::body_profile"
            && std::thread::current().id() == self.thread
        {
            let mut fields = Fields(BTreeMap::new());
            event.record(&mut fields);
            self.seen.lock().expect("capture").0.push(fields.0);
        }
    }
}

#[test]
fn body_profile_event_is_written() {
    let mut app = app(budgeted(2));
    for (_, schedule) in app.world_mut().resource_mut::<Schedules>().iter_mut() {
        schedule.set_executor(SingleThreadedExecutor::new());
    }
    // The process-wide subscriber (a scoped one misses callsites whose interest other tests of
    // this binary cached first); it records only this thread, where every system runs.
    let captured = Arc::new(Mutex::new(Captured::default()));
    let subscriber = bevy::log::tracing_subscriber::registry().with(Capture {
        thread: std::thread::current().id(),
        seen: Arc::clone(&captured),
    });
    bevy::log::tracing::subscriber::set_global_default(subscriber)
        .expect("GATE broken: another test set the global subscriber");

    let boxes = spawn_boxes(&mut app, 3);
    tick(&mut app); // two created, one deferred
    tick(&mut app); // the third created
    assert_eq!(created(&mut app, &boxes), 3, "GATE broken");
    for &entity in &boxes[..2] {
        app.world_mut().despawn(entity);
    }
    tick(&mut app); // two removed
    tick(&mut app); // nothing: no event

    let events = captured.lock().expect("capture").0.clone();
    assert_eq!(events.len(), 3, "{events:?}");
    let counts = [
        "candidates",
        "admitted",
        "deferred",
        "rejected",
        "created",
        "removed",
        "created_native",
        "optimized",
    ];
    let expected: [[u64; 8]; 3] = [
        [3, 2, 1, 0, 2, 0, 2, 0],
        [1, 1, 0, 0, 1, 0, 1, 0],
        [0, 0, 0, 0, 0, 2, 0, 0],
    ];
    for (event, expected) in events.iter().zip(expected) {
        for (field, value) in counts.iter().zip(expected) {
            assert_eq!(event.get(*field), Some(&value), "{field}: {event:?}");
        }
    }
    assert!(
        events[0]["create_ns"] > 0 && events[2]["remove_ns"] > 0,
        "{events:?}"
    );
    assert!(
        events[0]["create_native_ns"] > 0 && events[2]["remove_native_ns"] > 0,
        "{events:?}"
    );
    assert_eq!(events[2]["create_ns"], 0, "no body batch: {events:?}");
    let mut names: Vec<&str> = counts.to_vec();
    names.extend([
        "gather_ns",
        "apply_ns",
        "create_ns",
        "remove_ns",
        "optimize_ns",
        "create_native_ns",
        "remove_native_ns",
        "closure_ns",
        "commit_ns",
    ]);
    names.sort_unstable();
    for event in &events {
        let fields: Vec<&str> = event.keys().map(String::as_str).collect();
        assert_eq!(fields, names, "the event's field list");
        assert!(
            event["create_native_ns"] <= event["create_ns"]
                && event["remove_native_ns"] <= event["remove_ns"],
            "native time inside the outer timer: {event:?}"
        );
    }

    // A `Prepare` whose only static change is a shape commit optimizes and is reported.
    let (parent, _) = inline_parent(&mut app, 20.0, 2);
    tick(&mut app);
    assert!(
        support::body_of(&mut app, parent).is_some(),
        "GATE broken: no root body"
    );
    app.world_mut().spawn((
        cube(0.2),
        Transform::from_xyz(0.0, 0.0, 2.0),
        ChildOf(parent),
    ));
    let rebuilds = diagnostics(&app).compound_rebuilds();
    let mut commit = None;
    for _ in 0..4 {
        let before = captured.lock().expect("capture").0.len();
        tick(&mut app);
        if diagnostics(&app).compound_rebuilds() > rebuilds {
            let captured = captured.lock().expect("capture");
            commit = Some(captured.0[before..].to_vec());
            break;
        }
    }
    let commit = commit.expect("GATE broken: no commit");
    assert_eq!(commit.len(), 1, "one event in the commit tick: {commit:?}");
    let event = &commit[0];
    for (field, value) in [
        ("created", 0),
        ("removed", 0),
        ("optimized", 1),
        ("deferred", 0),
    ] {
        assert_eq!(event.get(field), Some(&value), "{field}: {event:?}");
    }
    assert!(event["commit_ns"] > 0, "{event:?}");
}
