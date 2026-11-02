//! Law 7 with layers and properties through the `App`: declared layer pairs filter contacts, a live
//! layer or group change ends a contact on the same body, a static layer change wakes what rests on
//! it, a `Sensor` contact has no estimate and survives sleep, restitution ends and restarts a
//! contact, and a live sensor toggle keeps every Start paired with one End.

#[allow(
    dead_code,
    reason = "this law uses a subset of the shared law-7 helpers"
)]
mod events_support;
mod support;

use bevy::prelude::*;
use events_support::*;
use oxijolt::{BroadPhaseLayer, CollisionLayers, GroupFilterTableBuilder, ObjectLayer};
use oxijolt_bevy::{
    CollisionGroup, CollisionLayer, CollisionStart, ImpactEstimate, JoltSettings, Restitution,
    RigidBody, Sensor,
};
use support::{body_of, update};

/// The ghost layer of [`layers`]: no pair names it.
const GHOST: ObjectLayer = ObjectLayer::new(2);

/// Ground (object layer 0 on the non-moving broad phase), moving (1) and ghost (2, moving broad
/// phase); only ground–moving and moving–moving collide.
fn layers() -> CollisionLayers {
    let mut layers = CollisionLayers::new(2);
    let ground = layers.add_object_layer(BroadPhaseLayer::NON_MOVING);
    let moving = layers.add_object_layer(BroadPhaseLayer::MOVING);
    let ghost = layers.add_object_layer(BroadPhaseLayer::MOVING);
    assert_eq!(
        (ground, moving, ghost),
        (ObjectLayer::NON_MOVING, ObjectLayer::MOVING, GHOST)
    );
    layers
        .enable_collision(ground, moving)
        .enable_collision(moving, moving);
    layers
}

fn settings(substeps: u32) -> JoltSettings {
    JoltSettings::default()
        .with_layers(layers())
        .with_substeps(substeps)
}

/// A ground and a ball (`ball_extra` added) dropped from 1 m above it; the ball is opted in.
fn drop_ball(substeps: u32, ball_extra: impl Bundle) -> (App, Entity, Entity) {
    let mut app = app(settings(substeps));
    let floor = ground(&mut app, false);
    let ball = ball(&mut app, Vec3::new(0.0, 1.5, 0.0), true);
    app.world_mut().entity_mut(ball).insert(ball_extra);
    update(&mut app, 1, 1);
    created(&mut app, floor);
    created(&mut app, ball);
    (app, floor, ball)
}

/// [`drop_ball`] run until the ball rests, then four ticks; one Start.
fn landed_ball(substeps: u32) -> (App, Entity, Entity) {
    let (mut app, floor, ball) = drop_ball(substeps, ());
    let id = created(&mut app, ball);
    land(&mut app, id);
    ticks(&mut app, 4);
    assert_eq!(
        starts_of(&app, ball).len(),
        1,
        "GATE broken: no landing Start"
    );
    (app, floor, ball)
}

/// Ticks long enough for a ball free of the ground to fall 2 m below it (about 45 ticks).
fn fall(app: &mut App) {
    ticks(app, 96);
}

/// Witness, checked after a verdict: the ball is below the ground.
fn assert_fell_through(app: &mut App, ball: Entity) {
    let id = created(app, ball);
    let y = height(app, id);
    assert!(y < -2.0, "witness: the ball did not fall through: y = {y}");
}

#[test]
fn law7_undeclared_pair_never_contacts() {
    let (mut app, floor, ball) = drop_ball(1, CollisionLayer(GHOST));
    app.world_mut()
        .entity_mut(floor)
        .insert(oxijolt_bevy::CollisionEventsEnabled);
    fall(&mut app);
    let (starts, ends) = (starts_of(&app, ball), ends_of(&app, ball));
    assert!(starts.is_empty() && ends.is_empty(), "{starts:?} {ends:?}");
    let (ball_id, floor_id) = (created(&mut app, ball), created(&mut app, floor));
    assert_eq!(raw_counts(&app, ball_id, floor_id), (0, 0));
    assert_fell_through(&mut app, ball);
    // Control after the verdict: the same drop in the moving layer lands with one Start.
    drop(landed_ball(1));
}

#[test]
fn law7_live_layer_change_ends_the_contact_and_keeps_the_body() {
    let (mut app, floor, ball) = landed_ball(1);
    let id = created(&mut app, ball);
    app.world_mut()
        .entity_mut(ball)
        .insert(CollisionLayer(GHOST));
    fall(&mut app);
    let ends = ends_of(&app, ball);
    assert_eq!(ends.len(), 1, "one End: {ends:?}");
    assert!(names_end(&ends[0].message, floor));
    assert_eq!(starts_of(&app, ball).len(), 1, "no new Start");
    assert_eq!(body_of(&mut app, ball), Some(id), "same body");
    let floor_id = created(&mut app, floor);
    assert_eq!(
        raw_counts(&app, id, floor_id).1,
        1,
        "witness: one native Removed"
    );
    assert_fell_through(&mut app, ball);
}

fn static_layer_change_wakes(substeps: u32) {
    let (mut app, floor, ball) = landed_ball(substeps);
    let id = created(&mut app, ball);
    let floor_id = created(&mut app, floor);
    sleep(&mut app, id);
    assert!(!active(&app, id), "GATE broken: the ball is awake");

    app.world_mut()
        .entity_mut(floor)
        .insert(CollisionLayer(GHOST));
    update(&mut app, 1, 1);
    assert!(
        active(&app, id),
        "substeps {substeps}: the resting ball stays asleep"
    );
    fall(&mut app);
    assert_eq!(ends_of(&app, ball).len(), 1, "substeps {substeps}");
    assert_eq!(body_of(&mut app, floor), Some(floor_id));
    assert_fell_through(&mut app, ball);
}

#[test]
fn law7_static_layer_change_wakes_the_bodies_resting_on_it() {
    static_layer_change_wakes(1);
    static_layer_change_wakes(4);
}

#[test]
fn law7_live_group_change_filters_the_contact() {
    let mut builder = GroupFilterTableBuilder::new(2).expect("two sub groups");
    builder.disable_collision(0, 1).expect("sub groups");
    let table = builder.build();
    let group = |sub| oxijolt::CollisionGroup::new(&table, 1, sub).expect("group");

    let (mut app, floor, ball) = drop_ball(1, ());
    app.world_mut()
        .entity_mut(floor)
        .insert(CollisionGroup(group(0)));
    let id = created(&mut app, ball);
    land(&mut app, id);
    ticks(&mut app, 4);
    assert_eq!(starts_of(&app, ball).len(), 1, "GATE broken: no landing");

    app.world_mut()
        .entity_mut(ball)
        .insert(CollisionGroup(group(1)));
    fall(&mut app);
    assert_eq!(ends_of(&app, ball).len(), 1);
    assert_eq!(starts_of(&app, ball).len(), 1);
    assert_eq!(body_of(&mut app, ball), Some(id));
    assert_fell_through(&mut app, ball);
}

fn sensor_contact_survives_sleep(substeps: u32) {
    let (mut app, _floor, ball) = landed_ball(substeps);
    let id = created(&mut app, ball);
    let collider = oxijolt_bevy::Collider::cuboid(Vec3::ONE).expect("extents");
    let field = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            collider,
            Transform::from_xyz(0.0, 0.5, 0.0),
            Sensor,
        ))
        .id();
    update(&mut app, 1, 1);
    let of_field = |app: &App| -> Vec<Seen<CollisionStart>> {
        starts_of(app, ball)
            .into_iter()
            .filter(|seen| names_start(&seen.message, field))
            .collect()
    };
    let starts = of_field(&app);
    assert_eq!(starts.len(), 1, "substeps {substeps}: one sensor Start");
    assert_eq!(starts[0].message.impact, ImpactEstimate::Sensor);

    sleep(&mut app, id);
    ticks(&mut app, 2);
    let ends = ends_of(&app, ball);
    assert!(
        ends.is_empty(),
        "substeps {substeps}: ended by sleep: {ends:?}"
    );
    // Woken by a push, the contact goes on; moved away, it ends once.
    app.world_mut()
        .get_mut::<oxijolt_bevy::LinearVelocity>(ball)
        .expect("velocity")
        .0 = Vec3::X * 0.1;
    ticks(&mut app, 2);
    assert_eq!(
        of_field(&app).len(),
        1,
        "substeps {substeps}: a new Start on wake"
    );
    set_translation(&mut app, ball, Vec3::new(10.0, 10.0, 0.0));
    ticks(&mut app, 2);
    let ends = ends_of(&app, ball);
    assert_eq!(
        ends.iter()
            .filter(|seen| names_end(&seen.message, field))
            .count(),
        1,
        "substeps {substeps}: {ends:?}"
    );
    // Witness: the field is natively a sensor.
    let field_id = created(&mut app, field);
    let world = app.world().resource::<oxijolt_bevy::JoltWorld>();
    assert!(world.body(field_id).expect("field").is_sensor());
}

#[test]
fn law7_sensor_component_contact_has_no_estimate_and_survives_sleep() {
    sensor_contact_survives_sleep(1);
    sensor_contact_survives_sleep(4);
}

/// Starts and Ends of the ball with the floor so far.
fn floor_counts(app: &App, ball: Entity, floor: Entity) -> (usize, usize) {
    let starts = starts_of(app, ball);
    let ends = ends_of(app, ball);
    (
        starts
            .iter()
            .filter(|s| names_start(&s.message, floor))
            .count(),
        ends.iter().filter(|e| names_end(&e.message, floor)).count(),
    )
}

#[test]
fn law7_restitution_bounce_ends_and_restarts_the_contact() {
    let (mut app, floor, ball) = drop_ball(1, Restitution(0.8));
    ticks(&mut app, 128);
    let (starts, ends) = floor_counts(&app, ball, floor);
    assert!(
        starts >= 2,
        "a bounce restarts the contact: {starts} Starts"
    );
    assert!(
        ends + 1 == starts || ends == starts,
        "{starts} Starts, {ends} Ends"
    );
    // Control after the verdict: without restitution the ball lands once and stays.
    let (mut control, floor, ball) = drop_ball(1, ());
    ticks(&mut control, 128);
    assert_eq!(floor_counts(&control, ball, floor), (1, 0), "GATE broken");
}

/// Per pair, the running count of Starts minus Ends after each tick never leaves `0..=1`, and
/// ends at 0.
fn assert_paired(app: &App) {
    let mut keys: Vec<[u32; 4]> = log(app)
        .starts
        .iter()
        .map(|s| key(&s.message.pair))
        .collect();
    keys.sort_unstable();
    keys.dedup();
    for pair in keys {
        let mut ticks: Vec<(u64, i32)> = log(app)
            .starts
            .iter()
            .filter(|s| key(&s.message.pair) == pair)
            .map(|s| (s.at, 1))
            .chain(
                log(app)
                    .ends
                    .iter()
                    .filter(|e| key(&e.message.pair) == pair)
                    .map(|e| (e.at, -1)),
            )
            .collect();
        ticks.sort_unstable();
        let mut open = 0;
        let mut last = None;
        for (at, delta) in ticks {
            if last.is_some_and(|last| last != at) {
                assert!((0..=1).contains(&open), "pair {pair:?}: {open} open");
            }
            open += delta;
            last = Some(at);
        }
        assert_eq!(open, 0, "pair {pair:?}: a Start without its End");
    }
    let ends = log(app).ends.len();
    let unmatched = log(app)
        .ends
        .iter()
        .filter(|e| {
            !log(app)
                .starts
                .iter()
                .any(|s| s.message.pair == e.message.pair)
        })
        .count();
    assert_eq!(unmatched, 0, "{ends} Ends, some for an unreported pair");
}

fn sensor_toggle_pairing(substeps: u32) {
    let (mut app, _floor, ball) = landed_ball(substeps);
    let id = created(&mut app, ball);
    app.world_mut().entity_mut(ball).insert(Sensor);
    let mut lowest = f32::MAX;
    for _ in 0..8 {
        update(&mut app, 1, 1);
        lowest = lowest.min(height(&app, id));
    }
    app.world_mut().entity_mut(ball).remove::<Sensor>();
    ticks(&mut app, 32);
    set_translation(&mut app, ball, Vec3::new(10.0, 10.0, 0.0));
    ticks(&mut app, 2);
    assert_paired(&app);
    // Witnesses after the verdict: the sensor sank into the ground, the solid ball came back out.
    assert!(
        lowest < RADIUS - 0.05,
        "substeps {substeps}: lowest {lowest}"
    );
    assert_eq!(body_of(&mut app, ball), Some(id));
}

#[test]
fn law7_live_sensor_toggle_preserves_event_pairing() {
    sensor_toggle_pairing(1);
    sensor_toggle_pairing(4);
}
