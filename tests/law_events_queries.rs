//! Law 7, events part: collision messages through the `App`. Starts carry point, normal and
//! impact estimate; every reported Start ends exactly once; only opted-in pairs are reported; a
//! contact persists through sleep; removed bodies end in tombstones; a mid-contact opt-in gives one
//! synthesized Start; maintenance facts of non-stepping ticks arrive with the next step; messages
//! reach `Update` and `FixedUpdate` readers exactly once. Sensor, restitution and layer rows are in
//! `law_events_layers.rs`; in-step transients are covered by the engine's own law-7 tests.

mod events_support;
mod support;

use std::time::Duration;

use bevy::prelude::*;
use events_support::*;
use oxijolt::ActivationEvent;
use oxijolt_bevy::{
    CollisionEnd, CollisionEventsEnabled, CollisionSide, CollisionStart, ImpactEstimate,
    JoltSettings, LinearVelocity, PhysicsPaused, PhysicsStep, PhysicsSystems, RigidBody,
    StepEvents,
};
use support::{entity_of, update, update_with_timestep};

#[test]
fn law7_contact_start_has_point_normal_and_impulse() {
    let mut scene = landed(false, true);
    let seen = only_start(&scene.app, scene.ball);
    let start = &seen.message;
    assert_eq!(start.step, seen.at, "stamped with the landing PhysicsStep");
    assert_eq!(start.recorded_at, start.step, "a native start");
    assert_eq!(
        entity_of(&mut scene.app, start.pair.body1),
        Some(start.entity1)
    );
    assert_eq!(
        entity_of(&mut scene.app, start.pair.body2),
        Some(start.entity2)
    );
    assert!(
        names_start(start, scene.floor),
        "the other side is the ground"
    );
    let up = if start.entity1 == scene.floor {
        1.0
    } else {
        -1.0
    };
    assert!(
        (start.normal - Vec3::Y * up).length() < 1e-3,
        "normal {:?}, body 2 out of body 1",
        start.normal
    );
    assert!(!start.points.is_empty(), "a start has points");
    for [on1, on2] in &start.points {
        assert!(
            on1.y.abs() < 0.1 && on2.y.abs() < 0.1,
            "points near y = 0: {on1} {on2}"
        );
    }
    let impulse = start.impact.normal_impulse();
    assert!(impulse.is_some_and(|i| i > 0.0), "impulse {impulse:?}");

    // Witness after the verdict: the documented raw read finds the same Added.
    let (points, estimate) = raw_added_of(&scene.app, start).expect("the raw Added of the start");
    assert_eq!(points, start.points, "points of the raw Added");
    let ImpactEstimate::Estimated(carried) = &start.impact else {
        panic!("an estimated start: {:?}", start.impact);
    };
    let raw = estimate.expect("the raw Added has an estimate");
    assert_eq!(&raw, carried, "the message carries the raw estimate");
    assert_eq!(impulse_bits(&raw), impulse_bits(carried), "bit for bit");
}

#[test]
fn law7_start_and_end_pair_up() {
    let mut scene = landed(false, true);
    let start = only_start(&scene.app, scene.ball).message;
    assert!(
        ends_of(&scene.app, scene.ball).is_empty(),
        "no End while touching"
    );
    set_translation(&mut scene.app, scene.ball, Vec3::new(0.0, 10.0, 0.0));
    update(&mut scene.app, 1, 1);
    let teleported = physics_step(&scene.app);
    assert!(
        height(&scene.app, scene.ball_id) > 9.0,
        "GATE broken: no teleport"
    );
    let ends = ends_of(&scene.app, scene.ball);
    assert_eq!(ends.len(), 1, "one End: {ends:?}");
    let end = ends[0].message;
    assert_eq!(end.pair, start.pair, "the End names the Start's pair");
    assert_eq!(end.side1, CollisionSide::Live(start.entity1));
    assert_eq!(end.side2, CollisionSide::Live(start.entity2));
    assert_eq!(
        (end.step, ends[0].at),
        (teleported, teleported),
        "stamped with the teleport step"
    );
    ticks(&mut scene.app, 8);
    assert_eq!(starts_of(&scene.app, scene.ball).len(), 1, "no new Start");
    assert_eq!(ends_of(&scene.app, scene.ball).len(), 1, "no second End");
}

/// A ground and two balls landing on it, opted in as given; the starts after both landed.
fn two_balls(opted: [bool; 3]) -> (Vec<CollisionStart>, Entity, Entity, (usize, usize)) {
    let mut app = app(JoltSettings::default());
    let floor = ground(&mut app, opted[0]);
    let a = ball(&mut app, Vec3::new(-2.0, 1.5, 0.0), opted[1]);
    let b = ball(&mut app, Vec3::new(2.0, 1.5, 0.0), opted[2]);
    update(&mut app, 1, 1);
    let floor_id = created(&mut app, floor);
    let (a_id, b_id) = (created(&mut app, a), created(&mut app, b));
    land(&mut app, a_id);
    land(&mut app, b_id);
    ticks(&mut app, 4);
    let starts = log(&app)
        .starts
        .iter()
        .map(|seen| seen.message.clone())
        .collect();
    let added = (
        raw_counts(&app, floor_id, a_id).0,
        raw_counts(&app, floor_id, b_id).0,
    );
    (starts, a, b, added)
}

#[test]
fn law7_only_opted_in_pairs_are_reported() {
    let (starts, a, _, added_one) = two_balls([false, true, false]);
    assert_eq!(starts.len(), 1, "only the opted-in ball: {starts:?}");
    assert!(names_start(&starts[0], a));

    let (starts, a, b, added_ground) = two_balls([true, false, false]);
    assert_eq!(
        starts.len(),
        2,
        "the opted-in ground reports both: {starts:?}"
    );
    assert!(starts.iter().any(|s| names_start(s, a)) && starts.iter().any(|s| names_start(s, b)));

    let (starts, _, _, added_none) = two_balls([false, false, false]);
    assert!(starts.is_empty(), "nothing opted in: {starts:?}");

    // Witness after the verdict: both pairs touched natively in every run.
    for (a, b) in [added_one, added_ground, added_none] {
        assert!(
            a >= 1 && b >= 1,
            "GATE broken: a ball never touched natively"
        );
    }
}

#[test]
fn law7_sleep_keeps_the_contact() {
    let mut app = app(JoltSettings::default());
    let floor = ground(&mut app, false);
    let ball = ball(&mut app, Vec3::new(0.0, 0.55, 0.0), true);
    update(&mut app, 1, 1);
    let floor_id = created(&mut app, floor);
    let ball_id = created(&mut app, ball);
    sleep(&mut app, ball_id);
    *app.world_mut()
        .get_mut::<LinearVelocity>(ball)
        .expect("LinearVelocity") = LinearVelocity(Vec3::new(0.3, 0.0, 0.0));
    update(&mut app, 1, 1);
    assert!(
        active(&app, ball_id),
        "GATE broken: the velocity did not wake the ball"
    );
    ticks(&mut app, 8);
    assert!(
        height(&app, ball_id) <= RADIUS + 0.02,
        "GATE broken: the ball left the ground"
    );
    assert_eq!(
        starts_of(&app, ball).len(),
        1,
        "one Start across sleep and wake"
    );
    let ends = ends_of(&app, ball);
    assert!(ends.is_empty(), "no End through sleep: {ends:?}");

    // Witnesses after the verdict: the sleep Removed and the wake Added were native.
    let (added, removed) = raw_counts(&app, floor_id, ball_id);
    assert!(removed >= 1, "GATE broken: no native sleep Removed");
    assert!(added >= 2, "GATE broken: no native Added after the wake");
}

/// Despawns the ball (and the ground too when `both`) of a landed scene, awake or asleep; checks
/// one End per pair with the despawned sides as tombstones.
fn despawn_case(asleep: bool, both: bool) {
    let mut scene = landed(both, true);
    if asleep {
        sleep(&mut scene.app, scene.ball_id);
    }
    let start = only_start(&scene.app, scene.ball).message;
    let before = physics_step(&scene.app);
    scene.app.world_mut().despawn(scene.ball);
    if both {
        scene.app.world_mut().despawn(scene.floor);
    }
    update(&mut scene.app, 1, 1);
    let ends = ends_of(&scene.app, scene.ball);
    assert_eq!(
        ends.len(),
        1,
        "one End (asleep {asleep}, both {both}): {ends:?}"
    );
    let end = ends[0].message;
    assert_eq!(end.pair, start.pair);
    assert_eq!(ends[0].at, before + 1, "published with the next step");
    assert_eq!(
        end.step, before,
        "stamped with the last step the body took part in"
    );
    let side = |entity: Entity, removed: bool| match removed {
        true => CollisionSide::Removed(entity),
        false => CollisionSide::Live(entity),
    };
    let floor_removed = both;
    let expected = if start.entity1 == scene.floor {
        (side(scene.floor, floor_removed), side(scene.ball, true))
    } else {
        (side(scene.ball, true), side(scene.floor, floor_removed))
    };
    assert_eq!((end.side1, end.side2), expected, "tombstone sides");
    ticks(&mut scene.app, 10);
    assert_eq!(
        starts_of(&scene.app, scene.ball).len(),
        1,
        "no later Start names the entity"
    );
    assert_eq!(
        ends_of(&scene.app, scene.ball).len(),
        1,
        "no later End names the entity"
    );
}

#[test]
fn law7_despawn_mid_contact_gives_a_tombstone() {
    despawn_case(false, false);
    despawn_case(true, false);
    despawn_case(false, true);
}

#[test]
fn law7_rigid_body_removal_gives_a_tombstone() {
    let mut scene = landed(false, true);
    let first = only_start(&scene.app, scene.ball).message;
    scene
        .app
        .world_mut()
        .entity_mut(scene.ball)
        .remove::<RigidBody>();
    update(&mut scene.app, 1, 1);
    let ends = ends_of(&scene.app, scene.ball);
    assert_eq!(ends.len(), 1, "one End: {ends:?}");
    let end = ends[0].message;
    assert_eq!(end.pair, first.pair);
    let ball_side = if first.entity1 == scene.ball {
        end.side1
    } else {
        end.side2
    };
    assert_eq!(
        ball_side,
        CollisionSide::Removed(scene.ball),
        "a tombstone for a live entity"
    );
    assert!(
        scene.app.world().get_entity(scene.ball).is_ok(),
        "GATE broken: the entity died"
    );

    set_translation(&mut scene.app, scene.ball, Vec3::new(0.0, 1.5, 0.0));
    scene
        .app
        .world_mut()
        .entity_mut(scene.ball)
        .insert(RigidBody::Dynamic);
    update(&mut scene.app, 1, 1);
    let new_id = created(&mut scene.app, scene.ball);
    land(&mut scene.app, new_id);
    ticks(&mut scene.app, 4);
    let starts = starts_of(&scene.app, scene.ball);
    assert_eq!(starts.len(), 2, "a new Start for the new body: {starts:?}");
    let second = &starts[1].message;
    let raw_of_ball = |start: &CollisionStart| {
        if start.entity1 == scene.ball {
            start.pair.body1
        } else {
            start.pair.body2
        }
        .to_raw()
    };
    assert_ne!(
        raw_of_ball(second),
        raw_of_ball(&first),
        "a different native body"
    );
    assert_eq!(raw_of_ball(second), new_id.to_raw());

    set_translation(&mut scene.app, scene.ball, Vec3::new(0.0, 10.0, 0.0));
    update(&mut scene.app, 1, 1);
    let ends = ends_of(&scene.app, scene.ball);
    assert_eq!(ends.len(), 2, "the new contact ends: {ends:?}");
    let end = ends[1].message;
    assert_eq!(end.pair, second.pair);
    let ball_side = if second.entity1 == scene.ball {
        end.side1
    } else {
        end.side2
    };
    assert_eq!(
        ball_side,
        CollisionSide::Live(scene.ball),
        "the live body's side"
    );
}

/// Inserts the marker on `entity`, runs one tick and returns the Start it synthesized.
fn opt_in_once(app: &mut App, entity: Entity) -> CollisionStart {
    app.world_mut()
        .entity_mut(entity)
        .insert(CollisionEventsEnabled);
    update(app, 1, 1);
    let starts = starts_of(app, entity);
    assert_eq!(starts.len(), 1, "one synthesized Start: {starts:?}");
    let seen = starts[0].clone();
    let start = seen.message;
    assert_eq!(
        start.impact,
        ImpactEstimate::NotRecorded,
        "no estimate for a synthesized start"
    );
    assert_eq!(start.step, seen.at, "stamped with the publishing step");
    assert!(start.recorded_at < start.step, "historical geometry");
    assert!(!start.points.is_empty(), "the stored geometry is carried");
    ticks(app, 5);
    assert_eq!(
        starts_of(app, entity).len(),
        1,
        "no duplicate on the next ticks"
    );
    start
}

#[test]
fn law7_mid_contact_opt_in_starts_once() {
    let mut app = app(JoltSettings::default());
    let floor = ground(&mut app, false);
    let awake = ball(&mut app, Vec3::new(-2.0, 1.5, 0.0), false);
    let sleeper = ball(&mut app, Vec3::new(2.0, 0.55, 0.0), false);
    update(&mut app, 1, 1);
    created(&mut app, floor);
    let awake_id = created(&mut app, awake);
    let sleeper_id = created(&mut app, sleeper);
    land(&mut app, awake_id);
    ticks(&mut app, 3);
    assert!(log(&app).starts.is_empty(), "nothing opted in yet");
    assert!(active(&app, awake_id), "GATE broken: the awake ball sleeps");
    opt_in_once(&mut app, awake);

    sleep(&mut app, sleeper_id);
    assert!(
        starts_of(&app, sleeper).is_empty(),
        "the sleeper was not opted in"
    );
    opt_in_once(&mut app, sleeper);
    assert!(!active(&app, sleeper_id), "GATE broken: the sleeper woke");
}

#[test]
fn law7_opt_in_on_the_wake_step_uses_its_added() {
    let mut app = app(JoltSettings::default());
    let floor = ground(&mut app, false);
    let sleeper = ball(&mut app, Vec3::new(0.0, 0.55, 0.0), false);
    update(&mut app, 1, 1);
    created(&mut app, floor);
    let sleeper_id = created(&mut app, sleeper);
    sleep(&mut app, sleeper_id);
    assert!(starts_of(&app, sleeper).is_empty(), "not opted in yet");
    app.world_mut()
        .entity_mut(sleeper)
        .insert((CollisionEventsEnabled, LinearVelocity(Vec3::X * 0.3)));
    update(&mut app, 1, 1);
    assert!(
        active(&app, sleeper_id),
        "GATE broken: the sleeper did not wake"
    );
    let starts = starts_of(&app, sleeper);
    assert_eq!(starts.len(), 1, "one synthesized Start: {starts:?}");
    let start = &starts[0].message;
    assert_eq!(start.step, starts[0].at, "stamped with the publishing step");
    assert_eq!(
        start.impact,
        ImpactEstimate::NotRecorded,
        "synthesized, though its step has a native Added"
    );
    assert_eq!(
        start.recorded_at, start.step,
        "the geometry of the wake Added of the same step"
    );
    let (points, estimate) =
        raw_added_of(&app, start).expect("the wake Added in the publishing step's batch");
    assert_eq!(points, start.points, "points of that Added");
    assert!(
        estimate.is_some(),
        "GATE broken: the wake Added has no estimate"
    );
}

#[test]
fn law7_opt_out_keeps_the_end() {
    let mut scene = landed(false, true);
    let start = only_start(&scene.app, scene.ball).message;
    scene
        .app
        .world_mut()
        .entity_mut(scene.ball)
        .remove::<CollisionEventsEnabled>();
    update(&mut scene.app, 1, 1);
    set_translation(&mut scene.app, scene.ball, Vec3::new(0.0, 10.0, 0.0));
    update(&mut scene.app, 1, 1);
    assert!(
        height(&scene.app, scene.ball_id) > 9.0,
        "GATE broken: no teleport"
    );
    let ends = ends_of(&scene.app, scene.ball);
    assert_eq!(
        ends.len(),
        1,
        "the End of a reported pair still comes: {ends:?}"
    );
    assert_eq!(ends[0].message.pair, start.pair);
}

#[test]
fn law7_multi_substep_batch_reports_one_start_per_pair() {
    let mut app = app(JoltSettings::default().with_substeps(4));
    let floor = ground(&mut app, false);
    let a = ball(&mut app, Vec3::new(-2.0, 1.5, 0.0), true);
    let b = ball(&mut app, Vec3::new(2.0, 1.5, 0.0), true);
    update(&mut app, 1, 1);
    created(&mut app, floor);
    let (a_id, b_id) = (created(&mut app, a), created(&mut app, b));
    land(&mut app, a_id);
    land(&mut app, b_id);
    ticks(&mut app, 4);
    let starts = &log(&app).starts;
    assert_eq!(starts.len(), 2, "one Start per pair: {starts:?}");
    let (first, second) = (&starts[0], &starts[1]);
    assert!(names_start(&first.message, a) && names_start(&second.message, b));
    assert_eq!(
        first.message.step, second.message.step,
        "both land in one step"
    );
    assert_eq!(
        (first.message.step, first.at),
        (second.at, second.at),
        "stamped PhysicsStep"
    );
    assert!(
        key(&first.message.pair) < key(&second.message.pair),
        "ascending pair-key order"
    );
}

/// A landed opted-in ball despawned on a tick that does not step (`hold`), then one stepping tick
/// (`resume`): the removal's End and its maintenance batch arrive with that step.
fn maintenance_case(hold: impl Fn(&mut App), resume: impl Fn(&mut App)) {
    let mut scene = landed(false, true);
    let start = only_start(&scene.app, scene.ball).message;
    assert!(
        active(&scene.app, scene.ball_id),
        "GATE broken: the ball sleeps"
    );
    let paused_step = physics_step(&scene.app);
    let (starts, ends, raw) = {
        let log = log(&scene.app);
        (log.starts.len(), log.ends.len(), log.raw.len())
    };
    scene.app.world_mut().despawn(scene.ball);
    hold(&mut scene.app);
    assert_eq!(
        physics_step(&scene.app),
        paused_step,
        "GATE broken: the tick stepped"
    );
    {
        let log = log(&scene.app);
        let now = (log.starts.len(), log.ends.len(), log.raw.len());
        assert_eq!(
            now,
            (starts, ends, raw),
            "no message while the tick does not step"
        );
    }
    resume(&mut scene.app);
    assert_eq!(
        physics_step(&scene.app),
        paused_step + 1,
        "GATE broken: no step"
    );
    let ends = ends_of(&scene.app, scene.ball);
    assert_eq!(ends.len(), 1, "one End: {ends:?}");
    assert_eq!(ends[0].message.pair, start.pair);
    assert_eq!(
        ends[0].message.step, paused_step,
        "stamped with the paused PhysicsStep"
    );
    assert_eq!(
        ends[0].at,
        paused_step + 1,
        "published with the first executed step"
    );
    let maintenance: Vec<&StepEvents> = log(&scene.app)
        .raw
        .iter()
        .filter(|batch| batch.is_maintenance())
        .collect();
    assert_eq!(maintenance.len(), 1, "one maintenance batch");
    assert_eq!(
        maintenance[0].step(),
        paused_step,
        "with the maintenance stamp"
    );
    assert!(
        maintenance[0]
            .events()
            .activations
            .contains(&ActivationEvent::Deactivated(scene.ball_id)),
        "the removal's Deactivated"
    );
}

#[test]
fn law7_physics_paused_prepare_yields_maintenance_facts() {
    let paused = |app: &mut App, paused: bool| {
        app.world_mut().resource_mut::<PhysicsPaused>().0 = paused;
        update(app, 1, 1);
    };
    maintenance_case(|app| paused(app, true), |app| paused(app, false));
}

#[test]
fn law7_invalid_timestep_prepare_yields_maintenance_facts() {
    // Two seconds is past the step's bound on `dt`; 1/64 s is the law's timestep.
    maintenance_case(
        |app| update_with_timestep(app, Duration::from_secs(2), 1),
        |app| update_with_timestep(app, Duration::from_secs_f64(1.0 / 64.0), 1),
    );
}

/// Despawns the entity in `target` when the `PhysicsStep` before the system equals the step.
#[derive(Resource, Default)]
struct DespawnAt(Option<(Entity, u64)>);

fn despawn_at(world: &mut World) {
    let step = world.resource::<PhysicsStep>().get();
    if let Some((entity, at)) = world.resource::<DespawnAt>().0
        && at == step
    {
        world.despawn(entity);
        world.resource_mut::<DespawnAt>().0 = None;
    }
}

/// The step of the ball's landing Start in an undisturbed run of the pending-body scene.
fn landing_step() -> u64 {
    let scene = landed(true, true);
    only_start(&scene.app, scene.ball).message.step
}

#[test]
fn law7_pending_body_is_not_reported() {
    let landing = landing_step();

    // Despawned between Prepare and Step of the landing tick: the step still sees its body.
    let mut app = app(JoltSettings::default());
    app.init_resource::<DespawnAt>().add_systems(
        FixedPostUpdate,
        despawn_at
            .after(PhysicsSystems::Prepare)
            .before(PhysicsSystems::Step),
    );
    let floor = ground(&mut app, true);
    let ball = ball(&mut app, Vec3::new(0.0, 1.5, 0.0), true);
    update(&mut app, 1, 1);
    let floor_id = created(&mut app, floor);
    let ball_id = created(&mut app, ball);
    app.world_mut().resource_mut::<DespawnAt>().0 = Some((ball, landing - 1));
    run_until(&mut app, "the landing step did not pass", |app| {
        physics_step(app) >= landing + 5
    });
    assert!(
        app.world().get_entity(ball).is_err(),
        "GATE broken: not despawned"
    );
    assert!(
        starts_of(&app, ball).is_empty(),
        "no Start names a pending body"
    );
    assert!(
        ends_of(&app, ball).is_empty(),
        "no End for an unreported pair"
    );
    // Witness after the verdict: the step did record the contact natively.
    assert!(
        raw_counts(&app, floor_id, ball_id).0 >= 1,
        "GATE broken: no native Added"
    );

    // Despawned after Events of the landing tick: the reported pair ends in the next tick.
    let mut app = self::app(JoltSettings::default());
    app.init_resource::<DespawnAt>()
        .add_systems(FixedPostUpdate, despawn_at.after(PhysicsSystems::Events));
    ground(&mut app, true);
    let ball = self::ball(&mut app, Vec3::new(0.0, 1.5, 0.0), true);
    update(&mut app, 1, 1);
    app.world_mut().resource_mut::<DespawnAt>().0 = Some((ball, landing));
    run_until(&mut app, "the landing step did not pass", |app| {
        physics_step(app) >= landing + 5
    });
    let start = only_start(&app, ball);
    assert_eq!(
        start.message.step, landing,
        "GATE broken: a different landing"
    );
    let ends = ends_of(&app, ball);
    assert_eq!(ends.len(), 1, "one End: {ends:?}");
    let end = ends[0].message;
    assert_eq!(
        (end.step, ends[0].at),
        (landing, landing + 1),
        "End in the next tick"
    );
    let ball_side = if start.message.entity1 == ball {
        end.side1
    } else {
        end.side2
    };
    assert_eq!(ball_side, CollisionSide::Removed(ball));
}

/// A ball resting on a floor, nothing opted in; the ball gets the marker and, when `despawn_floor`,
/// the floor is despawned between Prepare and Step of that same tick. Five ticks follow. With
/// `ball_first` the ball is spawned first, so it is body 1 of the pair and the floor body 2.
fn opt_in_with_partner(despawn_floor: bool, ball_first: bool) -> (App, Entity, Entity) {
    let mut app = app(JoltSettings::default());
    app.init_resource::<DespawnAt>().add_systems(
        FixedPostUpdate,
        despawn_at
            .after(PhysicsSystems::Prepare)
            .before(PhysicsSystems::Step),
    );
    let (floor, ball) = if ball_first {
        let ball = ball(&mut app, Vec3::new(0.0, 1.0, 0.0), false);
        (ground(&mut app, false), ball)
    } else {
        let floor = ground(&mut app, false);
        (floor, ball(&mut app, Vec3::new(0.0, 1.0, 0.0), false))
    };
    update(&mut app, 1, 1);
    let ball_id = created(&mut app, ball);
    land(&mut app, ball_id);
    ticks(&mut app, 3);
    assert!(
        log(&app).starts.is_empty(),
        "GATE broken: nothing opted in yet"
    );
    app.world_mut()
        .entity_mut(ball)
        .insert(CollisionEventsEnabled);
    if despawn_floor {
        let step = physics_step(&app);
        app.world_mut().resource_mut::<DespawnAt>().0 = Some((floor, step));
    }
    ticks(&mut app, 5);
    (app, floor, ball)
}

#[test]
fn law7_opt_in_with_a_pending_partner_synthesizes_nothing() {
    let (app, floor, ball) = opt_in_with_partner(true, false);
    assert!(
        app.world().get_entity(floor).is_err(),
        "GATE broken: floor not despawned"
    );
    let starts = starts_of(&app, ball);
    assert!(
        starts.is_empty(),
        "a Start names the pending partner: {starts:?}"
    );
    let ends = ends_of(&app, ball);
    assert!(ends.is_empty(), "an End for an unreported pair: {ends:?}");
    // Witness after the verdict: without the despawn the same opt-in synthesizes one Start.
    let (control, _, ball) = opt_in_with_partner(false, false);
    assert_eq!(
        starts_of(&control, ball).len(),
        1,
        "GATE broken: the control synthesizes no Start"
    );
}

#[test]
fn law7_opt_in_with_a_pending_partner_as_body2_synthesizes_nothing() {
    let (mut app, floor, ball) = opt_in_with_partner(true, true);
    assert!(
        app.world().get_entity(floor).is_err(),
        "GATE broken: floor not despawned"
    );
    let starts = starts_of(&app, ball);
    assert!(
        starts.is_empty(),
        "a Start names the pending partner: {starts:?}"
    );
    let ends = ends_of(&app, ball);
    assert!(ends.is_empty(), "an End for an unreported pair: {ends:?}");
    // Witnesses after the verdict: the stored pair has the ball as body 1 (the floor is body 2),
    // and without the despawn the same opt-in synthesizes one Start.
    let ball_id = created(&mut app, ball);
    let mut pairs = 0;
    for batch in log(&app).raw.iter().filter(|batch| !batch.is_maintenance()) {
        for event in &batch.events().contacts {
            if let oxijolt::ContactEvent::Added { manifold, .. } = event
                && (manifold.pair.body1 == ball_id || manifold.pair.body2 == ball_id)
            {
                assert_eq!(manifold.pair.body1, ball_id, "GATE broken: floor is body 1");
                pairs += 1;
            }
        }
    }
    assert!(pairs > 0, "GATE broken: no raw contact of the ball");
    let (control, _, ball) = opt_in_with_partner(false, true);
    assert_eq!(
        starts_of(&control, ball).len(),
        1,
        "GATE broken: the control synthesizes no Start"
    );
}

/// The pair keys and stamps of messages a reader saw.
#[derive(Resource, Default)]
struct Heard {
    update: Vec<(char, [u32; 4], u64)>,
    fixed: Vec<(char, [u32; 4], u64)>,
}

fn hear_update(
    mut starts: MessageReader<CollisionStart>,
    mut ends: MessageReader<CollisionEnd>,
    mut heard: ResMut<Heard>,
) {
    let starts = starts.read().map(|s| ('s', key(&s.pair), s.step));
    let heard_now: Vec<_> = starts
        .chain(ends.read().map(|e| ('e', key(&e.pair), e.step)))
        .collect();
    heard.update.extend(heard_now);
}

fn hear_fixed(
    mut starts: MessageReader<CollisionStart>,
    mut ends: MessageReader<CollisionEnd>,
    mut heard: ResMut<Heard>,
) {
    let starts = starts.read().map(|s| ('s', key(&s.pair), s.step));
    let heard_now: Vec<_> = starts
        .chain(ends.read().map(|e| ('e', key(&e.pair), e.step)))
        .collect();
    heard.fixed.extend(heard_now);
}

/// Teleports the entity up when the `PhysicsStep` before the tick's step equals the step.
#[derive(Resource, Default)]
struct LiftAt(Option<(Entity, u64)>);

fn lift_at(step: Res<PhysicsStep>, lift: Res<LiftAt>, mut transforms: Query<&mut Transform>) {
    if let Some((entity, at)) = lift.0
        && at == step.get()
        && let Ok(mut transform) = transforms.get_mut(entity)
    {
        transform.translation = Vec3::new(0.0, 10.0, 0.0);
    }
}

#[test]
fn law7_messages_survive_multi_tick_and_zero_tick_frames() {
    let landing = {
        let scene = landed(false, true);
        only_start(&scene.app, scene.ball).message.step
    };
    let mut app = app(JoltSettings::default());
    app.init_resource::<Heard>()
        .init_resource::<LiftAt>()
        .add_systems(Update, hear_update)
        .add_systems(FixedUpdate, (hear_fixed, lift_at));
    ground(&mut app, false);
    let ball = ball(&mut app, Vec3::new(0.0, 1.5, 0.0), true);
    // The frame of seven ticks runs steps landing - 2 ..= landing + 4; the lift in its last tick
    // ends the contact there.
    app.world_mut().resource_mut::<LiftAt>().0 = Some((ball, landing + 3));
    run_until(&mut app, "the frame start was not reached", |app| {
        physics_step(app) >= landing - 3
    });
    assert_eq!(
        physics_step(&app),
        landing - 3,
        "GATE broken: overshot the frame start"
    );
    update(&mut app, 7, 7);
    assert_eq!(physics_step(&app), landing + 4, "GATE broken: seven steps");
    let truth: Vec<(char, [u32; 4], u64)> = {
        let log = log(&app);
        let starts = log
            .starts
            .iter()
            .map(|s| ('s', key(&s.message.pair), s.message.step));
        starts
            .chain(
                log.ends
                    .iter()
                    .map(|e| ('e', key(&e.message.pair), e.message.step)),
            )
            .collect()
    };
    let steps: Vec<(char, u64)> = truth.iter().map(|&(kind, _, step)| (kind, step)).collect();
    assert_eq!(
        steps,
        [('s', landing), ('e', landing + 4)],
        "GATE broken: the scripted contact"
    );
    assert_eq!(
        app.world().resource::<Heard>().update,
        truth,
        "Update reader in the same frame"
    );

    update(&mut app, 0, 0);
    ticks(&mut app, 3);
    let heard = app.world().resource::<Heard>();
    assert_eq!(heard.update, truth, "no duplicate after a zero-tick frame");
    assert_eq!(
        heard.fixed, truth,
        "the FixedUpdate reader sees each message once"
    );
}
