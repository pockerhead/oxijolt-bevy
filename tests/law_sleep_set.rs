//! Sleep requests: [`SleepBodies`] puts a given set of bodies to sleep in one call. A pile held
//! awake by its own rocking blocker sleeps and stays asleep, the wake contract holds row by row,
//! refusals are typed and all-or-nothing, despawned members are dropped, requests wait for a tick
//! that steps, and the slept bodies keep their contacts, their joints' break state and their
//! rendered pose.

mod interpolation_support;
mod sleep_support;
mod support;

use std::time::Duration;

use bevy::ecs::schedule::IntoScheduleConfigs;
use bevy::prelude::*;
use oxijolt::{DistanceConstraintSettings, ObjectLayer, RVec3};
use oxijolt_bevy::{
    AngularVelocity, BreakableJoint, CollisionEnd, CollisionEventsEnabled, CollisionLayer,
    CollisionStart, DistanceJoint, ExternalForce, ExternalImpulse, Friction, JointBroken,
    LinearVelocity, PhysicsInterpolation, PhysicsPaused, PhysicsSystems, RigidBody, SleepBodies,
    SleepError, SleepOutcome, SleepRefusal, SleepRefused,
};

use sleep_support::{
    Pile, SUBSTEPS, active, active_before_last_step, app, awake_of, ball, cube,
    deactivated_in_step, ground, id, only_outcome, outcomes, pile, pile_with, request, spinner,
    step_count, tick, unit, warm_pile,
};
use support::{collected, native};

/// The ticks a pile runs before a request, all awake.
const WARM: usize = 10;

/// Asserts that none of `entities` is awake, naming the tick.
fn assert_asleep(app: &mut App, entities: &[Entity], what: &str) {
    let awake = awake_of(app, entities);
    assert_eq!(awake, Vec::<Entity>::new(), "{what}: awake bodies");
}

/// Ticks `n` times, asserting after each that none of `entities` is awake.
fn stays_asleep(app: &mut App, entities: &[Entity], n: usize, what: &str) {
    for tick_index in 0..n {
        tick(app);
        assert_asleep(app, entities, &format!("{what}, tick {tick_index} after"));
    }
}

/// The `Ok` outcome of a request for `bodies` with `despawned`.
fn ok(
    bodies: Vec<Entity>,
    despawned: Vec<Entity>,
) -> (Vec<Entity>, Vec<Entity>, Result<(), SleepError>) {
    (bodies, despawned, Ok(()))
}

/// The refused entities of an `Err` outcome; `None` for `Ok`.
fn refusals(outcome: &SleepOutcome) -> Option<Vec<SleepRefused>> {
    outcome
        .result
        .as_ref()
        .err()
        .map(|error| error.refused.clone())
}

/// An outcome as a comparable tuple.
fn parts(outcome: &SleepOutcome) -> (Vec<Entity>, Vec<Entity>, Result<(), SleepError>) {
    (
        outcome.bodies.clone(),
        outcome.despawned.clone(),
        outcome.result.clone(),
    )
}

#[test]
fn a_pile_held_awake_by_its_rocking_blocker_sleeps_and_stays_asleep() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app(substeps);
        // Witness: the spinner holds the pile awake for 300 ticks.
        let pile = warm_pile(&mut app, 300);
        let bodies = pile.bodies();

        request(&mut app, bodies.clone());
        for tick_index in 0..600 {
            tick(&mut app);
            assert_asleep(
                &mut app,
                &bodies,
                &format!("{what}, tick {tick_index} after"),
            );
            if tick_index == 0 {
                assert_eq!(
                    parts(&only_outcome(&app)),
                    ok(bodies.clone(), vec![]),
                    "{what}"
                );
            }
        }
        for &entity in &bodies {
            let linear = app
                .world()
                .get::<LinearVelocity>(entity)
                .expect("velocity")
                .0;
            let angular = app
                .world()
                .get::<AngularVelocity>(entity)
                .expect("velocity")
                .0;
            assert_eq!(linear.to_array().map(f32::to_bits), [0; 3], "{what}");
            assert_eq!(angular.to_array().map(f32::to_bits), [0; 3], "{what}");
            let transform = *app.world().get::<Transform>(entity).expect("Transform");
            let body = id(&mut app, entity);
            let state = native(&app, body).expect("native");
            assert_eq!(
                interpolation_support::bits((transform.translation, transform.rotation)),
                interpolation_support::bits((
                    interpolation_support::narrow(state.position),
                    interpolation_support::narrow_rotation(state.rotation)
                )),
                "{what}: Transform is not the native pose"
            );
        }
    }
}

#[test]
fn a_slept_body_leaves_the_readback_set_the_same_tick() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app(substeps);
        let pile = pile(&mut app);
        // A box resting alone, far from the pile, falls asleep on its own.
        let lone = cube(&mut app, Vec3::new(-3.5, 0.5, 3.5), ());
        let mut slept = false;
        for _ in 0..300 {
            tick(&mut app);
            if !active(&mut app, lone) {
                slept = true;
                break;
            }
        }
        assert!(slept, "GATE broken: {what}: the lone box never slept");
        tick(&mut app);
        // A velocity below Jolt's wake threshold is accepted without waking the sleeper.
        app.world_mut()
            .get_mut::<LinearVelocity>(lone)
            .expect("velocity")
            .0 = Vec3::new(5e-7, 0.0, 0.0);
        tick(&mut app);
        let lone_id = id(&mut app, lone);
        let state = native(&app, lone_id).expect("native");
        assert!(
            !state.active && state.linear.x == 5e-7,
            "GATE broken: {what}: {state:?}"
        );

        let mut bodies = pile.bodies();
        bodies.push(lone);
        request(&mut app, bodies.clone());
        tick(&mut app);
        assert_eq!(
            parts(&only_outcome(&app)),
            ok(bodies.clone(), vec![]),
            "{what}"
        );
        let linear = app.world().get::<LinearVelocity>(lone).expect("velocity").0;
        assert_eq!(
            linear.to_array().map(f32::to_bits),
            [0; 3],
            "{what}: not read back"
        );

        let changed: Vec<_> = bodies
            .iter()
            .map(|&e| {
                app.world()
                    .entity(e)
                    .get_ref::<Transform>()
                    .expect("Transform")
                    .last_changed()
            })
            .collect();
        for tick_index in 0..10 {
            tick(&mut app);
            let now: Vec<_> = bodies
                .iter()
                .map(|&e| {
                    app.world()
                        .entity(e)
                        .get_ref::<Transform>()
                        .expect("Transform")
                        .last_changed()
                })
                .collect();
            assert_eq!(
                now, changed,
                "{what}: a Transform changed {tick_index} ticks after"
            );
        }
    }
}

/// Sleeps the warm pile with one request; returns it after asserting the outcome.
fn slept_pile(app: &mut App, what: &str) -> Pile {
    let pile = warm_pile(app, WARM);
    request(app, pile.bodies());
    tick(app);
    assert_eq!(
        parts(&only_outcome(app)),
        ok(pile.bodies(), vec![]),
        "{what}"
    );
    assert_asleep(app, &pile.bodies(), &format!("GATE broken: {what}"));
    pile
}

/// Ticks up to `n` times until one of `entities` is awake; returns the ticks it took.
fn ticks_until_awake(app: &mut App, entities: &[Entity], n: usize) -> Option<usize> {
    for tick_index in 0..n {
        tick(app);
        if !awake_of(app, entities).is_empty() {
            return Some(tick_index + 1);
        }
    }
    None
}

#[test]
fn a_contact_with_an_awake_body_wakes_the_pile() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app(substeps);
        let pile = slept_pile(&mut app, &what);
        stays_asleep(&mut app, &pile.bodies(), 20, &what);
        app.world_mut().spawn((
            RigidBody::Dynamic,
            ball(0.25),
            Transform::from_xyz(-1.0, 1.5, 0.0),
        ));
        assert!(
            ticks_until_awake(&mut app, &pile.bodies(), 60).is_some(),
            "{what}: the dropped ball did not wake the pile"
        );
    }
}

#[test]
fn a_near_body_within_the_speculative_distance_wakes_it() {
    // Observed on one scene: a box put to sleep with an awake spinner 0.01 m beside it wakes;
    // with the spinner 0.5 m away it stays asleep.
    for substeps in SUBSTEPS {
        for (gap, wakes) in [(0.01, true), (0.5, false)] {
            let what = format!("substeps {substeps}, gap {gap} m");
            let mut app = app(substeps);
            ground(&mut app);
            let target = cube(&mut app, Vec3::new(0.0, 0.5, 0.0), ());
            spinner(&mut app, Vec3::new(1.0 + gap, 0.5, 0.0));
            for _ in 0..WARM {
                tick(&mut app);
            }
            request(&mut app, vec![target]);
            let woke = ticks_until_awake(&mut app, &[target], 60);
            assert_eq!(
                parts(&only_outcome(&app)),
                ok(vec![target], vec![]),
                "{what}"
            );
            assert_eq!(woke.is_some(), wakes, "{what}: woke after {woke:?} ticks");
        }
    }
}

#[test]
fn a_ground_layer_change_in_the_request_tick_wakes_the_set() {
    // Observed on one scene: a static ground's layer change in the request tick wakes the whole
    // set in that tick; a friction change in the same place wakes nothing.
    for substeps in SUBSTEPS {
        for (change, wakes) in [("layer", true), ("friction", false)] {
            let what = format!("substeps {substeps}, ground {change}");
            let mut app = app(substeps);
            let pile = warm_pile(&mut app, WARM);
            request(&mut app, pile.bodies());
            let mut ground = app.world_mut().entity_mut(pile.ground);
            if wakes {
                ground.insert(CollisionLayer(ObjectLayer::MOVING));
            } else {
                ground.insert(Friction(0.7));
            }
            tick(&mut app);
            assert_eq!(
                parts(&only_outcome(&app)),
                ok(pile.bodies(), vec![]),
                "{what}"
            );
            if wakes {
                assert_eq!(awake_of(&mut app, &pile.bodies()), pile.bodies(), "{what}");
            } else {
                assert_asleep(&mut app, &pile.bodies(), &what);
                stays_asleep(&mut app, &pile.bodies(), 5, &what);
            }
        }
    }
}

#[test]
fn a_joint_to_an_awake_body_wakes_it() {
    for substeps in SUBSTEPS {
        for jointed in [true, false] {
            let what = format!("substeps {substeps}, jointed {jointed}");
            let mut app = app(substeps);
            ground(&mut app);
            let target = cube(&mut app, Vec3::new(-1.0, 0.5, 0.0), ());
            let partner = spinner(&mut app, Vec3::new(2.0, 0.5, 0.0));
            if jointed {
                let settings = DistanceConstraintSettings::new(
                    RVec3::new(-1.0, 0.5, 0.0),
                    RVec3::new(2.0, 0.5, 0.0),
                );
                app.world_mut()
                    .spawn(DistanceJoint::new(target, partner, settings));
            }
            for _ in 0..WARM {
                tick(&mut app);
            }
            request(&mut app, vec![target]);
            tick(&mut app);
            assert_eq!(
                parts(&only_outcome(&app)),
                ok(vec![target], vec![]),
                "{what}"
            );
            let woke =
                active(&mut app, target) || ticks_until_awake(&mut app, &[target], 5).is_some();
            assert_eq!(woke, jointed, "{what}");
        }
    }
}

#[test]
fn a_nonzero_force_wakes_it_at_once() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app(substeps);
        let pile = warm_pile(&mut app, WARM);
        // Written a tick before the request: the persistent force is added on every stepping tick.
        app.world_mut()
            .entity_mut(pile.row[2])
            .insert(ExternalForce(Vec3::new(0.0, 0.0, 1.0)));
        tick(&mut app);
        request(&mut app, pile.bodies());
        tick(&mut app);
        assert_eq!(
            parts(&only_outcome(&app)),
            ok(pile.bodies(), vec![]),
            "{what}"
        );
        assert!(
            active(&mut app, pile.row[2]),
            "{what}: the forced body is asleep after the request tick's step"
        );
    }
}

#[test]
fn a_same_tick_impulse_wakes_and_moves_it() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app(substeps);
        let pile = warm_pile(&mut app, WARM);
        request(&mut app, pile.bodies());
        app.world_mut()
            .entity_mut(pile.top)
            .insert(ExternalImpulse(Vec3::new(0.0, 0.0, 500.0)));
        tick(&mut app);
        assert_eq!(
            parts(&only_outcome(&app)),
            ok(pile.bodies(), vec![]),
            "{what}"
        );
        let impulse = app
            .world()
            .get::<ExternalImpulse>(pile.top)
            .expect("impulse")
            .0;
        assert_eq!(impulse, Vec3::ZERO, "{what}: the impulse was not consumed");
        let body = id(&mut app, pile.top);
        let state = native(&app, body).expect("native");
        assert!(
            state.active && state.linear.z != 0.0,
            "{what}: the impulse did not wake and move the body: {state:?}"
        );
    }
}

#[test]
fn a_partial_island_is_woken_at_the_next_step() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app(substeps);
        let pile = warm_pile(&mut app, WARM);
        let partial = vec![pile.row[0], pile.row[1], pile.row[2], pile.top];
        request(&mut app, partial.clone());
        tick(&mut app);
        assert_eq!(parts(&only_outcome(&app)), ok(partial, vec![]), "{what}");
        let bodies = pile.bodies();
        assert_eq!(awake_of(&mut app, &bodies), bodies, "{what}");
    }
}

/// What the scheduled system does at its tick.
#[derive(Resource, Clone, Default)]
struct Script {
    /// The fixed tick (1-based) the system acts at.
    at: u64,
    /// The ticks counted so far.
    count: u64,
    /// The request queued at `at`, if any.
    request: Option<Vec<Entity>>,
    /// The entities despawned at `at`, after the request.
    despawn: Vec<Entity>,
    /// The request queued first at `at` by the chained pair of systems.
    first: Vec<Entity>,
}

/// In `FixedUpdate`: at the script's tick, queues the request, then despawns.
fn run_script(mut script: ResMut<Script>, mut commands: Commands) {
    script.count += 1;
    if script.count != script.at {
        return;
    }
    if let Some(bodies) = script.request.clone() {
        commands.queue(SleepBodies { bodies });
    }
    for &entity in &script.despawn {
        commands.entity(entity).despawn();
    }
}

/// Despawns the script's entities at its tick, between `Prepare` and `SyncToPhysics`.
fn despawn_after_prepare(mut script: ResMut<Script>, mut commands: Commands) {
    script.count += 1;
    if script.count == script.at {
        for &entity in &script.despawn {
            commands.entity(entity).despawn();
        }
    }
}

#[test]
fn a_despawned_member_is_dropped_and_the_rest_sleeps() {
    for substeps in SUBSTEPS {
        for all in [false, true] {
            let what = format!("substeps {substeps}, all despawned {all}");
            let mut app = app(substeps);
            app.init_resource::<Script>()
                .add_systems(FixedUpdate, run_script);
            let pile = pile(&mut app);
            let bodies = pile.bodies();
            let despawn = if all {
                bodies.clone()
            } else {
                vec![pile.row[0]]
            };
            *app.world_mut().resource_mut::<Script>() = Script {
                at: WARM as u64 + 1,
                count: 0,
                request: Some(bodies.clone()),
                despawn: despawn.clone(),
                first: vec![],
            };
            for _ in 0..WARM {
                tick(&mut app);
            }
            assert!(
                awake_of(&mut app, &pile.rest()).len() == 4,
                "GATE broken: {what}"
            );
            tick(&mut app);
            assert_eq!(parts(&only_outcome(&app)), ok(bodies, despawn), "{what}");
            if !all {
                stays_asleep(&mut app, &pile.rest(), 300, &what);
            }
        }
    }
}

#[test]
fn a_despawn_after_prepare_is_dropped_and_the_set_wakes() {
    // The documented limit, pinned as an observation: a member despawned after this tick's
    // `Prepare` still has its native body when the request is applied, so the set wakes again.
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app(substeps);
        app.init_resource::<Script>().add_systems(
            FixedPostUpdate,
            despawn_after_prepare
                .after(PhysicsSystems::Prepare)
                .before(PhysicsSystems::SyncToPhysics),
        );
        let pile = warm_pile(&mut app, WARM);
        *app.world_mut().resource_mut::<Script>() = Script {
            at: WARM as u64 + 1,
            count: WARM as u64,
            request: None,
            despawn: vec![pile.row[0]],
            first: vec![],
        };
        request(&mut app, pile.bodies());
        tick(&mut app);
        assert_eq!(
            parts(&only_outcome(&app)),
            ok(pile.bodies(), vec![pile.row[0]]),
            "{what}"
        );
        let woke = !awake_of(&mut app, &pile.rest()).is_empty()
            || ticks_until_awake(&mut app, &pile.rest(), 1).is_some();
        assert!(woke, "{what}: the set stayed asleep");
    }
}

#[test]
fn a_despawn_of_a_slept_member_in_a_later_tick_wakes_the_set() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app(substeps);
        let pile = slept_pile(&mut app, &what);
        app.world_mut().despawn(pile.row[0]);
        tick(&mut app);
        assert!(
            !awake_of(&mut app, &pile.rest()).is_empty(),
            "{what}: the removal did not wake the set"
        );
    }
}

#[test]
fn refusals_are_typed_and_nothing_sleeps() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app(substeps);
        let pile = pile(&mut app);
        let no_body = app.world_mut().spawn(Transform::default()).id();
        let root = cube(&mut app, Vec3::new(20.0, 0.5, 0.0), ());
        let child = app
            .world_mut()
            .spawn((unit(), Transform::from_xyz(1.0, 0.0, 0.0), ChildOf(root)))
            .id();
        let kinematic = app
            .world_mut()
            .spawn((
                RigidBody::Kinematic,
                unit(),
                Transform::from_xyz(-20.0, 0.5, 0.0),
            ))
            .id();
        let gone = cube(&mut app, Vec3::new(0.0, 0.5, 20.0), ());
        for _ in 0..WARM {
            tick(&mut app);
        }
        app.world_mut().despawn(gone);
        let island = pile.bodies();
        let mut bodies = vec![no_body, child, pile.ground, kinematic, gone];
        bodies.extend(island.iter().copied());
        request(&mut app, bodies.clone());
        tick(&mut app);

        let refused = vec![
            SleepRefused {
                entity: no_body,
                reason: SleepRefusal::NoBody,
            },
            SleepRefused {
                entity: child,
                reason: SleepRefusal::NoBody,
            },
            SleepRefused {
                entity: pile.ground,
                reason: SleepRefusal::Static,
            },
            SleepRefused {
                entity: kinematic,
                reason: SleepRefusal::Kinematic,
            },
        ];
        let outcome = only_outcome(&app);
        assert_eq!(outcome.bodies, bodies, "{what}");
        assert_eq!(outcome.despawned, [gone], "{what}");
        assert_eq!(refusals(&outcome), Some(refused), "{what}");
        // Witness against partial success: nothing of the island was put to sleep.
        let ids: Vec<_> = island.iter().map(|&e| id(&mut app, e)).collect();
        assert!(
            !deactivated_in_step(&app, step_count(&app), &ids),
            "{what}: an island body was deactivated"
        );
        assert_eq!(awake_of(&mut app, &island), island, "{what}");
    }
}

#[cfg(feature = "character")]
#[test]
fn a_character_is_refused() {
    use oxijolt_bevy::{CharacterController, Collider};

    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app(substeps);
        ground(&mut app);
        let character = app
            .world_mut()
            .spawn((
                CharacterController::default(),
                Collider::capsule(0.5, 0.3).expect("a valid capsule"),
                Transform::from_xyz(0.0, 1.0, 0.0),
            ))
            .id();
        for _ in 0..WARM {
            tick(&mut app);
        }
        request(&mut app, vec![character]);
        tick(&mut app);
        let refused = vec![SleepRefused {
            entity: character,
            reason: SleepRefusal::Character,
        }];
        assert_eq!(refusals(&only_outcome(&app)), Some(refused), "{what}");
    }
}

/// How a request is held while waiting.
#[derive(Clone, Copy, Debug)]
enum Hold {
    Paused,
    RejectedTimestep,
}

/// One tick that does not step.
fn hold_tick(app: &mut App, hold: Hold) {
    match hold {
        Hold::Paused => tick(app),
        Hold::RejectedTimestep => {
            support::update_with_timestep(app, Duration::from_secs(2), 1);
        }
    }
}

/// Ends the hold and restores the 64 Hz timestep.
fn release(app: &mut App, hold: Hold) {
    match hold {
        Hold::Paused => {
            app.insert_resource(PhysicsPaused(false));
        }
        Hold::RejectedTimestep => {
            app.world_mut()
                .resource_mut::<Time<Fixed>>()
                .set_timestep(Duration::from_secs_f64(1.0 / support::HZ));
        }
    }
}

/// What happens to the left row cube while the request waits.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Change {
    None,
    Despawned,
    RigidBodyRemoved,
    RigidBodyReAdded,
    MadeKinematic,
}

#[test]
fn a_request_in_a_pause_waits_for_the_first_step() {
    let rows = [
        (Hold::Paused, Change::None),
        (Hold::RejectedTimestep, Change::None),
        (Hold::Paused, Change::Despawned),
        (Hold::Paused, Change::RigidBodyRemoved),
        (Hold::Paused, Change::RigidBodyReAdded),
        (Hold::Paused, Change::MadeKinematic),
    ];
    for substeps in SUBSTEPS {
        for (hold, change) in rows {
            let what = format!("substeps {substeps}, {hold:?}, {change:?}");
            let mut app = app(substeps);
            let pile = warm_pile(&mut app, WARM);
            let member = pile.row[0];
            request(&mut app, pile.bodies());
            if let Hold::Paused = hold {
                app.insert_resource(PhysicsPaused(true));
            }
            let steps = step_count(&app);
            for wait in 0..5 {
                match (wait, change) {
                    (1, Change::Despawned) => {
                        app.world_mut().despawn(member);
                    }
                    (1, Change::RigidBodyRemoved | Change::RigidBodyReAdded) => {
                        app.world_mut().entity_mut(member).remove::<RigidBody>();
                    }
                    (3, Change::RigidBodyReAdded) => {
                        app.world_mut()
                            .entity_mut(member)
                            .insert(RigidBody::Dynamic);
                    }
                    (1, Change::MadeKinematic) => {
                        app.world_mut()
                            .entity_mut(member)
                            .insert(RigidBody::Kinematic);
                    }
                    _ => {}
                }
                hold_tick(&mut app, hold);
                assert_eq!(step_count(&app), steps, "GATE broken: {what}: a step ran");
                assert!(
                    outcomes(&app).is_empty(),
                    "{what}: an outcome while waiting"
                );
                assert_eq!(awake_of(&mut app, &pile.rest()), pile.rest(), "{what}");
            }
            release(&mut app, hold);
            tick(&mut app);
            assert_eq!(step_count(&app), steps + 1, "GATE broken: {what}");
            let outcome = only_outcome(&app);
            match change {
                Change::None | Change::RigidBodyReAdded | Change::MadeKinematic => {
                    assert_eq!(parts(&outcome), ok(pile.bodies(), vec![]), "{what}");
                    assert_asleep(&mut app, &pile.bodies(), &what);
                }
                Change::Despawned => {
                    assert_eq!(parts(&outcome), ok(pile.bodies(), vec![member]), "{what}");
                    assert_asleep(&mut app, &pile.rest(), &what);
                }
                Change::RigidBodyRemoved => {
                    let refused = vec![SleepRefused {
                        entity: member,
                        reason: SleepRefusal::NoBody,
                    }];
                    assert_eq!(refusals(&outcome), Some(refused), "{what}");
                    assert_eq!(awake_of(&mut app, &pile.rest()), pile.rest(), "{what}");
                }
            }
        }
    }
}

#[test]
fn a_dynamic_compound_root_sleeps_whole() {
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let mut app = app(substeps);
        ground(&mut app);
        let root = cube(&mut app, Vec3::new(0.0, 0.5, 0.0), ());
        let child = app
            .world_mut()
            .spawn((unit(), Transform::from_xyz(1.0, 0.0, 0.0), ChildOf(root)))
            .id();
        for _ in 0..WARM {
            tick(&mut app);
        }
        assert!(active(&mut app, root), "GATE broken: {what}");
        assert!(support::body_of(&mut app, child).is_none(), "GATE broken");
        request(&mut app, vec![root]);
        tick(&mut app);
        assert_eq!(parts(&only_outcome(&app)), ok(vec![root], vec![]), "{what}");
        stays_asleep(&mut app, &[root], 60, &what);
    }
}

#[test]
fn the_body_put_to_sleep_renders_its_final_pose() {
    use interpolation_support::{bits, frame, native_pose, rendered_bits, steps};

    let mut app = interpolation_support::app(oxijolt_bevy::JoltSettings::default());
    sleep_support::ground(&mut app);
    let body = spinner(&mut app, Vec3::new(0.0, 0.5, 0.0));
    app.world_mut()
        .entity_mut(body)
        .insert(PhysicsInterpolation);
    frame(&mut app, steps(1, 1));
    frame(&mut app, steps(1, 1));
    frame(&mut app, steps(1, 3));
    // Witness: while it spins, a fractional frame renders between two ticks.
    assert_ne!(
        rendered_bits(&app, body),
        bits(native_pose(&mut app, body)),
        "GATE broken: no eased render"
    );
    app.world_mut()
        .commands()
        .queue(SleepBodies { bodies: vec![body] });
    app.world_mut().flush();
    assert_eq!(frame(&mut app, steps(1, 1)), 1, "GATE broken");
    assert_eq!(frame(&mut app, steps(1, 1)), 1, "GATE broken");
    for ns in [
        steps(1, 3),
        steps(1, 2),
        0,
        steps(5, 4),
        steps(1, 8),
        steps(3, 1),
    ] {
        frame(&mut app, ns);
        assert_eq!(
            rendered_bits(&app, body),
            bits(native_pose(&mut app, body)),
            "frame of {ns} ns"
        );
    }
}

/// One cell of the kept-contacts test: the pile with collision events is put to sleep with a far
/// spinner awake (Jolt's normal update) or as the only dynamic content (its early-out).
fn kept_contacts(far_spinner: bool, substeps: u32) {
    let what = format!("far spinner {far_spinner}, substeps {substeps}");
    let mut app = app(substeps);
    let pile = pile_with(&mut app, CollisionEventsEnabled);
    app.world_mut()
        .entity_mut(pile.ground)
        .insert(CollisionEventsEnabled);
    if far_spinner {
        spinner(&mut app, Vec3::new(4.0, 0.5, 4.0));
    }
    for _ in 0..WARM {
        tick(&mut app);
    }
    let starts_before = collected::<CollisionStart>(&app).len();
    request(&mut app, pile.bodies());
    tick(&mut app);
    let active_before = active_before_last_step(&app);
    assert_eq!(
        active_before > 0,
        far_spinner,
        "GATE broken: {what}: {active_before} active before the step"
    );
    let removed = collected::<oxijolt_bevy::StepEvents>(&app)
        .iter()
        .filter(|batch| batch.step() == step_count(&app) && !batch.is_maintenance())
        .flat_map(|batch| &batch.events().contacts)
        .filter(|event| matches!(event, oxijolt::ContactEvent::Removed(_)))
        .count();
    assert!(
        removed > 0,
        "GATE broken: {what}: no Removed in the request step"
    );
    for _ in 0..20 {
        tick(&mut app);
    }
    app.world_mut().spawn((
        RigidBody::Dynamic,
        ball(0.25),
        Transform::from_xyz(-1.0, 1.5, 0.0),
    ));
    assert!(
        ticks_until_awake(&mut app, &pile.bodies(), 60).is_some(),
        "GATE broken: {what}: the ball did not wake the pile"
    );
    for _ in 0..10 {
        tick(&mut app);
    }
    let mut pile_entities = pile.bodies();
    pile_entities.push(pile.ground);
    let in_pile = |a: Entity, b: Entity| pile_entities.contains(&a) && pile_entities.contains(&b);
    let ended: Vec<&CollisionEnd> = collected::<CollisionEnd>(&app)
        .iter()
        .filter(|end| in_pile(end.collider1, end.collider2))
        .collect();
    assert_eq!(ended, Vec::<&CollisionEnd>::new(), "{what}");
    let row: Vec<Entity> = vec![pile.ground, pile.row[0], pile.row[1], pile.row[2]];
    let restarted: Vec<&CollisionStart> = collected::<CollisionStart>(&app)[starts_before..]
        .iter()
        .filter(|start| row.contains(&start.collider1) && row.contains(&start.collider2))
        .collect();
    assert_eq!(restarted, Vec::<&CollisionStart>::new(), "{what}");
}

#[test]
fn the_slept_pile_keeps_its_contacts() {
    let mut failed = Vec::new();
    for far_spinner in [true, false] {
        for substeps in SUBSTEPS {
            let cell = format!("far spinner {far_spinner}, substeps {substeps}");
            if let Err(payload) = std::panic::catch_unwind(|| kept_contacts(far_spinner, substeps))
            {
                let message = payload
                    .downcast_ref::<String>()
                    .cloned()
                    .unwrap_or_else(|| "panicked".to_owned());
                failed.push(format!("{cell}: {message}"));
            }
        }
    }
    assert!(failed.is_empty(), "failed cells: {failed:?}");
}

#[test]
fn a_slept_breakable_joint_is_not_sampled_again() {
    const K: u16 = 4;
    let weight = 1000.0 * 9.81;
    for substeps in SUBSTEPS {
        let what = format!("substeps {substeps}");
        let rig = |app: &mut App| {
            let anchor = app
                .world_mut()
                .spawn((
                    RigidBody::Static,
                    unit(),
                    Transform::from_xyz(0.0, 2.0, 0.0),
                ))
                .id();
            let block = app
                .world_mut()
                .spawn((RigidBody::Dynamic, unit(), Transform::default()))
                .id();
            let settings = oxijolt::FixedConstraintSettings::new(
                RVec3::ZERO,
                oxijolt::Vec3::new(1.0, 0.0, 0.0),
                oxijolt::Vec3::new(0.0, 1.0, 0.0),
            );
            app.world_mut().spawn((
                oxijolt_bevy::FixedJoint::new(anchor, block, settings),
                BreakableJoint {
                    max_force: weight * 0.75,
                    max_torque: f32::INFINITY,
                    confirm_steps: K,
                },
            ));
            block
        };

        // Control: the weld breaks at step `n_b`.
        let mut control = app(substeps);
        rig(&mut control);
        let mut n_b = None;
        for _ in 0..30 {
            tick(&mut control);
            if let Some(broken) = collected::<JointBroken>(&control).first() {
                n_b = Some(broken.step);
                break;
            }
        }
        let n_b = n_b.expect("GATE broken: the control weld never broke");
        assert!(n_b > 1, "GATE broken: {what}: broke at step {n_b}");

        let mut app = app(substeps);
        let block = rig(&mut app);
        while step_count(&app) < n_b - 1 {
            tick(&mut app);
        }
        request(&mut app, vec![block]);
        for _ in 0..300 {
            tick(&mut app);
        }
        assert_eq!(
            parts(&only_outcome(&app)),
            ok(vec![block], vec![]),
            "{what}"
        );
        assert!(collected::<JointBroken>(&app).is_empty(), "{what}");
    }
}

/// In `FixedUpdate`, chained: each queues its request at the script's tick.
fn first_request(script: Res<Script>, mut commands: Commands) {
    if script.count + 1 == script.at {
        commands.queue(SleepBodies {
            bodies: script.first.clone(),
        });
    }
}

fn second_request(mut script: ResMut<Script>, mut commands: Commands) {
    script.count += 1;
    if script.count == script.at
        && let Some(bodies) = script.request.clone()
    {
        commands.queue(SleepBodies { bodies });
    }
}

#[test]
fn outcomes_follow_command_order() {
    let mut app = app(1);
    app.init_resource::<Script>()
        .add_systems(FixedUpdate, (first_request, second_request).chain());
    let pile = pile(&mut app);
    // The first request is refused (the ground), the second is accepted.
    let first = vec![pile.ground];
    let second = pile.bodies();
    *app.world_mut().resource_mut::<Script>() = Script {
        at: WARM as u64,
        count: 0,
        request: Some(second.clone()),
        despawn: vec![],
        first: first.clone(),
    };
    for _ in 0..WARM {
        tick(&mut app);
    }
    let all = outcomes(&app);
    let bodies: Vec<Vec<Entity>> = all.iter().map(|outcome| outcome.bodies.clone()).collect();
    assert_eq!(bodies, [first, second]);
    assert!(all[0].result.is_err() && all[1].result.is_ok(), "{all:?}");
}
