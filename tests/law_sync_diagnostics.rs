//! Law 5, sync diagnostics: a rejected kinematic target is reported once per target however many
//! ticks an update runs, and a `Transform`, `LinearVelocity` or `AngularVelocity` removed from a
//! live body is reported once per missing period while the body keeps simulating.

mod support;

use std::time::Duration;

use bevy::prelude::*;
use oxijolt::{BodyError, BodyId, RVec3, WorldSettings};
use oxijolt_bevy::{
    AngularVelocity, BodyInputError, BodyInputRejected, Collider, ExternalForce, ExternalImpulse,
    ExternalTorque, JoltSettings, JoltWorld, LinearVelocity, PhysicsPaused, RigidBody, Teleport,
};
use support::{DT, NativeState, body_of, collect, collected, native, update, update_with_timestep};

/// Jolt's default linear and angular damping (1/s) of a dynamic body.
const DAMPING: f64 = 0.05;

/// The radius of every test sphere, in meters.
const RADIUS: f32 = 0.5;

/// A kinematic target 10 m away: 640 m/s at 64 Hz, above Jolt's 500 m/s limit.
const FAR: Transform = Transform::from_xyz(10.0, 0.0, 0.0);

fn zero_gravity() -> JoltSettings {
    JoltSettings::new(WorldSettings::default().gravity(oxijolt::Vec3::ZERO))
}

fn spawn(app: &mut App, motion: RigidBody, at: Vec3, extra: impl Bundle) -> Entity {
    app.world_mut()
        .spawn((
            motion,
            Collider::sphere(RADIUS).expect("valid radius"),
            Transform::from_translation(at),
            extra,
        ))
        .id()
}

fn created(app: &mut App, entity: Entity) -> BodyId {
    body_of(app, entity).expect("GATE broken: the body was not created")
}

fn state(app: &App, id: BodyId) -> NativeState {
    native(app, id).expect("GATE broken: the body is not native")
}

fn set_transform(app: &mut App, entity: Entity, transform: Transform) {
    *app.world_mut()
        .get_mut::<Transform>(entity)
        .expect("Transform") = transform;
}

/// One tick of damping, `max(0, 1 - c·dt)`.
fn damp() -> f64 {
    (1.0 - DAMPING * f64::from(DT)).max(0.0)
}

fn mass(app: &App, id: BodyId) -> f64 {
    let body = app
        .world()
        .resource::<JoltWorld>()
        .body(id)
        .expect("native");
    f64::from(body.mass().expect("a dynamic body has a mass"))
}

fn set_paused(app: &mut App, paused: bool) {
    app.world_mut().resource_mut::<PhysicsPaused>().0 = paused;
}

fn set_virtual_paused(app: &mut App, paused: bool) {
    let mut time = app.world_mut().resource_mut::<Time<Virtual>>();
    if paused {
        time.pause();
    } else {
        time.unpause();
    }
}

fn transform(app: &App, entity: Entity) -> Transform {
    *app.world().get::<Transform>(entity).expect("Transform")
}

/// A world position rounded to the `f32` a `Transform` holds.
#[allow(
    clippy::unnecessary_cast,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
fn narrow(position: RVec3) -> Vec3 {
    Vec3::new(position.x as f32, position.y as f32, position.z as f32)
}

fn bits(v: Vec3) -> [u32; 3] {
    v.to_array().map(f32::to_bits)
}

fn position_bits(position: RVec3) -> [u32; 3] {
    bits(narrow(position))
}

fn rotation_bits(rotation: oxijolt::Quat) -> [u32; 4] {
    [rotation.x, rotation.y, rotation.z, rotation.w].map(f32::to_bits)
}

fn assert_close(actual: f64, expected: f64, relative: f64, what: &str) {
    let error = (actual - expected).abs();
    assert!(
        error <= relative * expected.abs(),
        "{what}: {actual} vs {expected} (error {error})"
    );
}

fn jolt_bits(v: oxijolt::Vec3) -> [u32; 3] {
    [v.x, v.y, v.z].map(f32::to_bits)
}

/// A world position widened to `f64` per axis.
#[allow(
    clippy::useless_conversion,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
fn wide(position: RVec3) -> [f64; 3] {
    [position.x, position.y, position.z].map(f64::from)
}

fn assert_kinematic_rejections(app: &App, expected: usize) {
    let messages = collected::<BodyInputRejected>(app);
    assert_eq!(messages.len(), expected, "{messages:?}");
    for message in messages {
        assert!(
            matches!(
                message.error,
                BodyInputError::KinematicTarget(BodyError::InvalidValue(_))
            ),
            "{message:?}"
        );
    }
}

/// A zero-gravity app with a created kinematic sphere at the origin and the rejections collected.
fn kinematic_mover() -> (App, Entity, BodyId) {
    let mut app = support::app(zero_gravity());
    collect::<BodyInputRejected>(&mut app);
    let mover = spawn(&mut app, RigidBody::Kinematic, Vec3::ZERO, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, mover);
    (app, mover, id)
}

/// The target the per-tick driver writes to the entity named by `Driven`.
#[derive(Resource)]
struct Driven(Entity);

fn drive_far(driven: Res<Driven>, mut transforms: Query<&mut Transform>) {
    if let Ok(mut transform) = transforms.get_mut(driven.0) {
        *transform = FAR;
    }
}

#[test]
fn rejected_kinematic_target_is_reported_once_across_multi_tick_updates() {
    let (mut app, mover, id) = kinematic_mover();
    for _ in 0..3 {
        set_transform(&mut app, mover, FAR);
        update(&mut app, 7, 7);
    }
    assert_kinematic_rejections(&app, 1);
    let now = state(&app, id);
    assert_eq!(wide(now.position), [0.0; 3]);
    assert_eq!(jolt_bits(now.linear), [0; 3]);
    assert_eq!(jolt_bits(now.angular), [0; 3]);
}

#[test]
fn rejected_kinematic_target_written_every_tick_is_reported_once() {
    let (mut app, mover, id) = kinematic_mover();
    app.insert_resource(Driven(mover))
        .add_systems(FixedUpdate, drive_far);
    for _ in 0..3 {
        update(&mut app, 7, 7);
    }
    assert_kinematic_rejections(&app, 1);
    assert_eq!(wide(state(&app, id).position), [0.0; 3]);
}

#[test]
fn rejection_memory_resets_only_after_an_accepted_user_target() {
    let (mut app, mover, id) = kinematic_mover();
    set_transform(&mut app, mover, FAR);
    update(&mut app, 7, 7);
    assert_kinematic_rejections(&app, 1);

    // 3.2 m/s at 64 Hz: reachable.
    set_transform(&mut app, mover, Transform::from_xyz(0.05, 0.0, 0.0));
    update(&mut app, 1, 1);
    let x = wide(state(&app, id).position)[0];
    assert!((x - 0.05).abs() <= 1e-5, "accepted target reached: {x}");
    assert_kinematic_rejections(&app, 1);

    set_transform(&mut app, mover, FAR);
    update(&mut app, 7, 7);
    assert_kinematic_rejections(&app, 2);
}

/// The rejection messages collected so far as `(entity, body, error)`.
fn rejections(app: &App) -> Vec<(Entity, BodyId, BodyInputError)> {
    collected::<BodyInputRejected>(app)
        .iter()
        .map(|message| (message.entity, message.body, message.error))
        .collect()
}

/// Asserts that `count` messages were collected and that each is `expected` on `entity`.
fn assert_removals(app: &App, entity: Entity, expected: BodyInputError, count: usize) {
    let messages = rejections(app);
    assert_eq!(messages.len(), count, "{messages:?}");
    for (from, _, error) in messages {
        assert_eq!((from, error), (entity, expected));
    }
}

/// A zero-gravity app with a created dynamic sphere at the origin, `extra` on it, and the
/// rejections collected.
fn dynamic_ball(extra: impl Bundle) -> (App, Entity, BodyId) {
    let mut app = support::app(zero_gravity());
    collect::<BodyInputRejected>(&mut app);
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, extra);
    update(&mut app, 1, 1);
    let id = created(&mut app, ball);
    (app, ball, id)
}

/// The force (N) and torque (N·m) of the removal tests: enough to keep a 0.5 m sphere far above
/// Jolt's sleep threshold over the test.
const LOAD: f32 = 1000.0;

#[test]
fn removed_linear_velocity_is_reported_once_and_other_inputs_apply() {
    let (mut app, ball, id) = dynamic_ball(ExternalForce(Vec3::new(LOAD, 0.0, 0.0)));
    app.world_mut().entity_mut(ball).remove::<LinearVelocity>();
    let mut previous = state(&app, id).linear.x;
    for _ in 0..3 {
        update(&mut app, 7, 7);
        let now = state(&app, id).linear.x;
        assert!(
            now > previous,
            "the force is applied: {now} after {previous}"
        );
        previous = now;
    }
    assert_removals(&app, ball, BodyInputError::LinearVelocityRemoved, 1);
    assert_eq!(body_of(&mut app, ball), Some(id), "the body stays live");
    assert!(
        app.world().get::<LinearVelocity>(ball).is_none(),
        "nothing is re-inserted"
    );

    app.world_mut()
        .get_mut::<AngularVelocity>(ball)
        .expect("AngularVelocity")
        .0 = Vec3::new(0.0, 1.0, 0.0);
    update(&mut app, 1, 1);
    let native_angular = state(&app, id).angular;
    assert_close(f64::from(native_angular.y), damp(), 1e-5, "angular write");
    let angular = app.world().get::<AngularVelocity>(ball).expect("velocity");
    assert_eq!(
        bits(angular.0),
        jolt_bits(native_angular),
        "angular readback"
    );

    let m = mass(&app, id);
    let before = f64::from(state(&app, id).linear.x);
    app.world_mut()
        .entity_mut(ball)
        .insert(ExternalImpulse(Vec3::new(1.0, 0.0, 0.0)));
    update(&mut app, 1, 1);
    let after = f64::from(state(&app, id).linear.x);
    let dt = f64::from(DT);
    let expected = (before + 1.0 / m + dt * f64::from(LOAD) / m) * damp();
    assert_close(after, expected, 1e-5, "impulse and force");
    assert_eq!(
        app.world().get::<ExternalImpulse>(ball),
        Some(&ExternalImpulse(Vec3::ZERO))
    );
    assert_removals(&app, ball, BodyInputError::LinearVelocityRemoved, 1);
}

#[test]
fn removed_angular_velocity_is_reported_once_and_other_inputs_apply() {
    let (mut app, ball, id) = dynamic_ball(ExternalTorque(Vec3::new(0.0, LOAD, 0.0)));
    app.world_mut().entity_mut(ball).remove::<AngularVelocity>();
    let mut previous = state(&app, id).angular.y;
    for _ in 0..3 {
        update(&mut app, 7, 7);
        let now = state(&app, id).angular.y;
        assert!(
            now > previous,
            "the torque is applied: {now} after {previous}"
        );
        previous = now;
    }
    assert_removals(&app, ball, BodyInputError::AngularVelocityRemoved, 1);
    assert_eq!(body_of(&mut app, ball), Some(id), "the body stays live");
    assert!(
        app.world().get::<AngularVelocity>(ball).is_none(),
        "nothing is re-inserted"
    );

    app.world_mut()
        .get_mut::<LinearVelocity>(ball)
        .expect("LinearVelocity")
        .0 = Vec3::new(1.0, 0.0, 0.0);
    update(&mut app, 1, 1);
    let native_linear = state(&app, id).linear;
    assert_close(f64::from(native_linear.x), damp(), 1e-5, "linear write");
    let linear = app.world().get::<LinearVelocity>(ball).expect("velocity");
    assert_eq!(bits(linear.0), jolt_bits(native_linear), "linear readback");

    let m = mass(&app, id);
    let before = f64::from(native_linear.x);
    app.world_mut()
        .entity_mut(ball)
        .insert(ExternalImpulse(Vec3::new(1.0, 0.0, 0.0)));
    update(&mut app, 1, 1);
    let after = f64::from(state(&app, id).linear.x);
    assert_close(after, (before + 1.0 / m) * damp(), 1e-5, "impulse");
    assert_eq!(
        app.world().get::<ExternalImpulse>(ball),
        Some(&ExternalImpulse(Vec3::ZERO))
    );
    update(&mut app, 1, 1);
    let next = f64::from(state(&app, id).linear.x);
    assert_close(next, after * damp(), 1e-5, "the impulse is consumed once");
    assert_removals(&app, ball, BodyInputError::AngularVelocityRemoved, 1);
}

#[test]
fn removed_transform_is_reported_once_and_the_body_keeps_simulating() {
    let mut app = support::app(JoltSettings::default());
    collect::<BodyInputRejected>(&mut app);
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::Y * 50.0, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, ball);
    app.world_mut().entity_mut(ball).remove::<Transform>();
    let mut height = wide(state(&app, id).position)[1];
    let mut velocity = app.world().get::<LinearVelocity>(ball).expect("velocity").0;
    for _ in 0..3 {
        update(&mut app, 7, 7);
        let now = wide(state(&app, id).position)[1];
        assert!(now < height, "the body keeps falling: {now} after {height}");
        height = now;
        let read = app.world().get::<LinearVelocity>(ball).expect("velocity").0;
        assert!(
            read.y < 0.0 && read != velocity,
            "velocity readback: {read}"
        );
        velocity = read;
    }
    assert_removals(&app, ball, BodyInputError::TransformRemoved, 1);
    assert!(
        app.world().get::<Transform>(ball).is_none(),
        "nothing is re-inserted"
    );
    assert_eq!(body_of(&mut app, ball), Some(id), "the body stays live");
}

/// The kinematic body the `nudge` system moves `+0.1` m in x per tick, if any.
#[derive(Resource)]
struct Nudged(Option<Entity>);

fn nudge(nudged: Res<Nudged>, mut transforms: Query<&mut Transform>) {
    if let Some(entity) = nudged.0
        && let Ok(mut transform) = transforms.get_mut(entity)
    {
        transform.translation.x += 0.1;
    }
}

#[test]
fn kinematic_without_transform_stops_where_it_is() {
    let (mut app, mover, id) = kinematic_mover();
    app.insert_resource(Nudged(Some(mover)))
        .add_systems(FixedUpdate, nudge);
    for _ in 0..3 {
        update(&mut app, 1, 1);
    }
    let moving = state(&app, id);
    assert!(
        moving.linear.x > 1.0,
        "GATE broken: the body is not moving ({:?})",
        moving.linear
    );

    app.world_mut().resource_mut::<Nudged>().0 = None;
    app.world_mut().entity_mut(mover).remove::<Transform>();
    update(&mut app, 1, 1);
    let stopped = state(&app, id);
    assert_eq!(jolt_bits(stopped.linear), [0; 3]);
    assert_eq!(jolt_bits(stopped.angular), [0; 3]);
    let velocity = app.world().get::<LinearVelocity>(mover).expect("velocity");
    assert_eq!(bits(velocity.0), [0; 3]);

    update(&mut app, 7, 7);
    let still = state(&app, id);
    assert_eq!(wide(still.position), wide(stopped.position));
    assert_eq!(jolt_bits(still.linear), [0; 3]);
    assert_removals(&app, mover, BodyInputError::TransformRemoved, 1);
}

#[test]
fn simultaneous_removals_are_reported_once_each_in_field_order() {
    let mut app = support::app(zero_gravity());
    collect::<BodyInputRejected>(&mut app);
    let a = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    let b = spawn(&mut app, RigidBody::Dynamic, Vec3::new(5.0, 0.0, 0.0), ());
    update(&mut app, 1, 1);
    let (id_a, id_b) = (created(&mut app, a), created(&mut app, b));
    assert!(id_a.to_raw() < id_b.to_raw(), "GATE broken: A is not first");

    app.world_mut()
        .entity_mut(a)
        .remove::<(Transform, LinearVelocity, AngularVelocity)>();
    app.world_mut().entity_mut(b).remove::<LinearVelocity>();
    update(&mut app, 7, 7);
    let expected = vec![
        (a, id_a, BodyInputError::TransformRemoved),
        (a, id_a, BodyInputError::LinearVelocityRemoved),
        (a, id_a, BodyInputError::AngularVelocityRemoved),
        (b, id_b, BodyInputError::LinearVelocityRemoved),
    ];
    assert_eq!(rejections(&app), expected);
    update(&mut app, 7, 7);
    update(&mut app, 7, 7);
    assert_eq!(rejections(&app), expected, "no repeats");

    app.world_mut().entity_mut(a).insert((
        Transform::from_xyz(0.0, 0.0, 0.0),
        LinearVelocity(Vec3::ZERO),
        AngularVelocity(Vec3::ZERO),
    ));
    update(&mut app, 1, 1);
    assert_eq!(rejections(&app), expected, "re-insertion is not reported");
    app.world_mut().entity_mut(a).remove::<LinearVelocity>();
    update(&mut app, 1, 1);
    let messages = rejections(&app);
    assert_eq!(messages.len(), 5, "{messages:?}");
    assert_eq!(
        messages[4],
        (a, id_a, BodyInputError::LinearVelocityRemoved),
        "a second removal is reported again"
    );
}

#[test]
fn removed_angular_velocity_rearms_after_reinsertion() {
    let (mut app, ball, _) = dynamic_ball(());
    app.world_mut().entity_mut(ball).remove::<AngularVelocity>();
    update(&mut app, 7, 7);
    app.world_mut()
        .entity_mut(ball)
        .insert(AngularVelocity(Vec3::ZERO));
    update(&mut app, 1, 1);
    app.world_mut().entity_mut(ball).remove::<AngularVelocity>();
    update(&mut app, 7, 7);
    assert_removals(&app, ball, BodyInputError::AngularVelocityRemoved, 2);
}

#[test]
fn removed_transform_rearms_after_reinsertion() {
    let (mut app, ball, _) = dynamic_ball(());
    app.world_mut().entity_mut(ball).remove::<Transform>();
    update(&mut app, 7, 7);
    app.world_mut()
        .entity_mut(ball)
        .insert(Transform::from_xyz(1.0, 0.0, 0.0));
    update(&mut app, 1, 1);
    app.world_mut().entity_mut(ball).remove::<Transform>();
    update(&mut app, 7, 7);
    assert_removals(&app, ball, BodyInputError::TransformRemoved, 2);
}

/// How a removal test makes its tick not step.
#[derive(Clone, Copy, Debug)]
enum NoStep {
    Paused,
    InvalidTimestep,
}

fn removal_on_non_stepping_tick(how: NoStep) {
    let (mut app, ball, id) = dynamic_ball(());
    let m = mass(&app, id);
    let force = 10.0;
    app.world_mut().entity_mut(ball).insert((
        ExternalImpulse(Vec3::X),
        ExternalForce(Vec3::new(force, 0.0, 0.0)),
    ));
    app.world_mut().entity_mut(ball).remove::<LinearVelocity>();
    match how {
        NoStep::Paused => {
            set_paused(&mut app, true);
            update(&mut app, 1, 1);
        }
        NoStep::InvalidTimestep => update_with_timestep(&mut app, Duration::from_secs(2), 1),
    }
    assert_removals(&app, ball, BodyInputError::LinearVelocityRemoved, 1);
    assert_eq!(
        app.world().get::<ExternalImpulse>(ball),
        Some(&ExternalImpulse(Vec3::X)),
        "{how:?}: the impulse waits"
    );
    assert_eq!(
        jolt_bits(state(&app, id).linear),
        [0; 3],
        "{how:?}: no load"
    );

    match how {
        NoStep::Paused => {
            set_paused(&mut app, false);
            update(&mut app, 1, 1);
        }
        NoStep::InvalidTimestep => {
            update_with_timestep(&mut app, Duration::from_secs_f64(1.0 / 64.0), 1);
        }
    }
    let dt = f64::from(DT);
    let expected = (1.0 / m + dt * f64::from(force) / m) * damp();
    let x = f64::from(state(&app, id).linear.x);
    assert_close(x, expected, 1e-5, &format!("{how:?}: loads applied once"));
    assert_eq!(
        app.world().get::<ExternalImpulse>(ball),
        Some(&ExternalImpulse(Vec3::ZERO))
    );
    assert_removals(&app, ball, BodyInputError::LinearVelocityRemoved, 1);
}

#[test]
fn removal_is_observed_on_non_stepping_ticks_without_consuming_inputs() {
    removal_on_non_stepping_tick(NoStep::Paused);
    removal_on_non_stepping_tick(NoStep::InvalidTimestep);
}

#[test]
fn virtual_pause_defers_the_removal_report() {
    let (mut app, ball, _) = dynamic_ball(());
    set_virtual_paused(&mut app, true);
    app.world_mut().entity_mut(ball).remove::<Transform>();
    update(&mut app, 1, 0);
    assert_removals(&app, ball, BodyInputError::TransformRemoved, 0);

    set_virtual_paused(&mut app, false);
    update(&mut app, 1, 1);
    assert_removals(&app, ball, BodyInputError::TransformRemoved, 1);
}

#[test]
fn reinserted_components_are_ordinary_inputs() {
    let mut app = support::app(zero_gravity());
    collect::<BodyInputRejected>(&mut app);
    let start = LinearVelocity(Vec3::new(1.0, 0.0, 0.0));
    let subject = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, start);
    let twin = spawn(&mut app, RigidBody::Dynamic, Vec3::Y * 10.0, start);
    let control = spawn(&mut app, RigidBody::Dynamic, Vec3::Y * 20.0, start);
    update(&mut app, 1, 1);
    let subject_id = created(&mut app, subject);
    let twin_id = created(&mut app, twin);
    let control_id = created(&mut app, control);

    // Differing velocity bits are written.
    app.world_mut()
        .entity_mut(subject)
        .remove::<LinearVelocity>();
    update(&mut app, 7, 7);
    app.world_mut()
        .entity_mut(subject)
        .insert(LinearVelocity(Vec3::ZERO));
    update(&mut app, 1, 1);
    assert_eq!(jolt_bits(state(&app, subject_id).linear), [0; 3]);

    // The same velocity bits are not written: the twin evolves exactly like the control.
    let v = *app.world().get::<LinearVelocity>(twin).expect("velocity");
    app.world_mut().entity_mut(twin).remove::<LinearVelocity>();
    update(&mut app, 7, 7);
    app.world_mut().entity_mut(twin).insert(v);
    update(&mut app, 1, 1);
    let twin_linear = jolt_bits(state(&app, twin_id).linear);
    assert_eq!(twin_linear, jolt_bits(state(&app, control_id).linear));
    assert_ne!(
        twin_linear,
        bits(v.0),
        "GATE broken: the velocity did not decay"
    );

    // A remove-and-insert between two ticks is never observed; differing bits teleport.
    set_paused(&mut app, true);
    let placed = Transform::from_xyz(3.0, 4.0, 5.0);
    app.world_mut().entity_mut(subject).remove::<Transform>();
    app.world_mut().entity_mut(subject).insert(placed);
    update(&mut app, 1, 1);
    assert_eq!(
        position_bits(state(&app, subject_id).position),
        bits(placed.translation)
    );
    set_paused(&mut app, false);

    // The same Transform bits are not written: no pose reset.
    app.world_mut()
        .get_mut::<LinearVelocity>(subject)
        .expect("velocity")
        .0 = Vec3::new(1.0, 0.0, 0.0);
    update(&mut app, 1, 1);
    let at_removal = transform(&app, subject);
    app.world_mut().entity_mut(subject).remove::<Transform>();
    update(&mut app, 7, 7);
    let before = wide(state(&app, subject_id).position)[0];
    assert!(
        before > f64::from(at_removal.translation.x),
        "GATE broken: the body is not moving"
    );
    app.world_mut().entity_mut(subject).insert(at_removal);
    update(&mut app, 1, 1);
    let after = wide(state(&app, subject_id).position)[0];
    assert!(after > before, "no pose reset: {after} after {before}");

    let seen: Vec<_> = rejections(&app)
        .into_iter()
        .map(|(entity, _, error)| (entity, error))
        .collect();
    assert_eq!(
        seen,
        vec![
            (subject, BodyInputError::LinearVelocityRemoved),
            (twin, BodyInputError::LinearVelocityRemoved),
            (subject, BodyInputError::TransformRemoved),
        ]
    );
}

/// A dynamic sphere moving at 1 m/s loses its `Transform` and gets a `Teleport`. The marker waits
/// until a `Transform` comes back: `target`, or with `None` the one it had at removal.
fn teleport_case(target: Option<Transform>) {
    let (mut app, ball, id) = dynamic_ball(LinearVelocity(Vec3::new(1.0, 0.0, 0.0)));
    let cached = transform(&app, ball);
    app.world_mut().entity_mut(ball).remove::<Transform>();
    app.world_mut().entity_mut(ball).insert(Teleport);
    let x = wide(state(&app, id).position)[0];
    update(&mut app, 7, 7);
    assert!(
        app.world().get::<Teleport>(ball).is_some(),
        "the teleport waits"
    );
    assert!(
        wide(state(&app, id).position)[0] > x,
        "the body keeps moving"
    );

    set_paused(&mut app, true);
    let target = target.unwrap_or(cached);
    app.world_mut().entity_mut(ball).insert(target);
    update(&mut app, 1, 1);
    let now = state(&app, id);
    assert_eq!(position_bits(now.position), bits(target.translation));
    assert_eq!(
        rotation_bits(now.rotation),
        target.rotation.to_array().map(f32::to_bits)
    );
    assert!(
        app.world().get::<Teleport>(ball).is_none(),
        "the marker is consumed"
    );
    assert_removals(&app, ball, BodyInputError::TransformRemoved, 1);
}

#[test]
fn teleport_waits_for_a_transform() {
    teleport_case(Some(Transform::from_xyz(0.0, 2.0, 0.0)));
    teleport_case(None);
}
