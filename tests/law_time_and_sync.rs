//! Law 5: time and sync. Steps run only on fixed ticks that step, both pauses stop the step,
//! invalid timesteps are typed and keep every pending input, `PhysicsStep` counts only executed
//! steps, a body's final sleep pose reaches its `Transform`, and the D10 inputs (teleports,
//! velocities, kinematic targets, persistent forces and torques, one-shot impulses) reach Jolt
//! exactly as documented.

mod support;

use std::time::Duration;

use bevy::prelude::*;
use oxijolt::{BodyError, BodyId, RVec3, StepError, WorldSettings};
use oxijolt_bevy::{
    AngularVelocity, BodyInputError, BodyInputRejected, Collider, ExternalForce, ExternalImpulse,
    ExternalTorque, JoltDiagnostics, JoltInitError, JoltPlugin, JoltSettings, JoltWorld,
    LinearVelocity, PhysicsPaused, PhysicsStep, RigidBody, Teleport,
};
use support::{DT, NativeState, body_of, collect, collected, native, update, update_with_timestep};

/// Jolt's default linear and angular damping (1/s) of a dynamic body.
const DAMPING: f64 = 0.05;

/// The radius of every test sphere, in meters.
const RADIUS: f32 = 0.5;

/// The bound on single ticks a slow body needs to fall asleep.
const SLEEP_BOUND: u32 = 128;

/// One tick of damping, `max(0, 1 - c·dt)`.
fn damp() -> f64 {
    (1.0 - DAMPING * f64::from(DT)).max(0.0)
}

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

fn physics_step(app: &App) -> u64 {
    app.world().resource::<PhysicsStep>().get()
}

fn diagnostics(app: &App) -> &JoltDiagnostics {
    app.world().resource::<JoltDiagnostics>()
}

fn transform(app: &App, entity: Entity) -> Transform {
    *app.world().get::<Transform>(entity).expect("Transform")
}

fn set_transform(app: &mut App, entity: Entity, transform: Transform) {
    *app.world_mut()
        .get_mut::<Transform>(entity)
        .expect("Transform") = transform;
}

/// A world position widened to `f64` per axis.
#[allow(
    clippy::useless_conversion,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
fn wide(position: RVec3) -> [f64; 3] {
    [position.x, position.y, position.z].map(f64::from)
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

fn jolt_bits(v: oxijolt::Vec3) -> [u32; 3] {
    [v.x, v.y, v.z].map(f32::to_bits)
}

fn position_bits(position: RVec3) -> [u32; 3] {
    bits(narrow(position))
}

fn rotation_bits(rotation: oxijolt::Quat) -> [u32; 4] {
    [rotation.x, rotation.y, rotation.z, rotation.w].map(f32::to_bits)
}

fn norm(v: oxijolt::Vec3) -> f32 {
    (v.x * v.x + v.y * v.y + v.z * v.z).sqrt()
}

fn assert_close(actual: f64, expected: f64, relative: f64, absolute: f64, what: &str) {
    let error = (actual - expected).abs();
    assert!(
        error <= absolute.max(relative * expected.abs()),
        "{what}: {actual} vs {expected} (error {error})"
    );
}

/// Single ticks until the body of `entity` sleeps; returns its id and its native position in the
/// tick before the deactivating one.
fn fall_asleep(app: &mut App, entity: Entity) -> (BodyId, RVec3) {
    let id = created(app, entity);
    let mut previous = state(app, id).position;
    for _ in 0..SLEEP_BOUND {
        update(app, 1, 1);
        let now = state(app, id);
        if !now.active {
            return (id, previous);
        }
        previous = now.position;
    }
    panic!("GATE broken: the body did not fall asleep within {SLEEP_BOUND} ticks");
}

/// A zero-gravity app with a dynamic sphere that drifted slowly and fell asleep.
fn sleeper() -> (App, Entity, BodyId) {
    let mut app = support::app(zero_gravity());
    let entity = spawn(
        &mut app,
        RigidBody::Dynamic,
        Vec3::new(1.0, 2.0, 3.0),
        LinearVelocity(Vec3::new(0.01, 0.0, 0.0)),
    );
    update(&mut app, 1, 1);
    let (id, _) = fall_asleep(&mut app, entity);
    (app, entity, id)
}

#[test]
fn zero_one_and_many_ticks_step_exactly() {
    let mut app = support::app(JoltSettings::default());
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::Y * 10.0, ());
    update(&mut app, 1, 1);
    assert_eq!(physics_step(&app), 1);
    assert_eq!(diagnostics(&app).steps_this_frame(), 1);

    let mut expected_step = 1;
    for (k, ticks) in [(0, 0), (1, 1), (7, 7), (0, 0), (1, 1)] {
        let before = transform(&app, ball);
        update(&mut app, k, ticks);
        expected_step += ticks;
        assert_eq!(physics_step(&app), expected_step, "after an update of {k}");
        assert_eq!(
            u64::from(diagnostics(&app).steps_this_frame()),
            ticks,
            "steps this frame after an update of {k}"
        );
        let after = transform(&app, ball);
        assert_eq!(
            after.translation != before.translation,
            ticks > 0,
            "the falling body moves only in updates with ticks"
        );
    }
}

#[test]
fn virtual_pause_runs_no_physics() {
    let mut app = support::app(JoltSettings::default());
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::Y * 10.0, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, ball);
    let step = physics_step(&app);
    let prepares = diagnostics(&app).prepares();
    let pose = state(&app, id).position;
    let before = transform(&app, ball);

    set_virtual_paused(&mut app, true);
    let late = spawn(&mut app, RigidBody::Dynamic, Vec3::new(5.0, 10.0, 0.0), ());
    for _ in 0..5 {
        update(&mut app, 1, 0);
        assert_eq!(physics_step(&app), step);
        assert_eq!(diagnostics(&app).prepares(), prepares);
        assert_eq!(wide(state(&app, id).position), wide(pose));
        assert_eq!(transform(&app, ball), before);
        assert_eq!(body_of(&mut app, late), None, "no creation while paused");
    }

    set_virtual_paused(&mut app, false);
    update(&mut app, 1, 1);
    assert_eq!(physics_step(&app), step + 1);
    assert!(body_of(&mut app, late).is_some(), "created on resume");
}

#[test]
fn physics_paused_runs_prepare_and_teleports_only() {
    let mut app = support::app(JoltSettings::default());
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::Y * 10.0, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, ball);
    let step = physics_step(&app);

    set_paused(&mut app, true);
    let late = spawn(&mut app, RigidBody::Dynamic, Vec3::new(5.0, 10.0, 0.0), ());
    let before = state(&app, id);
    update(&mut app, 1, 1);
    assert!(
        body_of(&mut app, late).is_some(),
        "Prepare creates while paused"
    );
    assert_eq!(physics_step(&app), step);
    let after = state(&app, id);
    assert_eq!(wide(after.position), wide(before.position), "no step");
    assert_eq!(jolt_bits(after.linear), jolt_bits(before.linear));

    let moved = Transform::from_xyz(-4.0, 6.0, 2.0);
    set_transform(&mut app, ball, moved);
    update(&mut app, 1, 1);
    assert_eq!(
        position_bits(state(&app, id).position),
        bits(moved.translation),
        "the pose write reaches Jolt while paused"
    );

    let velocity_before = state(&app, id).linear;
    app.world_mut()
        .get_mut::<LinearVelocity>(ball)
        .expect("LinearVelocity")
        .0 = Vec3::new(1.0, 0.0, 0.0);
    update(&mut app, 1, 1);
    assert_eq!(
        jolt_bits(state(&app, id).linear),
        jolt_bits(velocity_before),
        "a velocity write waits for a tick that steps"
    );
    assert_eq!(physics_step(&app), step);

    set_paused(&mut app, false);
    update(&mut app, 1, 1);
    assert_eq!(physics_step(&app), step + 1);
    let first = f64::from(state(&app, id).linear.x);
    assert_close(first, damp(), 1e-6, 0.0, "velocity applied on unpause");
    update(&mut app, 1, 1);
    let second = f64::from(state(&app, id).linear.x);
    assert_close(second, first * damp(), 1e-6, 0.0, "velocity applied once");
}

#[test]
fn invalid_substeps_are_a_typed_init_error() {
    for substeps in [0, 5] {
        assert!(
            matches!(
                JoltPlugin::new(JoltSettings::default().with_substeps(substeps)),
                Err(JoltInitError::InvalidSubsteps(n)) if n == substeps
            ),
            "substeps {substeps}"
        );
    }
    let mut app = support::app(JoltSettings::default().with_substeps(4));
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::Y * 10.0, ());
    update(&mut app, 1, 1);
    assert_eq!(physics_step(&app), 1);
    assert_eq!(diagnostics(&app).step_error(), None);
    let id = created(&mut app, ball);
    assert!(
        wide(state(&app, id).position)[1] < 10.0,
        "four substeps step"
    );
}

/// Pending impulse, velocity and force survive a rejected timestep and apply once on recovery.
fn invalid_timestep_case(settings: JoltSettings, bad: Duration) {
    let mut app = support::app(settings);
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, ball);
    let m = mass(&app, id);
    app.world_mut().entity_mut(ball).insert((
        ExternalImpulse(Vec3::new(5.0, 0.0, 0.0)),
        LinearVelocity(Vec3::new(1.0, 0.0, 0.0)),
        ExternalForce(Vec3::new(10.0, 0.0, 0.0)),
    ));
    let step = physics_step(&app);
    let prepares = diagnostics(&app).prepares();

    update_with_timestep(&mut app, bad, 1);
    assert_eq!(
        diagnostics(&app).step_error(),
        Some(StepError::InvalidDeltaTime),
        "timestep {bad:?}"
    );
    assert_eq!(physics_step(&app), step);
    assert_eq!(diagnostics(&app).prepares(), prepares + 1);
    assert_eq!(jolt_bits(state(&app, id).linear), [0; 3], "nothing applied");
    assert_eq!(
        app.world().get::<ExternalImpulse>(ball),
        Some(&ExternalImpulse(Vec3::new(5.0, 0.0, 0.0)))
    );

    update_with_timestep(&mut app, Duration::from_secs_f64(1.0 / 64.0), 1);
    assert_eq!(diagnostics(&app).step_error(), None);
    assert_eq!(physics_step(&app), step + 1);
    let dt = f64::from(DT);
    let expected = (1.0 + 5.0 / m + dt * 10.0 / m) * damp();
    let first = f64::from(state(&app, id).linear.x);
    assert_close(first, expected, 1e-5, 0.0, "recovery tick");
    assert_eq!(
        app.world().get::<ExternalImpulse>(ball),
        Some(&ExternalImpulse(Vec3::ZERO))
    );

    update(&mut app, 1, 1);
    let second = f64::from(state(&app, id).linear.x);
    assert_close(
        second,
        (first + dt * 10.0 / m) * damp(),
        1e-5,
        0.0,
        "only force and damping",
    );
}

#[test]
fn invalid_timestep_keeps_inputs_and_recovers() {
    invalid_timestep_case(zero_gravity(), Duration::from_secs(2));
    invalid_timestep_case(zero_gravity().with_substeps(4), Duration::from_micros(3));
}

#[test]
fn physics_step_counts_only_executed_steps() {
    let mut app = support::app(JoltSettings::default());
    spawn(&mut app, RigidBody::Dynamic, Vec3::Y * 10.0, ());
    update(&mut app, 1, 1);
    assert_eq!(physics_step(&app), 1, "a normal tick");

    set_paused(&mut app, true);
    update(&mut app, 1, 1);
    assert_eq!(physics_step(&app), 1, "a PhysicsPaused tick");
    assert_eq!(diagnostics(&app).steps_this_frame(), 0);
    set_paused(&mut app, false);

    set_virtual_paused(&mut app, true);
    update(&mut app, 1, 0);
    assert_eq!(physics_step(&app), 1, "a virtual-paused update");
    set_virtual_paused(&mut app, false);

    update_with_timestep(&mut app, Duration::from_secs(2), 1);
    assert_eq!(physics_step(&app), 1, "an invalid timestep");
    assert_eq!(diagnostics(&app).steps_this_frame(), 0);

    app.world_mut()
        .resource_mut::<Time<Fixed>>()
        .set_timestep(Duration::from_secs_f64(1.0 / 64.0));
    update(&mut app, 7, 7);
    assert_eq!(physics_step(&app), 8, "seven ticks");
    assert_eq!(diagnostics(&app).steps_this_frame(), 7);
}

#[test]
fn final_sleep_pose_equals_native_pose() {
    let mut app = support::app(zero_gravity());
    let ball = spawn(
        &mut app,
        RigidBody::Dynamic,
        Vec3::new(1.0, 2.0, 3.0),
        LinearVelocity(Vec3::new(0.01, 0.0, 0.0)),
    );
    update(&mut app, 1, 1);
    let (id, previous) = fall_asleep(&mut app, ball);
    let native = state(&app, id);
    assert_ne!(
        wide(native.position),
        wide(previous),
        "GATE broken: the deactivating step did not move the body"
    );
    let transform = transform(&app, ball);
    assert_eq!(bits(transform.translation), position_bits(native.position));
    assert_eq!(
        transform.rotation.to_array().map(f32::to_bits),
        rotation_bits(native.rotation)
    );
    let linear = app.world().get::<LinearVelocity>(ball).expect("velocity").0;
    let angular = app
        .world()
        .get::<AngularVelocity>(ball)
        .expect("velocity")
        .0;
    assert_eq!(bits(linear), jolt_bits(native.linear));
    assert_eq!(bits(angular), jolt_bits(native.angular));
}

#[test]
fn unchanged_sleeping_body_is_not_woken() {
    let (mut app, ball, id) = sleeper();
    let asleep = state(&app, id);
    let pose = transform(&app, ball);
    for _ in 0..10 {
        update(&mut app, 1, 1);
        let now = state(&app, id);
        assert!(!now.active, "the sleeping body was woken");
        assert_eq!(wide(now.position), wide(asleep.position));
        assert_eq!(transform(&app, ball), pose);
    }
}

#[test]
fn dynamic_transform_write_teleports_and_wakes() {
    let (mut app, ball, id) = sleeper();
    let velocity = state(&app, id).linear;
    set_paused(&mut app, true);
    let moved = Transform::from_xyz(-3.5, 7.25, 1.5).with_rotation(Quat::from_rotation_y(0.5));
    set_transform(&mut app, ball, moved);
    update(&mut app, 1, 1);
    let now = state(&app, id);
    assert_eq!(position_bits(now.position), bits(moved.translation));
    assert_eq!(
        rotation_bits(now.rotation),
        moved.rotation.to_array().map(f32::to_bits)
    );
    assert!(now.active, "a teleport wakes the body");
    assert_eq!(jolt_bits(now.linear), jolt_bits(velocity), "velocity kept");
}

#[test]
fn static_transform_write_moves_without_waking_neighbours() {
    let (mut app, _, id) = sleeper();
    let ground = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(2.0, 0.5, 2.0)).expect("valid extents"),
            Transform::from_xyz(-50.0, 0.0, 0.0),
        ))
        .id();
    update(&mut app, 1, 1);
    let ground_id = created(&mut app, ground);
    assert!(!state(&app, id).active, "GATE broken: the sleeper woke");

    let moved = Transform::from_xyz(-40.0, 1.0, 0.0);
    set_transform(&mut app, ground, moved);
    update(&mut app, 1, 1);
    assert_eq!(
        position_bits(state(&app, ground_id).position),
        bits(moved.translation)
    );
    assert!(!state(&app, id).active, "the far sleeper stays asleep");
}

#[test]
fn user_velocity_writes_reach_jolt() {
    let mut app = support::app(zero_gravity());
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    let mover = spawn(&mut app, RigidBody::Kinematic, Vec3::X * 10.0, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, ball);
    let mover_id = created(&mut app, mover);
    let mover_pose = state(&app, mover_id).position;

    let linear = Vec3::new(1.0, 2.0, 3.0);
    let angular = Vec3::new(0.1, 0.2, 0.3);
    app.world_mut()
        .entity_mut(ball)
        .insert((LinearVelocity(linear), AngularVelocity(angular)));
    app.world_mut()
        .entity_mut(mover)
        .insert(LinearVelocity(Vec3::new(5.0, 0.0, 0.0)));
    update(&mut app, 1, 1);

    let now = state(&app, id);
    let native_linear = [now.linear.x, now.linear.y, now.linear.z];
    let native_angular = [now.angular.x, now.angular.y, now.angular.z];
    for axis in 0..3 {
        let expected = f64::from(linear.to_array()[axis]) * damp();
        assert_close(
            f64::from(native_linear[axis]),
            expected,
            1e-5,
            0.0,
            "linear",
        );
        let expected = f64::from(angular.to_array()[axis]) * damp();
        assert_close(
            f64::from(native_angular[axis]),
            expected,
            1e-5,
            0.0,
            "angular",
        );
    }

    let kinematic = state(&app, mover_id);
    assert!(
        norm(kinematic.linear) <= 1e-6,
        "a kinematic velocity write is ignored: {:?}",
        kinematic.linear
    );
    for axis in 0..3 {
        assert_close(
            wide(kinematic.position)[axis],
            wide(mover_pose)[axis],
            0.0,
            1e-6,
            "kinematic pose",
        );
    }
}

#[test]
fn kinematic_target_versus_teleport() {
    let mut app = support::app(zero_gravity());
    let mover = spawn(&mut app, RigidBody::Kinematic, Vec3::ZERO, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, mover);

    set_transform(&mut app, mover, Transform::from_xyz(0.5, 0.0, 0.0));
    update(&mut app, 1, 1);
    let now = state(&app, id);
    assert_close(wide(now.position)[0], 0.5, 0.0, 1e-5, "reached the target");
    assert_close(f64::from(now.linear.x), 32.0, 1e-4, 0.0, "target velocity");

    update(&mut app, 1, 1);
    let rest = state(&app, id);
    assert!(norm(rest.linear) <= 1e-4, "stopped: {:?}", rest.linear);
    assert_close(
        wide(rest.position)[0],
        wide(now.position)[0],
        0.0,
        1e-6,
        "stays at the target",
    );

    set_transform(&mut app, mover, Transform::from_xyz(1.0, 0.0, 0.0));
    update(&mut app, 1, 1);
    let moving = state(&app, id);
    assert_close(f64::from(moving.linear.x), 32.0, 1e-4, 0.0, "second target");

    set_paused(&mut app, true);
    set_transform(&mut app, mover, Transform::from_xyz(2.0, 0.0, 0.0));
    update(&mut app, 1, 1);
    let paused = state(&app, id);
    assert_eq!(
        wide(paused.position),
        wide(moving.position),
        "a target under PhysicsPaused does not move the body"
    );

    let teleport = Transform::from_xyz(3.0, 0.0, 0.0);
    app.world_mut()
        .entity_mut(mover)
        .insert((teleport, Teleport));
    update(&mut app, 1, 1);
    let jumped = state(&app, id);
    assert_eq!(position_bits(jumped.position), bits(teleport.translation));
    assert_eq!(
        jolt_bits(jumped.linear),
        [0; 3],
        "linear velocity exactly zero"
    );
    assert_eq!(
        jolt_bits(jumped.angular),
        [0; 3],
        "angular velocity exactly zero"
    );
    assert!(
        app.world().get::<Teleport>(mover).is_none(),
        "marker removed"
    );
    let linear = app
        .world()
        .get::<LinearVelocity>(mover)
        .expect("velocity")
        .0;
    assert_eq!(linear, Vec3::ZERO);
}

#[test]
fn same_bits_teleport_is_applied_and_consumed() {
    let (mut app, ball, id) = sleeper();
    set_paused(&mut app, true);
    update(&mut app, 1, 1);
    assert!(!state(&app, id).active, "unchanged bits are not a teleport");

    app.world_mut().entity_mut(ball).insert(Teleport);
    update(&mut app, 1, 1);
    assert!(state(&app, id).active, "the teleport woke the body");
    assert!(
        app.world().get::<Teleport>(ball).is_none(),
        "marker removed"
    );
}

#[test]
fn failed_teleport_keeps_its_marker_and_reports_once() {
    let mut app = support::app(zero_gravity());
    collect::<BodyInputRejected>(&mut app);
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::new(1.0, 2.0, 3.0), ());
    update(&mut app, 1, 1);
    let id = created(&mut app, ball);
    let before = state(&app, id);

    set_paused(&mut app, true);
    let bad = Transform::from_xyz(4.0, 5.0, 6.0).with_rotation(Quat::from_xyzw(0.0, 0.0, 0.0, 2.0));
    app.world_mut().entity_mut(ball).insert((bad, Teleport));
    for _ in 0..3 {
        update(&mut app, 1, 1);
    }
    let messages = collected::<BodyInputRejected>(&app);
    assert_eq!(messages.len(), 1, "{messages:?}");
    assert_eq!((messages[0].entity, messages[0].body), (ball, id));
    assert!(matches!(
        messages[0].error,
        BodyInputError::Pose(BodyError::InvalidValue(_))
    ));
    assert!(app.world().get::<Teleport>(ball).is_some(), "marker kept");
    assert_eq!(wide(state(&app, id).position), wide(before.position));

    let good = bad.with_rotation(Quat::from_rotation_y(0.3));
    set_transform(&mut app, ball, good);
    update(&mut app, 1, 1);
    assert!(
        app.world().get::<Teleport>(ball).is_none(),
        "marker removed"
    );
    assert_eq!(
        position_bits(state(&app, id).position),
        bits(good.translation)
    );
    assert_eq!(collected::<BodyInputRejected>(&app).len(), 1);
}

#[test]
fn impulse_kept_across_both_pauses_and_consumed_once() {
    let mut app = support::app(zero_gravity());
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, ball);
    let m = mass(&app, id);
    let impulse = ExternalImpulse(Vec3::new(5.0, 0.0, 0.0));
    app.world_mut().entity_mut(ball).insert(impulse);

    let kept = |app: &App, what: &str| {
        assert_eq!(jolt_bits(state(app, id).linear), [0; 3], "{what}: applied");
        assert_eq!(
            app.world().get::<ExternalImpulse>(ball),
            Some(&impulse),
            "{what}"
        );
    };
    set_paused(&mut app, true);
    for _ in 0..3 {
        update(&mut app, 1, 1);
        kept(&app, "PhysicsPaused");
    }
    set_paused(&mut app, false);
    set_virtual_paused(&mut app, true);
    for _ in 0..3 {
        update(&mut app, 1, 0);
        kept(&app, "virtual pause");
    }
    set_virtual_paused(&mut app, false);
    for _ in 0..3 {
        update(&mut app, 0, 0);
        kept(&app, "zero-tick update");
    }

    update(&mut app, 1, 1);
    let first = f64::from(state(&app, id).linear.x);
    assert_close(first, 5.0 / m * damp(), 1e-5, 0.0, "impulse applied");
    assert_eq!(
        app.world().get::<ExternalImpulse>(ball),
        Some(&ExternalImpulse(Vec3::ZERO))
    );
    update(&mut app, 1, 1);
    let second = f64::from(state(&app, id).linear.x);
    assert_close(second, first * damp(), 1e-5, 0.0, "only damping");
}

#[test]
fn impulse_consumed_once_in_a_multi_tick_update() {
    let mut app = support::app(zero_gravity());
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, ball);
    let m = mass(&app, id);
    app.world_mut()
        .entity_mut(ball)
        .insert(ExternalImpulse(Vec3::new(5.0, 0.0, 0.0)));
    update(&mut app, 7, 7);
    let v = f64::from(state(&app, id).linear.x);
    assert_close(
        v,
        5.0 / m * damp().powi(7),
        1e-5,
        0.0,
        "one impulse in 7 ticks",
    );
}

/// The damped recurrence of a constant load: `x' = (x + dt·load/inertia)·damp`, per update of
/// `chunk` ticks, in a fresh app. `read` picks the native component under test.
fn persistent_load_case(
    load: impl Bundle,
    chunk: u32,
    updates: u32,
    inertia_of_mass: fn(f64) -> f64,
    magnitude: f64,
    read: fn(&NativeState) -> f64,
) {
    let mut app = support::app(zero_gravity());
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, load);
    let dt = f64::from(DT);
    let mut expected = 0.0;
    let mut inertia = None;
    for _ in 0..updates {
        update(&mut app, chunk, u64::from(chunk));
        let id = created(&mut app, ball);
        let i = *inertia.get_or_insert_with(|| inertia_of_mass(mass(&app, id)));
        for _ in 0..chunk {
            expected = (expected + dt * magnitude / i) * damp();
        }
        assert_close(
            read(&state(&app, id)),
            expected,
            1e-5,
            1e-7,
            "load recurrence",
        );
    }

    set_paused(&mut app, true);
    let id = created(&mut app, ball);
    let before = state(&app, id);
    update(&mut app, 1, 1);
    let after = state(&app, id);
    assert_eq!(
        jolt_bits(after.linear),
        jolt_bits(before.linear),
        "paused tick"
    );
    assert_eq!(
        jolt_bits(after.angular),
        jolt_bits(before.angular),
        "paused tick"
    );
}

#[test]
fn persistent_force_applies_once_per_executed_step() {
    let force = ExternalForce(Vec3::new(10.0, 0.0, 0.0));
    for (chunk, updates) in [(1, 10), (7, 3)] {
        persistent_load_case(
            force,
            chunk,
            updates,
            |m| m,
            10.0,
            |s| f64::from(s.linear.x),
        );
    }
}

#[test]
fn persistent_torque_applies_once_per_executed_step() {
    let torque = ExternalTorque(Vec3::new(0.0, 0.0, 1.0));
    // Jolt's solid-sphere inertia, `0.4·m·r²`.
    let inertia = |m: f64| 0.4 * m * f64::from(RADIUS) * f64::from(RADIUS);
    for (chunk, updates) in [(1, 10), (7, 3)] {
        persistent_load_case(torque, chunk, updates, inertia, 1.0, |s| {
            assert!(
                s.angular.x.abs() <= 1e-7 && s.angular.y.abs() <= 1e-7,
                "omega points along +z: {:?}",
                s.angular
            );
            f64::from(s.angular.z)
        });
    }
}

#[test]
fn live_scale_change_is_reported_once() {
    let mut app = support::app(JoltSettings::default());
    collect::<BodyInputRejected>(&mut app);
    let ball = spawn(&mut app, RigidBody::Dynamic, Vec3::Y * 10.0, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, ball);

    app.world_mut()
        .get_mut::<Transform>(ball)
        .expect("Transform")
        .scale = Vec3::splat(2.0);
    let mut height = wide(state(&app, id).position)[1];
    for _ in 0..3 {
        update(&mut app, 1, 1);
        let now = wide(state(&app, id).position)[1];
        assert!(now < height, "the body keeps falling");
        height = now;
    }
    let messages = collected::<BodyInputRejected>(&app);
    assert_eq!(messages.len(), 1, "{messages:?}");
    assert_eq!(
        messages[0].error,
        BodyInputError::UnsupportedScale(Vec3::splat(2.0))
    );

    app.world_mut()
        .get_mut::<Transform>(ball)
        .expect("Transform")
        .scale = Vec3::ONE;
    update(&mut app, 1, 1);
    assert_eq!(collected::<BodyInputRejected>(&app).len(), 1, "no message");
}

#[test]
fn rejected_velocity_is_reported_once_and_not_retried() {
    let (mut app, ball, id) = sleeper();
    collect::<BodyInputRejected>(&mut app);
    app.world_mut()
        .get_mut::<LinearVelocity>(ball)
        .expect("LinearVelocity")
        .0 = Vec3::new(1000.0, 0.0, 0.0);
    for _ in 0..3 {
        update(&mut app, 1, 1);
    }
    let messages = collected::<BodyInputRejected>(&app);
    assert_eq!(messages.len(), 1, "{messages:?}");
    assert!(matches!(
        messages[0].error,
        BodyInputError::LinearVelocity(BodyError::InvalidValue(_))
    ));
    let now = state(&app, id);
    assert!(!now.active, "a rejected velocity does not wake the body");
    assert_eq!(jolt_bits(now.linear), [0; 3]);
}

/// The kinematic target the rejection tests drive toward, 10 m from the origin.
const FAR: Transform = Transform::from_xyz(10.0, 0.0, 0.0);

/// Writes the kinematic target `FAR` before each of three ticks at 64 Hz (640 m/s, above Jolt's
/// speed limit; the readback puts the native pose back into the `Transform` after each step):
/// one message, the body stays put.
fn rejected_kinematic_target() -> (App, Entity, BodyId) {
    let mut app = support::app(zero_gravity());
    collect::<BodyInputRejected>(&mut app);
    let mover = spawn(&mut app, RigidBody::Kinematic, Vec3::ZERO, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, mover);
    for _ in 0..3 {
        set_transform(&mut app, mover, FAR);
        update(&mut app, 1, 1);
    }
    let messages = collected::<BodyInputRejected>(&app);
    assert_eq!(messages.len(), 1, "{messages:?}");
    assert!(matches!(
        messages[0].error,
        BodyInputError::KinematicTarget(BodyError::InvalidValue(_))
    ));
    assert_eq!(wide(state(&app, id).position), [0.0; 3]);
    (app, mover, id)
}

#[test]
fn rejected_kinematic_target_moves_once_the_timestep_allows_it() {
    let (mut app, mover, id) = rejected_kinematic_target();
    set_transform(&mut app, mover, FAR);
    update_with_timestep(&mut app, Duration::from_secs_f64(1.0 / 32.0), 1);
    let x = wide(state(&app, id).position)[0];
    assert_close(x, 10.0, 0.0, 1e-5, "320 m/s target reached");
    assert_eq!(collected::<BodyInputRejected>(&app).len(), 1, "no message");
}

#[test]
fn rejected_kinematic_target_moves_once_a_teleport_brings_it_close() {
    let (mut app, mover, id) = rejected_kinematic_target();
    set_paused(&mut app, true);
    let teleport = Transform::from_xyz(9.0, 0.0, 0.0);
    app.world_mut()
        .entity_mut(mover)
        .insert((teleport, Teleport));
    update(&mut app, 1, 1);
    assert_eq!(
        position_bits(state(&app, id).position),
        bits(teleport.translation)
    );

    set_paused(&mut app, false);
    set_transform(&mut app, mover, FAR);
    update(&mut app, 1, 1);
    let x = wide(state(&app, id).position)[0];
    assert_close(x, 10.0, 0.0, 1e-5, "64 m/s target reached");
    assert_eq!(collected::<BodyInputRejected>(&app).len(), 1, "no message");
}

#[test]
fn rejected_kinematic_target_stops_a_moving_body() {
    let mut app = support::app(zero_gravity());
    collect::<BodyInputRejected>(&mut app);
    let mover = spawn(&mut app, RigidBody::Kinematic, Vec3::ZERO, ());
    update(&mut app, 1, 1);
    let id = created(&mut app, mover);
    set_transform(&mut app, mover, Transform::from_xyz(0.5, 0.0, 0.0));
    update(&mut app, 1, 1);
    let start = state(&app, id);
    assert!(
        norm(start.linear) > 30.0,
        "GATE broken: the body is not moving ({:?})",
        start.linear
    );

    for _ in 0..3 {
        set_transform(&mut app, mover, FAR);
        update(&mut app, 1, 1);
    }
    let now = state(&app, id);
    assert_eq!(
        wide(now.position),
        wide(start.position),
        "the body moved after its target was rejected"
    );
    assert_eq!(jolt_bits(now.linear), [0; 3]);
    assert_eq!(jolt_bits(now.angular), [0; 3]);
    let velocity = app.world().get::<LinearVelocity>(mover).expect("velocity");
    assert_eq!(bits(velocity.0), [0; 3]);
    let messages = collected::<BodyInputRejected>(&app);
    assert_eq!(messages.len(), 1, "{messages:?}");
    assert!(matches!(
        messages[0].error,
        BodyInputError::KinematicTarget(BodyError::InvalidValue(_))
    ));
}

#[test]
fn kinematic_creation_velocity_does_not_move_the_body() {
    let mut app = support::app(zero_gravity());
    let mover = spawn(
        &mut app,
        RigidBody::Kinematic,
        Vec3::ZERO,
        (
            LinearVelocity(Vec3::new(1.0, 0.0, 0.0)),
            AngularVelocity(Vec3::new(0.0, 1.0, 0.0)),
        ),
    );
    update(&mut app, 4, 4);
    let id = created(&mut app, mover);
    let now = state(&app, id);
    assert_eq!(wide(now.position), [0.0; 3]);
    assert_eq!(
        rotation_bits(now.rotation),
        rotation_bits(oxijolt::Quat::IDENTITY)
    );
    assert_eq!(jolt_bits(now.linear), [0; 3]);
    assert_eq!(jolt_bits(now.angular), [0; 3]);
}

#[test]
fn inputs_are_written_in_ascending_raw_id_order_after_index_reuse() {
    let mut app = support::app(zero_gravity());
    collect::<BodyInputRejected>(&mut app);
    let first = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    let second = spawn(&mut app, RigidBody::Dynamic, Vec3::X * 20.0, ());
    update(&mut app, 1, 1);
    app.world_mut().despawn(first);
    update(&mut app, 1, 1);
    let reuser = spawn(&mut app, RigidBody::Dynamic, Vec3::ZERO, ());
    update(&mut app, 1, 1);
    let (old, new) = (created(&mut app, second), created(&mut app, reuser));
    assert_eq!(
        (old.index(), new.index()),
        (1, 0),
        "GATE broken: index 0 was not reused"
    );
    assert!(
        new.to_raw() > old.to_raw(),
        "GATE broken: reuse kept the sequence"
    );

    for entity in [reuser, second] {
        app.world_mut()
            .entity_mut(entity)
            .insert(ExternalImpulse(Vec3::new(f32::NAN, 0.0, 0.0)));
    }
    update(&mut app, 1, 1);
    let order: Vec<u32> = collected::<BodyInputRejected>(&app)
        .iter()
        .map(|message| message.body.to_raw())
        .collect();
    assert_eq!(order, [old.to_raw(), new.to_raw()]);
}
