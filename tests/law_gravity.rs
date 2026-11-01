//! Law 6: gravity is Jolt's own. A body falls under the world's configured gravity with Jolt's
//! integration and damping and nothing else: the plugin adds no force, so free fall matches the
//! analytic recurrence and a bare `PhysicsWorld` bit for bit, and a resting body falls asleep.

mod support;

use std::error::Error;

use bevy::prelude::*;
use oxijolt::{BodyId, BodySettings, PhysicsWorld, RVec3, Shape, WorldSettings};
use oxijolt_bevy::{Collider, JoltSettings, JoltWorld, RigidBody};
use support::{DT, NativeState, body_of, native, update};

type TestResult = Result<(), Box<dyn Error>>;

/// Jolt's default linear damping (1/s) of a dynamic body.
const LINEAR_DAMPING: f64 = 0.05;

/// The update chunks of a 40-tick fall, each below `max_delta`.
const CHUNKS: [u32; 6] = [7, 7, 7, 7, 7, 5];

fn world(gravity: oxijolt::Vec3) -> WorldSettings {
    WorldSettings::default().gravity(gravity)
}

/// The radius (m) of the ball the recurrence test drops. Gravity's acceleration does not depend on
/// mass, but any other force does: at about 0.52 kg a stray force of one millinewton moves the ball
/// beyond the recurrence tolerance within the 40-tick fall.
const LIGHT_BALL_RADIUS: f32 = 0.05;

fn spawn_ball(app: &mut App, at: Vec3) -> Entity {
    spawn_sphere(app, at, 0.5)
}

fn spawn_sphere(app: &mut App, at: Vec3, radius: f32) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(radius).expect("valid radius"),
            Transform::from_translation(at),
        ))
        .id()
}

/// A world position rounded to the `f32` a `Transform` holds.
#[allow(
    clippy::unnecessary_cast,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
fn narrow(position: RVec3) -> Vec3 {
    Vec3::new(position.x as f32, position.y as f32, position.z as f32)
}

/// A world coordinate widened to `f64`.
#[allow(
    clippy::useless_conversion,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
fn real(value: oxijolt::Real) -> f64 {
    f64::from(value)
}

fn state(app: &App, id: BodyId) -> Result<NativeState, Box<dyn Error>> {
    Ok(native(app, id).ok_or("body is not native")?)
}

/// The `Transform` of `entity` holds exactly the native pose, narrowed to `f32`.
fn assert_transform_is_native(app: &App, entity: Entity, native: &NativeState) {
    let transform = app.world().get::<Transform>(entity).expect("Transform");
    let position = narrow(native.position);
    assert_eq!(
        transform.translation.to_array().map(f32::to_bits),
        position.to_array().map(f32::to_bits)
    );
    let rotation = [
        native.rotation.x,
        native.rotation.y,
        native.rotation.z,
        native.rotation.w,
    ];
    assert_eq!(
        transform.rotation.to_array().map(f32::to_bits),
        rotation.map(f32::to_bits)
    );
}

/// One tick of Jolt's integration of a free body: gravity, then damping, then position.
fn integrate(velocity: &mut [f64; 3], position: &mut [f64; 3], gravity: [f64; 3]) {
    let dt = f64::from(DT);
    let damping = (1.0 - LINEAR_DAMPING * dt).max(0.0);
    for axis in 0..3 {
        velocity[axis] = (velocity[axis] + gravity[axis] * dt) * damping;
        position[axis] += velocity[axis] * dt;
    }
}

/// Falls 40 ticks from rest at `(0, 10, 0)` and compares with the recurrence after every update.
/// Returns the world's gravity.
fn free_fall_follows_the_recurrence(
    settings: WorldSettings,
) -> Result<oxijolt::Vec3, Box<dyn Error>> {
    let mut app = support::app(JoltSettings::new(settings));
    let gravity = app.world().resource::<JoltWorld>().gravity();
    let ball = spawn_sphere(&mut app, Vec3::Y * 10.0, LIGHT_BALL_RADIUS);
    let g = [gravity.x, gravity.y, gravity.z].map(f64::from);
    let mut velocity = [0.0; 3];
    let mut position = [0.0, 10.0, 0.0];
    for chunk in CHUNKS {
        update(&mut app, chunk, u64::from(chunk));
        for _ in 0..chunk {
            integrate(&mut velocity, &mut position, g);
        }
        let id = body_of(&mut app, ball).ok_or("body not created")?;
        let native = state(&app, id)?;
        let actual_v = [native.linear.x, native.linear.y, native.linear.z].map(f64::from);
        let actual_p = [native.position.x, native.position.y, native.position.z].map(f64::from);
        for axis in 0..3 {
            assert!(
                (actual_v[axis] - velocity[axis]).abs() <= 1e-4,
                "axis {axis}: velocity {} vs {}",
                actual_v[axis],
                velocity[axis]
            );
            assert!(
                (actual_p[axis] - position[axis]).abs() <= 1e-4,
                "axis {axis}: position {} vs {}",
                actual_p[axis],
                position[axis]
            );
            if g[axis] == 0.0 {
                assert_eq!(actual_v[axis], 0.0, "axis {axis} without gravity moved");
            }
        }
        assert_transform_is_native(&app, ball, &native);
    }
    Ok(gravity)
}

#[test]
fn default_gravity_free_fall_follows_jolt_integration() -> TestResult {
    let gravity = free_fall_follows_the_recurrence(WorldSettings::default())?;
    assert_eq!(gravity, oxijolt::Vec3::new(0.0, -9.81, 0.0));
    Ok(())
}

#[test]
fn configured_gravity_is_jolts() -> TestResult {
    let configured = oxijolt::Vec3::new(0.5, -7.25, 0.125);
    let gravity = free_fall_follows_the_recurrence(world(configured))?;
    assert_eq!(gravity, configured);
    Ok(())
}

#[test]
fn zero_gravity_body_stays_put() -> TestResult {
    let mut app = support::app(JoltSettings::new(world(oxijolt::Vec3::ZERO)));
    let ball = spawn_ball(&mut app, Vec3::new(1.0, 2.0, 3.0));
    update(&mut app, 1, 1);
    let id = body_of(&mut app, ball).ok_or("body not created")?;
    let start = state(&app, id)?.position;
    for _ in 0..9 {
        update(&mut app, 7, 7);
        let now = state(&app, id)?;
        assert_eq!(
            [now.position.x, now.position.y, now.position.z].map(|v| v.to_bits()),
            [start.x, start.y, start.z].map(|v| v.to_bits())
        );
        assert_transform_is_native(&app, ball, &now);
    }
    Ok(())
}

#[test]
fn free_fall_matches_a_bare_world_bit_for_bit() -> TestResult {
    let settings = WorldSettings::default();
    let mut app = support::app(JoltSettings::new(settings.clone()));
    let ball = spawn_ball(&mut app, Vec3::Y * 10.0);

    let mut bare = PhysicsWorld::new(settings)?;
    let bare_id = bare.create_body(
        &Shape::new_sphere(0.5)?,
        &BodySettings::new_dynamic().position(RVec3::new(0.0, 10.0, 0.0)),
    )?;
    for chunk in CHUNKS {
        update(&mut app, chunk, u64::from(chunk));
        for _ in 0..chunk {
            assert!(bare.step(DT)?.is_complete());
        }
        let id = body_of(&mut app, ball).ok_or("body not created")?;
        let plugin = state(&app, id)?;
        let body = bare.body(bare_id)?;
        let position = body.position();
        let rotation = body.rotation();
        let linear = body.linear_velocity();
        let angular = body.angular_velocity();
        assert_eq!(
            [plugin.position.x, plugin.position.y, plugin.position.z].map(|v| v.to_bits()),
            [position.x, position.y, position.z].map(|v| v.to_bits())
        );
        assert_eq!(
            [
                plugin.rotation.x,
                plugin.rotation.y,
                plugin.rotation.z,
                plugin.rotation.w
            ]
            .map(f32::to_bits),
            [rotation.x, rotation.y, rotation.z, rotation.w].map(f32::to_bits)
        );
        assert_eq!(
            [plugin.linear.x, plugin.linear.y, plugin.linear.z].map(f32::to_bits),
            [linear.x, linear.y, linear.z].map(f32::to_bits)
        );
        assert_eq!(
            [plugin.angular.x, plugin.angular.y, plugin.angular.z].map(f32::to_bits),
            [angular.x, angular.y, angular.z].map(f32::to_bits)
        );
    }
    Ok(())
}

#[test]
fn free_fall_then_sleep_with_no_plugin_force() -> TestResult {
    let mut app = support::app(JoltSettings::default());
    app.world_mut().spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(10.0, 0.5, 10.0))?,
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));
    let ball = spawn_ball(&mut app, Vec3::Y * 2.0);

    // Bound fixed before any sabotage. Measured on Windows x86-64, debug: asleep at tick 67.
    const SLEEP_BOUND: u64 = 320;
    let mut asleep_at = None;
    for tick in 1..=SLEEP_BOUND {
        update(&mut app, 1, 1);
        let id = body_of(&mut app, ball).ok_or("body not created")?;
        let now = state(&app, id)?;
        let p = [now.position.x, now.position.y, now.position.z].map(f64::from);
        assert!(p.iter().all(|v| v.is_finite()), "tick {tick}: {p:?}");
        assert!(p[1] >= 0.45, "tick {tick}: sank to {}", p[1]);
        if !now.active {
            asleep_at = Some(tick);
            break;
        }
    }
    let asleep_at = asleep_at.ok_or("did not fall asleep within the bound")?;
    let id = body_of(&mut app, ball).ok_or("body not created")?;
    let rest = state(&app, id)?;
    assert!(
        (real(rest.position.y) - 0.5).abs() <= 0.02,
        "rests at {} (asleep at tick {asleep_at})",
        rest.position.y
    );
    assert_transform_is_native(&app, ball, &rest);

    for _ in 0..64 {
        update(&mut app, 1, 1);
        let now = state(&app, id)?;
        assert!(!now.active, "woke up without any force");
        assert_eq!(
            [now.position.x, now.position.y, now.position.z].map(|v| v.to_bits()),
            [rest.position.x, rest.position.y, rest.position.z].map(|v| v.to_bits())
        );
        assert_transform_is_native(&app, ball, &now);
    }
    Ok(())
}
