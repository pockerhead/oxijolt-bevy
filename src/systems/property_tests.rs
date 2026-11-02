//! Crate-internal tests of the live mass path through the real systems: oxijolt's refusals (a
//! constraint, pending loads) become one typed message, keep the state and the constraint, and
//! the unchanged request applies once the cause is gone.

use std::error::Error;
use std::sync::Arc;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{
    AnyConstraintId, BodyError, BodyId, BodySettings, HingeConstraintSettings, PhysicsWorld, RVec3,
    Shape, WorldSettings,
};

use crate::components::{Collider, RigidBody};
use crate::diagnostics::{BodyInputError, BodyInputRejected};
use crate::engine::{Engine, JointDesc, JointRequest, OrderKey, SpawnSeq};
use crate::ownership::BodyHandle;
use crate::plugin::{JoltPlugin, JoltSettings};
use crate::properties::{Damping, Mass};
use crate::resource::JoltWorld;
use crate::schedule::{PhysicsPaused, PhysicsStep, PhysicsSystems};

type TestResult = Result<(), Box<dyn Error>>;

const Z: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 0.0, 1.0);
const X: oxijolt::Vec3 = oxijolt::Vec3::new(1.0, 0.0, 0.0);
const DT: f32 = 1.0 / 64.0;

/// Every `BodyInputRejected` seen after each tick.
#[derive(Resource, Default)]
struct Seen(Vec<BodyInputRejected>);

fn collect(mut reader: MessageReader<BodyInputRejected>, mut seen: ResMut<Seen>) {
    seen.0.extend(reader.read().copied());
}

/// A zero-gravity app with the plugin, one fixed tick per update, and the clock started.
fn app() -> App {
    let mut app = App::new();
    let world = WorldSettings::default().gravity(oxijolt::Vec3::ZERO);
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::new(world)).expect("valid settings"))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1))
        .init_resource::<Seen>()
        .add_systems(FixedPostUpdate, collect.after(PhysicsSystems::Breakables));
    app.update();
    app
}

fn tick(app: &mut App) {
    let before = app.world().resource::<Time<Fixed>>().elapsed();
    app.update();
    assert!(
        app.world().resource::<Time<Fixed>>().elapsed() > before,
        "one tick"
    );
}

fn engine(app: &mut App) -> &mut Engine {
    app.world_mut()
        .resource_mut::<JoltWorld>()
        .into_inner()
        .engine_mut()
}

fn handle(app: &App, entity: Entity) -> Result<BodyId, Box<dyn Error>> {
    Ok(app
        .world()
        .get::<BodyHandle>(entity)
        .ok_or("entity has no body")?
        .0)
}

fn seen(app: &App) -> Vec<BodyInputError> {
    let seen = &app.world().resource::<Seen>().0;
    seen.iter().map(|rejected| rejected.error).collect()
}

fn mass(app: &App, id: BodyId) -> Result<Option<f32>, BodyError> {
    Ok(app.world().resource::<JoltWorld>().body(id)?.mass())
}

/// The app, the hinged body's entity and id, the hinge's owner and the hinge.
type Hinged = (App, Entity, BodyId, Entity, AnyConstraintId);

/// Two dynamic plugin cubes, the second with `extra`, joined by a hinge queued in the engine.
fn hinged(extra: impl Bundle) -> Result<Hinged, Box<dyn Error>> {
    let mut app = app();
    let cube = Collider::cuboid(Vec3::splat(0.5))?;
    let a = app
        .world_mut()
        .spawn((RigidBody::Dynamic, cube.clone(), Transform::default()))
        .id();
    let b = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            cube,
            Transform::from_xyz(3.0, 0.0, 0.0),
            extra,
        ))
        .id();
    tick(&mut app);
    let owner = app.world_mut().spawn_empty().id();
    let spawn = SpawnSeq(u64::MAX);
    engine(&mut app).queue_joint(JointRequest {
        owner: owner.to_bits(),
        key: OrderKey::new(None, spawn),
        spawn,
        bodies: [a.to_bits(), b.to_bits()],
        desc: JointDesc::Hinge(HingeConstraintSettings::new(RVec3::ZERO, Z, X)),
    });
    tick(&mut app);
    let joint = engine(&mut app)
        .joint_of(owner.to_bits())
        .ok_or("joint missing")?;
    let id = handle(&app, b)?;
    Ok((app, b, id, owner, joint))
}

/// Requests a mass change with `change` on a hinged body: one typed refusal over three ticks,
/// nothing changed; with the hinge removed, the unchanged request applies.
fn refused_under_constraint(
    extra: impl Bundle,
    change: impl FnOnce(&mut EntityWorldMut),
    applied: Option<f32>,
) -> TestResult {
    let (mut app, b, id, owner, joint) = hinged(extra)?;
    let before = mass(&app, id)?;
    change(&mut app.world_mut().entity_mut(b));
    for _ in 0..3 {
        tick(&mut app);
    }
    assert_eq!(
        seen(&app),
        [BodyInputError::Mass(BodyError::UsedByConstraint(id))]
    );
    assert_eq!(mass(&app, id)?, before);
    assert_eq!(handle(&app, b)?, id);
    assert_eq!(engine(&mut app).joint_of(owner.to_bits()), Some(joint));

    engine(&mut app)
        .queue_joint_removal(joint)
        .map_err(|error| format!("{error:?}"))?;
    tick(&mut app);
    assert_eq!(engine(&mut app).joint_of(owner.to_bits()), None);
    let after = mass(&app, id)?.ok_or("dynamic mass")?;
    let expected = applied.unwrap_or(1000.0);
    assert!(
        (after - expected).abs() < 1e-2,
        "mass {after}, expected {expected}"
    );
    assert_eq!(seen(&app).len(), 1, "no further message");
    assert_eq!(handle(&app, b)?, id);
    Ok(())
}

#[test]
fn constrained_mass_change_emits_typed_rejection_and_keeps_constraint() -> TestResult {
    refused_under_constraint(
        (),
        |entity| {
            entity.insert(Mass(5.0));
        },
        Some(5.0),
    )
}

#[test]
fn mass_removal_is_refused_like_a_mass_change() -> TestResult {
    refused_under_constraint(
        Mass(5.0),
        |entity| {
            entity.remove::<Mass>();
        },
        None,
    )
}

#[test]
fn pending_load_mass_change_emits_typed_rejection_and_keeps_loads() -> TestResult {
    const FORCE: oxijolt::Vec3 = oxijolt::Vec3::new(30.0, 0.0, 0.0);
    const TORQUE: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 20.0, 0.0);
    let mut app = app();
    let ball = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(Vec3::splat(0.5))?,
            Transform::default(),
            Damping::ZERO,
        ))
        .id();
    tick(&mut app);
    let id = handle(&app, ball)?;
    let old = mass(&app, id)?;

    app.insert_resource(PhysicsPaused(true));
    engine(&mut app).add_force(id, FORCE)?;
    engine(&mut app).add_torque(id, TORQUE)?;
    app.world_mut().entity_mut(ball).insert(Mass(5.0));
    tick(&mut app);
    tick(&mut app);
    let errors = seen(&app);
    assert!(
        matches!(
            errors[..],
            [BodyInputError::Mass(BodyError::InvalidValue(_))]
        ),
        "{errors:?}"
    );
    let body = app.world().resource::<JoltWorld>().body(id)?;
    assert_eq!(body.mass(), old);
    assert_eq!(body.linear_velocity(), oxijolt::Vec3::ZERO);

    // The loads stay and act with the old mass in the next step, like on a bare native body.
    let step = app.world().resource::<PhysicsStep>().get();
    app.insert_resource(PhysicsPaused(false));
    tick(&mut app);
    assert_eq!(app.world().resource::<PhysicsStep>().get(), step + 1);
    let mut control = PhysicsWorld::new(WorldSettings::default().gravity(oxijolt::Vec3::ZERO))?;
    let shape = Arc::new(Shape::new_box(oxijolt::Vec3::new(0.5, 0.5, 0.5))?);
    let bare = control.create_body(
        &shape,
        &BodySettings::new_dynamic()
            .linear_damping(0.0)
            .angular_damping(0.0),
    )?;
    control.body_mut(bare)?.add_force(FORCE)?;
    control.body_mut(bare)?.add_torque(TORQUE)?;
    assert!(control.step(DT)?.is_complete());
    let expected = control.body(bare)?;
    let body = app.world().resource::<JoltWorld>().body(id)?;
    assert_eq!(
        body.mass(),
        old,
        "refused again while the loads were pending"
    );
    assert_eq!(body.linear_velocity(), expected.linear_velocity());
    assert_eq!(body.angular_velocity(), expected.angular_velocity());
    assert!(body.linear_velocity().x > 0.0, "GATE broken: no load acted");

    tick(&mut app);
    assert_eq!(mass(&app, id)?, Some(5.0));
    assert_eq!(seen(&app).len(), 1, "one message for the request");
    Ok(())
}
