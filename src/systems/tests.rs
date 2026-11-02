//! Crate-internal tests of the systems, with native fixtures behind the engine's back.

use std::error::Error;
use std::sync::Arc;
use std::time::Duration;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{
    ActivationEvent, AnyConstraintId, BodyId, BodySettings, HingeConstraintSettings, RVec3, Shape,
    WorldSettings,
};

use crate::components::{Collider, RigidBody};
use crate::diagnostics::{BodyRemovalFailed, JoltDiagnostics, ownership_report};
use crate::engine::{Engine, JointDesc, JointRequest, OrderKey, SpawnSeq};
use crate::ownership::BodyHandle;
use crate::plugin::{JoltPlugin, JoltSettings};
use crate::resource::JoltWorld;
use crate::schedule::{PhysicsPaused, PhysicsStep, PhysicsSystems};

type TestResult = Result<(), Box<dyn Error>>;

const Z: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 0.0, 1.0);
const X: oxijolt::Vec3 = oxijolt::Vec3::new(1.0, 0.0, 0.0);

/// Removal failure messages seen by a reader after every tick.
#[derive(Resource, Default)]
struct SeenRemovalFailures(Vec<BodyRemovalFailed>);

fn collect_removal_failures(
    mut reader: MessageReader<BodyRemovalFailed>,
    mut seen: ResMut<SeenRemovalFailures>,
) {
    seen.0.extend(reader.read().copied());
}

/// An app with the plugin, one fixed tick per update, and the clock already started.
fn app(settings: WorldSettings) -> App {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::new(settings)).expect("valid settings"))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1))
        .init_resource::<SeenRemovalFailures>()
        .add_systems(
            FixedPostUpdate,
            collect_removal_failures.after(PhysicsSystems::Breakables),
        );
    app.update();
    assert_eq!(prepares(&app), 0, "the first update only starts the clock");
    app
}

/// One update, asserting it ran exactly one fixed tick.
fn tick(app: &mut App) {
    let before = prepares(app);
    app.update();
    assert_eq!(prepares(app), before + 1, "one update is one tick");
}

fn prepares(app: &App) -> u64 {
    app.world().resource::<JoltDiagnostics>().prepares()
}

fn diagnostics(app: &App) -> &JoltDiagnostics {
    app.world().resource::<JoltDiagnostics>()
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

fn spawn(app: &mut App, motion: RigidBody, collider: Collider, at: Vec3) -> Entity {
    app.world_mut()
        .spawn((motion, collider, Transform::from_translation(at)))
        .id()
}

#[test]
fn removal_failure_is_reported_once_per_change() -> TestResult {
    let mut app = app(WorldSettings::default().gravity(oxijolt::Vec3::ZERO));
    let a = spawn(
        &mut app,
        RigidBody::Dynamic,
        Collider::sphere(0.5)?,
        Vec3::ZERO,
    );
    let b = spawn(
        &mut app,
        RigidBody::Dynamic,
        Collider::sphere(0.5)?,
        Vec3::X * 3.0,
    );
    tick(&mut app);
    let (body_a, body_b) = (handle(&app, a)?, handle(&app, b)?);
    let foreign = engine(&mut app).world_mut().create_constraint(
        body_a,
        body_b,
        &HingeConstraintSettings::new(RVec3::ZERO, Z, X),
    )?;

    app.world_mut().despawn(a);
    for _ in 0..5 {
        tick(&mut app);
        let failures = diagnostics(&app).body_removal_failures();
        assert_eq!(failures.len(), 1);
        assert_eq!((failures[0].entity, failures[0].body), (a, body_a));
    }
    let seen = &app.world().resource::<SeenRemovalFailures>().0;
    assert_eq!(seen.len(), 1);
    assert_eq!((seen[0].entity, seen[0].body), (a, body_a));

    engine(&mut app).world_mut().remove_constraint(foreign)?;
    tick(&mut app);
    assert!(diagnostics(&app).body_removal_failures().is_empty());
    assert_eq!(app.world().resource::<SeenRemovalFailures>().0.len(), 1);
    assert!(
        engine(&mut app)
            .body_records()
            .all(|(_, id, _)| id != body_a)
    );
    Ok(())
}

#[test]
fn static_changes_optimize_the_broad_phase_once_per_prepare() -> TestResult {
    let mut app = app(WorldSettings::default());
    let ground = Collider::cuboid(Vec3::new(5.0, 0.5, 5.0))?;
    let statics: Vec<Entity> = (0..3)
        .map(|i| {
            spawn(
                &mut app,
                RigidBody::Static,
                ground.clone(),
                Vec3::X * 20.0 * i as f32,
            )
        })
        .collect();
    tick(&mut app);
    assert_eq!(engine(&mut app).broad_phase_optimizations(), 1);

    spawn(
        &mut app,
        RigidBody::Dynamic,
        Collider::sphere(0.5)?,
        Vec3::Y * 10.0,
    );
    tick(&mut app);
    assert_eq!(engine(&mut app).broad_phase_optimizations(), 1);

    app.world_mut().despawn(statics[1]);
    assert_eq!(engine(&mut app).broad_phase_optimizations(), 1);
    tick(&mut app);
    assert_eq!(engine(&mut app).broad_phase_optimizations(), 2);
    tick(&mut app);
    assert_eq!(engine(&mut app).broad_phase_optimizations(), 2);

    // A static pose write lands in `SyncToPhysics`, after this tick's `Prepare`: the broad phase
    // is optimized at the next one, not before.
    app.world_mut()
        .get_mut::<Transform>(statics[0])
        .ok_or("static Transform")?
        .translation
        .y = 2.0;
    tick(&mut app);
    assert_eq!(engine(&mut app).broad_phase_optimizations(), 2);
    tick(&mut app);
    assert_eq!(engine(&mut app).broad_phase_optimizations(), 3);
    tick(&mut app);
    assert_eq!(engine(&mut app).broad_phase_optimizations(), 3);
    Ok(())
}

/// A tick that does not step (`halt(app, true)`) drains the events recorded outside a step into
/// one maintenance batch; the next stepping tick (`halt(app, false)`) takes them.
fn non_stepping_prepare_drains_events(halt: fn(&mut App, bool)) -> TestResult {
    let mut app = app(WorldSettings::default());
    let ball = spawn(
        &mut app,
        RigidBody::Dynamic,
        Collider::sphere(0.5)?,
        Vec3::Y * 10.0,
    );
    for _ in 0..3 {
        tick(&mut app);
    }
    let id = handle(&app, ball)?;
    assert!(engine(&mut app).world().body(id)?.is_active());
    assert!(engine(&mut app).facts().is_empty());
    let step = app.world().resource::<PhysicsStep>().get();
    assert_eq!(step, 3);

    halt(&mut app, true);
    app.world_mut().despawn(ball);
    tick(&mut app);
    assert_eq!(app.world().resource::<PhysicsStep>().get(), step);
    let engine_ref = engine(&mut app);
    assert!(!engine_ref.world().contains_body(id));
    let facts = engine_ref.facts();
    assert_eq!(facts.len(), 1);
    assert_eq!((facts[0].step, facts[0].maintenance), (step, true));
    assert!(
        facts[0]
            .events
            .activations
            .contains(&ActivationEvent::Deactivated(id))
    );
    assert!(engine_ref.world_mut().take_events().is_empty());

    halt(&mut app, false);
    tick(&mut app);
    assert_eq!(app.world().resource::<PhysicsStep>().get(), step + 1);
    assert!(engine(&mut app).facts().is_empty());
    Ok(())
}

#[test]
fn paused_prepare_drains_events_into_maintenance_facts() -> TestResult {
    non_stepping_prepare_drains_events(|app, paused| {
        app.world_mut().resource_mut::<PhysicsPaused>().0 = paused;
    })
}

#[test]
fn invalid_timestep_prepare_drains_events_into_maintenance_facts() -> TestResult {
    non_stepping_prepare_drains_events(|app, invalid| {
        // Two seconds is past the step's bound on `dt`; 1/64 s is Bevy's default timestep.
        let timestep = if invalid {
            Duration::from_secs(2)
        } else {
            Duration::from_secs_f64(1.0 / 64.0)
        };
        app.world_mut()
            .resource_mut::<Time<Virtual>>()
            .set_max_delta(Duration::from_secs(5));
        app.world_mut()
            .resource_mut::<Time<Fixed>>()
            .set_timestep(timestep);
    })
}

#[test]
fn incomplete_step_reaches_diagnostics() -> TestResult {
    // Jolt sizes its pair cache in blocks, so one small limit alone does not overflow; a crowded
    // floor with both limits at 1 does (as in oxijolt's own world tests).
    let mut app = app(WorldSettings::default()
        .max_body_pairs(1)
        .max_contact_constraints(1));
    spawn(
        &mut app,
        RigidBody::Static,
        Collider::cuboid(Vec3::new(20.0, 0.5, 5.0))?,
        Vec3::ZERO,
    );
    for i in 0..16 {
        spawn(
            &mut app,
            RigidBody::Dynamic,
            Collider::sphere(0.5)?,
            Vec3::new(2.0 * i as f32 - 15.0, 0.9, 0.0),
        );
    }
    for tick_count in 1..=16 {
        tick(&mut app);
        assert_eq!(app.world().resource::<PhysicsStep>().get(), tick_count);
        if diagnostics(&app).incomplete_steps() > 0 {
            assert!(
                diagnostics(&app)
                    .last_step_report()
                    .is_some_and(|report| !report.is_complete())
            );
            return Ok(());
        }
    }
    panic!("GATE broken: fixture produced no incomplete step");
}

#[test]
fn every_incomplete_step_is_counted() -> TestResult {
    // The fixture of `incomplete_step_reaches_diagnostics`, run long enough for the dropped-contacts
    // warning to stay silent on most incomplete steps.
    let mut app = app(WorldSettings::default()
        .max_body_pairs(1)
        .max_contact_constraints(1));
    spawn(
        &mut app,
        RigidBody::Static,
        Collider::cuboid(Vec3::new(20.0, 0.5, 5.0))?,
        Vec3::ZERO,
    );
    for i in 0..16 {
        spawn(
            &mut app,
            RigidBody::Dynamic,
            Collider::sphere(0.5)?,
            Vec3::new(2.0 * i as f32 - 15.0, 0.9, 0.0),
        );
    }
    let mut incomplete = 0;
    for _ in 0..100 {
        tick(&mut app);
        let report = diagnostics(&app)
            .last_step_report()
            .ok_or("no step report")?;
        incomplete += u64::from(!report.is_complete());
    }
    assert!(
        incomplete >= 2,
        "GATE broken: {incomplete} incomplete steps"
    );
    assert_eq!(diagnostics(&app).incomplete_steps(), incomplete);
    Ok(())
}

#[test]
fn ownership_report_keeps_every_native_list() -> TestResult {
    let shape = Arc::new(Shape::new_sphere(0.5)?);

    // A native body nobody owns.
    let mut app = app(WorldSettings::default());
    tick(&mut app);
    let foreign = engine(&mut app)
        .world_mut()
        .create_body(&shape, &BodySettings::new_dynamic())?;
    let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    assert_eq!(report.untracked_bodies, [foreign]);
    assert!(!report.is_consistent());

    // An owned body removed natively.
    let mut app = self::app(WorldSettings::default());
    let ball = spawn(
        &mut app,
        RigidBody::Dynamic,
        Collider::sphere(0.5)?,
        Vec3::ZERO,
    );
    tick(&mut app);
    let id = handle(&app, ball)?;
    engine(&mut app).world_mut().remove_body(id)?;
    let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    assert_eq!(report.missing_bodies, [(ball, id)]);
    assert!(!report.is_consistent());

    // A native constraint nobody owns, then an owned one removed natively.
    let mut app = self::app(WorldSettings::default().gravity(oxijolt::Vec3::ZERO));
    let a = spawn(
        &mut app,
        RigidBody::Dynamic,
        Collider::sphere(0.5)?,
        Vec3::ZERO,
    );
    let b = spawn(
        &mut app,
        RigidBody::Dynamic,
        Collider::sphere(0.5)?,
        Vec3::X * 3.0,
    );
    tick(&mut app);
    let (body_a, body_b) = (handle(&app, a)?, handle(&app, b)?);
    let hinge = HingeConstraintSettings::new(RVec3::ZERO, Z, X);
    let foreign = engine(&mut app)
        .world_mut()
        .create_constraint(body_a, body_b, &hinge)?;
    let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    assert_eq!(report.untracked_joints, [AnyConstraintId::from(foreign)]);
    assert!(!report.is_consistent());
    engine(&mut app).world_mut().remove_constraint(foreign)?;
    assert!(
        ownership_report(app.world_mut())
            .ok_or("no JoltWorld")?
            .is_settled()
    );

    let owner = app.world_mut().spawn_empty().id();
    let spawn = SpawnSeq(u64::MAX);
    engine(&mut app).queue_joint(JointRequest {
        owner: owner.to_bits(),
        key: OrderKey::new(None, spawn),
        spawn,
        bodies: [a.to_bits(), b.to_bits()],
        desc: JointDesc::Hinge(hinge),
    });
    tick(&mut app);
    let owned = engine(&mut app)
        .joint_of(owner.to_bits())
        .ok_or("owned joint missing")?;
    engine(&mut app).world_mut().remove_constraint(owned)?;
    let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    assert_eq!(report.missing_joints, [(owner, owned)]);
    assert!(!report.is_consistent());
    Ok(())
}
