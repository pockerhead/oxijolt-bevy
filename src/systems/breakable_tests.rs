//! Crate-internal tests of the breakable and solver-override halves of `Prepare` and of the break
//! pass, through a real app.

use std::error::Error;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{AnyConstraintId, ConstraintType, FixedConstraintSettings, HingeConstraintSettings};

use crate::breakables::{
    BreakableJoint, BreakableJointError, BreakableJointRejected, JointBroken, UnsupportedBreakable,
};
use crate::components::{Collider, RigidBody};
use crate::diagnostics::JoltDiagnostics;
use crate::engine::{Engine, SolverValues};
use crate::joint_ownership::{BreakableSync, JointHandle, JointSolverSync, JointSync};
use crate::joint_solver::JointSolverOverrides;
use crate::joints::{FixedJoint, HingeJoint, JointDisabled};
use crate::plugin::{JoltPlugin, JoltSettings};
use crate::resource::JoltWorld;
use crate::schedule::{PhysicsStep, PhysicsSystems};

type TestResult = Result<(), Box<dyn Error>>;

/// The hanging cube's weight in N: 1 m³ at Jolt's default density, 1000 kg.
const WEIGHT: f32 = 1000.0 * 9.81;

#[derive(Resource)]
struct Seen<M: Message>(Vec<M>);

fn collect<M: Message + Clone>(mut reader: MessageReader<M>, mut seen: ResMut<Seen<M>>) {
    seen.0.extend(reader.read().cloned());
}

fn record<M: Message + Clone>(app: &mut App) {
    app.insert_resource(Seen::<M>(Vec::new())).add_systems(
        FixedPostUpdate,
        collect::<M>.after(PhysicsSystems::Breakables),
    );
}

fn seen<M: Message>(app: &App) -> &[M] {
    &app.world().resource::<Seen<M>>().0
}

/// An app with Jolt's gravity, one fixed tick per update, the breakable messages recorded and the
/// clock started.
fn app(substeps: u32) -> App {
    let mut app = App::new();
    let settings = JoltSettings::default().with_substeps(substeps);
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings).expect("valid settings"))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    record::<JointBroken>(&mut app);
    record::<BreakableJointRejected>(&mut app);
    record::<UnsupportedBreakable>(&mut app);
    app.update();
    app
}

fn engine(app: &App) -> &Engine {
    app.world().resource::<JoltWorld>().engine()
}

fn handle(app: &App, entity: Entity) -> Option<AnyConstraintId> {
    app.world().get::<JointHandle>(entity).map(|h| h.0)
}

/// A static anchor at (0, 2, 0) and a dynamic unit cube at the origin.
fn bodies(app: &mut App) -> (Entity, Entity) {
    let cube = Collider::cuboid(Vec3::splat(0.5)).expect("valid cube");
    let anchor = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            cube.clone(),
            Transform::from_xyz(0.0, 2.0, 0.0),
        ))
        .id();
    let block = app
        .world_mut()
        .spawn((RigidBody::Dynamic, cube, Transform::default()))
        .id();
    (anchor, block)
}

#[test]
fn hanging_weld_breaks_once_with_message_and_marker() -> TestResult {
    for substeps in [1, 2] {
        let mut app = app(substeps);
        let (anchor, block) = bodies(&mut app);
        let weld = app
            .world_mut()
            .spawn((
                FixedJoint::new(anchor, block, FixedConstraintSettings::default()),
                BreakableJoint {
                    max_force: WEIGHT * 0.75,
                    max_torque: f32::INFINITY,
                    confirm_steps: 2,
                },
            ))
            .id();

        // Created and registered in the first tick; sampled over the limit in that tick's step.
        app.update();
        let id = handle(&app, weld).ok_or("weld not created")?;
        assert_eq!(engine(&app).breakable_state(id), Some((1, Some(1))));
        assert!(seen::<JointBroken>(&app).is_empty());
        assert_eq!(
            app.world()
                .resource::<JoltDiagnostics>()
                .breakables_visited(),
            1
        );

        app.update();
        let step = app.world().resource::<PhysicsStep>().get();
        let broken = seen::<JointBroken>(&app).to_vec();
        assert_eq!(broken.len(), 1, "substeps {substeps}");
        assert_eq!(broken[0].joint, weld);
        assert_eq!(broken[0].bodies, [anchor, block]);
        assert_eq!(broken[0].step, step);
        assert!(
            (broken[0].force - WEIGHT).abs() < WEIGHT * 0.05,
            "substeps {substeps}: {} N",
            broken[0].force
        );
        assert!(broken[0].torque.is_finite());
        assert_eq!(engine(&app).is_joint_enabled(id), Some(false));
        assert!(app.world().get::<JointDisabled>(weld).is_some());
        assert_eq!(
            app.world().get::<JointSync>(weld).map(|s| s.enabled),
            Some(false)
        );

        for _ in 0..4 {
            app.update();
        }
        assert_eq!(seen::<JointBroken>(&app).len(), 1);
        assert_eq!(handle(&app, weld), Some(id));
        assert_eq!(engine(&app).is_joint_enabled(id), Some(false));
        assert_eq!(
            app.world()
                .resource::<JoltDiagnostics>()
                .breakables_visited(),
            0
        );
    }
    Ok(())
}

#[test]
fn invalid_and_unsupported_values_are_reported_once() -> TestResult {
    let mut app = app(1);
    let (anchor, block) = bodies(&mut app);
    let nan = BreakableJoint {
        max_force: f32::NAN,
        max_torque: 1.0,
        confirm_steps: 1,
    };
    let weld = app
        .world_mut()
        .spawn((
            FixedJoint::new(anchor, block, FixedConstraintSettings::default()),
            nan,
        ))
        .id();
    let hinge_settings = HingeConstraintSettings::new(
        oxijolt::RVec3::new(0.0, 1.0, 0.0),
        oxijolt::Vec3::new(0.0, 0.0, 1.0),
        oxijolt::Vec3::new(1.0, 0.0, 0.0),
    );
    let valid = BreakableJoint {
        max_force: 1.0,
        max_torque: f32::INFINITY,
        confirm_steps: 1,
    };
    let hinge = app
        .world_mut()
        .spawn((HingeJoint::new(anchor, block, hinge_settings), valid))
        .id();
    for _ in 0..3 {
        app.update();
        app.world_mut().entity_mut(weld).insert(nan);
    }
    let rejected = seen::<BreakableJointRejected>(&app);
    assert_eq!(rejected.len(), 1);
    assert_eq!(rejected[0].entity, weld);
    assert!(matches!(rejected[0].error, BreakableJointError::MaxForce(v) if v.is_nan()));
    assert_eq!(
        seen::<UnsupportedBreakable>(&app),
        [UnsupportedBreakable {
            entity: hinge,
            kind: ConstraintType::Hinge,
        }]
    );
    let hinge_id = handle(&app, hinge).ok_or("hinge missing")?;
    assert_eq!(engine(&app).is_joint_enabled(hinge_id), Some(true));
    let weld_id = handle(&app, weld).ok_or("weld missing")?;
    assert_eq!(engine(&app).breakable_state(weld_id), None);

    // A corrected value registers; removing the component drops the registration and the cache.
    app.world_mut().entity_mut(weld).insert(BreakableJoint {
        max_force: f32::INFINITY,
        max_torque: f32::INFINITY,
        confirm_steps: 1,
    });
    app.update();
    assert!(engine(&app).breakable_state(weld_id).is_some());
    app.world_mut().entity_mut(weld).remove::<BreakableJoint>();
    app.update();
    assert_eq!(engine(&app).breakable_state(weld_id), None);
    assert!(app.world().get::<BreakableSync>(weld).is_none());
    Ok(())
}

#[test]
fn solver_overrides_apply_live_and_restore_the_creation_values() -> TestResult {
    let mut app = app(1);
    let (anchor, block) = bodies(&mut app);
    let settings = FixedConstraintSettings::default()
        .constraint_priority(7)
        .position_steps_override(3);
    let weld = app
        .world_mut()
        .spawn((
            FixedJoint::new(anchor, block, settings),
            JointSolverOverrides {
                priority: Some(1),
                velocity_steps_override: Some(20),
                position_steps_override: None,
            },
        ))
        .id();
    app.update();
    let id = handle(&app, weld).ok_or("weld missing")?;
    let values = |app: &App| engine(app).solver_values(id);
    let expect = |priority, velocity, position| {
        Some(SolverValues {
            priority,
            velocity,
            position,
        })
    };
    assert_eq!(values(&app), expect(1, 20, 3));

    app.world_mut()
        .entity_mut(weld)
        .insert(JointSolverOverrides {
            velocity_steps_override: Some(20),
            ..Default::default()
        });
    app.update();
    assert_eq!(values(&app), expect(7, 20, 3));

    app.world_mut()
        .entity_mut(weld)
        .remove::<JointSolverOverrides>();
    app.update();
    assert_eq!(values(&app), expect(7, 0, 3));
    assert!(app.world().get::<JointSolverSync>(weld).is_none());
    Ok(())
}
