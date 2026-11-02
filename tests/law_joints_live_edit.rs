//! A live edit of a joint component is reported once per change and never rebuilds the native
//! joint: same id, same native constraint, no recreation.

use std::error::Error;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{AnyConstraintId, ConstraintType, FixedConstraintSettings, RVec3};
use oxijolt_bevy::{
    Collider, FixedJoint, JointDisabled, JointLiveChangeUnsupported, JoltEntities, JoltPlugin,
    JoltSettings, JoltWorld, PhysicsSystems, RigidBody, ownership_report,
};

type TestResult = Result<(), Box<dyn Error>>;

/// Every live-change message, collected after each fixed tick.
#[derive(Resource, Default)]
struct Seen(Vec<JointLiveChangeUnsupported>);

fn collect(mut reader: MessageReader<JointLiveChangeUnsupported>, mut seen: ResMut<Seen>) {
    seen.0.extend(reader.read().copied());
}

/// The messages seen so far as `(entity, joint, kind)`.
fn seen(app: &App) -> Vec<(Entity, AnyConstraintId, ConstraintType)> {
    app.world()
        .resource::<Seen>()
        .0
        .iter()
        .map(|message| (message.entity, message.joint, message.kind))
        .collect()
}

fn joint_of(app: &mut App, entity: Entity) -> Result<Option<AnyConstraintId>, Box<dyn Error>> {
    Ok(app
        .world_mut()
        .run_system_once(move |joints: JoltEntities| joints.joint_of(entity))
        .map_err(|err| err.to_string())?)
}

fn weld(at_y: oxijolt::Real) -> FixedConstraintSettings {
    FixedConstraintSettings::new(
        RVec3::new(0.0, at_y, 0.0),
        oxijolt::Vec3::new(1.0, 0.0, 0.0),
        oxijolt::Vec3::new(0.0, 1.0, 0.0),
    )
}

/// After every tick: the one native joint is still `id`, owned by `joint`, and nothing is pending.
fn assert_unchanged(app: &mut App, joint: Entity, id: AnyConstraintId) -> TestResult {
    assert_eq!(
        joint_of(app, joint)?,
        Some(id),
        "the live joint keeps its id"
    );
    let natives: Vec<AnyConstraintId> = app
        .world()
        .resource::<JoltWorld>()
        .constraint_ids()
        .collect();
    assert_eq!(natives, [id], "no native joint was rebuilt or added");
    let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    assert!(report.is_settled(), "{report:?}");
    Ok(())
}

#[test]
fn live_joint_settings_edit_reports_once() -> TestResult {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default())?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1))
        .init_resource::<Seen>()
        .add_systems(FixedPostUpdate, collect.after(PhysicsSystems::Breakables));
    let cube = Collider::cuboid(Vec3::splat(0.25))?;
    let anchor = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            cube.clone(),
            Transform::from_xyz(0.0, 3.0, 0.0),
        ))
        .id();
    let block = app
        .world_mut()
        .spawn((RigidBody::Dynamic, cube, Transform::from_xyz(0.0, 2.0, 0.0)))
        .id();
    let joint = app
        .world_mut()
        .spawn(FixedJoint::new(anchor, block, weld(2.5)))
        .id();
    app.update(); // the first update only starts the clock
    app.update(); // one fixed tick: bodies, then the joint
    let id = joint_of(&mut app, joint)?.ok_or("GATE broken: the joint was not created")?;
    assert_unchanged(&mut app, joint, id)?;

    let expected = (joint, id, ConstraintType::Fixed);
    let edit = |app: &mut App, settings: FixedConstraintSettings| -> TestResult {
        app.world_mut()
            .get_mut::<FixedJoint>(joint)
            .ok_or("no FixedJoint")?
            .settings = settings;
        Ok(())
    };

    // Ticks without an edit report nothing.
    for _ in 0..3 {
        app.update();
        assert_unchanged(&mut app, joint, id)?;
    }
    assert_eq!(seen(&app), []);

    // A different value: one message, then quiet on later ticks.
    edit(&mut app, weld(2.4))?;
    for _ in 0..5 {
        app.update();
        assert_unchanged(&mut app, joint, id)?;
        assert_eq!(seen(&app), [expected]);
    }

    // The same value written again is not a change.
    edit(&mut app, weld(2.4))?;
    for _ in 0..3 {
        app.update();
        assert_unchanged(&mut app, joint, id)?;
    }
    assert_eq!(seen(&app), [expected]);

    // Toggling `JointDisabled` is not a settings edit.
    app.world_mut().entity_mut(joint).insert(JointDisabled);
    app.update();
    app.world_mut().entity_mut(joint).remove::<JointDisabled>();
    app.update();
    assert_unchanged(&mut app, joint, id)?;
    assert_eq!(seen(&app), [expected]);

    // A further different value is reported again, on the same joint.
    edit(&mut app, weld(2.3))?;
    for _ in 0..3 {
        app.update();
        assert_unchanged(&mut app, joint, id)?;
        assert_eq!(seen(&app), [expected, expected]);
    }
    Ok(())
}

#[test]
fn identical_nan_settings_rewrite_reports_once() -> TestResult {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default())?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1))
        .init_resource::<Seen>()
        .add_systems(FixedPostUpdate, collect.after(PhysicsSystems::Breakables));
    let cube = Collider::cuboid(Vec3::splat(0.25))?;
    let anchor = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            cube.clone(),
            Transform::from_xyz(0.0, 3.0, 0.0),
        ))
        .id();
    let block = app
        .world_mut()
        .spawn((RigidBody::Dynamic, cube, Transform::from_xyz(0.0, 2.0, 0.0)))
        .id();
    let joint = app
        .world_mut()
        .spawn(FixedJoint::new(anchor, block, weld(2.0)))
        .id();
    app.update(); // the first update only starts the clock
    app.update(); // one fixed tick: bodies, then the joint
    let id = joint_of(&mut app, joint)?.ok_or("GATE broken: the joint was not created")?;

    let expected = (joint, id, ConstraintType::Fixed);
    let edit = |app: &mut App, settings: FixedConstraintSettings| -> TestResult {
        app.world_mut()
            .get_mut::<FixedJoint>(joint)
            .ok_or("no FixedJoint")?
            .settings = settings;
        Ok(())
    };

    // The same NaN-holding value written on consecutive ticks is one change, not one per write.
    for _ in 0..3 {
        edit(&mut app, weld(oxijolt::Real::NAN))?;
        app.update();
        assert_unchanged(&mut app, joint, id)?;
        assert_eq!(seen(&app), [expected]);
    }

    // A further different value is still reported.
    edit(&mut app, weld(2.4))?;
    app.update();
    assert_unchanged(&mut app, joint, id)?;
    assert_eq!(seen(&app), [expected, expected]);
    Ok(())
}
