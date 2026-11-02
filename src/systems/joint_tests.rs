//! Crate-internal tests of the joint half of `Prepare`: routing by object kind, the one-kind rule,
//! a removal closure blocked behind the engine's back, removal failure reports and the toggle's
//! failure path.

use std::error::Error;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{
    AnyConstraintId, ConstraintError, FixedConstraintSettings, GearConstraintSettings,
    HingeConstraint, HingeConstraintSettings, PointConstraintSettings, RVec3, Real, WorldSettings,
};

use crate::components::{Collider, RigidBody};
use crate::diagnostics::{
    BodyCreationError, BodyCreationFailed, JoltDiagnostics, ownership_report,
};
use crate::engine::Engine;
use crate::entities::JoltEntities;
use crate::joint_diagnostics::{
    JointCreationError, JointCreationFailed, JointOrphaned, JointRemovalFailed,
};
use crate::joint_impulses::JointImpulses;
use crate::joint_ownership::{JointHandle, JointSync};
use crate::joints::{FixedJoint, HingeJoint, JointDisabled, PointJoint};
use crate::ownership::BodyHandle;
use crate::plugin::{JoltPlugin, JoltSettings};
use crate::properties::Mass;
use crate::resource::JoltWorld;
use crate::schedule::PhysicsSystems;

type TestResult = Result<(), Box<dyn Error>>;

const Z: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 0.0, 1.0);
const X: oxijolt::Vec3 = oxijolt::Vec3::new(1.0, 0.0, 0.0);
const Y: oxijolt::Vec3 = oxijolt::Vec3::new(0.0, 1.0, 0.0);

/// Every message of type `M` seen after each tick.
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

/// An app with gravity off, one fixed tick per update, every joint and body failure recorded and
/// the clock already started.
fn app() -> App {
    let mut app = App::new();
    let settings = WorldSettings::default().gravity(oxijolt::Vec3::ZERO);
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::new(settings)).expect("valid settings"))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    record::<JointCreationFailed>(&mut app);
    record::<JointOrphaned>(&mut app);
    record::<JointRemovalFailed>(&mut app);
    record::<BodyCreationFailed>(&mut app);
    app.update();
    app
}

fn prepares(app: &App) -> u64 {
    app.world().resource::<JoltDiagnostics>().prepares()
}

/// One update, asserting it ran exactly one fixed tick.
fn tick(app: &mut App) {
    let before = prepares(app);
    app.update();
    assert_eq!(prepares(app), before + 1, "one update is one tick");
}

fn engine(app: &mut App) -> &mut Engine {
    app.world_mut()
        .resource_mut::<JoltWorld>()
        .into_inner()
        .engine_mut()
}

fn cube() -> Collider {
    Collider::cuboid(Vec3::splat(0.25)).expect("valid cube")
}

fn body(app: &mut App, motion: RigidBody, at: Vec3) -> Entity {
    app.world_mut()
        .spawn((motion, cube(), Transform::from_translation(at)))
        .id()
}

fn point(at: Vec3) -> RVec3 {
    RVec3::new(at.x as Real, at.y as Real, at.z as Real)
}

fn hinge_at(at: Vec3) -> HingeConstraintSettings {
    HingeConstraintSettings::new(point(at), Z, X)
}

fn weld_at(at: Vec3) -> FixedConstraintSettings {
    FixedConstraintSettings::new(point(at), X, Y)
}

fn handle(app: &App, entity: Entity) -> Option<AnyConstraintId> {
    app.world()
        .get::<JointHandle>(entity)
        .map(|handle| handle.0)
}

fn joint_of(app: &mut App, entity: Entity) -> Option<AnyConstraintId> {
    app.world_mut()
        .run_system_once(move |joints: JoltEntities| joints.joint_of(entity))
        .expect("JoltEntities is available")
}

fn readable(app: &mut App, entity: Entity) -> bool {
    app.world_mut()
        .run_system_once(move |impulses: JointImpulses| impulses.get(entity).is_some())
        .expect("JointImpulses is available")
}

fn joint_errors(app: &App) -> Vec<(Entity, JointCreationError)> {
    seen::<JointCreationFailed>(app)
        .iter()
        .map(|message| (message.entity, message.error))
        .collect()
}

fn orphan_messages(app: &App) -> Vec<(Entity, AnyConstraintId)> {
    seen::<JointOrphaned>(app)
        .iter()
        .map(|message| (message.entity, message.joint))
        .collect()
}

#[test]
fn same_entity_body_and_joint_route_by_object() -> TestResult {
    let mut app = app();
    let anchor = body(&mut app, RigidBody::Static, Vec3::Y * 2.0);

    // Success: the entity owns a body and a joint, both created in one `Prepare`.
    let both = body(&mut app, RigidBody::Dynamic, Vec3::ZERO);
    app.world_mut().entity_mut(both).insert(FixedJoint::new(
        anchor,
        both,
        FixedConstraintSettings::default(),
    ));
    // The joint fails while the body succeeds.
    let missing = app.world_mut().spawn_empty().id();
    let joint_fails = body(&mut app, RigidBody::Dynamic, Vec3::X * 3.0);
    app.world_mut()
        .entity_mut(joint_fails)
        .insert(FixedJoint::new(
            missing,
            joint_fails,
            weld_at(Vec3::X * 3.0),
        ));
    // The body fails natively (invalid mass) while the joint waits for it.
    let body_fails = body(&mut app, RigidBody::Dynamic, Vec3::X * 6.0);
    app.world_mut().entity_mut(body_fails).insert((
        Mass(-1.0),
        FixedJoint::new(anchor, body_fails, weld_at(Vec3::X * 6.0)),
    ));
    tick(&mut app);

    assert!(app.world().get::<BodyHandle>(both).is_some());
    assert!(joint_of(&mut app, both).is_some());
    assert!(app.world().get::<BodyHandle>(joint_fails).is_some());
    assert_eq!(joint_of(&mut app, joint_fails), None);
    assert!(app.world().get::<BodyHandle>(body_fails).is_none());
    assert_eq!(
        joint_errors(&app),
        [
            (
                joint_fails,
                JointCreationError::MissingBody { entity: missing }
            ),
            (
                body_fails,
                JointCreationError::MissingBody { entity: body_fails }
            ),
        ]
    );
    let body_errors: Vec<(Entity, BodyCreationError)> = seen::<BodyCreationFailed>(&app)
        .iter()
        .map(|message| (message.entity, message.error))
        .collect();
    assert_eq!(body_errors.len(), 1, "{body_errors:?}");
    assert_eq!(body_errors[0].0, body_fails);
    assert!(
        matches!(body_errors[0].1, BodyCreationError::Native(_)),
        "{body_errors:?}"
    );

    // The body is fixed: it is created, and the joint is retried after it.
    app.world_mut().entity_mut(body_fails).insert(Mass(2.0));
    tick(&mut app);
    tick(&mut app);
    assert!(app.world().get::<BodyHandle>(body_fails).is_some());
    assert!(joint_of(&mut app, body_fails).is_some());
    assert_eq!(seen::<BodyCreationFailed>(&app).len(), 1);
    assert_eq!(joint_errors(&app).len(), 2);
    let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    assert!(report.is_settled(), "{report:?}");
    Ok(())
}

#[test]
fn several_kinds_are_rejected_in_one_bundle_and_after_adding_a_second_kind() -> TestResult {
    let mut app = app();
    let anchor = body(&mut app, RigidBody::Static, Vec3::Y * 2.0);
    let block = body(&mut app, RigidBody::Dynamic, Vec3::ZERO);
    let bundle = app
        .world_mut()
        .spawn((
            FixedJoint::new(anchor, block, FixedConstraintSettings::default()),
            PointJoint::new(anchor, block, PointConstraintSettings::default()),
        ))
        .id();
    let live = app
        .world_mut()
        .spawn(HingeJoint::new(anchor, block, hinge_at(Vec3::ZERO)))
        .id();
    tick(&mut app);
    let hinge = joint_of(&mut app, live).ok_or("no hinge")?;
    assert_eq!(joint_of(&mut app, bundle), None);
    assert_eq!(engine(&mut app).world().constraint_count(), 1);
    assert_eq!(
        joint_errors(&app),
        [(bundle, JointCreationError::SeveralKinds)]
    );

    // A second kind on a live joint removes the native joint.
    app.world_mut().entity_mut(live).insert(PointJoint::new(
        anchor,
        block,
        PointConstraintSettings::default(),
    ));
    tick(&mut app);
    assert!(!engine(&mut app).world().contains_constraint(hinge));
    assert_eq!(engine(&mut app).world().constraint_count(), 0);
    assert_eq!(
        joint_errors(&app),
        [
            (bundle, JointCreationError::SeveralKinds),
            (live, JointCreationError::SeveralKinds)
        ]
    );
    for _ in 0..3 {
        tick(&mut app);
    }
    assert_eq!(joint_errors(&app).len(), 2, "rejected once per change");

    // Back to one kind: a fresh joint.
    app.world_mut().entity_mut(live).remove::<PointJoint>();
    tick(&mut app);
    let fresh = joint_of(&mut app, live).ok_or("no fresh hinge")?;
    assert_ne!(fresh, hinge);
    let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    assert!(report.is_settled(), "{report:?}");
    Ok(())
}

/// Two hinges on one static anchor, H1 on `b` and H2 on `c`, and a foreign gear on (b, c) that
/// couples them, so the engine cannot remove H1 or H2 while it exists.
struct Blocked {
    b: Entity,
    h1: Entity,
    h1_id: AnyConstraintId,
    foreign: AnyConstraintId,
}

fn blocked_rig(app: &mut App) -> Result<Blocked, Box<dyn Error>> {
    let anchor = body(app, RigidBody::Static, Vec3::Y * 2.0);
    let b = body(app, RigidBody::Dynamic, Vec3::new(-1.0, 0.0, 0.0));
    let c = body(app, RigidBody::Dynamic, Vec3::new(1.0, 0.0, 0.0));
    let h1 = app
        .world_mut()
        .spawn(HingeJoint::new(
            anchor,
            b,
            hinge_at(Vec3::new(-1.0, 0.0, 0.0)),
        ))
        .id();
    let h2 = app
        .world_mut()
        .spawn(HingeJoint::new(
            anchor,
            c,
            hinge_at(Vec3::new(1.0, 0.0, 0.0)),
        ))
        .id();
    tick(app);
    let h1_id = joint_of(app, h1).ok_or("no hinge 1")?;
    let h2_id = joint_of(app, h2).ok_or("no hinge 2")?;
    let body_b = app.world().get::<BodyHandle>(b).ok_or("no body b")?.0;
    let body_c = app.world().get::<BodyHandle>(c).ok_or("no body c")?.0;
    let settings = GearConstraintSettings::new(Z, Z, 1.0).constraints(
        h1_id.downcast::<HingeConstraint>().ok_or("not a hinge")?,
        h2_id.downcast::<HingeConstraint>().ok_or("not a hinge")?,
    );
    let foreign = engine(app)
        .world_mut()
        .create_constraint(body_b, body_c, &settings)?
        .into();
    Ok(Blocked {
        b,
        h1,
        h1_id,
        foreign,
    })
}

fn unblock(app: &mut App, rig: &Blocked) -> TestResult {
    engine(app).world_mut().remove_constraint(rig.foreign)?;
    Ok(())
}

/// The ownership report, which must be consistent; the foreign gear is its one untracked joint.
fn consistent_but_foreign(app: &mut App, rig: &Blocked) -> Result<(), Box<dyn Error>> {
    let mut report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    assert_eq!(report.untracked_joints, [rig.foreign]);
    assert_eq!(report.invalid_joint_handles, []);
    report.untracked_joints.clear();
    assert!(report.is_consistent(), "{report:?}");
    Ok(())
}

#[test]
fn blocked_closure_joint_keeps_its_handle_then_is_orphaned_once() -> TestResult {
    let mut app = app();
    let rig = blocked_rig(&mut app)?;
    let owner = rig.h1.to_bits();

    // The body goes: the closure takes H1, whose removal the foreign gear blocks.
    app.world_mut().despawn(rig.b);
    for _ in 0..3 {
        tick(&mut app);
        assert_eq!(handle(&app, rig.h1), Some(rig.h1_id), "the handle stays");
        assert_eq!(joint_of(&mut app, rig.h1), None);
        assert!(!readable(&mut app, rig.h1));
        assert_eq!(
            engine(&mut app).joint_record(rig.h1_id),
            Some((owner, false, false))
        );
        consistent_but_foreign(&mut app, &rig)?;
        assert_eq!(orphan_messages(&app), []);
    }

    unblock(&mut app, &rig)?;
    tick(&mut app);
    assert_eq!(orphan_messages(&app), [(rig.h1, rig.h1_id)]);
    assert!(app.world().get::<JointDisabled>(rig.h1).is_some());
    assert_eq!(handle(&app, rig.h1), None);
    for _ in 0..3 {
        tick(&mut app);
    }
    assert_eq!(orphan_messages(&app).len(), 1, "orphaned exactly once");
    assert_eq!(handle(&app, rig.h1), None, "not recreated");
    assert_eq!(engine(&mut app).joint_record(rig.h1_id), None);
    let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    assert!(report.is_settled(), "{report:?}");
    Ok(())
}

#[test]
fn blocked_closure_joint_explicit_removal_while_blocked_is_not_an_orphan() -> TestResult {
    for despawn in [true, false] {
        let mut app = app();
        let rig = blocked_rig(&mut app)?;
        let owner = rig.h1.to_bits();
        app.world_mut().despawn(rig.b);
        tick(&mut app);
        assert_eq!(
            engine(&mut app).joint_record(rig.h1_id),
            Some((owner, false, false))
        );

        if despawn {
            app.world_mut().despawn(rig.h1);
        } else {
            app.world_mut().entity_mut(rig.h1).remove::<HingeJoint>();
        }
        tick(&mut app);
        assert_eq!(
            engine(&mut app).joint_record(rig.h1_id),
            Some((owner, false, true)),
            "despawn {despawn}: the explicit removal is recorded as requested"
        );

        unblock(&mut app, &rig)?;
        tick(&mut app);
        tick(&mut app);
        assert_eq!(orphan_messages(&app), [], "despawn {despawn}");
        assert_eq!(engine(&mut app).joint_record(rig.h1_id), None);
        if !despawn {
            assert!(app.world().get::<JointDisabled>(rig.h1).is_none());
        }
        let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
        assert!(report.is_settled(), "despawn {despawn}: {report:?}");
    }
    Ok(())
}

#[test]
fn blocked_closure_joint_with_rebuilt_body() -> TestResult {
    let mut app = app();
    let rig = blocked_rig(&mut app)?;
    let old_body = app.world().get::<BodyHandle>(rig.b).ok_or("no body")?.0;

    // The body is rebuilt while H1's removal is blocked.
    app.world_mut().entity_mut(rig.b).remove::<RigidBody>();
    tick(&mut app);
    app.world_mut().entity_mut(rig.b).insert(RigidBody::Dynamic);
    for _ in 0..2 {
        tick(&mut app);
        assert_eq!(handle(&app, rig.h1), Some(rig.h1_id));
        assert_eq!(joint_of(&mut app, rig.h1), None);
    }

    unblock(&mut app, &rig)?;
    tick(&mut app);
    assert_eq!(orphan_messages(&app), [(rig.h1, rig.h1_id)]);
    assert!(app.world().get::<JointDisabled>(rig.h1).is_some());
    let new_body = app.world().get::<BodyHandle>(rig.b).ok_or("no new body")?.0;
    assert_ne!(new_body, old_body);
    for _ in 0..3 {
        tick(&mut app);
    }
    assert_eq!(handle(&app, rig.h1), None, "no new joint while disabled");
    assert_eq!(joint_of(&mut app, rig.h1), None);
    assert_eq!(orphan_messages(&app).len(), 1);
    let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    assert!(report.is_settled(), "{report:?}");
    Ok(())
}

#[test]
fn joint_removal_failure_is_reported_once_per_change() -> TestResult {
    let mut app = app();
    let rig = blocked_rig(&mut app)?;
    app.world_mut().despawn(rig.h1);
    for _ in 0..5 {
        tick(&mut app);
        let failures = app
            .world()
            .resource::<JoltDiagnostics>()
            .joint_removal_failures()
            .to_vec();
        assert_eq!(failures.len(), 1);
        assert_eq!(
            (failures[0].entity, failures[0].joint, failures[0].error),
            (
                rig.h1,
                rig.h1_id,
                ConstraintError::UsedByConstraint(rig.foreign)
            )
        );
    }
    let messages: Vec<_> = seen::<JointRemovalFailed>(&app)
        .iter()
        .map(|message| (message.entity, message.joint, message.error))
        .collect();
    assert_eq!(
        messages,
        [(
            rig.h1,
            rig.h1_id,
            ConstraintError::UsedByConstraint(rig.foreign)
        )]
    );

    unblock(&mut app, &rig)?;
    tick(&mut app);
    assert!(
        app.world()
            .resource::<JoltDiagnostics>()
            .joint_removal_failures()
            .is_empty()
    );
    assert_eq!(seen::<JointRemovalFailed>(&app).len(), 1);
    assert!(!engine(&mut app).world().contains_constraint(rig.h1_id));
    assert_eq!(orphan_messages(&app), []);
    Ok(())
}

#[test]
fn toggle_mutation_failure_keeps_the_cache() -> TestResult {
    let mut app = app();
    let anchor = body(&mut app, RigidBody::Static, Vec3::Y * 2.0);
    let block = body(&mut app, RigidBody::Dynamic, Vec3::ZERO);
    let joint = app
        .world_mut()
        .spawn(FixedJoint::new(
            anchor,
            block,
            FixedConstraintSettings::new(point(Vec3::ZERO), X, Y),
        ))
        .id();
    tick(&mut app);
    let id = joint_of(&mut app, joint).ok_or("no joint")?;

    // The native joint goes behind the engine's back: the record stays live, the native call fails.
    engine(&mut app).world_mut().remove_constraint(id)?;
    app.world_mut().entity_mut(joint).insert(JointDisabled);
    for _ in 0..3 {
        tick(&mut app);
        let sync = app.world().get::<JointSync>(joint).ok_or("no cache")?;
        assert!(sync.enabled, "the cache changed after a failed native call");
        let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
        assert_eq!(report.missing_joints, [(joint, id)]);
    }
    Ok(())
}

#[test]
fn foreign_handle_reads_none() -> TestResult {
    let mut app = app();
    let anchor = body(&mut app, RigidBody::Static, Vec3::Y * 2.0);
    let block = body(&mut app, RigidBody::Dynamic, Vec3::ZERO);
    let joint = app
        .world_mut()
        .spawn(FixedJoint::new(
            anchor,
            block,
            FixedConstraintSettings::default(),
        ))
        .id();
    tick(&mut app);
    let id = joint_of(&mut app, joint).ok_or("no joint")?;
    assert!(readable(&mut app, joint));

    // A handle naming another entity's live joint, as a bug could leave it.
    let forged = app.world_mut().spawn(JointHandle(id)).id();
    assert_eq!(joint_of(&mut app, forged), None);
    assert!(!readable(&mut app, forged), "a foreign live joint is read");
    let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    assert_eq!(report.invalid_joint_handles, [(forged, id)]);
    Ok(())
}
