//! Law 3, joints: no orphan Jolt constraints. After every update D5 holds for bodies and joints:
//! every native constraint has one record and every record its native constraint, every live joint
//! maps to its entity and back, a joint waiting for removal is hidden from `JoltEntities` and
//! `JointImpulses`, and no joint is pending after an executed `Prepare`.

mod joints_support;
mod support;

use std::error::Error;

use bevy::prelude::*;
use oxijolt::{
    AnyConstraintId, BodyError, ConstraintError, DistanceConstraintSettings,
    FixedConstraintSettings, GearConstraintSettings, HingeConstraintSettings, PhysicsWorld,
    PointConstraintSettings, PulleyConstraintSettings, RVec3, RackAndPinionConstraintSettings,
    SixDofAxis, SixDofConstraintAxis, SixDofConstraintSettings, SliderConstraintSettings,
    WorldSettings,
};
use oxijolt_bevy::{
    BodyInputError, BodyInputRejected, DistanceJoint, FixedJoint, GearJoint, HingeJoint,
    JointCreationError, JointDisabled, JoltSettings, JoltWorld, Mass, PhysicsPaused, PhysicsStep,
    PhysicsSystems, PointJoint, PulleyJoint, RackAndPinionJoint, RigidBody, SixDofJoint,
    SliderJoint, ownership_report,
};

use joints_support::{
    Coupling, X, Y, Z, body, creation_failures, cube, disabled, orphans, point, rig, step,
};
use support::{body_of, collect, collected, entity_of_joint, impulse, joint_of, native_joints};

type TestResult = Result<(), Box<dyn Error>>;

fn law_app() -> App {
    joints_support::app(JoltSettings::default())
}

/// A static anchor and a dynamic block 1 m below it, welded at the block's centre.
fn weld(app: &mut App, origin: Vec3) -> (Entity, Entity, Entity) {
    let anchor = body(app, RigidBody::Static, origin + Vec3::Y);
    let block = body(app, RigidBody::Dynamic, origin);
    let joint = app
        .world_mut()
        .spawn(FixedJoint::new(anchor, block, weld_settings(origin)))
        .id();
    (anchor, block, joint)
}

fn weld_settings(at: Vec3) -> FixedConstraintSettings {
    FixedConstraintSettings::new(point(at), X, Y)
}

fn settled(app: &mut App) -> bool {
    ownership_report(app.world_mut())
        .expect("GATE broken: no JoltWorld")
        .is_settled()
}

fn pending_joints(app: &mut App) -> Vec<(Entity, AnyConstraintId)> {
    ownership_report(app.world_mut())
        .expect("GATE broken: no JoltWorld")
        .pending_joints
}

fn is_native(app: &App, id: AnyConstraintId) -> bool {
    app.world().resource::<JoltWorld>().contains_constraint(id)
}

fn set_virtual_paused(app: &mut App, paused: bool) {
    let mut time = app.world_mut().resource_mut::<Time<Virtual>>();
    if paused {
        time.pause();
    } else {
        time.unpause();
    }
}

/// Whether the native constraint `id` (a fixed joint) is enabled.
fn fixed_enabled(app: &App, id: AnyConstraintId) -> Result<bool, Box<dyn Error>> {
    let typed = id
        .downcast::<oxijolt::FixedConstraint>()
        .ok_or("not a fixed joint")?;
    Ok(app
        .world()
        .resource::<JoltWorld>()
        .constraint(typed)?
        .is_enabled())
}

#[test]
fn joint_and_body_removed_in_one_update_in_both_orders() -> TestResult {
    for joint_first in [true, false] {
        let mut app = law_app();
        let (anchor, block, joint) = weld(&mut app, Vec3::ZERO);
        step(&mut app, 1, 1);
        let id = joint_of(&mut app, joint).ok_or("GATE broken: no joint")?;
        let block_id = body_of(&mut app, block).ok_or("GATE broken: no block")?;
        if joint_first {
            app.world_mut().despawn(joint);
            app.world_mut().despawn(block);
        } else {
            app.world_mut().despawn(block);
            app.world_mut().despawn(joint);
        }
        step(&mut app, 1, 1);
        assert!(!is_native(&app, id), "joint_first {joint_first}");
        assert!(
            !app.world().resource::<JoltWorld>().contains_body(block_id),
            "joint_first {joint_first}"
        );
        assert_eq!(orphans(&app), [], "an explicit removal is no orphan");
        assert!(body_of(&mut app, anchor).is_some());
        assert!(settled(&mut app));
    }
    Ok(())
}

#[test]
fn body_and_joint_on_one_entity_despawn() -> TestResult {
    let mut app = law_app();
    let anchor = body(&mut app, RigidBody::Static, Vec3::Y);
    let block = body(&mut app, RigidBody::Dynamic, Vec3::ZERO);
    app.world_mut().entity_mut(block).insert(FixedJoint::new(
        anchor,
        block,
        weld_settings(Vec3::ZERO),
    ));
    step(&mut app, 1, 1);
    let id = joint_of(&mut app, block).ok_or("no joint")?;
    let block_id = body_of(&mut app, block).ok_or("no body")?;
    assert_eq!(entity_of_joint(&mut app, id), Some(block));

    app.world_mut().despawn(block);
    step(&mut app, 1, 1);
    assert!(!is_native(&app, id));
    assert!(!app.world().resource::<JoltWorld>().contains_body(block_id));
    assert_eq!(orphans(&app), []);
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn joint_removal_while_virtual_paused_stays_hidden() -> TestResult {
    let mut app = law_app();
    let (_, _, joint) = weld(&mut app, Vec3::ZERO);
    step(&mut app, 1, 1);
    let id = joint_of(&mut app, joint).ok_or("no joint")?;

    set_virtual_paused(&mut app, true);
    app.world_mut().despawn(joint);
    for _ in 0..3 {
        step(&mut app, 1, 0);
        assert!(is_native(&app, id));
        assert_eq!(pending_joints(&mut app), [(joint, id)]);
        assert_eq!(entity_of_joint(&mut app, id), None);
    }
    set_virtual_paused(&mut app, false);
    step(&mut app, 1, 1);
    assert!(!is_native(&app, id));
    assert_eq!(orphans(&app), []);
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn zero_tick_updates_keep_joint_state() -> TestResult {
    let mut app = law_app();
    let (_, _, joint) = weld(&mut app, Vec3::ZERO);
    let (_, _, other) = weld(&mut app, Vec3::X * 4.0);
    step(&mut app, 1, 1);
    let id = joint_of(&mut app, joint).ok_or("no joint")?;
    let other_id = joint_of(&mut app, other).ok_or("no joint")?;

    app.world_mut().entity_mut(joint).insert(JointDisabled);
    step(&mut app, 1, 1);
    assert!(!fixed_enabled(&app, id)?);

    // The toggle goes and the other joint is despawned during updates without a fixed tick: no
    // `Prepare`, so nothing changes natively, and the removal is not lost.
    app.world_mut().entity_mut(joint).remove::<JointDisabled>();
    app.world_mut().despawn(other);
    for _ in 0..3 {
        step(&mut app, 0, 0);
        assert!(!fixed_enabled(&app, id)?);
        assert!(is_native(&app, other_id));
        assert_eq!(pending_joints(&mut app), [(other, other_id)]);
        assert_eq!(entity_of_joint(&mut app, other_id), None);
    }
    step(&mut app, 1, 1);
    assert!(fixed_enabled(&app, id)?, "the toggle removal was lost");
    assert!(!is_native(&app, other_id));
    assert_eq!(joint_of(&mut app, joint), Some(id));
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn physics_paused_prepare_creates_and_removes_joints() -> TestResult {
    let mut app = law_app();
    let (_, _, old) = weld(&mut app, Vec3::ZERO);
    step(&mut app, 1, 1);
    let old_id = joint_of(&mut app, old).ok_or("no joint")?;

    app.insert_resource(PhysicsPaused(true));
    app.world_mut().despawn(old);
    let (_, _, new) = weld(&mut app, Vec3::X * 4.0);
    step(&mut app, 1, 1);
    assert!(!is_native(&app, old_id));
    let new_id = joint_of(&mut app, new).ok_or("no joint created while paused")?;
    assert!(is_native(&app, new_id));
    assert_eq!(app.world().resource::<PhysicsStep>().get(), 1);
    assert!(settled(&mut app));
    Ok(())
}

/// The joint entity a system after the physics sets despawns.
#[derive(Resource, Default)]
struct DespawnAfterEvents(Option<Entity>);

fn despawn_after_events(mut target: ResMut<DespawnAfterEvents>, mut commands: Commands) {
    if let Some(entity) = target.0.take() {
        commands.entity(entity).despawn();
    }
}

#[test]
fn joint_despawn_after_events_waits_for_next_prepare() -> TestResult {
    let mut app = law_app();
    app.init_resource::<DespawnAfterEvents>().add_systems(
        FixedPostUpdate,
        despawn_after_events.after(PhysicsSystems::Breakables),
    );
    let (_, _, joint) = weld(&mut app, Vec3::ZERO);
    step(&mut app, 1, 1);
    let id = joint_of(&mut app, joint).ok_or("no joint")?;

    app.insert_resource(DespawnAfterEvents(Some(joint)));
    step(&mut app, 1, 1);
    assert!(app.world().get_entity(joint).is_err());
    assert!(is_native(&app, id));
    assert_eq!(pending_joints(&mut app), [(joint, id)]);
    assert_eq!(entity_of_joint(&mut app, id), None);

    step(&mut app, 1, 1);
    assert!(!is_native(&app, id));
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn joint_creation_failure_is_typed_and_retried_only_after_a_change() -> TestResult {
    let mut app = law_app();
    // `MissingBody`: the second entity has no body yet.
    let anchor = body(&mut app, RigidBody::Static, Vec3::Y);
    let later = app.world_mut().spawn_empty().id();
    let joint = app
        .world_mut()
        .spawn(FixedJoint::new(anchor, later, weld_settings(Vec3::ZERO)))
        .id();
    for _ in 0..5 {
        step(&mut app, 1, 1);
    }
    let missing = (joint, JointCreationError::MissingBody { entity: later });
    assert_eq!(creation_failures(&app), [missing]);
    assert_eq!(joint_of(&mut app, joint), None);

    // The body appears without any edit of the joint: the joint follows.
    app.world_mut()
        .entity_mut(later)
        .insert((RigidBody::Dynamic, cube(), Transform::default()));
    step(&mut app, 1, 1);
    step(&mut app, 1, 1);
    assert!(joint_of(&mut app, joint).is_some(), "not retried");
    assert_eq!(creation_failures(&app), [missing]);

    // NaN settings: one native failure, then quiet.
    let nan = app
        .world_mut()
        .spawn(FixedJoint::new(
            anchor,
            later,
            FixedConstraintSettings::new(RVec3::new(f64::NAN as oxijolt::Real, 0.0, 0.0), X, Y),
        ))
        .id();
    for _ in 0..20 {
        step(&mut app, 1, 1);
    }
    let failures = creation_failures(&app);
    assert_eq!(failures.len(), 2, "{failures:?}");
    assert_eq!(failures[1].0, nan);
    assert!(
        matches!(
            failures[1].1,
            JointCreationError::Native(ConstraintError::InvalidValue(_))
        ),
        "{failures:?}"
    );
    assert!(settled(&mut app));

    // `NotDynamic`, one row per side: body 1 static, body 2 kinematic.
    for static_side in [true, false] {
        let mut app = law_app();
        let r = rig(&mut app, Coupling::Gear, Vec3::ZERO);
        let wrong = if static_side {
            body(&mut app, RigidBody::Static, Vec3::new(-1.0, 4.0, 0.0))
        } else {
            body(&mut app, RigidBody::Kinematic, Vec3::new(1.0, 4.0, 0.0))
        };
        let (body1, body2) = if static_side {
            (wrong, r.w2)
        } else {
            (r.w1, wrong)
        };
        let gear = app
            .world_mut()
            .spawn(GearJoint::new(
                body1,
                body2,
                r.r1,
                r.r2,
                GearConstraintSettings::new(Z, Z, 2.0),
            ))
            .id();
        for _ in 0..3 {
            step(&mut app, 1, 1);
        }
        let wrong_id = body_of(&mut app, wrong).ok_or("no body")?;
        assert_eq!(
            creation_failures(&app),
            [(
                gear,
                JointCreationError::Native(ConstraintError::NotDynamic(wrong_id))
            )],
            "static_side {static_side}"
        );
        assert!(
            joint_of(&mut app, r.c).is_some(),
            "the rig's own gear lives"
        );
    }
    Ok(())
}

#[test]
fn remove_and_readd_joint_in_one_update_creates_a_new_joint() -> TestResult {
    let mut app = law_app();
    let (anchor, block, joint) = weld(&mut app, Vec3::ZERO);
    step(&mut app, 1, 1);
    let old = joint_of(&mut app, joint).ok_or("no joint")?;

    app.world_mut().entity_mut(joint).remove::<FixedJoint>();
    app.world_mut().entity_mut(joint).insert(FixedJoint::new(
        anchor,
        block,
        weld_settings(Vec3::ZERO),
    ));
    step(&mut app, 1, 1);
    let new = joint_of(&mut app, joint).ok_or("no new joint")?;
    assert_ne!(new, old);
    assert!(!is_native(&app, old));
    assert_eq!(native_joints(&app), [new]);
    assert_eq!(orphans(&app), []);
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn cloned_joint_entity_gets_its_own_joint() -> TestResult {
    let mut app = law_app();
    let (_, _, joint) = weld(&mut app, Vec3::ZERO);
    step(&mut app, 1, 1);
    let id = joint_of(&mut app, joint).ok_or("no joint")?;

    let clone = app.world_mut().entity_mut(joint).clone_and_spawn();
    step(&mut app, 1, 1);
    let clone_id = joint_of(&mut app, clone).ok_or("the clone has no joint")?;
    assert_ne!(clone_id, id);
    assert_eq!(joint_of(&mut app, joint), Some(id));
    assert_eq!(entity_of_joint(&mut app, clone_id), Some(clone));
    assert_eq!(native_joints(&app), [id, clone_id]);
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn joint_withdrawn_before_first_prepare_never_reaches_jolt() -> TestResult {
    let mut app = law_app();
    let (_, _, despawned) = weld(&mut app, Vec3::ZERO);
    let (_, _, removed) = weld(&mut app, Vec3::X * 4.0);
    app.world_mut().despawn(despawned);
    app.world_mut().entity_mut(removed).remove::<FixedJoint>();
    for _ in 0..3 {
        step(&mut app, 1, 1);
    }
    assert_eq!(native_joints(&app), []);
    // The next joint gets the world's first constraint id: nothing was created and removed.
    let (_, _, joint) = weld(&mut app, Vec3::X * 8.0);
    step(&mut app, 1, 1);
    let id = joint_of(&mut app, joint).ok_or("no joint")?;
    assert_eq!(id.to_raw(), 1);
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn live_joint_edit_does_not_rebuild() -> TestResult {
    let mut app = law_app();
    let (_, _, joint) = weld(&mut app, Vec3::ZERO);
    step(&mut app, 1, 1);
    let id = joint_of(&mut app, joint).ok_or("no joint")?;
    app.world_mut()
        .get_mut::<FixedJoint>(joint)
        .ok_or("no component")?
        .settings = weld_settings(Vec3::new(0.0, 0.5, 0.0));
    for _ in 0..3 {
        step(&mut app, 1, 1);
        assert_eq!(joint_of(&mut app, joint), Some(id));
        assert_eq!(native_joints(&app), [id]);
    }
    Ok(())
}

#[test]
fn stale_and_foreign_joint_ids_map_to_none() -> TestResult {
    let mut app = law_app();
    let (anchor, block, joint) = weld(&mut app, Vec3::ZERO);
    step(&mut app, 1, 1);
    let old = joint_of(&mut app, joint).ok_or("no joint")?;
    assert!(impulse(&mut app, joint).is_some());

    // Pending: removed in this update, not yet in a `Prepare`.
    app.world_mut().entity_mut(joint).remove::<FixedJoint>();
    assert_eq!(joint_of(&mut app, joint), None);
    assert_eq!(entity_of_joint(&mut app, old), None);
    assert_eq!(impulse(&mut app, joint), None);

    // Stale: a new joint on the same entity, the old id maps to nothing.
    app.world_mut().entity_mut(joint).insert(FixedJoint::new(
        anchor,
        block,
        weld_settings(Vec3::ZERO),
    ));
    step(&mut app, 1, 1);
    let new = joint_of(&mut app, joint).ok_or("no new joint")?;
    assert_ne!(new, old);
    assert_eq!(entity_of_joint(&mut app, old), None);
    assert_eq!(entity_of_joint(&mut app, new), Some(joint));

    // Foreign: a constraint of another world with the same raw id and kind.
    let mut bare = PhysicsWorld::new(WorldSettings::default())?;
    let shape = oxijolt::Shape::new_sphere(0.5)?;
    let a = bare.create_body(&shape, &oxijolt::BodySettings::new_static())?;
    let b = bare.create_body(&shape, &oxijolt::BodySettings::new_dynamic())?;
    let mut foreign: AnyConstraintId = bare
        .create_constraint(a, b, &FixedConstraintSettings::default())?
        .into();
    while foreign.to_raw() < new.to_raw() {
        foreign = bare
            .create_constraint(a, b, &FixedConstraintSettings::default())?
            .into();
    }
    assert_eq!(foreign.to_raw(), new.to_raw());
    assert_eq!(entity_of_joint(&mut app, foreign), None);

    // Dead and never-jointed entities.
    let plain = app.world_mut().spawn_empty().id();
    assert_eq!(joint_of(&mut app, plain), None);
    assert_eq!(impulse(&mut app, plain), None);
    app.world_mut().despawn(joint);
    assert_eq!(joint_of(&mut app, joint), None);
    assert_eq!(impulse(&mut app, joint), None);
    assert_eq!(entity_of_joint(&mut app, new), None);
    Ok(())
}

#[test]
fn refused_mass_on_a_jointed_body_applies_after_joint_removal() -> TestResult {
    let mut app = law_app();
    collect::<BodyInputRejected>(&mut app);
    let (_, block, joint) = weld(&mut app, Vec3::ZERO);
    step(&mut app, 1, 1);
    let id = body_of(&mut app, block).ok_or("no body")?;
    let mass = |app: &App| {
        app.world()
            .resource::<JoltWorld>()
            .body(id)
            .ok()
            .and_then(|body| body.mass())
    };
    let before = mass(&app);

    app.world_mut().entity_mut(block).insert(Mass(5.0));
    for _ in 0..4 {
        step(&mut app, 1, 1);
        assert_eq!(mass(&app), before, "the mass changed under a joint");
    }
    let rejected: Vec<_> = collected::<BodyInputRejected>(&app)
        .iter()
        .map(|message| (message.entity, message.body, message.error))
        .collect();
    assert_eq!(
        rejected,
        [(
            block,
            id,
            BodyInputError::Mass(BodyError::UsedByConstraint(id))
        )],
        "refused once"
    );

    app.world_mut().despawn(joint);
    step(&mut app, 1, 1);
    assert_eq!(
        mass(&app),
        Some(5.0),
        "the mass applies on the tick the joint goes"
    );
    assert_eq!(body_of(&mut app, block), Some(id), "same body");
    assert_eq!(collected::<BodyInputRejected>(&app).len(), 1);
    Ok(())
}

#[test]
fn refused_mass_on_a_jointed_kinematic_body_is_reported_once() -> TestResult {
    let mut app = law_app();
    collect::<BodyInputRejected>(&mut app);
    // A dynamic block hanging under a kinematic carrier.
    let carrier = body(&mut app, RigidBody::Kinematic, Vec3::Y);
    let block = body(&mut app, RigidBody::Dynamic, Vec3::ZERO);
    let joint = app
        .world_mut()
        .spawn(FixedJoint::new(carrier, block, weld_settings(Vec3::ZERO)))
        .id();
    step(&mut app, 1, 1);
    let id = body_of(&mut app, carrier).ok_or("no body")?;
    let native = joint_of(&mut app, joint).ok_or("no joint")?;

    app.world_mut().entity_mut(carrier).insert(Mass(5.0));
    for _ in 0..4 {
        step(&mut app, 1, 1);
    }
    let rejected: Vec<_> = collected::<BodyInputRejected>(&app)
        .iter()
        .map(|message| (message.entity, message.body, message.error))
        .collect();
    assert_eq!(
        rejected,
        [(
            carrier,
            id,
            BodyInputError::Mass(BodyError::UsedByConstraint(id))
        )],
        "refused once"
    );
    assert!(is_native(&app, native), "the joint stays");
    assert_eq!(body_of(&mut app, carrier), Some(id), "same body");

    app.world_mut().despawn(joint);
    step(&mut app, 1, 1);
    app.world_mut().entity_mut(carrier).insert(Mass(6.0));
    step(&mut app, 1, 1);
    assert_eq!(
        collected::<BodyInputRejected>(&app).len(),
        1,
        "accepted without the joint"
    );
    assert_eq!(body_of(&mut app, carrier), Some(id), "same body");
    Ok(())
}

/// xorshift64, so the sequences are reproducible without a dependency.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
}

#[derive(Clone, Copy, Debug)]
enum Op {
    SpawnBody(RigidBody),
    DespawnBody,
    RemoveRigidBody,
    ReAddRigidBody,
    /// A joint of kind `0..9` (fixed, point, distance, hinge, slider, six-DOF, pulley, gear, rack).
    SpawnJoint(u8),
    /// A gear and a rack-and-pinion rig, then the removal of the gear rig's anchor.
    CouplingRigs,
    DespawnJoint,
    RemoveJointComponent,
    ReAddJointComponent,
    ToggleDisabled,
    ToggleVirtualPause,
    TogglePhysicsPause,
    Update(u32),
}

#[derive(Default)]
struct Coverage {
    gears: u32,
    racks: u32,
    paused_joint_despawns: u32,
    zero_tick_updates: u32,
}

/// A joint entity and the component it was spawned with, for re-adds.
struct JointEntity {
    entity: Entity,
    component: Box<dyn Fn(&mut EntityWorldMut)>,
    remove: fn(&mut EntityWorldMut),
    present: bool,
}

#[derive(Default)]
struct Scene {
    bodies: Vec<Entity>,
    without_body: Vec<Entity>,
    joints: Vec<JointEntity>,
    hinges: Vec<(Entity, Entity)>,
    sliders: Vec<(Entity, Entity)>,
    couplings: Vec<(Entity, bool)>,
    virtual_paused: bool,
    physics_paused: bool,
    spawned: u32,
}

fn random_op(rng: &mut Rng) -> Op {
    match rng.below(20) {
        0 => Op::SpawnBody(RigidBody::Static),
        1 | 2 => Op::SpawnBody(RigidBody::Dynamic),
        3 => Op::SpawnBody(RigidBody::Kinematic),
        4 => Op::DespawnBody,
        5 => Op::RemoveRigidBody,
        6 => Op::ReAddRigidBody,
        7..=9 => Op::SpawnJoint(rng.below(9) as u8),
        10 => Op::DespawnJoint,
        11 => Op::RemoveJointComponent,
        12 => Op::ReAddJointComponent,
        13 => Op::ToggleDisabled,
        14 => Op::ToggleVirtualPause,
        15 => Op::TogglePhysicsPause,
        _ => Op::Update([0, 1, 3, 7][rng.below(4)]),
    }
}

fn pick(rng: &mut Rng, entities: &[Entity]) -> Option<Entity> {
    (!entities.is_empty()).then(|| entities[rng.below(entities.len())])
}

fn remove_component<C: Component>(entity: &mut EntityWorldMut) {
    entity.remove::<C>();
}

/// Spawns a joint of `kind` on random bodies (body 2 at its spawn position as the frame point).
fn spawn_joint(app: &mut App, scene: &mut Scene, rng: &mut Rng, kind: u8) {
    let (Some(b1), Some(b2)) = (pick(rng, &scene.bodies), pick(rng, &scene.bodies)) else {
        return;
    };
    let at = app
        .world()
        .get::<Transform>(b2)
        .map_or(Vec3::ZERO, |transform| transform.translation);
    let p = point(at);
    let up = point(at + Vec3::Y);
    type Insert = Box<dyn Fn(&mut EntityWorldMut)>;
    let (component, remove): (Insert, fn(&mut EntityWorldMut)) = match kind {
        0 => (
            Box::new(move |e| {
                e.insert(FixedJoint::new(
                    b1,
                    b2,
                    FixedConstraintSettings::new(p, X, Y),
                ));
            }),
            remove_component::<FixedJoint>,
        ),
        1 => (
            Box::new(move |e| {
                e.insert(PointJoint::new(b1, b2, PointConstraintSettings::new(p)));
            }),
            remove_component::<PointJoint>,
        ),
        2 => (
            Box::new(move |e| {
                e.insert(DistanceJoint::new(
                    b1,
                    b2,
                    DistanceConstraintSettings::new(up, p),
                ));
            }),
            remove_component::<DistanceJoint>,
        ),
        3 => (
            Box::new(move |e| {
                e.insert(HingeJoint::new(
                    b1,
                    b2,
                    HingeConstraintSettings::new(p, Z, X),
                ));
            }),
            remove_component::<HingeJoint>,
        ),
        4 => (
            Box::new(move |e| {
                e.insert(SliderJoint::new(
                    b1,
                    b2,
                    SliderConstraintSettings::new(p, Z, X),
                ));
            }),
            remove_component::<SliderJoint>,
        ),
        5 => (
            Box::new(move |e| {
                let settings = SixDofConstraintSettings::new(p, X, Y)
                    .axis(SixDofConstraintAxis::TranslationY, SixDofAxis::Fixed);
                e.insert(SixDofJoint::new(b1, b2, settings));
            }),
            remove_component::<SixDofJoint>,
        ),
        6 => (
            Box::new(move |e| {
                e.insert(PulleyJoint::new(
                    b1,
                    b2,
                    PulleyConstraintSettings::new(p, up, p, up),
                ));
            }),
            remove_component::<PulleyJoint>,
        ),
        7 => {
            let (Some(&(h1, w1)), Some(&(h2, w2))) = (
                scene.hinges.get(rng.below(scene.hinges.len().max(1))),
                scene.hinges.get(rng.below(scene.hinges.len().max(1))),
            ) else {
                return;
            };
            (
                Box::new(move |e| {
                    e.insert(GearJoint::new(
                        w1,
                        w2,
                        h1,
                        h2,
                        GearConstraintSettings::new(Z, Z, 2.0),
                    ));
                }),
                remove_component::<GearJoint>,
            )
        }
        _ => {
            let (Some(&(h, w1)), Some(&(s, w2))) = (
                scene.hinges.get(rng.below(scene.hinges.len().max(1))),
                scene.sliders.get(rng.below(scene.sliders.len().max(1))),
            ) else {
                return;
            };
            (
                Box::new(move |e| {
                    e.insert(RackAndPinionJoint::new(
                        w1,
                        w2,
                        h,
                        s,
                        RackAndPinionConstraintSettings::new(Z, Z, 2.0),
                    ));
                }),
                remove_component::<RackAndPinionJoint>,
            )
        }
    };
    let mut entity = app.world_mut().spawn_empty();
    component(&mut entity);
    let id = entity.id();
    match kind {
        3 => scene.hinges.push((id, b2)),
        4 => scene.sliders.push((id, b2)),
        7 => scene.couplings.push((id, true)),
        8 => scene.couplings.push((id, false)),
        _ => {}
    }
    scene.joints.push(JointEntity {
        entity: id,
        component,
        remove,
        present: true,
    });
}

fn apply(app: &mut App, scene: &mut Scene, rng: &mut Rng, op: Op, coverage: &mut Coverage) {
    match op {
        Op::SpawnBody(motion) => {
            scene.spawned += 1;
            let at = Vec3::new(3.0 * scene.spawned as f32, 0.0, 0.0);
            scene.bodies.push(body(app, motion, at));
        }
        Op::DespawnBody => {
            if scene.bodies.is_empty() {
                return;
            }
            let entity = scene.bodies.swap_remove(rng.below(scene.bodies.len()));
            app.world_mut().despawn(entity);
        }
        Op::RemoveRigidBody => {
            if scene.bodies.is_empty() {
                return;
            }
            let entity = scene.bodies.swap_remove(rng.below(scene.bodies.len()));
            app.world_mut().entity_mut(entity).remove::<RigidBody>();
            scene.without_body.push(entity);
        }
        Op::ReAddRigidBody => {
            if scene.without_body.is_empty() {
                return;
            }
            let entity = scene
                .without_body
                .swap_remove(rng.below(scene.without_body.len()));
            app.world_mut()
                .entity_mut(entity)
                .insert(RigidBody::Dynamic);
            scene.bodies.push(entity);
        }
        Op::SpawnJoint(kind) => spawn_joint(app, scene, rng, kind),
        Op::CouplingRigs => {
            scene.spawned += 4;
            let origin = Vec3::new(3.0 * scene.spawned as f32, 10.0, 0.0);
            let gear = rig(app, Coupling::Gear, origin);
            let rack = rig(app, Coupling::RackAndPinion, origin + Vec3::Z * 5.0);
            step(app, 1, 1);
            if joint_of(app, gear.c).is_some() {
                coverage.gears += 1;
            }
            if joint_of(app, rack.c).is_some() {
                coverage.racks += 1;
            }
            let before = orphans(app).len();
            app.world_mut().despawn(gear.f);
            app.world_mut().despawn(rack.r2);
            step(app, 1, 1);
            assert_eq!(
                orphans(app).len(),
                before + 4,
                "GATE broken: the rigs' closures orphaned {:?}",
                &orphans(app)[before..]
            );
            for entity in [gear.r1, gear.r2, gear.c, rack.c] {
                assert!(disabled(app, entity), "orphan {entity} not disabled");
            }
        }
        Op::DespawnJoint => {
            if scene.joints.is_empty() {
                return;
            }
            let joint = scene.joints.swap_remove(rng.below(scene.joints.len()));
            if scene.virtual_paused && joint_of(app, joint.entity).is_some() {
                coverage.paused_joint_despawns += 1;
            }
            scene.hinges.retain(|&(h, _)| h != joint.entity);
            scene.sliders.retain(|&(s, _)| s != joint.entity);
            app.world_mut().despawn(joint.entity);
        }
        Op::RemoveJointComponent | Op::ReAddJointComponent => {
            let want = matches!(op, Op::RemoveJointComponent);
            let candidates: Vec<usize> = (0..scene.joints.len())
                .filter(|&i| scene.joints[i].present == want)
                .collect();
            let Some(&i) = candidates.get(rng.below(candidates.len().max(1))) else {
                return;
            };
            let joint = &mut scene.joints[i];
            let mut entity = app.world_mut().entity_mut(joint.entity);
            if want {
                (joint.remove)(&mut entity);
            } else {
                (joint.component)(&mut entity);
            }
            joint.present = !want;
        }
        Op::ToggleDisabled => {
            let Some(joint) = scene.joints.get(rng.below(scene.joints.len().max(1))) else {
                return;
            };
            let entity = joint.entity;
            if disabled(app, entity) {
                app.world_mut().entity_mut(entity).remove::<JointDisabled>();
            } else {
                app.world_mut().entity_mut(entity).insert(JointDisabled);
            }
        }
        Op::ToggleVirtualPause => {
            scene.virtual_paused = !scene.virtual_paused;
            set_virtual_paused(app, scene.virtual_paused);
        }
        Op::TogglePhysicsPause => {
            scene.physics_paused = !scene.physics_paused;
            app.insert_resource(PhysicsPaused(scene.physics_paused));
        }
        Op::Update(k) => {
            let expected = if scene.virtual_paused {
                0
            } else {
                u64::from(k)
            };
            if expected == 0 {
                coverage.zero_tick_updates += 1;
            }
            step(app, k, expected);
        }
    }
}

#[test]
fn seeded_joint_sequences_leave_no_orphans() {
    let prefix = [
        Op::CouplingRigs,
        Op::SpawnBody(RigidBody::Static),
        Op::SpawnBody(RigidBody::Dynamic),
        Op::SpawnBody(RigidBody::Dynamic),
        Op::SpawnJoint(3),
        Op::SpawnJoint(4),
        Op::Update(1),
        Op::SpawnJoint(7),
        Op::SpawnJoint(8),
        Op::Update(1),
        Op::ToggleDisabled,
        Op::Update(0),
        Op::ToggleVirtualPause,
        Op::DespawnJoint,
        Op::Update(1),
        Op::ToggleVirtualPause,
        Op::Update(1),
        Op::TogglePhysicsPause,
        Op::SpawnJoint(0),
        Op::RemoveRigidBody,
        Op::Update(1),
        Op::TogglePhysicsPause,
        Op::ReAddRigidBody,
        Op::Update(3),
        Op::Update(7),
    ];
    let mut coverage = Coverage::default();
    let mut orphan_total = 0;
    for seed in 1..=8u64 {
        let mut app = law_app();
        let mut scene = Scene::default();
        let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        for i in 0..120 {
            let op = prefix
                .get(i)
                .copied()
                .unwrap_or_else(|| random_op(&mut rng));
            apply(&mut app, &mut scene, &mut rng, op, &mut coverage);
        }
        set_virtual_paused(&mut app, false);
        app.insert_resource(PhysicsPaused(false));
        step(&mut app, 1, 1);
        assert!(settled(&mut app), "seed {seed}: not settled at the end");
        orphan_total += orphans(&app).len();
    }
    assert!(coverage.gears >= 1, "GATE broken: no gear was created");
    assert!(coverage.racks >= 1, "GATE broken: no rack was created");
    assert!(orphan_total >= 1, "GATE broken: no orphan closure");
    assert!(
        coverage.paused_joint_despawns >= 1,
        "GATE broken: {} joint despawns while virtual-paused",
        coverage.paused_joint_despawns
    );
    assert!(
        coverage.zero_tick_updates >= 1,
        "GATE broken: {} zero-tick updates",
        coverage.zero_tick_updates
    );
}
