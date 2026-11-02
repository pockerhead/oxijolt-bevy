//! Law 3, joints and couplings: creation order (bodies, then joints, then couplings after their
//! references) and every removal order of a coupling rig. After every update D5 holds for bodies
//! and joints, every surviving joint keeps its exact native id, a joint the removal closure took
//! is orphaned exactly once (`JointOrphaned` + `JointDisabled`), and no entity maps to a removed
//! native constraint.

mod joints_support;
mod support;

use std::collections::BTreeMap;
use std::error::Error;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{
    AnyConstraintId, ConstraintType, DistanceConstraintSettings, FixedConstraintSettings,
    GearConstraintSettings, HingeConstraintSettings, PointConstraintSettings,
    PulleyConstraintSettings, RackAndPinionConstraintSettings, SixDofAxis, SixDofConstraintAxis,
    SixDofConstraintSettings, SliderConstraintSettings,
};
use oxijolt_bevy::{
    DistanceJoint, FixedJoint, GearJoint, HingeJoint, JointCreationError, JointCreationFailed,
    JointDisabled, JoltPlugin, JoltSettings, PointJoint, PulleyJoint, RackAndPinionJoint,
    RigidBody, SixDofJoint, SliderJoint, StableId, ownership_report,
};

use joints_support::{
    Coupling, Rig, X, Y, Z, body, creation_failures, cube, disabled, orphans, point, rig, step,
};
use support::{HZ, assert_d5, body_of, collect, d5_probes, joint_of, native_joints};

type TestResult = Result<(), Box<dyn Error>>;

#[test]
fn all_nine_kinds_are_created_after_bodies_and_couplings_after_references() -> TestResult {
    let mut app = joints_support::app(JoltSettings::default());
    // Lowest stable ids on the couplings: sorted together with the other joints they would be
    // created first, before their references exist.
    let mut next = 100u64;
    let mut stable = || {
        next += 1;
        StableId(next)
    };
    let mut spawn_body = |app: &mut App, motion: RigidBody, at: Vec3| {
        let entity = body(app, motion, at);
        app.world_mut().entity_mut(entity).insert(stable());
        entity
    };
    let anchor = spawn_body(&mut app, RigidBody::Static, Vec3::new(0.0, 6.0, 0.0));
    let mut dynamic = Vec::new();
    for i in 0..12 {
        dynamic.push(spawn_body(
            &mut app,
            RigidBody::Dynamic,
            Vec3::new(2.0 * i as f32, 3.0, 0.0),
        ));
    }
    let at = |i: usize| point(Vec3::new(2.0 * i as f32, 3.0, 0.0));
    let above = |i: usize| point(Vec3::new(2.0 * i as f32, 6.0, 0.0));
    let d = &dynamic;
    let world = app.world_mut();
    let gear = world.spawn(StableId(0)).id();
    let rack = world.spawn(StableId(1)).id();
    let mut joints: Vec<(Entity, ConstraintType)> = Vec::new();
    fn spawn(
        world: &mut World,
        joints: &mut Vec<(Entity, ConstraintType)>,
        bundle: impl Bundle,
        kind: ConstraintType,
    ) -> Entity {
        let entity = world.spawn(bundle).id();
        joints.push((entity, kind));
        entity
    }
    spawn(
        world,
        &mut joints,
        (
            StableId(10),
            FixedJoint::new(anchor, d[0], FixedConstraintSettings::default()),
        ),
        ConstraintType::Fixed,
    );
    spawn(
        world,
        &mut joints,
        (
            StableId(11),
            PointJoint::new(anchor, d[1], PointConstraintSettings::new(at(1))),
        ),
        ConstraintType::Point,
    );
    spawn(
        world,
        &mut joints,
        (
            StableId(12),
            DistanceJoint::new(
                anchor,
                d[2],
                DistanceConstraintSettings::new(above(2), at(2)),
            ),
        ),
        ConstraintType::Distance,
    );
    spawn(
        world,
        &mut joints,
        (
            StableId(13),
            SliderJoint::new(anchor, d[3], SliderConstraintSettings::new(at(3), Z, X)),
        ),
        ConstraintType::Slider,
    );
    let six_dof = SixDofConstraintSettings::new(at(4), X, Y)
        .axis(SixDofConstraintAxis::TranslationY, SixDofAxis::Fixed);
    spawn(
        world,
        &mut joints,
        (StableId(14), SixDofJoint::new(anchor, d[4], six_dof)),
        ConstraintType::SixDof,
    );
    spawn(
        world,
        &mut joints,
        (
            StableId(15),
            PulleyJoint::new(
                d[5],
                d[6],
                PulleyConstraintSettings::new(at(5), above(5), at(6), above(6)),
            ),
        ),
        ConstraintType::Pulley,
    );
    let hinge = |i: usize| HingeJoint::new(anchor, d[i], HingeConstraintSettings::new(at(i), Z, X));
    let hinge1 = spawn(
        world,
        &mut joints,
        (StableId(16), hinge(7)),
        ConstraintType::Hinge,
    );
    let hinge2 = spawn(
        world,
        &mut joints,
        (StableId(17), hinge(8)),
        ConstraintType::Hinge,
    );
    let pinion = spawn(
        world,
        &mut joints,
        (StableId(18), hinge(9)),
        ConstraintType::Hinge,
    );
    let slider = spawn(
        world,
        &mut joints,
        (
            StableId(19),
            SliderJoint::new(anchor, d[10], SliderConstraintSettings::new(at(10), Z, X)),
        ),
        ConstraintType::Slider,
    );
    world.entity_mut(gear).insert(GearJoint::new(
        d[7],
        d[8],
        hinge1,
        hinge2,
        GearConstraintSettings::new(Z, Z, 1.0),
    ));
    world.entity_mut(rack).insert(RackAndPinionJoint::new(
        d[9],
        d[10],
        pinion,
        slider,
        RackAndPinionConstraintSettings::new(Z, Z, 2.0),
    ));
    joints.push((gear, ConstraintType::Gear));
    joints.push((rack, ConstraintType::RackAndPinion));

    step(&mut app, 1, 1);
    assert_eq!(creation_failures(&app), []);
    let mut ordinary_max = 0;
    for &(entity, kind) in &joints {
        let id = joint_of(&mut app, entity).ok_or("a joint was not created")?;
        assert_eq!(id.kind(), kind, "{entity}");
        if !matches!(kind, ConstraintType::Gear | ConstraintType::RackAndPinion) {
            ordinary_max = ordinary_max.max(id.to_raw());
        }
    }
    // Couplings get the last raw ids, in their own key order (gear 0, rack 1).
    let gear_raw = joint_of(&mut app, gear).ok_or("no gear")?.to_raw();
    let rack_raw = joint_of(&mut app, rack).ok_or("no rack")?.to_raw();
    assert_eq!(
        (gear_raw, rack_raw),
        (ordinary_max + 1, ordinary_max + 2),
        "couplings are created after every other joint"
    );
    assert_eq!(native_joints(&app).len(), joints.len());
    let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
    assert!(report.is_settled(), "{report:?}");
    Ok(())
}

/// One item of a rig the removal orders despawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Item {
    Anchor,
    Ref1,
    Ref2,
    Coupling,
    Body1,
    Body2,
}

impl Item {
    fn entity(self, rig: &Rig) -> Entity {
        match self {
            Item::Anchor => rig.f,
            Item::Ref1 => rig.r1,
            Item::Ref2 => rig.r2,
            Item::Coupling => rig.c,
            Item::Body1 => rig.w1,
            Item::Body2 => rig.w2,
        }
    }
}

/// The joints of a rig and their native ids at creation.
struct Joints {
    r1: AnyConstraintId,
    r2: AnyConstraintId,
    c: AnyConstraintId,
}

/// The joints that survive the removal of `removed`: a reference needs the anchor and its coupled
/// body, the coupling needs both references and both bodies.
fn surviving(removed: &[Item]) -> [bool; 3] {
    let gone = |item| removed.contains(&item);
    let r1 = !gone(Item::Anchor) && !gone(Item::Ref1) && !gone(Item::Body1);
    let r2 = !gone(Item::Anchor) && !gone(Item::Ref2) && !gone(Item::Body2);
    let c = r1 && r2 && !gone(Item::Coupling);
    [r1, r2, c]
}

/// Spawns a rig and runs the update that creates it.
fn created_rig(coupling: Coupling) -> Result<(App, Rig, Joints), Box<dyn Error>> {
    let mut app = joints_support::app(JoltSettings::default());
    let rig = rig(&mut app, coupling, Vec3::ZERO);
    step(&mut app, 1, 1);
    let joints = Joints {
        r1: joint_of(&mut app, rig.r1).ok_or("GATE broken: no reference 1")?,
        r2: joint_of(&mut app, rig.r2).ok_or("GATE broken: no reference 2")?,
        c: joint_of(&mut app, rig.c).ok_or("GATE broken: no coupling")?,
    };
    assert_eq!(creation_failures(&app), [], "GATE broken: the rig failed");
    Ok((app, rig, joints))
}

/// Runs `batches` (each one update) on a fresh rig and checks the closure after every update.
fn run_removals(coupling: Coupling, batches: &[&[Item]]) -> TestResult {
    let (mut app, rig, joints) = created_rig(coupling)?;
    let entries = [(rig.r1, joints.r1), (rig.r2, joints.r2), (rig.c, joints.c)];
    let mut removed: Vec<Item> = Vec::new();
    let mut expected_orphans: BTreeMap<Entity, AnyConstraintId> = BTreeMap::new();
    let mut alive = [true; 3];
    for batch in batches {
        for &item in *batch {
            app.world_mut().despawn(item.entity(&rig));
            removed.push(item);
        }
        step(&mut app, 1, 1);
        let now = surviving(&removed);
        for (i, &(entity, id)) in entries.iter().enumerate() {
            let own = [Item::Ref1, Item::Ref2, Item::Coupling][i];
            if alive[i] && !now[i] && !removed.contains(&own) {
                expected_orphans.insert(entity, id);
            }
        }
        alive = now;
        let what = format!("{coupling:?} after {removed:?}");

        let expected_natives: Vec<AnyConstraintId> = entries
            .iter()
            .zip(alive)
            .filter(|(_, live)| *live)
            .map(|(&(_, id), _)| id)
            .collect();
        assert_eq!(
            native_joints(&app),
            expected_natives,
            "{what}: native joints"
        );
        for (i, &(entity, id)) in entries.iter().enumerate() {
            let mapped = joint_of(&mut app, entity);
            assert_eq!(mapped, alive[i].then_some(id), "{what}: {entity} maps");
        }
        let mut seen = orphans(&app);
        seen.sort();
        let expected: Vec<(Entity, AnyConstraintId)> =
            expected_orphans.clone().into_iter().collect();
        assert_eq!(seen, expected, "{what}: orphans, each exactly once");
        for &entity in expected_orphans.keys() {
            if app.world().get_entity(entity).is_ok() {
                assert!(
                    disabled(&app, entity),
                    "{what}: orphan {entity} not disabled"
                );
            }
        }
        let report = ownership_report(app.world_mut()).ok_or("no JoltWorld")?;
        assert!(report.is_settled(), "{what}: {report:?}");
    }
    // Quiet afterwards: no late orphan, no recreation.
    for _ in 0..3 {
        step(&mut app, 1, 1);
    }
    assert_eq!(orphans(&app).len(), expected_orphans.len(), "late orphans");
    let natives = native_joints(&app);
    assert!(
        natives
            .iter()
            .all(|id| [joints.r1, joints.r2, joints.c].contains(id)),
        "a joint was recreated: {natives:?}"
    );
    assert_eq!(creation_failures(&app), []);
    Ok(())
}

/// Every order of `items`.
fn permutations(items: &[Item]) -> Vec<Vec<Item>> {
    if items.len() <= 1 {
        return vec![items.to_vec()];
    }
    let mut all = Vec::new();
    for (i, &first) in items.iter().enumerate() {
        let mut rest = items.to_vec();
        rest.remove(i);
        for mut tail in permutations(&rest) {
            tail.insert(0, first);
            all.push(tail);
        }
    }
    all
}

fn every_order(coupling: Coupling) -> TestResult {
    let items = [Item::Anchor, Item::Ref1, Item::Ref2, Item::Coupling];
    let orders = permutations(&items);
    assert_eq!(orders.len(), 24, "GATE broken: not every order");
    for order in orders {
        let batches: Vec<&[Item]> = order.iter().map(std::slice::from_ref).collect();
        run_removals(coupling, &batches)?;
    }
    run_removals(coupling, &[&items])?;
    for single in [
        Item::Anchor,
        Item::Ref1,
        Item::Ref2,
        Item::Coupling,
        Item::Body1,
        Item::Body2,
    ] {
        run_removals(coupling, &[&[single]])?;
    }
    Ok(())
}

#[test]
fn coupling_removal_orders_leave_no_handle_of_a_removed_constraint() -> TestResult {
    every_order(Coupling::Gear)?;
    every_order(Coupling::RackAndPinion)
}

#[test]
fn missing_reference_is_reported_once_and_retried_when_the_reference_is_enabled() {
    let mut app = joints_support::app(JoltSettings::default());
    let r = rig(&mut app, Coupling::Gear, Vec3::ZERO);
    // The first hinge is held back, so the gear finds no live joint behind it.
    app.world_mut().entity_mut(r.r1).insert(JointDisabled);
    for _ in 0..3 {
        step(&mut app, 1, 1);
    }
    let missing = (r.c, JointCreationError::MissingReference { entity: r.r1 });
    assert_eq!(joint_of(&mut app, r.r1), None);
    assert_eq!(joint_of(&mut app, r.c), None);
    assert!(
        joint_of(&mut app, r.r2).is_some(),
        "GATE broken: second hinge not created"
    );
    assert_eq!(creation_failures(&app), [missing]);

    // The hinge is enabled without any edit of the gear: the gear follows.
    app.world_mut().entity_mut(r.r1).remove::<JointDisabled>();
    for _ in 0..3 {
        step(&mut app, 1, 1);
    }
    assert!(joint_of(&mut app, r.r1).is_some(), "hinge not created");
    assert!(joint_of(&mut app, r.c).is_some(), "gear not retried");
    assert_eq!(creation_failures(&app), [missing]);
}

#[test]
fn wrong_reference_kind_is_reported_once_and_retried_when_the_reference_is_replaced() {
    let mut app = joints_support::app(JoltSettings::default());
    let r = rig(&mut app, Coupling::Gear, Vec3::ZERO);
    let at2 = point(Vec3::new(1.0, 0.0, 0.0));
    // The gear's second reference becomes a slider before the first `Prepare`.
    app.world_mut()
        .entity_mut(r.r2)
        .remove::<HingeJoint>()
        .insert(SliderJoint::new(
            r.f,
            r.w2,
            SliderConstraintSettings::new(at2, Z, X),
        ));
    for _ in 0..3 {
        step(&mut app, 1, 1);
    }
    let wrong = (
        r.c,
        JointCreationError::WrongReferenceKind {
            entity: r.r2,
            kind: ConstraintType::Slider,
        },
    );
    assert!(
        joint_of(&mut app, r.r2).is_some(),
        "GATE broken: slider not created"
    );
    assert_eq!(joint_of(&mut app, r.c), None);
    assert_eq!(creation_failures(&app), [wrong]);

    // The slider is replaced by a hinge without any edit of the gear: the gear follows.
    app.world_mut()
        .entity_mut(r.r2)
        .remove::<SliderJoint>()
        .insert(HingeJoint::new(
            r.f,
            r.w2,
            HingeConstraintSettings::new(at2, Z, X),
        ));
    for _ in 0..3 {
        step(&mut app, 1, 1);
    }
    assert!(joint_of(&mut app, r.r2).is_some(), "hinge not created");
    assert!(joint_of(&mut app, r.c).is_some(), "gear not retried");
    assert_eq!(creation_failures(&app), [wrong]);
}

#[test]
fn joint_spawned_before_the_plugin_is_rejected_once_and_created_after_a_readd() {
    // Built by hand: the joint component lands before `JoltPlugin` exists.
    let mut app = App::new();
    let anchor = app.world_mut().spawn_empty().id();
    let swing = app.world_mut().spawn_empty().id();
    let joint = app
        .world_mut()
        .spawn(FixedJoint::new(
            anchor,
            swing,
            FixedConstraintSettings::default(),
        ))
        .id();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default()).expect("valid settings"))
        .insert_resource(Time::<Fixed>::from_hz(HZ))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    d5_probes(&mut app);
    collect::<JointCreationFailed>(&mut app);
    app.world_mut().entity_mut(anchor).insert((
        RigidBody::Static,
        cube(),
        Transform::from_xyz(0.0, 1.0, 0.0),
    ));
    app.world_mut()
        .entity_mut(swing)
        .insert((RigidBody::Dynamic, cube(), Transform::default()));
    for _ in 0..5 {
        app.update();
    }
    assert!(
        body_of(&mut app, swing).is_some(),
        "GATE broken: no Prepare ran"
    );
    assert_eq!(joint_of(&mut app, joint), None);
    assert_eq!(
        creation_failures(&app),
        [(joint, JointCreationError::MissingSpawnOrder)]
    );

    // The remedy is a fresh add with the plugin present: the joint gets a spawn order.
    app.world_mut().entity_mut(joint).remove::<FixedJoint>();
    app.world_mut().entity_mut(joint).insert(FixedJoint::new(
        anchor,
        swing,
        FixedConstraintSettings::default(),
    ));
    for _ in 0..2 {
        app.update();
    }
    assert!(
        joint_of(&mut app, joint).is_some(),
        "re-added joint not created"
    );
    assert_eq!(creation_failures(&app).len(), 1);
    assert_d5(&mut app);
}
