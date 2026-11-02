//! Law 8, lifecycle and identity: a compound follows its members' `Collider`, `ChildOf`,
//! `Transform` and `StableId` through removal and re-insertion, reparenting, entity cloning, the
//! root's `RigidBody` going and coming back and the root's despawn; contact messages, raw batches
//! and `JoltEntities::collider_of` name the child collider; a joint spawned against a compound
//! child is created in the `Prepare` that detaches the child; a waiting detach is checked again
//! when its child changes and runs once a parent created after the command has its body.

mod compounds_support;
mod support;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use oxijolt::{BodyId, FixedConstraintSettings, SubShapeId};
use oxijolt_bevy::{
    Collider, CollisionEnd, CollisionEventsEnabled, CollisionStart, CompoundError,
    CompoundRebuildFailed, DetachCollider, DetachError, DetachFailed, DetachIsland, FixedJoint,
    JoltEntities, RigidBody, StableId, StepEvents, ownership_report,
};

use compounds_support::{
    app, body_count, collider_below, cube, ray, rebuilds, spawn_compound, tick, ticks, until_body,
};

fn at(x: f32, y: f32, z: f32) -> Transform {
    Transform::from_xyz(x, y, z)
}

/// The compound child index of the child above `(x, 0, z)`.
fn index_below(app: &mut App, x: f64, z: f64) -> Option<u32> {
    ray(app, [x, 10.0, z], Vec3::new(0.0, -20.0, 0.0)).and_then(|hit| hit.index)
}

#[test]
fn law_8_a_root_collider_is_the_first_child() {
    let mut app = app(1, false);
    let root = app
        .world_mut()
        .spawn((RigidBody::Static, cube(0.5), at(0.0, 0.0, 0.0)))
        .id();
    let child = app
        .world_mut()
        .spawn((cube(0.25), at(3.0, 0.0, 0.0), ChildOf(root)))
        .id();
    until_body(&mut app, root, 4);
    assert_eq!(collider_below(&mut app, 0.0, 0.0), Some(root));
    assert_eq!(index_below(&mut app, 0.0, 0.0), Some(0));
    assert_eq!(collider_below(&mut app, 3.0, 0.0), Some(child));
    assert_eq!(index_below(&mut app, 3.0, 0.0), Some(1));
    assert_eq!(rebuilds(&app), 0, "creation is not a rebuild");
}

#[test]
fn law_8_member_inputs_removed_and_added_again_rebuild_the_compound() {
    let mut app = app(1, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.25), at(0.0, 0.0, 0.0)),
            (cube(0.25), at(2.0, 0.0, 0.0)),
        ],
    );
    let b = children[1];
    until_body(&mut app, root, 4);
    assert_eq!(collider_below(&mut app, 2.0, 0.0), Some(b));
    let mut published = 0;
    let mut step = |app: &mut App, expected: Option<Entity>, what: &str| {
        ticks(app, 3);
        published += 1;
        assert_eq!(collider_below(app, 2.0, 0.0), expected, "{what}");
        assert_eq!(rebuilds(app), published, "{what}: one rebuild");
    };

    app.world_mut().entity_mut(b).remove::<Collider>();
    step(&mut app, None, "Collider removed");
    app.world_mut().entity_mut(b).insert(cube(0.25));
    step(&mut app, Some(b), "Collider added again");
    app.world_mut().entity_mut(b).remove::<ChildOf>();
    step(&mut app, None, "ChildOf removed");
    app.world_mut().entity_mut(b).insert(ChildOf(root));
    step(&mut app, Some(b), "ChildOf added again");
    app.world_mut().entity_mut(b).insert(StableId(1));
    step(&mut app, Some(b), "StableId added");
    assert_eq!(index_below(&mut app, 2.0, 0.0), Some(0), "labelled first");
    app.world_mut().entity_mut(b).remove::<StableId>();
    step(&mut app, Some(b), "StableId removed");
    assert_eq!(
        index_below(&mut app, 2.0, 0.0),
        Some(1),
        "back in spawn order"
    );

    app.world_mut().entity_mut(b).remove::<Transform>();
    ticks(&mut app, 3);
    let failed = support::collected::<CompoundRebuildFailed>(&app);
    assert_eq!(failed.len(), 1, "{failed:?}");
    assert_eq!(
        (failed[0].parent, &failed[0].error),
        (root, &CompoundError::MissingTransform(b))
    );
    assert_eq!(
        collider_below(&mut app, 2.0, 0.0),
        Some(b),
        "the old geometry is kept"
    );
    app.world_mut().entity_mut(b).insert(at(2.0, 0.5, 0.0));
    ticks(&mut app, 3);
    let hit = ray(&mut app, [2.0, 10.0, 0.0], Vec3::new(0.0, -20.0, 0.0)).expect("B is hit");
    assert_eq!(hit.collider, Some(b));
    assert!(
        (10.0 - f64::from(hit.distance) - 0.75).abs() < 1e-5,
        "Transform added again"
    );
    assert_eq!(rebuilds(&app), 7);
}

#[test]
fn law_8_a_child_moves_between_roots() {
    let mut app = app(1, false);
    let (first, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.25), at(0.0, 0.0, 0.0)),
            (cube(0.25), at(2.0, 0.0, 0.0)),
        ],
    );
    let (second, _) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 10.0),
        vec![(cube(0.25), at(0.0, 0.0, 0.0))],
    );
    until_body(&mut app, first, 4);
    until_body(&mut app, second, 4);
    app.world_mut()
        .entity_mut(children[1])
        .insert(ChildOf(second));
    ticks(&mut app, 3);
    assert_eq!(
        collider_below(&mut app, 2.0, 0.0),
        None,
        "gone from the first root"
    );
    let hit = ray(&mut app, [2.0, 10.0, 10.0], Vec3::new(0.0, -20.0, 0.0)).expect("moved");
    assert_eq!(hit.collider, Some(children[1]));
    assert_eq!(hit.entity, Some(second));
    assert_eq!(rebuilds(&app), 2, "one rebuild per root");
}

#[test]
fn law_8_a_cloned_child_is_a_member_of_its_own() {
    let mut app = app(1, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.25), at(0.0, 0.0, 0.0)),
            (cube(0.25), at(2.0, 0.0, 0.0)),
        ],
    );
    until_body(&mut app, root, 4);
    let clone = app.world_mut().entity_mut(children[1]).clone_and_spawn();
    assert_eq!(
        app.world().get::<ChildOf>(clone).map(ChildOf::parent),
        Some(root),
        "GATE broken: the clone has no ChildOf"
    );
    app.world_mut()
        .get_mut::<Transform>(clone)
        .expect("a transform")
        .translation
        .x = 4.0;
    ticks(&mut app, 3);
    assert_eq!(collider_below(&mut app, 2.0, 0.0), Some(children[1]));
    assert_eq!(collider_below(&mut app, 4.0, 0.0), Some(clone));
    assert_ne!(
        index_below(&mut app, 2.0, 0.0),
        index_below(&mut app, 4.0, 0.0)
    );
}

#[test]
fn law_8_a_root_whose_rigid_body_comes_back_gets_a_new_body() {
    let mut app = app(2, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.25), at(0.0, 0.0, 0.0)),
            (cube(0.25), at(2.0, 0.0, 0.0)),
        ],
    );
    let first = until_body(&mut app, root, 6);
    // An edit whose build is in flight when the body goes.
    app.world_mut()
        .get_mut::<Transform>(children[0])
        .expect("a transform")
        .translation
        .y = 0.5;
    tick(&mut app);
    app.world_mut().entity_mut(root).remove::<RigidBody>();
    tick(&mut app);
    assert_eq!(support::body_of(&mut app, root), None);
    assert!(!support::is_native(&app, first), "the old body is removed");
    app.world_mut().entity_mut(root).insert(RigidBody::Static);
    let second = until_body(&mut app, root, 6);
    assert_ne!(first, second);
    let hit = ray(&mut app, [0.0, 10.0, 0.0], Vec3::new(0.0, -20.0, 0.0)).expect("A is hit");
    assert_eq!(hit.collider, Some(children[0]));
    assert!(
        (10.0 - f64::from(hit.distance) - 0.75).abs() < 1e-5,
        "the edited geometry"
    );
    assert_eq!(collider_below(&mut app, 2.0, 0.0), Some(children[1]));
    assert!(support::collected::<CompoundRebuildFailed>(&app).is_empty());
}

#[test]
fn law_8_despawning_a_root_removes_its_body_and_children() {
    let mut app = app(1, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.25), at(0.0, 0.0, 0.0)),
            (cube(0.25), at(2.0, 0.0, 0.0)),
        ],
    );
    until_body(&mut app, root, 4);
    assert_eq!(body_count(&app), 1);
    app.world_mut().despawn(root);
    tick(&mut app);
    for child in children {
        assert!(
            app.world().get_entity(child).is_err(),
            "children go with the root"
        );
    }
    assert_eq!(body_count(&app), 0);
    let report = ownership_report(app.world_mut()).expect("the plugin is installed");
    assert!(report.is_consistent(), "{report:?}");
}

/// Ticks until a `CollisionStart` naming `ball` arrives.
fn start_with(app: &mut App, ball: Entity) -> CollisionStart {
    for _ in 0..64 {
        if let Some(start) = support::collected::<CollisionStart>(app)
            .iter()
            .find(|s| s.entity1 == ball || s.entity2 == ball)
        {
            return start.clone();
        }
        tick(app);
    }
    panic!("GATE broken: the ball never touched the compound");
}

fn collider_of(app: &mut App, id: BodyId, sub_shape: SubShapeId) -> Option<Entity> {
    app.world_mut()
        .run_system_once(move |bodies: JoltEntities| bodies.collider_of(id, sub_shape))
        .expect("JoltEntities is available")
}

/// A ball resting on child A of a static compound; A is replaced by B at the same slot. Returns
/// the side of the compound in the contact pair.
fn identity_case(ball_first: bool) -> usize {
    let mut app = app(1, true);
    support::collect::<CollisionStart>(&mut app);
    support::collect::<CollisionEnd>(&mut app);
    support::collect::<StepEvents>(&mut app);
    let spawn_ball = |app: &mut App| {
        app.world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::sphere(0.25).expect("valid sphere"),
                at(0.0, 0.8, 0.0),
                CollisionEventsEnabled,
            ))
            .id()
    };
    let early = ball_first.then(|| spawn_ball(&mut app));
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.5), at(0.0, 0.0, 0.0)),
            (cube(0.5), at(3.0, 0.0, 0.0)),
        ],
    );
    let a = children[0];
    app.world_mut().entity_mut(a).insert(StableId(1));
    let compound = until_body(&mut app, root, 4);
    let ball = early.unwrap_or_else(|| spawn_ball(&mut app));
    let start = start_with(&mut app, ball);
    let side = usize::from(start.pair.body2 == compound);
    let pair_bodies = [start.pair.body1, start.pair.body2];
    assert_eq!(
        pair_bodies[side], compound,
        "GATE broken: the compound is in the pair"
    );
    let entities = [start.entity1, start.entity2];
    let colliders = [start.collider1, start.collider2];
    assert_eq!((entities[side], entities[1 - side]), (root, ball));
    assert_eq!(
        (colliders[side], colliders[1 - side]),
        (a, ball),
        "the child is named"
    );
    let sub_shape = [start.pair.sub_shape1, start.pair.sub_shape2][side];
    assert_eq!(collider_of(&mut app, compound, sub_shape), Some(a));

    // Replace A by B at the same slot: the same geometry, another collider.
    app.world_mut().despawn(a);
    let b = app
        .world_mut()
        .spawn((cube(0.5), at(0.0, 0.0, 0.0), ChildOf(root), StableId(1)))
        .id();
    ticks(&mut app, 3);
    assert_eq!(rebuilds(&app), 1, "GATE broken: one republish");
    let ends: Vec<_> = support::collected::<CollisionEnd>(&app)
        .iter()
        .filter(|end| end.pair == start.pair)
        .map(|end| [end.collider1, end.collider2])
        .collect();
    let starts: Vec<_> = support::collected::<CollisionStart>(&app)
        .iter()
        .filter(|s| s.pair == start.pair)
        .map(|s| [s.collider1, s.collider2])
        .collect();
    assert_eq!(ends.len(), 1, "the contact with A ends once");
    assert_eq!(ends[0][side], a, "the End names the despawned child");
    assert_eq!(starts.len(), 2, "the contact with B starts once");
    assert_eq!(starts[1][side], b);
    let batch = support::collected::<StepEvents>(&app)
        .iter()
        .find(|batch| batch.collider_before_rebuild(compound, sub_shape).is_some())
        .cloned()
        .expect("a batch decodes the previous geometry");
    assert_eq!(batch.collider_before_rebuild(compound, sub_shape), Some(a));
    assert_eq!(batch.collider(compound, sub_shape), Some(b));
    assert_eq!(collider_of(&mut app, compound, sub_shape), Some(b));
    side
}

#[test]
fn law_8_contacts_name_the_child_collider_on_either_body_side() {
    let sides = [identity_case(true), identity_case(false)];
    assert_eq!(
        sides,
        [1, 0],
        "GATE broken: both sides of the pair are covered"
    );
}

#[test]
fn law_8_a_joint_to_a_compound_child_is_created_when_the_child_detaches() {
    let mut app = app(1, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.25), at(1.0, 0.0, 0.0)),
            (cube(0.25), at(-1.0, 0.0, 0.0)),
        ],
    );
    let ball = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25).expect("valid sphere"),
            at(3.0, 0.0, 0.0),
        ))
        .id();
    let settings = FixedConstraintSettings::new(
        oxijolt::RVec3::new(2.0, 0.0, 0.0),
        oxijolt::Vec3::new(1.0, 0.0, 0.0),
        oxijolt::Vec3::new(0.0, 1.0, 0.0),
    );
    let joint = app
        .world_mut()
        .spawn(FixedJoint::new(children[0], ball, settings))
        .id();
    until_body(&mut app, root, 4);
    ticks(&mut app, 2);
    assert_eq!(
        support::joint_of(&mut app, joint),
        None,
        "the child has no body yet"
    );
    app.world_mut()
        .commands()
        .entity(children[0])
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    for _ in 0..4 {
        tick(&mut app);
        if support::body_of(&mut app, children[0]).is_some() {
            break;
        }
    }
    assert!(
        support::body_of(&mut app, children[0]).is_some(),
        "detached"
    );
    assert!(
        support::joint_of(&mut app, joint).is_some(),
        "created in the update that detached the child"
    );
}

/// Latency of the waiting-detach tests, steps.
const WAIT: u32 = 3;

/// A static compound with cubes at x = 3 and -3 and its body; `DetachCollider` queued on the first
/// child and `before_edit` ticks run. Returns the app, the root and the children.
fn waiting_detach(before_edit: u32) -> (App, Entity, Vec<Entity>) {
    let mut app = app(WAIT, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        vec![
            (cube(0.5), at(3.0, 0.0, 0.0)),
            (cube(0.5), at(-3.0, 0.0, 0.0)),
        ],
    );
    until_body(&mut app, root, 4);
    app.world_mut()
        .commands()
        .entity(children[0])
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    ticks(&mut app, before_edit);
    (app, root, children)
}

#[test]
fn law_8_a_detach_whose_child_is_scaled_while_it_waits_is_refused() {
    // Unedited, the detach runs in the `Prepare` of tick WAIT + 1: an edit after `WAIT` ticks
    // lands on the eligibility tick.
    let (mut app, _, children) = waiting_detach(WAIT);
    assert_eq!(
        support::body_of(&mut app, children[0]),
        None,
        "GATE broken: the detach ran before its eligibility tick"
    );
    tick(&mut app);
    assert!(
        support::body_of(&mut app, children[0]).is_some(),
        "GATE broken: the detach did not run at its eligibility tick"
    );

    for before_edit in 1..=WAIT {
        let (mut app, root, children) = waiting_detach(before_edit);
        let scale = Vec3::splat(2.0);
        app.world_mut()
            .get_mut::<Transform>(children[0])
            .expect("the child has a Transform")
            .scale = scale;
        ticks(&mut app, 2 * WAIT);
        let failed = support::collected::<DetachFailed>(&app);
        assert_eq!(
            failed.len(),
            1,
            "edit after {before_edit} tick(s): {failed:?}"
        );
        assert_eq!(
            (failed[0].target, failed[0].parent),
            (children[0], Some(root))
        );
        assert_eq!(
            failed[0].error,
            DetachError::ScaledCollider {
                child: children[0],
                scale,
            }
        );
        assert_eq!(support::body_of(&mut app, children[0]), None);
        assert_eq!(body_count(&app), 1);
        assert_eq!(
            app.world().get::<ChildOf>(children[0]).map(ChildOf::parent),
            Some(root)
        );
        assert_eq!(
            app.world().get::<Transform>(children[0]).map(|t| t.scale),
            Some(scale)
        );
        // The parent keeps the child, at its new scale: the cube's top is at y = 1.
        let hit = ray(&mut app, [3.0, 10.0, 0.0], Vec3::new(0.0, -20.0, 0.0))
            .expect("the scaled child is still part of the parent");
        assert_eq!(hit.collider, Some(children[0]));
        assert!((hit.distance - 9.0).abs() < 1e-4, "{}", hit.distance);
    }
}

#[test]
fn law_8_a_detach_queued_before_the_parent_has_a_body_runs_after_its_creation() {
    let mut app = app(WAIT, false);
    let (root, children) = spawn_compound(
        &mut app,
        RigidBody::Static,
        at(0.0, 0.0, 0.0),
        [-6.0, -2.0, 2.0, 6.0]
            .map(|x| (cube(0.5), at(x, 0.0, 0.0)))
            .to_vec(),
    );
    let destination = app.world_mut().spawn_empty().id();
    app.world_mut()
        .commands()
        .entity(children[0])
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    app.world_mut()
        .commands()
        .entity(destination)
        .queue(DetachIsland {
            children: vec![children[2], children[3]],
            motion: RigidBody::Dynamic,
        });
    ticks(&mut app, 4 * WAIT);

    let failed = support::collected::<DetachFailed>(&app);
    assert!(failed.is_empty(), "{failed:?}");
    assert!(support::body_of(&mut app, root).is_some());
    assert!(support::body_of(&mut app, children[0]).is_some());
    assert!(support::body_of(&mut app, destination).is_some());
    assert_eq!(body_count(&app), 3);
    assert_eq!(app.world().get::<ChildOf>(children[0]), None);
    for &child in &children[2..] {
        assert_eq!(
            app.world().get::<ChildOf>(child).map(ChildOf::parent),
            Some(destination)
        );
    }
    assert_eq!(collider_below(&mut app, -2.0, 0.0), Some(children[1]));
}
