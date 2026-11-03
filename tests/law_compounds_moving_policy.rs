//! Law 8, detach from a moving parent: the motion policy per parent and piece kind (a dynamic or
//! kinematic piece takes the parent's point velocity and angular velocity, a static one exact
//! zeros; a dynamic parent moves with the point velocity at its new centre of mass, a kinematic
//! one keeps its velocities and a kinematic piece then follows its `Transform`), the typed
//! refusals of moving parents through the public API, and the fallback counters of
//! `JoltDiagnostics`. The momentum law is in `law_compounds_moving.rs`.

mod compounds_support;
mod support;

use bevy::prelude::*;
use oxijolt::{BodyError, MotionType};
use oxijolt_bevy::{Collider, DetachCollider, DetachError, Mass, RigidBody};

use compounds_support::moving::{
    self, Detach, MOTION, Scene, app, asymmetric, child, failures, norm, point_velocity, queue,
    run, spawn, sub, turned_root, with_a_speck,
};
use compounds_support::{diagnostics, tick, ticks, until_body};

/// The policy check of one parent kind: right after the commit `Prepare`, a dynamic and a
/// kinematic piece move with the parent's point velocity and angular velocity, a static piece
/// not at all; a dynamic parent moves with the point velocity at its new centre of mass, a
/// kinematic one keeps its velocities bit for bit.
fn assert_policy(commit: &moving::Commit, motions: &[MotionType], what: &str) {
    let before = &commit.before;
    for (target, motion) in commit.targets.iter().zip(motions) {
        let piece = target.expect("committed");
        assert_eq!(piece.motion, *motion, "{what}");
        if *motion == MotionType::Static {
            let bits = [piece.raw_v, piece.raw_w].map(|v| [v.x, v.y, v.z].map(f32::to_bits));
            assert_eq!(bits, [[0; 3]; 2], "{what}: a static piece gets exact zeros");
        } else {
            let expected = point_velocity(before, piece.com);
            assert!(
                norm(sub(piece.v, expected)) < 1e-4,
                "{what}: {motion:?} {:?}",
                piece.v
            );
            assert_eq!(piece.raw_w, before.raw_w, "{what}: {motion:?} spin");
        }
    }
    let parent = &commit.parent;
    assert_eq!(parent.motion, before.motion, "{what}");
    if before.motion == MotionType::Dynamic {
        let expected = point_velocity(before, parent.com);
        assert!(
            norm(sub(parent.v, expected)) < 1e-4,
            "{what}: remainder {:?}",
            parent.v
        );
        assert_eq!(parent.raw_w, before.raw_w, "{what}");
    } else {
        assert_eq!(
            (parent.raw_v, parent.raw_w),
            (before.raw_v, before.raw_w),
            "{what}"
        );
    }
}

/// Moves a kinematic root's `Transform` every tick: 0.05 m along x and 0.02 rad about y.
#[derive(Component)]
struct Driven;

fn drive(mut roots: Query<&mut Transform, With<Driven>>) {
    for mut transform in &mut roots {
        transform.translation.x += 0.05;
        transform.rotate_y(0.02);
    }
}

/// A scene of `kind`: a dynamic root with the momentum rows' motion, or a kinematic root driven
/// by its `Transform`.
fn policy_scene(app: &mut App, kind: RigidBody) -> Scene {
    let motion = if kind == RigidBody::Dynamic {
        MOTION
    } else {
        (Vec3::ZERO, Vec3::ZERO)
    };
    let scene = spawn(app, kind, turned_root(), motion, None, &asymmetric());
    if kind == RigidBody::Kinematic {
        app.add_systems(FixedUpdate, drive);
        app.world_mut().entity_mut(scene.root).insert(Driven);
        ticks(app, 3);
        let id = support::body_of(app, scene.root).expect("the root");
        let state = support::native(app, id).expect("the root");
        assert!(
            state.linear.x > 1.0 && state.angular.y > 0.5,
            "GATE broken: {state:?}"
        );
    }
    scene
}

#[test]
fn law_8_output_motion_policy_per_parent_kind() {
    let detaches = [
        Detach::Collider(1, RigidBody::Dynamic),
        Detach::Collider(2, RigidBody::Kinematic),
        Detach::Collider(3, RigidBody::Static),
    ];
    let motions = [
        MotionType::Dynamic,
        MotionType::Kinematic,
        MotionType::Static,
    ];
    for kind in [RigidBody::Dynamic, RigidBody::Kinematic] {
        let mut app = app(1);
        let scene = policy_scene(&mut app, kind);
        let (commit, _) = run(&mut app, &scene, &detaches);
        assert_eq!(failures(&app), [], "{kind:?}");
        assert_policy(&commit, &motions, &format!("{kind:?} parent"));
    }
}

#[test]
fn law_8_kinematic_parent_keeps_its_velocity() {
    let mut app = app(1);
    let scene = policy_scene(&mut app, RigidBody::Kinematic);
    let detaches = [
        Detach::Collider(1, RigidBody::Dynamic),
        Detach::Collider(2, RigidBody::Kinematic),
    ];
    let (commit, targets) = run(&mut app, &scene, &detaches);
    assert_eq!(failures(&app), []);
    let motions = [MotionType::Dynamic, MotionType::Kinematic];
    assert_policy(&commit, &motions, "kinematic parent");
    // The kinematic piece left with the point velocity, then `SyncToPhysics` holds it at its
    // `Transform` (which nothing moves): after the next step it is where the `Transform` says.
    let kinematic = commit.targets[1].expect("committed");
    assert!(
        norm(kinematic.v) > 1.0,
        "GATE broken: the piece was handed no velocity"
    );
    tick(&mut app);
    let transform = *app
        .world()
        .get::<Transform>(targets[1])
        .expect("a Transform");
    let id = support::body_of(&mut app, targets[1]).expect("a body");
    let state = support::native(&app, id).expect("a body");
    let t = transform.translation;
    let off = compounds_support::distance(
        compounds_support::point(state.position),
        [t.x, t.y, t.z].map(f64::from),
    );
    assert!(
        off < 1e-4,
        "the kinematic piece drifted {off} m from its Transform"
    );
}

/// An app without the probe.
fn plain_app() -> App {
    compounds_support::app_with(1, false, 1)
}

#[test]
fn law_8_moving_parent_refusals_through_the_public_api() {
    // RemainderRefused: detaching A alone leaves T alone, below MIN_MASS.
    let mut app = plain_app();
    let spec = [child(0.5, -1.0, 0.0, 0.0), child(0.004, 0.0, 0.8, 0.0)];
    let scene = spawn(
        &mut app,
        RigidBody::Dynamic,
        Transform::IDENTITY,
        MOTION,
        None,
        &spec,
    );
    let targets = queue(&mut app, &scene, &[Detach::Collider(0, RigidBody::Dynamic)]);
    ticks(&mut app, 3);
    let failed = failures(&app);
    assert_eq!(failed.len(), 1, "{failed:?}");
    assert_eq!(
        (failed[0].target, failed[0].parent),
        (targets[0], Some(scene.root))
    );
    assert!(
        matches!(
            failed[0].error,
            DetachError::RemainderRefused(BodyError::InvalidValue(_))
        ),
        "{failed:?}"
    );
    assert_eq!(support::body_of(&mut app, targets[0]), None);

    // Native: a piece whose own body oxijolt refuses fails alone; the others commit.
    let mut app = plain_app();
    let scene = spawn(
        &mut app,
        RigidBody::Dynamic,
        turned_root(),
        MOTION,
        None,
        &asymmetric(),
    );
    app.world_mut()
        .entity_mut(scene.children[3])
        .insert(Mass(0.0));
    let detaches = [
        Detach::Collider(1, RigidBody::Dynamic),
        Detach::Collider(3, RigidBody::Dynamic),
        Detach::Collider(4, RigidBody::Dynamic),
    ];
    let targets = queue(&mut app, &scene, &detaches);
    ticks(&mut app, 3);
    let failed = failures(&app);
    assert_eq!(failed.len(), 1, "{failed:?}");
    assert_eq!(failed[0].target, targets[1]);
    assert!(
        matches!(
            failed[0].error,
            DetachError::Native(BodyError::InvalidValue(_))
        ),
        "{failed:?}"
    );
    assert!(support::body_of(&mut app, targets[0]).is_some());
    assert!(support::body_of(&mut app, targets[2]).is_some());
    assert_eq!(
        app.world().get::<ChildOf>(targets[1]).map(ChildOf::parent),
        Some(scene.root)
    );

    // MassShareUnknown: a parent `Mass` over shapes of no mass.
    let mut app = plain_app();
    let world = app.world_mut();
    let root = world
        .spawn((RigidBody::Dynamic, Transform::IDENTITY, Mass(1.0)))
        .id();
    let speck = || Collider::sphere(1.0e-20).expect("valid sphere");
    let children: Vec<Entity> = [0.5, -0.5]
        .map(|x| {
            world
                .spawn((speck(), Transform::from_xyz(x, 0.0, 0.0), ChildOf(root)))
                .id()
        })
        .to_vec();
    until_body(&mut app, root, 6);
    app.world_mut()
        .commands()
        .entity(children[0])
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    ticks(&mut app, 3);
    let failed = failures(&app);
    assert_eq!(failed.len(), 1, "{failed:?}");
    assert_eq!(
        (failed[0].target, &failed[0].error),
        (children[0], &DetachError::MassShareUnknown)
    );
    assert_eq!(app.world().get::<Mass>(root), Some(&Mass(1.0)));
    assert_eq!(compounds_support::body_count(&app), 1);
}

#[test]
fn law_8_detach_fallback_diagnostics_count_attempts_and_outputs() {
    let counters = |app: &App| {
        let d = diagnostics(app);
        (d.detach_fallback_commits(), d.detach_fallback_outputs())
    };
    let one = |index| vec![Detach::Collider(index, RigidBody::Dynamic)];
    let mut app = plain_app();
    assert_eq!(counters(&app), (0, 0));

    // A static batch and a moving batch whose final remainder is accepted add nothing.
    let rest = (Vec3::ZERO, Vec3::ZERO);
    let far = Transform::from_xyz(50.0, 0.0, 0.0);
    let fixed = spawn(&mut app, RigidBody::Static, far, rest, None, &asymmetric());
    queue(&mut app, &fixed, &[one(1), one(2)].concat());
    let fast = spawn(
        &mut app,
        RigidBody::Dynamic,
        turned_root(),
        MOTION,
        None,
        &asymmetric(),
    );
    queue(
        &mut app,
        &fast,
        &[one(1), vec![Detach::Island(vec![2, 4])]].concat(),
    );
    ticks(&mut app, 3);
    assert_eq!(failures(&app), []);
    for scene in [&fixed, &fast] {
        let committed = support::body_of(&mut app, scene.children[1]).is_some();
        assert!(committed, "GATE broken: the batch did not commit");
    }
    assert_eq!(counters(&app), (0, 0), "no fallback");

    // A partial fallback: one attempt, both outputs examined.
    let high = Transform::from_xyz(0.0, 30.0, 0.0);
    let partial = spawn(
        &mut app,
        RigidBody::Dynamic,
        high,
        MOTION,
        None,
        &with_a_speck(),
    );
    queue(&mut app, &partial, &[one(0), one(2)].concat());
    ticks(&mut app, 3);
    assert_eq!(failures(&app).len(), 1, "GATE broken: {:?}", failures(&app));
    assert_eq!(counters(&app), (1, 2));

    // An all-refused fallback, twice: one attempt and one output each time.
    let low = Transform::from_xyz(0.0, -30.0, 0.0);
    let spec = [child(0.5, -1.0, 0.0, 0.0), child(0.004, 0.0, 0.8, 0.0)];
    let refused = spawn(&mut app, RigidBody::Dynamic, low, MOTION, None, &spec);
    for attempt in 1..=2 {
        queue(&mut app, &refused, &one(0));
        ticks(&mut app, 3);
        assert_eq!(failures(&app).len(), 1 + attempt as usize, "GATE broken");
        assert_eq!(
            counters(&app),
            (1 + attempt, 2 + attempt),
            "attempt {attempt}"
        );
    }

    // A frame without a tick runs no `Prepare` and adds nothing.
    support::update(&mut app, 0, 0);
    assert_eq!(counters(&app), (3, 4));
}
