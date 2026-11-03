//! Crate-internal tests of the compound half of `Prepare`: compound roots, rebuilds, the build
//! guard and inline completion, detach of one child and of an island, and joints to detached
//! bodies.

use std::error::Error;
use std::num::NonZeroU32;

use bevy::prelude::*;
use bevy::tasks::AsyncComputeTaskPool;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{BodyId, FixedConstraintSettings, WorldSettings};

use crate::components::{AngularVelocity, Collider, LinearVelocity, RigidBody, StableId};
use crate::compound_sync::{Built, CompoundMember, CompoundRoot};
use crate::compounds::{CompoundError, DetachCollider, DetachFailed, DetachIsland};
use crate::convert::translation_to_jolt;
use crate::diagnostics::JoltDiagnostics;
use crate::joint_ownership::JointHandle;
use crate::joints::FixedJoint;
use crate::ownership::BodyHandle;
use crate::plugin::{JoltPlugin, JoltSettings};
use crate::resource::JoltWorld;
use crate::schedule::{PhysicsStep, PhysicsSystems};

type TestResult = Result<(), Box<dyn Error>>;

/// Every [`DetachFailed`] seen after each tick.
#[derive(Resource, Default)]
struct SeenDetachFailed(Vec<DetachFailed>);

fn collect(mut reader: MessageReader<DetachFailed>, mut seen: ResMut<SeenDetachFailed>) {
    seen.0.extend(reader.read().cloned());
}

/// An app without gravity, one fixed tick per update, the given build latency, and the clock
/// already started.
fn app(latency: u32) -> Result<App, Box<dyn Error>> {
    let settings = JoltSettings::new(WorldSettings::default().gravity(oxijolt::Vec3::ZERO))
        .with_compound_latency(NonZeroU32::new(latency).ok_or("zero latency")?);
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings)?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1))
        .init_resource::<SeenDetachFailed>()
        .add_systems(FixedPostUpdate, collect.after(PhysicsSystems::Breakables));
    app.update();
    Ok(app)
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

fn step(app: &App) -> u64 {
    app.world().resource::<PhysicsStep>().get()
}

fn diagnostics(app: &App) -> &JoltDiagnostics {
    app.world().resource::<JoltDiagnostics>()
}

fn body(app: &App, entity: Entity) -> Option<BodyId> {
    app.world().get::<BodyHandle>(entity).map(|handle| handle.0)
}

/// The collider entities of the compound body `id`, in slot order.
fn slots(app: &App, id: BodyId) -> Vec<Entity> {
    app.world()
        .resource::<JoltWorld>()
        .engine()
        .compound_of(id)
        .map(|revision| {
            revision
                .slots
                .iter()
                .filter_map(|&owner| Entity::try_from_bits(owner))
                .collect()
        })
        .unwrap_or_default()
}

fn revision(app: &App, id: BodyId) -> Option<u64> {
    app.world()
        .resource::<JoltWorld>()
        .engine()
        .compound_of(id)
        .map(|revision| revision.revision)
}

fn cube() -> Result<Collider, Box<dyn Error>> {
    Ok(Collider::cuboid(Vec3::splat(0.25))?)
}

/// A root of motion type `motion` at `root` with one cube child per local translation.
fn compound(
    app: &mut App,
    motion: RigidBody,
    root: Transform,
    children: &[Vec3],
) -> Result<(Entity, Vec<Entity>), Box<dyn Error>> {
    let world = app.world_mut();
    let parent = world.spawn((motion, root)).id();
    let mut spawned = Vec::new();
    for &at in children {
        spawned.push(
            world
                .spawn((cube()?, Transform::from_translation(at), ChildOf(parent)))
                .id(),
        );
    }
    Ok((parent, spawned))
}

#[test]
fn a_root_with_children_becomes_a_compound_body_at_its_eligibility_tick() -> TestResult {
    let mut app = app(1)?;
    let (root, children) = compound(
        &mut app,
        RigidBody::Static,
        Transform::IDENTITY,
        &[Vec3::X, -Vec3::X, Vec3::Y],
    )?;
    // Unlabelled children follow their spawn order, labelled ones come first by label.
    app.world_mut().entity_mut(children[2]).insert(StableId(7));
    tick(&mut app);
    assert_eq!(
        body(&app, root),
        None,
        "the build is eligible one step later"
    );
    tick(&mut app);
    let id = body(&app, root).ok_or("no compound body")?;
    assert_eq!(slots(&app, id), [children[2], children[0], children[1]]);
    for &child in &children {
        let member = app
            .world()
            .get::<CompoundMember>(child)
            .ok_or("no member")?;
        assert_eq!(member.parent, Some(root));
        assert_eq!(body(&app, child), None);
    }
    assert_eq!(
        diagnostics(&app).compound_rebuilds(),
        0,
        "creation is not a rebuild"
    );
    Ok(())
}

#[test]
fn a_child_edit_publishes_one_rebuild_after_the_latency() -> TestResult {
    let mut app = app(2)?;
    let (root, children) = compound(
        &mut app,
        RigidBody::Static,
        Transform::IDENTITY,
        &[Vec3::X, -Vec3::X],
    )?;
    for _ in 0..3 {
        tick(&mut app);
    }
    let id = body(&app, root).ok_or("no compound body")?;
    let created = revision(&app, id);
    for child in &children {
        app.world_mut()
            .get_mut::<Transform>(*child)
            .ok_or("no transform")?
            .translation
            .y += 0.5;
    }
    tick(&mut app);
    tick(&mut app);
    assert_eq!(revision(&app, id), created, "not before the latency");
    tick(&mut app);
    assert_ne!(revision(&app, id), created);
    assert_eq!(
        diagnostics(&app).compound_rebuilds(),
        1,
        "both edits in one rebuild"
    );
    tick(&mut app);
    assert_eq!(
        diagnostics(&app).compound_rebuilds(),
        1,
        "nothing else changed"
    );
    Ok(())
}

#[test]
fn a_build_overtaken_at_its_eligibility_tick_is_dropped() -> TestResult {
    let mut app = app(3)?;
    let (root, children) = compound(
        &mut app,
        RigidBody::Static,
        Transform::IDENTITY,
        &[Vec3::X, -Vec3::X],
    )?;
    while body(&app, root).is_none() {
        tick(&mut app);
    }
    let id = body(&app, root).ok_or("no compound body")?;
    let created = revision(&app, id);
    app.world_mut()
        .get_mut::<Transform>(children[0])
        .ok_or("no transform")?
        .translation
        .y = 1.0;
    let eligible = step(&app) + 3;
    while step(&app) < eligible {
        tick(&mut app);
    }
    // The next Prepare is the first build's eligibility tick; an edit seen in it wins.
    app.world_mut()
        .get_mut::<Transform>(children[0])
        .ok_or("no transform")?
        .translation
        .y = 2.0;
    tick(&mut app);
    assert_eq!(
        revision(&app, id),
        created,
        "the overtaken build is not applied"
    );
    assert_eq!(diagnostics(&app).stale_compound_builds(), 1);
    for _ in 0..3 {
        tick(&mut app);
    }
    assert!(revision(&app, id) > created);
    assert_eq!(diagnostics(&app).compound_rebuilds(), 1);
    Ok(())
}

#[test]
fn an_unfinished_build_is_completed_inline_at_its_eligibility_tick() -> TestResult {
    let mut app = app(1)?;
    let (root, children) = compound(
        &mut app,
        RigidBody::Static,
        Transform::IDENTITY,
        &[Vec3::X, -Vec3::X],
    )?;
    tick(&mut app);
    // Replace the build's task by one that never finishes.
    let pool = AsyncComputeTaskPool::try_get().ok_or("no task pool")?;
    let mut state = app
        .world_mut()
        .get_mut::<CompoundRoot>(root)
        .ok_or("no compound root")?;
    let build = state.builds.first_mut().ok_or("no build")?;
    build.task = Some(pool.spawn(std::future::pending::<Result<Built, CompoundError>>()));
    tick(&mut app);
    let id = body(&app, root).ok_or("no compound body")?;
    assert_eq!(slots(&app, id), children);
    assert_eq!(diagnostics(&app).late_compound_builds(), 1);
    Ok(())
}

#[test]
fn detach_collider_creates_a_body_at_the_child_world_pose() -> TestResult {
    let mut app = app(1)?;
    let parent = Transform::from_xyz(1.0, 2.0, 3.0).with_rotation(Quat::from_rotation_y(0.7));
    let (root, children) = compound(
        &mut app,
        RigidBody::Static,
        parent,
        &[Vec3::new(1.0, 0.5, 0.0), -Vec3::X],
    )?;
    app.world_mut()
        .get_mut::<Transform>(children[0])
        .ok_or("no transform")?
        .rotation = Quat::from_rotation_x(0.3);
    tick(&mut app);
    tick(&mut app);
    let id = body(&app, root).ok_or("no compound body")?;
    let local = *app
        .world()
        .get::<Transform>(children[0])
        .ok_or("no transform")?;
    app.world_mut()
        .commands()
        .entity(children[0])
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    tick(&mut app);
    assert_eq!(
        body(&app, children[0]),
        None,
        "the detach build waits for its latency"
    );
    tick(&mut app);
    let detached = body(&app, children[0]).ok_or("no detached body")?;
    assert!(app.world().get::<ChildOf>(children[0]).is_none());
    assert_eq!(
        app.world()
            .get::<CompoundMember>(children[0])
            .and_then(|m| m.parent),
        None
    );
    assert_eq!(
        app.world().get::<RigidBody>(children[0]),
        Some(&RigidBody::Dynamic)
    );
    assert_eq!(slots(&app, id), [children[1]]);
    assert_eq!(diagnostics(&app).compound_rebuilds(), 1);

    let expected = parent.mul_transform(local);
    let engine = app.world().resource::<JoltWorld>().engine();
    let native = engine.world().body(detached)?;
    let position = native.position();
    let target = translation_to_jolt(expected.translation);
    let distance = [
        position.x - target.x,
        position.y - target.y,
        position.z - target.z,
    ]
    .iter()
    .map(|d| d * d)
    .sum::<oxijolt::Real>()
    .sqrt();
    assert!(distance < 1e-5, "{distance} m from the child's world pose");
    assert_eq!(native.linear_velocity(), oxijolt::Vec3::ZERO);
    assert_eq!(native.angular_velocity(), oxijolt::Vec3::ZERO);

    tick(&mut app);
    assert_eq!(
        diagnostics(&app).compound_rebuilds(),
        1,
        "the hierarchy edit rebuilds nothing"
    );
    assert!(app.world().resource::<SeenDetachFailed>().0.is_empty());
    Ok(())
}

#[test]
fn detach_island_moves_children_into_one_new_compound_body() -> TestResult {
    let mut app = app(1)?;
    let (root, children) = compound(
        &mut app,
        RigidBody::Static,
        Transform::from_xyz(0.0, 1.0, 0.0),
        &[Vec3::X, -Vec3::X, Vec3::Z],
    )?;
    tick(&mut app);
    tick(&mut app);
    let id = body(&app, root).ok_or("no compound body")?;
    let destination = app.world_mut().spawn_empty().id();
    app.world_mut()
        .commands()
        .entity(destination)
        .queue(DetachIsland {
            children: vec![children[2], children[0]],
            motion: RigidBody::Dynamic,
        });
    tick(&mut app);
    tick(&mut app);
    let island = body(&app, destination).ok_or("no island body")?;
    assert_eq!(slots(&app, island), [children[0], children[2]]);
    assert_eq!(slots(&app, id), [children[1]]);
    for child in [children[0], children[2]] {
        assert_eq!(
            app.world().get::<ChildOf>(child).map(ChildOf::parent),
            Some(destination)
        );
        assert_eq!(
            app.world()
                .get::<CompoundMember>(child)
                .and_then(|m| m.parent),
            Some(destination)
        );
    }
    tick(&mut app);
    tick(&mut app);
    assert_eq!(
        diagnostics(&app).compound_rebuilds(),
        1,
        "the re-parenting rebuilds nothing"
    );
    assert_eq!(revision(&app, island), Some(1));
    assert!(app.world().resource::<SeenDetachFailed>().0.is_empty());
    Ok(())
}

#[test]
fn detach_from_a_moving_parent_commits_with_the_point_velocity() -> TestResult {
    let mut app = app(1)?;
    let (root, children) = compound(
        &mut app,
        RigidBody::Dynamic,
        Transform::IDENTITY,
        &[Vec3::X, -Vec3::X],
    )?;
    app.world_mut()
        .entity_mut(root)
        .insert(AngularVelocity(Vec3::new(0.0, 0.0, 2.0)));
    tick(&mut app);
    tick(&mut app);
    let id = body(&app, root).ok_or("no compound body")?;
    let created = revision(&app, id).ok_or("no revision")?;
    app.world_mut()
        .commands()
        .entity(children[0])
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    for _ in 0..3 {
        if body(&app, children[0]).is_some() {
            break;
        }
        tick(&mut app);
    }
    assert!(app.world().resource::<SeenDetachFailed>().0.is_empty());
    let piece = body(&app, children[0]).ok_or("the child got no body")?;
    assert_ne!(piece, id);
    assert_eq!(revision(&app, id), Some(created + 1));
    assert_eq!(
        app.world().get::<RigidBody>(root),
        Some(&RigidBody::Dynamic)
    );
    // The parent spins at 2 rad/s about z with its centre of mass at the origin, so the child 1 m
    // out leaves at about 2 m/s in the xy plane (a few steps of Jolt's default damping later).
    let linear = app
        .world()
        .get::<LinearVelocity>(children[0])
        .ok_or("no velocity")?
        .0;
    let angular = app
        .world()
        .get::<AngularVelocity>(children[0])
        .ok_or("no spin")?
        .0;
    assert!(
        (linear.length() - 2.0).abs() < 0.05 && linear.z.abs() < 1e-3,
        "{linear}"
    );
    assert!(
        (angular - Vec3::new(0.0, 0.0, 2.0)).length() < 0.05,
        "{angular}"
    );
    Ok(())
}

#[test]
fn a_joint_to_a_detached_child_is_created_in_the_detach_prepare() -> TestResult {
    let mut app = app(1)?;
    let (root, children) = compound(
        &mut app,
        RigidBody::Static,
        Transform::IDENTITY,
        &[Vec3::X, -Vec3::X],
    )?;
    let ball = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.25)?,
            Transform::from_xyz(3.0, 0.0, 0.0),
        ))
        .id();
    let joint = app
        .world_mut()
        .spawn(FixedJoint::new(
            children[0],
            ball,
            FixedConstraintSettings::default(),
        ))
        .id();
    tick(&mut app);
    tick(&mut app);
    assert!(body(&app, root).is_some());
    assert!(
        app.world().get::<JointHandle>(joint).is_none(),
        "the child has no body yet"
    );
    app.world_mut()
        .commands()
        .entity(children[0])
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    tick(&mut app);
    tick(&mut app);
    assert!(body(&app, children[0]).is_some());
    assert!(
        app.world().get::<JointHandle>(joint).is_some(),
        "created in the detach's Prepare, before the step"
    );
    Ok(())
}
