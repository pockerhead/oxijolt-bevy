//! Crate-internal tests of the compound half of `Prepare`: compound roots, rebuilds, the build
//! guard and inline completion, detach of one child and of an island, and joints to detached
//! bodies.

use std::error::Error;
use std::num::NonZeroU32;
use std::sync::Arc;

use bevy::prelude::*;
use bevy::tasks::AsyncComputeTaskPool;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{BodyId, FixedConstraintSettings, WorldSettings};

use crate::components::{AngularVelocity, Collider, LinearVelocity, RigidBody, StableId};
use crate::compound_sync::{Build, BuildInputs, Built, CompoundMember, CompoundRoot, Snapshot};
use crate::compounds::{
    CompoundError, DetachCollider, DetachFailed, DetachIsland, InlineCompoundBuilds,
};
use crate::convert::translation_to_jolt;
use crate::diagnostics::JoltDiagnostics;
use crate::joint_ownership::JointHandle;
use crate::joints::FixedJoint;
use crate::ownership::BodyHandle;
use crate::plugin::{JoltPlugin, JoltSettings};
use crate::resource::JoltWorld;
use crate::schedule::{PhysicsStep, PhysicsSystems};
use crate::systems::prepare_compounds::admission::{Selection, select};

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

/// Ticks until the next tick's `Prepare` runs at step `target`.
fn run_to(app: &mut App, target: u64) {
    assert!(
        step(app) <= target,
        "GATE broken: already past step {target}"
    );
    while step(app) < target {
        tick(app);
    }
}

/// Moves `child` to height `y`: an edit of its root.
fn lift(app: &mut App, child: Entity, y: f32) -> TestResult {
    app.world_mut()
        .get_mut::<Transform>(child)
        .ok_or("no transform")?
        .translation
        .y = y;
    Ok(())
}

/// A static root with two cube children at `latency`, its body created and nothing waiting:
/// the app, the root, the children, the body and its revision.
type Settled = (App, Entity, Vec<Entity>, BodyId, u64);

fn settled(latency: u32) -> Result<Settled, Box<dyn Error>> {
    let mut app = app(latency)?;
    let (root, children) = compound(
        &mut app,
        RigidBody::Static,
        Transform::IDENTITY,
        &[Vec3::X, -Vec3::X],
    )?;
    for _ in 0..latency + 2 {
        tick(&mut app);
    }
    let id = body(&app, root).ok_or("no compound body")?;
    let created = revision(&app, id).ok_or("no revision")?;
    Ok((app, root, children, id, created))
}

#[test]
fn a_second_overtaken_build_in_a_row_is_applied() -> TestResult {
    let (mut app, _, children, id, created) = settled(3)?;
    let stale = diagnostics(&app).stale_compound_builds();
    let s = step(&app);
    lift(&mut app, children[0], 1.0)?;
    run_to(&mut app, s + 3);
    // Requested in the Prepare that drops the first build.
    lift(&mut app, children[0], 2.0)?;
    tick(&mut app);
    assert_eq!(revision(&app, id), Some(created), "one overtake drops");
    run_to(&mut app, s + 6);
    lift(&mut app, children[0], 3.0)?;
    tick(&mut app);
    assert_eq!(
        revision(&app, id),
        Some(created + 2),
        "the second build overtaken in a row is applied at its eligibility tick"
    );
    run_to(&mut app, s + 9);
    tick(&mut app);
    assert_eq!(revision(&app, id), Some(created + 3));
    assert_eq!(diagnostics(&app).stale_compound_builds() - stale, 1);
    assert_eq!(diagnostics(&app).compound_rebuilds(), 2);
    Ok(())
}

#[test]
fn a_single_overtake_after_a_drop_with_nothing_wanted_is_still_dropped() -> TestResult {
    let (mut app, _, children, id, created) = settled(3)?;
    let s = step(&app);
    lift(&mut app, children[0], 1.0)?;
    run_to(&mut app, s + 3);
    lift(&mut app, children[0], 2.0)?;
    tick(&mut app);
    // Back to the published pose: nothing is wanted, so the second build is dropped at s + 6.
    lift(&mut app, children[0], 0.0)?;
    run_to(&mut app, s + 7);
    assert_eq!(revision(&app, id), Some(created), "nothing to publish");
    let t = s + 10;
    run_to(&mut app, t);
    lift(&mut app, children[0], 4.0)?;
    run_to(&mut app, t + 3);
    lift(&mut app, children[0], 5.0)?;
    let stale = diagnostics(&app).stale_compound_builds();
    tick(&mut app);
    assert_eq!(
        revision(&app, id),
        Some(created),
        "a single overtake after a drop with nothing wanted still drops"
    );
    assert_eq!(diagnostics(&app).stale_compound_builds() - stale, 1);
    run_to(&mut app, t + 6);
    tick(&mut app);
    assert_eq!(revision(&app, id), Some(created + 4));
    Ok(())
}

#[test]
fn an_overtaken_build_never_replaces_newer_geometry() -> TestResult {
    let (mut app, root, children, id, created) = settled(3)?;
    let s = step(&app);
    let mut published = Vec::new();
    let mut newest = Vec::new();
    for k in 0..8 {
        run_to(&mut app, s + k);
        if k <= 6 {
            lift(&mut app, children[0], k as f32 + 1.0)?;
        }
        if k == 2 {
            app.world_mut()
                .entity_mut(root)
                .insert(InlineCompoundBuilds);
        }
        if k == 3 {
            app.world_mut()
                .entity_mut(root)
                .remove::<InlineCompoundBuilds>();
        }
        tick(&mut app);
        published.push(revision(&app, id).ok_or("no revision")?);
        let state = app
            .world()
            .get::<CompoundRoot>(root)
            .ok_or("no compound root")?;
        newest.push(state.latest.as_ref().map(|(_, latest)| latest.revision));
    }
    // Revisions: R1 (k 0), R2 (k 1), the inline I3 (k 2), R4 (k 3) ... R7 (k 6). The engine
    // refuses an older revision on its own, so the root's newest geometry is checked too.
    let inline = created + 3;
    assert!(
        published[2..].iter().all(|&revision| revision >= inline)
            && newest[2..].iter().all(|&latest| latest >= Some(inline))
            && published[6] == created + 4,
        "the geometry went back behind the inline edit or R4 was not applied at 6: \
         published {published:?}, newest {newest:?}"
    );
    assert_eq!(
        published[2..6],
        [inline; 4],
        "GATE broken: the inline edit is not what R2 is guarded against"
    );
    Ok(())
}

#[test]
fn a_superseded_build_does_not_resolve_the_request() -> TestResult {
    let (mut app, root, children, id, _) = settled(1)?;
    let mut edits = 0;
    // Edit every tick until a tick applies a build while a newer one is wanted.
    loop {
        let before = revision(&app, id);
        edits += 1;
        lift(&mut app, children[0], edits as f32)?;
        tick(&mut app);
        if edits >= 3 && revision(&app, id) != before {
            break;
        }
        assert!(
            edits < 20,
            "GATE broken: no publication while the edits go on"
        );
    }
    let last = app
        .world()
        .get::<CompoundRoot>(root)
        .ok_or("no compound root")?
        .revision;
    tick(&mut app);
    assert_eq!(
        revision(&app, id),
        Some(last),
        "the last wanted build lands at its eligibility tick"
    );
    Ok(())
}

#[test]
fn a_root_that_lost_its_body_drops_its_first_overtaken_build() -> TestResult {
    let (mut app, root, children, _, _) = settled(3)?;
    let s = step(&app);
    lift(&mut app, children[0], 1.0)?;
    run_to(&mut app, s + 3);
    lift(&mut app, children[0], 2.0)?;
    tick(&mut app);
    let incarnation = |app: &App| {
        app.world()
            .get::<CompoundRoot>(root)
            .map(|state| (state.incarnation, state.overtaken))
    };
    let before = incarnation(&app);
    // The body goes and the root stays a root: the next `Prepare` starts a new incarnation.
    app.world_mut()
        .entity_mut(root)
        .remove::<RigidBody>()
        .insert(RigidBody::Static);
    app.world_mut().flush();
    let lost = body(&app, root).is_none();
    let t = step(&app);
    tick(&mut app);
    let after = incarnation(&app);
    run_to(&mut app, t + 3);
    // Overtakes the new incarnation's first build at its eligibility tick.
    lift(&mut app, children[0], 3.0)?;
    tick(&mut app);
    assert!(
        body(&app, root).is_none(),
        "a single overtake after the body was lost drops: the flag of the old body is reset"
    );
    run_to(&mut app, t + 6);
    tick(&mut app);
    assert!(
        body(&app, root).is_some(),
        "the wanted build creates the body"
    );
    assert!(
        lost && before.is_some_and(|(_, overtaken)| overtaken)
            && after.map(|(incarnation, _)| incarnation) == before.map(|(i, _)| i + 1),
        "GATE broken: no new incarnation of a root whose flag was set (lost {lost}, before \
         {before:?}, after {after:?})"
    );
    Ok(())
}

/// An eligible build of `incarnation` and `revision`, for [`select`].
fn candidate(incarnation: u64, revision: u64) -> Build {
    Build {
        incarnation,
        revision,
        eligible: 0,
        inputs: Arc::new(BuildInputs {
            revision,
            snapshot: Snapshot::default(),
            latest: None,
            batch: Vec::new(),
        }),
        task: None,
        inline: false,
    }
}

#[test]
fn select_applies_the_wanted_build_or_a_second_overtaken_one_newer_than_the_geometry() {
    type Row = (
        &'static [(u64, u64)],
        u64,
        Option<u64>,
        Option<u64>,
        bool,
        (Option<usize>, bool, Option<u64>),
    );
    // (eligible (incarnation, revision), incarnation, wanted, latest, overtaken) ->
    // (chosen, superseded, newest)
    #[rustfmt::skip]
    let rows: [Row; 12] = [
        (&[], 0, Some(1), None, true, (None, false, None)),
        (&[(0, 1)], 0, Some(1), None, false, (Some(0), false, Some(1))),
        (&[(0, 1)], 0, Some(1), None, true, (Some(0), false, Some(1))),
        (&[(0, 1)], 0, Some(2), None, false, (None, false, Some(1))),
        (&[(0, 1)], 0, Some(2), None, true, (Some(0), true, Some(1))),
        (&[(0, 1)], 0, None, None, true, (None, false, Some(1))),
        // The inline edit of `an_overtaken_build_never_replaces_newer_geometry`, k = 4.
        (&[(0, 2)], 0, Some(5), Some(3), true, (None, false, Some(2))),
        (&[(0, 3)], 0, Some(5), Some(3), true, (None, false, Some(3))),
        (&[(0, 4)], 0, Some(7), Some(3), true, (Some(0), true, Some(4))),
        // Builds of an earlier incarnation are never candidates.
        (&[(0, 4)], 1, Some(4), None, true, (None, false, None)),
        (&[(0, 7), (1, 2), (1, 3)], 1, Some(3), None, false, (Some(2), false, Some(3))),
        // Only the newest is a candidate.
        (&[(0, 2), (0, 1)], 0, Some(3), Some(1), true, (Some(0), true, Some(2))),
    ];
    for (eligible, incarnation, wanted, latest, overtaken, (chosen, superseded, newest)) in rows {
        let builds: Vec<Build> = eligible
            .iter()
            .map(|&(incarnation, revision)| candidate(incarnation, revision))
            .collect();
        assert_eq!(
            select(&builds, incarnation, wanted, latest, overtaken),
            Selection {
                chosen,
                superseded,
                newest
            },
            "{eligible:?} incarnation {incarnation} wanted {wanted:?} latest {latest:?} \
             overtaken {overtaken}"
        );
    }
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
