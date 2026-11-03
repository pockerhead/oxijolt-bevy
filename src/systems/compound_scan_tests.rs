//! Crate-internal tests of the compound change detection: which members carry `WatchedPose`
//! under `FixedChildPoses`, how a detach hands membership and watching over, and the storage of
//! the membership component and the watch marker.

use std::error::Error;
use std::num::NonZeroU32;

use bevy::ecs::component::{Component, StorageType};
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::WorldSettings;

use crate::components::{Collider, RigidBody};
use crate::compound_sync::{CompoundMember, WatchedPose};
use crate::compounds::{DetachCollider, DetachIsland, FixedChildPoses};
use crate::diagnostics::JoltDiagnostics;
use crate::ownership::BodyHandle;
use crate::plugin::{JoltPlugin, JoltSettings};

type TestResult = Result<(), Box<dyn Error>>;

/// An app without gravity, one fixed tick per update, build latency 1, the clock started.
fn app() -> Result<App, Box<dyn Error>> {
    let settings = JoltSettings::new(WorldSettings::default().gravity(oxijolt::Vec3::ZERO))
        .with_compound_latency(NonZeroU32::new(1).ok_or("zero latency")?);
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings)?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    app.update();
    Ok(app)
}

fn tick(app: &mut App) {
    let before = app.world().resource::<JoltDiagnostics>().prepares();
    app.update();
    let after = app.world().resource::<JoltDiagnostics>().prepares();
    assert_eq!(after, before + 1, "one update is one tick");
}

fn ticks(app: &mut App, n: u32) {
    for _ in 0..n {
        tick(app);
    }
}

/// A static root with three cube children at x = 0, 2, 4, with `FixedChildPoses` when `fixed`,
/// settled.
fn scene(app: &mut App, fixed: bool) -> Result<(Entity, Vec<Entity>), Box<dyn Error>> {
    let root = app
        .world_mut()
        .spawn((RigidBody::Static, Transform::IDENTITY))
        .id();
    if fixed {
        app.world_mut().entity_mut(root).insert(FixedChildPoses);
    }
    let mut children = Vec::new();
    for x in [0.0, 2.0, 4.0] {
        let collider = Collider::cuboid(Vec3::splat(0.25))?;
        let local = Transform::from_xyz(x, 0.0, 0.0);
        children.push(app.world_mut().spawn((collider, local, ChildOf(root))).id());
    }
    ticks(app, 4);
    if app.world().get::<BodyHandle>(root).is_none() {
        return Err("GATE broken: the root has no body".into());
    }
    Ok((root, children))
}

fn watched(app: &App, entity: Entity) -> bool {
    app.world().get::<WatchedPose>(entity).is_some()
}

fn member_of(app: &App, entity: Entity) -> Option<Entity> {
    app.world()
        .get::<CompoundMember>(entity)
        .and_then(|m| m.parent)
}

fn storage<T: Component>(app: &App) -> Option<StorageType> {
    let id = app.world().components().component_id::<T>()?;
    Some(app.world().components().get_info(id)?.storage_type())
}

#[test]
fn membership_is_required_by_collider_so_members_stay_in_their_spawn_archetype() -> TestResult {
    let mut app = app()?;
    let root = app
        .world_mut()
        .spawn((RigidBody::Static, Transform::IDENTITY, FixedChildPoses))
        .id();
    let collider = Collider::cuboid(Vec3::splat(0.25))?;
    let children: Vec<Entity> = [0.0, 2.0, 4.0]
        .into_iter()
        .map(|x| {
            let local = Transform::from_xyz(x, 0.0, 0.0);
            app.world_mut()
                .spawn((collider.clone(), local, ChildOf(root)))
                .id()
        })
        .collect();
    let archetype = |app: &App, entity: Entity| app.world().entity(entity).archetype().id();
    let spawned: Vec<_> = children.iter().map(|&c| archetype(&app, c)).collect();
    for &child in &children {
        assert_eq!(
            member_of(&app, child),
            None,
            "a fresh collider is no member"
        );
    }
    ticks(&mut app, 4);
    for (&child, &before) in children.iter().zip(&spawned) {
        assert_eq!(member_of(&app, child), Some(root));
        assert_eq!(archetype(&app, child), before, "joining moved the member");
    }
    assert_eq!(storage::<CompoundMember>(&app), Some(StorageType::Table));
    assert_eq!(storage::<WatchedPose>(&app), Some(StorageType::SparseSet));
    Ok(())
}

#[test]
fn members_of_a_fixed_root_are_watched_only_without_a_pose() -> TestResult {
    let mut app = app()?;
    let (root, children) = scene(&mut app, true)?;
    for &child in &children {
        assert_eq!(member_of(&app, child), Some(root));
        assert!(!watched(&app, child), "a posed member of a fixed root");
    }
    let bare = app
        .world_mut()
        .spawn((Collider::cuboid(Vec3::splat(0.25))?, ChildOf(root)))
        .id();
    ticks(&mut app, 2);
    assert_eq!(
        member_of(&app, bare),
        Some(root),
        "a member before validation"
    );
    assert!(watched(&app, bare), "a member without a pose is watched");
    app.world_mut()
        .entity_mut(bare)
        .insert(Transform::from_xyz(6.0, 0.0, 0.0));
    ticks(&mut app, 2);
    assert!(!watched(&app, bare), "posed, it is fixed");

    app.world_mut().entity_mut(root).remove::<FixedChildPoses>();
    tick(&mut app);
    for &child in children.iter().chain([&bare]) {
        assert!(watched(&app, child), "the marker went: watched again");
    }
    app.world_mut().entity_mut(root).insert(FixedChildPoses);
    tick(&mut app);
    for &child in children.iter().chain([&bare]) {
        assert!(!watched(&app, child), "the marker came back: fixed again");
    }
    Ok(())
}

#[test]
fn a_detached_collider_loses_membership_and_watching() -> TestResult {
    let mut app = app()?;
    let (_, children) = scene(&mut app, false)?;
    assert!(watched(&app, children[2]));
    app.world_mut()
        .commands()
        .entity(children[2])
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    ticks(&mut app, 3);
    assert!(
        app.world().get::<BodyHandle>(children[2]).is_some(),
        "detached"
    );
    assert_eq!(member_of(&app, children[2]), None);
    assert!(!watched(&app, children[2]));
    Ok(())
}

#[test]
fn a_leaver_loses_membership_and_watching() -> TestResult {
    for how in ["childof", "collider"] {
        let mut app = app()?;
        let (root, children) = scene(&mut app, false)?;
        let leaver = children[1];
        let scanned = |app: &App| {
            app.world()
                .resource::<JoltDiagnostics>()
                .compound_children_scanned()
        };
        if !watched(&app, leaver) || member_of(&app, leaver) != Some(root) || scanned(&app) != 3 {
            return Err(format!("GATE broken: {how}: the leaver is no watched member").into());
        }
        match how {
            "childof" => {
                app.world_mut().entity_mut(leaver).remove::<ChildOf>();
            }
            _ => {
                app.world_mut().entity_mut(leaver).remove::<Collider>();
            }
        }
        ticks(&mut app, 6);
        assert!(app.world().get_entity(leaver).is_ok(), "{how}: spawned");
        assert_eq!(member_of(&app, leaver), None, "{how}");
        assert!(!watched(&app, leaver), "{how}: still watched");
        assert_eq!(scanned(&app), 2, "{how}: the leaver is still counted");
    }
    Ok(())
}

/// Ticks until `destination` has a body, then returns: the state right after the commit, before
/// any later `Prepare` could re-derive it.
fn until_committed(app: &mut App, destination: Entity) -> TestResult {
    for _ in 0..6 {
        tick(app);
        if app.world().get::<BodyHandle>(destination).is_some() {
            return Ok(());
        }
    }
    Err("GATE broken: the island was never committed".into())
}

#[test]
fn island_members_are_watched_from_the_commit_unless_the_destination_is_fixed() -> TestResult {
    for (source_fixed, destination_fixed) in [(true, false), (false, false), (true, true)] {
        let what = format!("source fixed {source_fixed}, destination fixed {destination_fixed}");
        let mut app = app()?;
        let (_, children) = scene(&mut app, source_fixed)?;
        let destination = app.world_mut().spawn_empty().id();
        if destination_fixed {
            app.world_mut()
                .entity_mut(destination)
                .insert(FixedChildPoses);
        }
        app.world_mut()
            .commands()
            .entity(destination)
            .queue(DetachIsland {
                children: vec![children[1], children[2]],
                motion: RigidBody::Static,
            });
        until_committed(&mut app, destination)?;
        for &child in &children[1..] {
            assert_eq!(member_of(&app, child), Some(destination), "{what}");
            assert_eq!(watched(&app, child), !destination_fixed, "{what}");
        }
        assert_eq!(
            watched(&app, children[0]),
            !source_fixed,
            "{what}: the parent's member"
        );
        assert_eq!(
            app.world().get::<FixedChildPoses>(destination).is_some(),
            destination_fixed,
            "{what}: the marker is not inherited"
        );
    }
    Ok(())
}
