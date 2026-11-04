//! Crate-internal tests of how a build request captures `InlineCompoundBuilds`: eligibility at
//! the request step, no task, admission in the same `Prepare`, and a waiting build that keeps its
//! tick when the marker arrives later.

use std::error::Error;

use bevy::ecs::entity::Entity;
use bevy::ecs::world::World;
use bevy::math::Vec3;
use bevy::tasks::{AsyncComputeTaskPool, TaskPool};

use super::{CompoundBatch, admit, order_of, request};
use crate::components::Collider;
use crate::compound_sync::{CompoundRoot, DirtyCompounds, LeafInput, Snapshot};
use crate::compounds::InlineCompoundBuilds;

type TestResult = Result<(), Box<dyn Error>>;

/// The request step and the latency of every test.
const STEP: u64 = 7;
const LATENCY: u64 = 3;

/// A world with one compound root without a body whose snapshot is a cube leaf. The async pool
/// exists, so a request that wants a task gets one.
fn world_with_root() -> Result<(World, Entity), Box<dyn Error>> {
    AsyncComputeTaskPool::get_or_init(TaskPool::new);
    let mut world = World::new();
    world.init_resource::<DirtyCompounds>();
    let root = world.spawn_empty().id();
    let collider = Collider::cuboid(Vec3::splat(0.5))?;
    let snapshot = Snapshot {
        leaf: Some(LeafInput {
            entity: root,
            desc: collider.desc_bits(),
            shape: collider.shape_ref().clone(),
        }),
        members: Vec::new(),
    };
    world.entity_mut(root).insert(CompoundRoot {
        snapshot,
        ..CompoundRoot::default()
    });
    Ok((world, root))
}

/// `(eligible, inline, has task)` of every build waiting on `root`.
fn builds(world: &World, root: Entity) -> Vec<(u64, bool, bool)> {
    world
        .get::<CompoundRoot>(root)
        .map(|state| {
            state
                .builds
                .iter()
                .map(|b| (b.eligible, b.inline, b.task.is_some()))
                .collect()
        })
        .unwrap_or_default()
}

#[test]
fn a_marked_root_requests_an_inline_build_at_the_request_step() -> TestResult {
    let (mut world, root) = world_with_root()?;
    world.entity_mut(root).insert(InlineCompoundBuilds);
    let mut batch = CompoundBatch::default();
    request(&mut world, root, STEP, LATENCY, &mut batch);
    assert_eq!(builds(&world, root), [(STEP, true, false)]);

    // Admitted in the same `Prepare`: one inline build, not late, and the root has its geometry.
    let ordered = [(order_of(&world, root), root)];
    admit(&mut world, &ordered, STEP, &mut batch);
    assert_eq!((batch.inline, batch.late, batch.stale), (1, 0, 0));
    assert_eq!(builds(&world, root), []);
    let state = world.get::<CompoundRoot>(root).ok_or("no state")?;
    let (_, latest) = state.latest.as_ref().ok_or("nothing built")?;
    assert_eq!(latest.revision, 1);
    Ok(())
}

#[test]
fn an_unmarked_root_waits_for_the_latency() -> TestResult {
    let (mut world, root) = world_with_root()?;
    let mut batch = CompoundBatch::default();
    request(&mut world, root, STEP, LATENCY, &mut batch);
    assert_eq!(
        builds(&world, root),
        [(STEP + LATENCY, false, true)],
        "a latent build has its task"
    );

    let ordered = [(order_of(&world, root), root)];
    admit(&mut world, &ordered, STEP, &mut batch);
    assert_eq!((batch.inline, batch.late), (0, 0));
    assert_eq!(builds(&world, root).len(), 1, "still waiting");
    let state = world.get::<CompoundRoot>(root).ok_or("no state")?;
    assert!(state.latest.is_none());
    Ok(())
}

#[test]
fn a_marker_inserted_after_a_request_keeps_the_waiting_build() -> TestResult {
    let (mut world, root) = world_with_root()?;
    let mut batch = CompoundBatch::default();
    request(&mut world, root, STEP, LATENCY, &mut batch);
    let before = builds(&world, root);

    world.entity_mut(root).insert(InlineCompoundBuilds);
    request(&mut world, root, STEP + 1, LATENCY, &mut batch);
    assert_eq!(builds(&world, root), before);
    let state = world.get::<CompoundRoot>(root).ok_or("no state")?;
    assert_eq!(state.revision, 1, "no new request");
    Ok(())
}
