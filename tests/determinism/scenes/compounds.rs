//! `compounds`: a static building with `FixedChildPoses`, one compound of 40 cube children (some
//! with a `StableId`), under a stream of balls; a child moves at tick 30 and the marker is inserted
//! again in the same tick, so the move is published; one child detaches at tick 40; at tick 48 an island
//! of two and two collider detaches are queued against their key order as one batch, and one of
//! the colliders has a zero `Mass`, so its creation fails and the others commit; three children
//! detach as one island at tick 55 (without the marker, so its members are watched) and one of
//! them moves in place at tick 65; a weld to the building refuses a detach at tick 70, is removed
//! at tick 75, the detach succeeds at tick 80 and a new weld is added at tick 90. Builds have a
//! latency of 2 steps.
//!
//! Readiness is controlled: in chunk-7 rows every `AsyncComputeTaskPool` thread is parked before
//! the first tick, so no build task ever finishes and every build is completed inline at its
//! eligibility tick; chunk-1 rows leave the pool free. Equal digests across both prove that the
//! apply tick does not depend on when a task finishes.

use std::num::NonZeroU32;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use bevy::prelude::*;
use bevy::tasks::AsyncComputeTaskPool;
use oxijolt::{FixedConstraintSettings, RVec3, Real};
use oxijolt_bevy::{
    Collider, CollisionEventsEnabled, DetachCollider, DetachError, DetachFailed, DetachIsland,
    FixedChildPoses, FixedJoint, JoltDiagnostics, Mass, PhysicsStep, PhysicsSystems, RigidBody,
    StableId,
};

use super::{GROUND, spawn_ground};
use crate::determinism::events::START;
use crate::determinism::record::{Label, Recording, ScenePost};
use crate::determinism::{Report, Request, Scene};

/// Build latency of the scene, steps.
pub const LATENCY: u32 = 2;

const BUILDING: u32 = 300;
const ISLAND: u32 = 310;
const SECOND_ISLAND: u32 = 311;
const SIGN: u32 = 320;
const SECOND_SIGN: u32 = 321;
const WELD: u32 = 330;
const SECOND_WELD: u32 = 331;
/// Child labels: `CHILD + column + COLUMNS * floor`.
const CHILD: u32 = 400;
const COLUMNS: u32 = 4;
const FLOORS: u32 = 10;
const CHILDREN: u32 = COLUMNS * FLOORS;
/// Ball labels: `BALL + k`, ball `k` spawned at tick `FIRST_BALL + BALL_PERIOD * k`.
const BALL: u32 = 500;
const BALLS: u32 = 20;
const FIRST_BALL: u64 = 5;
const BALL_PERIOD: u64 = 10;

/// Half extent of a building block, m.
const HALF: f32 = 0.25;

const MOVE_TICK: u64 = 30;
const MOVED: u32 = CHILD + 37;
const DETACH_TICK: u64 = 40;
const DETACHED: u32 = CHILD + 38;
/// The batch: an island of two children and two collider detaches, issued in this order; the
/// last one cannot be created (zero mass).
const BATCH_TICK: u64 = 48;
const BATCH_ISLAND: [u32; 2] = [CHILD + 30, CHILD + 31];
const BATCH_DETACHED: u32 = CHILD + 29;
const BATCH_FAILED: u32 = CHILD + 28;
const ISLAND_TICK: u64 = 55;
const ISLAND_CHILDREN: [u32; 3] = [CHILD + 33, CHILD + 34, CHILD + 32];
/// An island member moved in place after the island is committed.
const ISLAND_MOVE_TICK: u64 = 65;
const WELD_TICK: u64 = 60;
const REFUSED_TICK: u64 = 70;
const UNWELD_TICK: u64 = 75;
const RETRY_TICK: u64 = 80;
const REWELD_TICK: u64 = 90;
const RETRIED: u32 = CHILD + 39;

/// Ticks from a command to its committed detach: the build is requested in the command's
/// `Prepare` at step `tick - 1` and applied at the first `Prepare` at or after step
/// `tick - 1 + LATENCY`, which runs in tick `tick + LATENCY`.
const fn committed(tick: u64) -> u64 {
    tick + LATENCY as u64
}

/// Builds that are applied in a run: the building's creation, the two moves, and four detaches
/// (the batch is one build).
const BUILDS: u64 = 7;

pub fn install(app: &mut App, request: &Request) {
    let world = app.world_mut();
    spawn_ground(world);
    let building = world
        .spawn((
            RigidBody::Static,
            Transform::from_xyz(0.0, 0.0, 0.0),
            FixedChildPoses,
            Label(BUILDING),
        ))
        .id();
    for floor in 0..FLOORS {
        for column in 0..COLUMNS {
            let index = column + COLUMNS * floor;
            let at = Vec3::new(
                (column as f32 - 1.5) * 2.0 * HALF,
                HALF + floor as f32 * 2.0 * HALF,
                0.0,
            );
            let mut child = world.spawn((
                Collider::cuboid(Vec3::splat(HALF)).expect("valid block"),
                Transform::from_translation(at),
                ChildOf(building),
                Label(CHILD + index),
            ));
            if index.is_multiple_of(3) {
                child.insert(StableId(1000 + u64::from(CHILDREN - index)));
            }
            if CHILD + index == BATCH_FAILED {
                child.insert(Mass(0.0));
            }
        }
    }
    world.spawn(Label(ISLAND));
    world.spawn(Label(SECOND_ISLAND));
    app.add_systems(FixedUpdate, script).add_systems(
        FixedPostUpdate,
        probe.after(PhysicsSystems::Events).in_set(ScenePost),
    );
    if request.chunk == 7 {
        park_async_pool();
    }
}

/// Parks every thread of `AsyncComputeTaskPool` for the rest of the process (a child process of
/// law 4) and waits until all of them run the parking task.
pub(super) fn park_async_pool() {
    static PARKED: AtomicUsize = AtomicUsize::new(0);
    let pool = AsyncComputeTaskPool::get();
    let threads = pool.thread_num();
    assert!(
        threads > 0,
        "GATE broken: the async compute pool has no thread"
    );
    for _ in 0..threads {
        pool.spawn(async {
            PARKED.fetch_add(1, Ordering::SeqCst);
            loop {
                std::thread::park();
            }
        })
        .detach();
    }
    let start = Instant::now();
    while PARKED.load(Ordering::SeqCst) < threads {
        assert!(
            start.elapsed() < Duration::from_secs(10),
            "GATE broken: {} of {threads} async compute threads parked",
            PARKED.load(Ordering::SeqCst)
        );
        std::thread::yield_now();
    }
}

fn entity_of(labelled: &Query<(Entity, &Label)>, label: u32) -> Entity {
    labelled
        .iter()
        .find(|(_, l)| l.0 == label)
        .map(|(entity, _)| entity)
        .unwrap_or_else(|| panic!("GATE broken: no entity labelled {label}"))
}

fn sign(label: u32, x: f32) -> impl Bundle {
    (
        RigidBody::Dynamic,
        cube_of(0.2),
        Transform::from_xyz(x, 3.0, 0.0),
        Label(label),
    )
}

fn cube_of(half: f32) -> Collider {
    Collider::cuboid(Vec3::splat(half)).expect("valid cube")
}

/// A weld between the building and a sign at `x`, at the sign's centre.
fn weld(label: u32, building: Entity, sign: Entity, x: f32) -> impl Bundle {
    let settings = FixedConstraintSettings::new(
        RVec3::new(x as Real, 3.0, 0.0),
        oxijolt::Vec3::new(1.0, 0.0, 0.0),
        oxijolt::Vec3::new(0.0, 1.0, 0.0),
    );
    (FixedJoint::new(building, sign, settings), Label(label))
}

fn script(
    mut commands: Commands,
    labelled: Query<(Entity, &Label)>,
    mut transforms: Query<&mut Transform>,
    step: Res<PhysicsStep>,
) {
    let tick = step.get() + 1;
    if tick >= FIRST_BALL && (tick - FIRST_BALL).is_multiple_of(BALL_PERIOD) {
        let k = ((tick - FIRST_BALL) / BALL_PERIOD) as u32;
        if k < BALLS {
            let x = (k % 5) as f32 * 0.3 - 0.6;
            let z = (k % 3) as f32 * 0.1 - 0.1;
            commands.spawn((
                RigidBody::Dynamic,
                Collider::sphere(0.2).expect("valid ball"),
                Transform::from_xyz(x, 8.0, z),
                CollisionEventsEnabled,
                Label(BALL + k),
            ));
        }
    }
    let building = || entity_of(&labelled, BUILDING);
    match tick {
        MOVE_TICK => {
            let mut moved = transforms
                .get_mut(entity_of(&labelled, MOVED))
                .expect("GATE broken: the moved child has a Transform");
            moved.translation.z += 0.1;
            commands.entity(building()).insert(FixedChildPoses);
        }
        ISLAND_MOVE_TICK => {
            let mut moved = transforms
                .get_mut(entity_of(&labelled, ISLAND_CHILDREN[0]))
                .expect("GATE broken: the island child has a Transform");
            moved.translation.z += 0.1;
        }
        DETACH_TICK => {
            commands
                .entity(entity_of(&labelled, DETACHED))
                .queue(DetachCollider {
                    motion: RigidBody::Dynamic,
                });
        }
        BATCH_TICK => {
            let children = BATCH_ISLAND
                .map(|label| entity_of(&labelled, label))
                .to_vec();
            commands
                .entity(entity_of(&labelled, SECOND_ISLAND))
                .queue(DetachIsland {
                    children,
                    motion: RigidBody::Dynamic,
                });
            for label in [BATCH_DETACHED, BATCH_FAILED] {
                commands
                    .entity(entity_of(&labelled, label))
                    .queue(DetachCollider {
                        motion: RigidBody::Dynamic,
                    });
            }
        }
        ISLAND_TICK => {
            let children = ISLAND_CHILDREN
                .map(|label| entity_of(&labelled, label))
                .to_vec();
            commands
                .entity(entity_of(&labelled, ISLAND))
                .queue(DetachIsland {
                    children,
                    motion: RigidBody::Dynamic,
                });
        }
        WELD_TICK => {
            let sign = commands.spawn(sign(SIGN, 1.5)).id();
            commands.spawn(weld(WELD, building(), sign, 1.5));
        }
        REFUSED_TICK | RETRY_TICK => {
            commands
                .entity(entity_of(&labelled, RETRIED))
                .queue(DetachCollider {
                    motion: RigidBody::Dynamic,
                });
        }
        UNWELD_TICK => {
            commands.entity(entity_of(&labelled, WELD)).despawn();
        }
        REWELD_TICK => {
            let sign = commands.spawn(sign(SECOND_SIGN, -1.5)).id();
            commands.spawn(weld(SECOND_WELD, building(), sign, -1.5));
        }
        _ => {}
    }
}

/// Records refusals as probes `(step, 0, "detach_failed", [blockers])` (`u64::MAX - 1` for a
/// refused body creation, `u64::MAX` for other refusals) and, at the last tick, the
/// compound diagnostics as `(step, 0, "compound_diag", [rebuilds, stale, late])`.
fn probe(
    mut failed: MessageReader<DetachFailed>,
    diagnostics: Res<JoltDiagnostics>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let step = step.get();
    for refusal in failed.read() {
        let blockers = match &refusal.error {
            DetachError::UsedByConstraint(list) => list.len() as u64,
            DetachError::Native(_) => u64::MAX - 1,
            _ => u64::MAX,
        };
        recording.probe(step, 0, "detach_failed", vec![blockers]);
    }
    if step == Scene::Compounds.ticks() {
        recording.probe(
            step,
            0,
            "compound_diag",
            vec![
                diagnostics.compound_rebuilds(),
                diagnostics.stale_compound_builds(),
                diagnostics.late_compound_builds(),
            ],
        );
    }
}

pub fn latency() -> NonZeroU32 {
    NonZeroU32::new(LATENCY).expect("a non-zero latency")
}

pub fn expected(step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND];
    if step > LATENCY as u64 {
        labels.push(BUILDING);
    }
    if step >= committed(DETACH_TICK) {
        labels.push(DETACHED);
    }
    if step >= committed(BATCH_TICK) {
        labels.push(SECOND_ISLAND);
        labels.push(BATCH_DETACHED);
    }
    if step >= committed(ISLAND_TICK) {
        labels.push(ISLAND);
    }
    if step >= WELD_TICK {
        labels.push(SIGN);
    }
    if step >= committed(RETRY_TICK) {
        labels.push(RETRIED);
    }
    if step >= REWELD_TICK {
        labels.push(SECOND_SIGN);
    }
    for k in 0..BALLS {
        if step >= FIRST_BALL + BALL_PERIOD * u64::from(k) {
            labels.push(BALL + k);
        }
    }
    labels
}

pub fn expected_joints(step: u64) -> Vec<u32> {
    let mut labels = Vec::new();
    if (WELD_TICK..UNWELD_TICK).contains(&step) {
        labels.push(WELD);
    }
    if step >= REWELD_TICK {
        labels.push(SECOND_WELD);
    }
    labels
}

/// Witnesses over one substeps group: exactly two refusals, the failed creation of the batch
/// and the welded detach naming one blocker; seven builds applied, every one of
/// them inline in the parked rows and none stale; six publications (the two moves, two detaches,
/// the batch and the island); and a `CollisionStart` naming a building child.
pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    for (request, report) in rows {
        let name = request.encode();
        let refusals: Vec<_> = report
            .meta
            .probes
            .iter()
            .filter(|p| p.kind == "detach_failed")
            .map(|p| (p.step, p.bits.clone()))
            .collect();
        if refusals
            != [
                (committed(BATCH_TICK), vec![u64::MAX - 1]),
                (REFUSED_TICK, vec![1]),
            ]
        {
            return Err(format!("{name}: refusals {refusals:?}"));
        }
        let diag = report
            .meta
            .probe(Scene::Compounds.ticks(), 0, "compound_diag")?;
        let [rebuilds, stale, late] = diag[..] else {
            return Err(format!("{name}: compound diagnostics {diag:?}"));
        };
        if rebuilds != BUILDS - 1 || stale != 0 {
            return Err(format!("{name}: {rebuilds} rebuilds, {stale} stale"));
        }
        if request.chunk == 7 && late != BUILDS {
            return Err(format!(
                "{name}: parked pool, {late} of {BUILDS} builds inline"
            ));
        }
        if late > BUILDS {
            return Err(format!("{name}: {late} late builds"));
        }
        let named_child = report.ticks.iter().flat_map(|t| &t.events).any(|e| {
            e.tag == START
                && e.colliders()
                    .iter()
                    .any(|&label| (u64::from(CHILD)..u64::from(CHILD + CHILDREN)).contains(&label))
        });
        if !named_child {
            return Err(format!("{name}: no CollisionStart names a building child"));
        }
    }
    Ok(())
}
