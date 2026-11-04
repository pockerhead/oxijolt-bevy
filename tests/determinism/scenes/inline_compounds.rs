//! `inline_compounds`: a static compound with `InlineCompoundBuilds` (eight cube children, one of
//! zero mass, a small dynamic cube resting on the first) and an unmarked static compound with a
//! build latency of 3 steps. At tick 20 a resting dynamic block becomes a child of the marked root
//! in place, a second is despawned and spawned again as its child, and a third becomes a child of
//! the unmarked root; at tick 30 a hull child is added to the marked root; at tick 40 a collider
//! detach and an island of two leave it as one batch; at tick 50 the zero-mass child's detach
//! fails while a fourth block becomes a child in the same flush; at tick 60 the marker is removed
//! and a child moves in place, at tick 70 it is inserted again and the child moves back.
//!
//! Readiness is controlled as in `compounds`: chunk-7 rows park every `AsyncComputeTaskPool`
//! thread, so the unmarked builds complete inline at their eligibility tick; the marked builds
//! never use the pool. Inline build durations are never recorded.

use std::num::NonZeroU32;

use bevy::prelude::*;
use oxijolt_bevy::{
    Collider, DetachCollider, DetachError, DetachFailed, DetachIsland, InlineCompoundBuilds,
    JoltDiagnostics, Mass, PhysicsStep, PhysicsSystems, RigidBody,
};

use super::compounds::park_async_pool;
use super::{GROUND, spawn_ground};
use crate::determinism::record::{Label, Recording, ScenePost};
use crate::determinism::{Report, Request, Scene};

/// Build latency of the unmarked root, steps.
pub const LATENCY: u32 = 3;

const MARKED: u32 = 800;
const LATENT: u32 = 801;
const ISLAND: u32 = 802;
const RIDER: u32 = 803;
/// Blocks: swapped in place, respawned, swapped into the unmarked root, swapped with the failing
/// detach.
const BLOCK_SAME: u32 = 810;
const BLOCK_RESPAWNED: u32 = 811;
const BLOCK_LATENT: u32 = 812;
const BLOCK_FAILING: u32 = 813;
const NEW_CHILD: u32 = 814;
const HULL_CHILD: u32 = 815;
/// Marked root children: `CHILD + k` at x = k - 4.
const CHILD: u32 = 820;
const CHILDREN: u32 = 8;
const DETACHED: u32 = CHILD + 1;
const ISLAND_CHILDREN: [u32; 2] = [CHILD + 2, CHILD + 3];
const MOVED: u32 = CHILD + 4;
const FAILING: u32 = CHILD + 5;
/// Unmarked root children: `LATENT_CHILD + k`.
const LATENT_CHILD: u32 = 840;

const SWAP_TICK: u64 = 20;
const HULL_TICK: u64 = 30;
const BATCH_TICK: u64 = 40;
const FAIL_TICK: u64 = 50;
const OFF_TICK: u64 = 60;
const ON_TICK: u64 = 70;

/// The `(step, count)` of every tick that published compound geometry: inline publications in
/// their own tick, unmarked ones `LATENCY` ticks later.
const PUBLICATIONS: [(u64, u64); 7] = [
    (SWAP_TICK, 1),
    (SWAP_TICK + LATENCY as u64, 1),
    (HULL_TICK, 1),
    (BATCH_TICK, 1),
    (FAIL_TICK, 1),
    (OFF_TICK + LATENCY as u64, 1),
    (ON_TICK, 1),
];

/// Inline builds: the marked root's creation, the swaps, the hull child, the batch, the failing
/// detach with its swap, and the move after the marker returns.
const INLINE: u64 = 6;

/// Builds that wait for the latency: the unmarked root's creation, its swap, and the move while
/// the marker is off.
const LATENT_BUILDS: u64 = 3;

fn cube(half: f32) -> Collider {
    Collider::cuboid(Vec3::splat(half)).expect("valid cube")
}

pub fn install(app: &mut App, request: &Request) {
    let world = app.world_mut();
    spawn_ground(world);
    let marked = world
        .spawn((
            RigidBody::Static,
            Transform::IDENTITY,
            InlineCompoundBuilds,
            Label(MARKED),
        ))
        .id();
    for k in 0..CHILDREN {
        let mut child = world.spawn((
            cube(0.25),
            Transform::from_xyz(k as f32 - 4.0, 0.25, 0.0),
            ChildOf(marked),
            Label(CHILD + k),
        ));
        if CHILD + k == FAILING {
            child.insert(Mass(0.0));
        }
    }
    let latent = world
        .spawn((RigidBody::Static, Transform::IDENTITY, Label(LATENT)))
        .id();
    for k in 0..3 {
        world.spawn((
            cube(0.25),
            Transform::from_xyz(k as f32 - 1.0, 0.25, -4.0),
            ChildOf(latent),
            Label(LATENT_CHILD + k),
        ));
    }
    world.spawn((
        RigidBody::Dynamic,
        cube(0.1),
        Transform::from_xyz(-4.0, 0.6, 0.0),
        Label(RIDER),
    ));
    for (label, x, z) in [
        (BLOCK_SAME, 2.0, 2.0),
        (BLOCK_RESPAWNED, 3.0, 2.0),
        (BLOCK_FAILING, 4.0, 2.0),
        (BLOCK_LATENT, 2.0, -2.0),
    ] {
        world.spawn((
            RigidBody::Dynamic,
            cube(0.25),
            Transform::from_xyz(x, 0.25, z),
            Label(label),
        ));
    }
    world.spawn(Label(ISLAND));
    app.add_systems(FixedUpdate, script).add_systems(
        FixedPostUpdate,
        probe.after(PhysicsSystems::Events).in_set(ScenePost),
    );
    if request.chunk == 7 {
        park_async_pool();
    }
}

fn entity_of(labelled: &Query<(Entity, &Label)>, label: u32) -> Entity {
    labelled
        .iter()
        .find(|(_, l)| l.0 == label)
        .map(|(entity, _)| entity)
        .unwrap_or_else(|| panic!("GATE broken: no entity labelled {label}"))
}

/// A small hull: the corners of a box of half extents (0.2, 0.15, 0.25) and one apex.
fn hull() -> Collider {
    let mut points: Vec<Vec3> = (0..8)
        .map(|i| {
            let s = |bit: u32| if i & (1 << bit) == 0 { -1.0 } else { 1.0 };
            Vec3::new(0.2 * s(0), 0.15 * s(1), 0.25 * s(2))
        })
        .collect();
    points.push(Vec3::new(0.05, 0.3, 0.0));
    Collider::convex_hull(points).expect("valid scene hull")
}

fn script(
    mut commands: Commands,
    labelled: Query<(Entity, &Label)>,
    mut transforms: Query<&mut Transform>,
    step: Res<PhysicsStep>,
) {
    let tick = step.get() + 1;
    let marked = || entity_of(&labelled, MARKED);
    let swap_in = |commands: &mut Commands, label: u32, root: Entity| {
        commands
            .entity(entity_of(&labelled, label))
            .remove::<RigidBody>()
            .insert(ChildOf(root));
    };
    match tick {
        SWAP_TICK => {
            swap_in(&mut commands, BLOCK_SAME, marked());
            swap_in(&mut commands, BLOCK_LATENT, entity_of(&labelled, LATENT));
            let block = entity_of(&labelled, BLOCK_RESPAWNED);
            let pose = *transforms
                .get(block)
                .expect("GATE broken: the block has a Transform");
            commands.entity(block).despawn();
            commands.spawn((cube(0.25), pose, ChildOf(marked()), Label(NEW_CHILD)));
        }
        HULL_TICK => {
            commands.spawn((
                hull(),
                Transform::from_xyz(0.0, 0.75, 0.0),
                ChildOf(marked()),
                Label(HULL_CHILD),
            ));
        }
        BATCH_TICK => {
            commands
                .entity(entity_of(&labelled, DETACHED))
                .queue(DetachCollider {
                    motion: RigidBody::Dynamic,
                });
            commands
                .entity(entity_of(&labelled, ISLAND))
                .queue(DetachIsland {
                    children: ISLAND_CHILDREN
                        .map(|label| entity_of(&labelled, label))
                        .to_vec(),
                    motion: RigidBody::Dynamic,
                });
        }
        FAIL_TICK => {
            swap_in(&mut commands, BLOCK_FAILING, marked());
            commands
                .entity(entity_of(&labelled, FAILING))
                .queue(DetachCollider {
                    motion: RigidBody::Dynamic,
                });
        }
        OFF_TICK | ON_TICK => {
            if tick == OFF_TICK {
                commands.entity(marked()).remove::<InlineCompoundBuilds>();
            } else {
                commands.entity(marked()).insert(InlineCompoundBuilds);
            }
            let mut moved = transforms
                .get_mut(entity_of(&labelled, MOVED))
                .expect("GATE broken: the moved child has a Transform");
            moved.translation.z += if tick == OFF_TICK { 0.1 } else { -0.1 };
        }
        _ => {}
    }
}

/// Records refusals as probes `(step, 0, "detach_failed", [native])` (1 for a refused body
/// creation), every tick that published geometry as `(step, 0, "published", [count])` and, at the
/// last tick, `(step, 0, "inline_diag", [inline, late, stale])`.
fn probe(
    mut failed: MessageReader<DetachFailed>,
    diagnostics: Res<JoltDiagnostics>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
    mut published: Local<u64>,
) {
    let step = step.get();
    for refusal in failed.read() {
        let native = u64::from(matches!(refusal.error, DetachError::Native(_)));
        recording.probe(step, 0, "detach_failed", vec![native]);
    }
    let rebuilds = diagnostics.compound_rebuilds();
    if rebuilds > *published {
        recording.probe(step, 0, "published", vec![rebuilds - *published]);
        *published = rebuilds;
    }
    if step == Scene::InlineCompounds.ticks() {
        recording.probe(
            step,
            0,
            "inline_diag",
            vec![
                diagnostics.inline_compound_builds(),
                diagnostics.late_compound_builds(),
                diagnostics.stale_compound_builds(),
            ],
        );
    }
}

pub fn latency() -> NonZeroU32 {
    NonZeroU32::new(LATENCY).expect("a non-zero latency")
}

pub fn expected(step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND];
    if step >= 1 {
        labels.extend([MARKED, RIDER]);
    }
    if step > u64::from(LATENCY) {
        labels.push(LATENT);
    }
    if (1..SWAP_TICK).contains(&step) {
        labels.extend([BLOCK_SAME, BLOCK_RESPAWNED, BLOCK_LATENT]);
    }
    if (1..FAIL_TICK).contains(&step) {
        labels.push(BLOCK_FAILING);
    }
    if step >= BATCH_TICK {
        labels.extend([DETACHED, ISLAND]);
    }
    labels
}

/// Witnesses over one substeps group: one refusal, the native creation of the zero-mass child
/// in the tick of its command; the publications at their ticks (inline ones in the tick of the
/// edit); six inline builds, none stale, and every latent build inline in the parked rows.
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
        if refusals != [(FAIL_TICK, vec![1])] {
            return Err(format!("{name}: refusals {refusals:?}"));
        }
        let published: Vec<(u64, u64)> = report
            .meta
            .probes
            .iter()
            .filter(|p| p.kind == "published")
            .map(|p| (p.step, p.bits.first().copied().unwrap_or(0)))
            .collect();
        if published != PUBLICATIONS {
            return Err(format!("{name}: publications {published:?}"));
        }
        let diag = report
            .meta
            .probe(Scene::InlineCompounds.ticks(), 0, "inline_diag")?;
        let [inline, late, stale] = diag[..] else {
            return Err(format!("{name}: inline diagnostics {diag:?}"));
        };
        if inline != INLINE || stale != 0 {
            return Err(format!("{name}: {inline} inline builds, {stale} stale"));
        }
        if request.chunk == 7 && late != LATENT_BUILDS {
            return Err(format!(
                "{name}: parked pool, {late} of {LATENT_BUILDS} latent builds inline"
            ));
        }
        if late > LATENT_BUILDS {
            return Err(format!("{name}: {late} late builds"));
        }
    }
    Ok(())
}
