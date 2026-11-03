//! `moving_compounds`: detaches from moving parents. A thrown, spinning dynamic compound with a
//! parent `Mass` gives away an island of two and two colliders as one batch at tick 20, mid-air;
//! a kinematic compound driven along a `Transform` path (translation and turn per tick) gives one
//! collider away at tick 30; a resting dynamic compound of a large cube, a speck and a smaller
//! cube detaches both cubes as one batch at tick 40: the final remainder (the speck alone) is
//! refused, so the batch goes through the per-output fallback, the large cube commits and the
//! smaller one fails with `RemainderRefused`. Everything is spawned at install time; builds have
//! a latency of 2 steps.

use std::num::NonZeroU32;

use bevy::prelude::*;
use oxijolt_bevy::{
    AngularVelocity, Collider, DetachCollider, DetachError, DetachFailed, DetachIsland,
    JoltDiagnostics, JoltEntities, JoltWorld, LinearVelocity, Mass, PhysicsStep, PhysicsSystems,
    RigidBody,
};

use super::{GROUND, spawn_ground};
use crate::determinism::record::{Label, Recording, ScenePost, body_by_label, vec_bits};
use crate::determinism::{Report, Request, Scene};

/// Build latency of the scene, steps.
pub const LATENCY: u32 = 2;

/// The spinning dynamic parent, its `Mass` (kg), and its children `SPIN_CHILD + i`.
const SPIN: u32 = 600;
const SPIN_MASS: f32 = 1500.0;
const SPIN_CHILD: u32 = 610;
/// The destination of the spinning parent's island.
const SPIN_ISLAND: u32 = 620;
/// The kinematic parent and its children `KINEMATIC_CHILD + i`.
const KINEMATIC: u32 = 700;
const KINEMATIC_CHILD: u32 = 710;
/// The resting parent of the fallback batch and its children: the large cube, the speck (811)
/// and the smaller cube.
const RESTING: u32 = 800;
const LARGE: u32 = 810;
const SMALLER: u32 = 812;

/// The spinning parent's batch: an island of children 1 and 2, then children 3 and 4.
const BATCH_TICK: u64 = 20;
const BATCH_ISLAND: [u32; 2] = [SPIN_CHILD + 1, SPIN_CHILD + 2];
const BATCH_DETACHED: [u32; 2] = [SPIN_CHILD + 3, SPIN_CHILD + 4];
const KINEMATIC_TICK: u64 = 30;
const KINEMATIC_DETACHED: u32 = KINEMATIC_CHILD + 1;
const FALLBACK_TICK: u64 = 40;

/// The kinematic parent's path step per tick: translation along x (m) and turn about y (rad).
const PATH_STEP: f32 = 0.05;
const TURN_STEP: f32 = 0.03;

/// A piece of a moving parent leaves faster than this (m/s); gravity alone gives one step
/// about 0.15 m/s. The large cube of the resting parent is not held to it.
const PIECE_SPEED: f32 = 1.0;

/// The `detach_failed` code of a `RemainderRefused`; other refusals record `u64::MAX`.
const REMAINDER_REFUSED: u64 = 2;

/// Ticks from a command to its committed detach (see `compounds::committed`).
const fn committed(tick: u64) -> u64 {
    tick + LATENCY as u64
}

pub fn latency() -> NonZeroU32 {
    NonZeroU32::new(LATENCY).expect("a non-zero latency")
}

fn cube(half: f32) -> Collider {
    Collider::cuboid(Vec3::splat(half)).expect("valid cube")
}

/// The kinematic parent's target pose after `tick`.
fn kinematic_pose(tick: u64) -> Transform {
    Transform::from_xyz(6.0 + PATH_STEP * tick as f32, 2.0, 0.0)
        .with_rotation(Quat::from_rotation_y(TURN_STEP * tick as f32))
}

/// Spawns a root and its cube children `(half, local position)` labelled `first + i`.
fn compound(world: &mut World, root: impl Bundle, first: u32, cubes: &[(f32, Vec3)]) -> Entity {
    let root = world.spawn(root).id();
    for (i, &(half, at)) in (0u32..).zip(cubes) {
        world.spawn((
            cube(half),
            Transform::from_translation(at),
            ChildOf(root),
            Label(first + i),
        ));
    }
    root
}

pub fn install(app: &mut App) {
    let world = app.world_mut();
    spawn_ground(world);
    let spin = Transform::from_xyz(0.0, 20.0, 0.0).with_rotation(Quat::from_euler(
        EulerRot::XYZ,
        0.3,
        0.7,
        -0.2,
    ));
    compound(
        world,
        (
            RigidBody::Dynamic,
            spin,
            LinearVelocity(Vec3::new(1.0, 3.0, 0.0)),
            AngularVelocity(Vec3::new(0.0, 1.5, 3.0)),
            Mass(SPIN_MASS),
            Label(SPIN),
        ),
        SPIN_CHILD,
        &[
            (0.5, Vec3::new(-1.5, 0.0, 0.0)),
            (0.3, Vec3::new(0.0, 1.2, 0.0)),
            (0.3, Vec3::new(0.0, 1.9, 0.0)),
            (0.35, Vec3::new(1.4, 0.0, 0.4)),
            (0.25, Vec3::new(0.0, -1.1, 1.0)),
            (0.4, Vec3::new(0.3, 0.0, -1.2)),
        ],
    );
    world.spawn(Label(SPIN_ISLAND));
    compound(
        world,
        (RigidBody::Kinematic, kinematic_pose(0), Label(KINEMATIC)),
        KINEMATIC_CHILD,
        &[
            (0.4, Vec3::new(0.0, 0.0, 0.0)),
            (0.3, Vec3::new(1.5, 0.0, 0.5)),
            (0.3, Vec3::new(-1.2, 0.3, 0.0)),
        ],
    );
    compound(
        world,
        (
            RigidBody::Dynamic,
            Transform::from_xyz(-6.0, 0.5, 0.0),
            Label(RESTING),
        ),
        LARGE,
        &[
            (0.5, Vec3::new(-1.0, 0.0, 0.0)),
            (0.004, Vec3::new(0.0, 0.8, 0.0)),
            (0.35, Vec3::new(1.2, 0.0, 0.0)),
        ],
    );
    app.add_systems(FixedUpdate, script).add_systems(
        FixedPostUpdate,
        probe.after(PhysicsSystems::Events).in_set(ScenePost),
    );
}

fn entity_of(labelled: &Query<(Entity, &Label)>, label: u32) -> Entity {
    labelled
        .iter()
        .find(|(_, l)| l.0 == label)
        .map(|(entity, _)| entity)
        .unwrap_or_else(|| panic!("GATE broken: no entity labelled {label}"))
}

fn detach_collider(commands: &mut Commands, labelled: &Query<(Entity, &Label)>, label: u32) {
    commands
        .entity(entity_of(labelled, label))
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
}

fn script(
    mut commands: Commands,
    labelled: Query<(Entity, &Label)>,
    mut transforms: Query<&mut Transform>,
    step: Res<PhysicsStep>,
) {
    let tick = step.get() + 1;
    *transforms
        .get_mut(entity_of(&labelled, KINEMATIC))
        .expect("GATE broken: the kinematic parent has a Transform") = kinematic_pose(tick);
    match tick {
        BATCH_TICK => {
            let children = BATCH_ISLAND
                .map(|label| entity_of(&labelled, label))
                .to_vec();
            commands
                .entity(entity_of(&labelled, SPIN_ISLAND))
                .queue(DetachIsland {
                    children,
                    motion: RigidBody::Dynamic,
                });
            for label in BATCH_DETACHED {
                detach_collider(&mut commands, &labelled, label);
            }
        }
        KINEMATIC_TICK => detach_collider(&mut commands, &labelled, KINEMATIC_DETACHED),
        FALLBACK_TICK => {
            for label in [LARGE, SMALLER] {
                detach_collider(&mut commands, &labelled, label);
            }
        }
        _ => {}
    }
}

/// Records refusals as `(step, 0, "detach_failed", [code])`; the native linear velocity of each
/// piece at its commit step as `(step, label, "piece_velocity", bits)`; and at the last tick the
/// spinning parent's `Mass` bits and the fallback counters as `(step, 0, "moving_diag",
/// [mass bits, fallback commits, fallback outputs])`.
#[allow(
    clippy::too_many_arguments,
    reason = "a Bevy system: each parameter is one system param"
)]
fn probe(
    mut failed: MessageReader<DetachFailed>,
    labelled: Query<(Entity, &Label)>,
    masses: Query<&Mass>,
    bodies: JoltEntities,
    world: Res<JoltWorld>,
    diagnostics: Res<JoltDiagnostics>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let step = step.get();
    for refusal in failed.read() {
        let code = match &refusal.error {
            DetachError::RemainderRefused(_) => REMAINDER_REFUSED,
            _ => u64::MAX,
        };
        recording.probe(step, 0, "detach_failed", vec![code]);
    }
    for (tick, label) in pieces() {
        if step != committed(tick) {
            continue;
        }
        let velocity = body_by_label(&labelled, &bodies, label)
            .and_then(|id| world.body(id).ok().map(|body| body.linear_velocity()));
        if let Some(v) = velocity {
            recording.probe(step, label, "piece_velocity", vec_bits([v.x, v.y, v.z]));
        }
    }
    if step == Scene::MovingCompounds.ticks() {
        let mass = masses
            .get(entity_of(&labelled, SPIN))
            .map_or(u64::MAX, |m| u64::from(m.0.to_bits()));
        recording.probe(
            step,
            0,
            "moving_diag",
            vec![
                mass,
                diagnostics.detach_fallback_commits(),
                diagnostics.detach_fallback_outputs(),
            ],
        );
    }
}

/// Every committed piece and the tick of its command.
fn pieces() -> [(u64, u32); 5] {
    [
        (BATCH_TICK, SPIN_ISLAND),
        (BATCH_TICK, BATCH_DETACHED[0]),
        (BATCH_TICK, BATCH_DETACHED[1]),
        (KINEMATIC_TICK, KINEMATIC_DETACHED),
        (FALLBACK_TICK, LARGE),
    ]
}

pub fn expected(step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND];
    if step > LATENCY as u64 {
        labels.extend([SPIN, KINEMATIC, RESTING]);
    }
    for (tick, label) in pieces() {
        if step >= committed(tick) {
            labels.push(label);
        }
    }
    labels
}

/// Witnesses over one substeps group: exactly one refusal, the smaller cube's `RemainderRefused`
/// at the fallback batch's commit step; every piece of a moving parent leaves faster than
/// `PIECE_SPEED` at its commit step; the spinning parent's `Mass` was rewritten to a share below `SPIN_MASS`; one
/// fallback commit that examined two outputs.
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
        if refusals != [(committed(FALLBACK_TICK), vec![REMAINDER_REFUSED])] {
            return Err(format!("{name}: refusals {refusals:?}"));
        }
        for (tick, label) in pieces().into_iter().filter(|&(_, label)| label != LARGE) {
            let bits = report
                .meta
                .probe(committed(tick), label, "piece_velocity")?;
            let v: Vec<f32> = bits.iter().map(|&b| f32::from_bits(b as u32)).collect();
            let speed = v.iter().map(|c| c * c).sum::<f32>().sqrt();
            if speed.is_nan() || speed <= PIECE_SPEED {
                return Err(format!("{name}: piece {label} leaves at {speed} m/s"));
            }
        }
        let diag = report
            .meta
            .probe(Scene::MovingCompounds.ticks(), 0, "moving_diag")?;
        let [mass, commits, outputs] = diag[..] else {
            return Err(format!("{name}: moving diagnostics {diag:?}"));
        };
        let mass = u32::try_from(mass).map(f32::from_bits).unwrap_or(f32::NAN);
        if mass.is_nan() || mass <= 0.0 || mass >= SPIN_MASS {
            return Err(format!("{name}: the spinning parent's Mass is {mass}"));
        }
        if (commits, outputs) != (1, 2) {
            return Err(format!(
                "{name}: {commits} fallback commits, {outputs} fallback outputs"
            ));
        }
    }
    Ok(())
}
