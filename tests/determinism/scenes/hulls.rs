//! `hulls`: convex hull colliders. Four sources of 8, 14, 24 and 32 points are made once and
//! shared by clones: five dynamic leaf bodies from the first two (unscaled, non-uniform, mirrored
//! and turned) and a static compound of three hull children (two of the 32-point source, one
//! scaled and one mirrored, and one of the 14-point source) are spawned at install time; the
//! 24-point source arrives at tick 20 (fresh in the world: it waits the latency), a clone of the
//! first source at tick 25 and of the 32-point source at tick 50 (both ready: created at once);
//! the scaled hull child detaches at tick 40. Hulls and builds have a latency of 2 steps.
//!
//! Readiness is controlled as in `compounds`: in chunk-7 rows every `AsyncComputeTaskPool` thread
//! is parked before the first tick, so every hull cook and every build runs inline at its
//! eligibility; chunk-1 rows leave the pool free. At install the child records the
//! `save_binary_state` bytes of each source cooked through oxijolt (on the async pool in chunk-1
//! rows, on the main thread in parked rows) and of the same cloud with its farthest point moved
//! by one ulp; at the last tick, the native mass and the `Transform` scale of every hull body and
//! the hull diagnostics.

use std::num::NonZeroU32;

use bevy::prelude::*;
use bevy::tasks::{AsyncComputeTaskPool, block_on};
use oxijolt::Shape;
use oxijolt_bevy::{
    AngularVelocity, Collider, DetachCollider, JoltDiagnostics, JoltEntities, JoltWorld,
    PhysicsStep, PhysicsSystems, RigidBody,
};

use super::compounds::park_async_pool;
use super::{GROUND, spawn_ground};
use crate::determinism::record::{Label, Recording, ScenePost, body_by_label, vec_bits};
use crate::determinism::{Report, Request, Scene};

/// Hull and build latency of the scene, steps.
pub const LATENCY: u32 = 2;

/// Point counts of the four sources.
const POINTS: [usize; 4] = [8, 14, 24, 32];
const A: usize = 0;
const B: usize = 1;
const C: usize = 2;
const D: usize = 3;

/// The static compound and its hull children.
const ROOT: u32 = 710;
const DETACHED: u32 = 711;
const DETACH_TICK: u64 = 40;
/// Late arrivals: the fresh source at `FRESH_TICK`, ready clones at `CLONE_TICK` and
/// `BUILT_CLONE_TICK`.
const FRESH_TICK: u64 = 20;
const CLONE_TICK: u64 = 25;
const BUILT_CLONE_TICK: u64 = 50;

/// Every dynamic hull body: `(label, source, scale, spawn tick)`, tick 0 for install time; the
/// detached child is listed with its command tick.
const BODIES: [(u32, usize, [f32; 3], u64); 10] = [
    (700, A, [1.0, 1.0, 1.0], 0),
    (701, A, [2.0, 0.5, 1.5], 0),
    (702, A, [-1.2, 0.8, 1.0], 0),
    (703, B, [0.7, 1.3, 0.9], 0),
    (704, B, [1.0, 1.0, 1.0], 0),
    (720, C, [1.0, 1.0, 1.0], FRESH_TICK),
    (721, C, [1.4, 0.6, 1.0], FRESH_TICK),
    (722, A, [0.6, 1.1, 0.8], CLONE_TICK),
    (723, D, [1.0, 0.9, 1.1], BUILT_CLONE_TICK),
    (DETACHED, D, [1.5, 0.7, 1.2], DETACH_TICK),
];

/// Hull sources a world waits for: all four.
const SOURCES: u64 = 4;
/// Hull cooks that run inline in a parked row: the first source and the fresh one; the 14-point
/// source is cooked by the compound build, which is admitted before the leaf admission.
const PARKED_LATE_HULLS: u64 = 2;
/// Builds applied in a run: the compound's creation and the detach.
const BUILDS: u64 = 2;

/// The shared hull values of the run, made once at install.
#[derive(Resource)]
struct Library([Collider; 4]);

pub fn latency() -> NonZeroU32 {
    NonZeroU32::new(LATENCY).expect("a non-zero latency")
}

/// Ticks from a request to its body: a hull that is fresh in the world, or a build, waits
/// `LATENCY` steps (see `compounds::committed`).
const fn committed(tick: u64) -> u64 {
    tick + LATENCY as u64
}

/// The step after which the body of a `BODIES` row exists.
fn appears(label: u32, tick: u64) -> u64 {
    match (label, tick) {
        (_, 0) => committed(1),
        (_, FRESH_TICK) | (DETACHED, _) => committed(tick),
        _ => tick,
    }
}

/// A deterministic irregular cloud of `POINTS[source]` points in `[-1, 1]^3`, every coordinate a
/// multiple of 1/1000.
fn points(source: usize) -> Vec<Vec3> {
    let mut state = 0x9e37_79b9_u32.wrapping_mul(source as u32 + 1);
    let mut next = || {
        state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        ((state >> 8) % 2001) as f32 / 1000.0 - 1.0
    };
    (0..POINTS[source])
        .map(|_| Vec3::new(next(), next(), next()))
        .collect()
}

/// `points` with the x of its farthest point from the origin (a hull vertex) moved by one ulp.
fn perturbed(source: usize) -> Vec<Vec3> {
    let mut cloud = points(source);
    let farthest = (0..cloud.len())
        .max_by(|&i, &j| {
            cloud[i]
                .length_squared()
                .total_cmp(&cloud[j].length_squared())
        })
        .expect("a cloud");
    cloud[farthest].x = f32::from_bits(cloud[farthest].x.to_bits() + 1);
    cloud
}

fn native(cloud: &[Vec3]) -> Shape {
    let cloud: Vec<oxijolt::Vec3> = cloud.iter().map(|&p| p.into()).collect();
    Shape::new_convex_hull(&cloud).expect("GATE broken: a scene cloud does not cook")
}

/// FNV-1a 64 of `bytes`.
fn fnv(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |hash, &b| {
        (hash ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

/// `[bytes hash, perturbed bytes hash]` of `source`, cooked by oxijolt.
fn byte_probe(source: usize) -> Vec<u64> {
    [points(source), perturbed(source)]
        .iter()
        .map(|cloud| {
            let bytes = native(cloud)
                .save_binary_state()
                .expect("GATE broken: a hull without binary state");
            fnv(&bytes)
        })
        .collect()
}

/// The native mass of `source`'s hull at `scale`, computed without the plugin.
fn reference_mass(source: usize, scale: [f32; 3]) -> f32 {
    let hull = native(&points(source));
    let scale = Vec3::from_array(scale);
    if scale == Vec3::ONE {
        return hull.mass_properties().mass;
    }
    Shape::new_scaled(&hull, scale.into())
        .expect("GATE broken: a scene scale is refused")
        .mass_properties()
        .mass
}

fn hull_body(library: &Library, label: u32, at: Vec3) -> impl Bundle {
    let &(_, source, scale, _) = BODIES
        .iter()
        .find(|row| row.0 == label)
        .expect("GATE broken: an unknown hull body");
    let turn = Quat::from_euler(EulerRot::XYZ, 0.1 * label as f32, 0.3, -0.2);
    (
        RigidBody::Dynamic,
        library.0[source].clone(),
        Transform::from_translation(at)
            .with_rotation(turn)
            .with_scale(Vec3::from_array(scale)),
        Label(label),
    )
}

pub fn install(app: &mut App, request: &Request) {
    let parked = request.chunk == 7;
    let probes: Vec<Vec<u64>> = if parked {
        (0..4).map(byte_probe).collect()
    } else {
        let pool = AsyncComputeTaskPool::get();
        let tasks: Vec<_> = (0..4)
            .rev()
            .map(|source| pool.spawn(async move { byte_probe(source) }))
            .collect();
        let mut probes: Vec<Vec<u64>> = tasks.into_iter().map(block_on).collect();
        probes.reverse();
        probes
    };
    let mut recording = app.world_mut().resource_mut::<Recording>();
    for (source, bits) in (0u32..).zip(probes) {
        recording.probe(0, source, "hull_bytes", bits);
    }

    let library =
        Library([A, B, C, D].map(|s| Collider::convex_hull(points(s)).expect("valid scene hull")));
    let world = app.world_mut();
    spawn_ground(world);
    for (i, label) in (0u32..).zip(700..705) {
        let mut body = world.spawn(hull_body(
            &library,
            label,
            Vec3::new(-6.0 + 3.0 * i as f32, 3.0, -4.0),
        ));
        if label == 704 {
            body.insert(AngularVelocity(Vec3::new(0.0, 2.0, 1.0)));
        }
    }
    let root = world
        .spawn((
            RigidBody::Static,
            Transform::from_xyz(0.0, 0.0, 4.0),
            Label(ROOT),
        ))
        .id();
    let children = [
        (DETACHED, D, Vec3::new(1.5, 0.7, 1.2), -3.0),
        (712, B, Vec3::ONE, 0.0),
        (713, D, Vec3::new(-1.0, 1.0, 1.0), 3.0),
    ];
    for (label, source, scale, x) in children {
        world.spawn((
            library.0[source].clone(),
            Transform::from_xyz(x, 2.0, 0.0).with_scale(scale),
            ChildOf(root),
            Label(label),
        ));
    }
    world.insert_resource(library);
    app.add_systems(FixedUpdate, script).add_systems(
        FixedPostUpdate,
        probe.after(PhysicsSystems::Events).in_set(ScenePost),
    );
    if parked {
        park_async_pool();
    }
}

fn script(
    mut commands: Commands,
    labelled: Query<(Entity, &Label)>,
    library: Res<Library>,
    step: Res<PhysicsStep>,
) {
    let tick = step.get() + 1;
    match tick {
        FRESH_TICK => {
            commands.spawn(hull_body(&library, 720, Vec3::new(-4.0, 4.0, 0.0)));
            commands.spawn(hull_body(&library, 721, Vec3::new(4.0, 4.0, 0.0)));
        }
        CLONE_TICK => {
            commands.spawn(hull_body(&library, 722, Vec3::new(0.0, 5.0, 0.0)));
        }
        DETACH_TICK => {
            let child = labelled
                .iter()
                .find(|(_, l)| l.0 == DETACHED)
                .map(|(entity, _)| entity)
                .expect("GATE broken: no detached child");
            commands.entity(child).queue(DetachCollider {
                motion: RigidBody::Dynamic,
            });
        }
        BUILT_CLONE_TICK => {
            commands.spawn(hull_body(&library, 723, Vec3::new(0.0, 7.0, -4.0)));
        }
        _ => {}
    }
}

/// At the last tick: `(step, label, "hull_mass", [mass bits])` (`u64::MAX` without a body or a
/// mass) and `(step, label, "hull_scale", scale bits)` (empty without a `Transform`) for every
/// dynamic hull body, and `(step, 0, "hull_diag", [hull cooks, late hull cooks, rebuilds, stale
/// builds, late builds])`.
fn probe(
    labelled: Query<(Entity, &Label)>,
    transforms: Query<&Transform>,
    bodies: JoltEntities,
    world: Res<JoltWorld>,
    diagnostics: Res<JoltDiagnostics>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let step = step.get();
    if step != Scene::Hulls.ticks() {
        return;
    }
    for (label, ..) in BODIES {
        let mass = body_by_label(&labelled, &bodies, label)
            .and_then(|id| world.body(id).ok().and_then(|body| body.mass()))
            .map_or(u64::MAX, |mass| u64::from(mass.to_bits()));
        recording.probe(step, label, "hull_mass", vec![mass]);
        let scale = labelled
            .iter()
            .find(|(_, l)| l.0 == label)
            .and_then(|(entity, _)| transforms.get(entity).ok())
            .map_or_else(Vec::new, |t| vec_bits(t.scale.to_array()));
        recording.probe(step, label, "hull_scale", scale);
    }
    recording.probe(
        step,
        0,
        "hull_diag",
        vec![
            diagnostics.hull_cooks(),
            diagnostics.late_hull_cooks(),
            diagnostics.compound_rebuilds(),
            diagnostics.stale_compound_builds(),
            diagnostics.late_compound_builds(),
        ],
    );
}

pub fn expected(step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND];
    if step >= committed(1) {
        labels.push(ROOT);
    }
    for (label, _, _, tick) in BODIES {
        if step >= appears(label, tick) {
            labels.push(label);
        }
    }
    labels
}

/// Witnesses over one substeps group: every source's bytes equal the reference row's, and the
/// one-ulp move of its farthest point changes them; every hull body's native mass equals the mass
/// of its source's hull at its scale built without the plugin (relative 1e-5), its `Transform`
/// keeps that scale (the detached child its child scale), and the scales change the mass; four sources waited for, two of them cooked inline in the parked rows and the
/// two builds inline there, none stale.
pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    let reference = &rows[0].1;
    let last = Scene::Hulls.ticks();
    for (request, report) in rows {
        let name = request.encode();
        for source in 0..4u32 {
            let bits = report.meta.probe(0, source, "hull_bytes")?;
            let [bytes, moved] = bits[..] else {
                return Err(format!("{name}: hull bytes {bits:?}"));
            };
            if bytes == moved {
                return Err(format!(
                    "{name}: a one-ulp move keeps the bytes of source {source}"
                ));
            }
            if bits != reference.meta.probe(0, source, "hull_bytes")? {
                return Err(format!("{name}: source {source} cooked to other bytes"));
            }
        }
        for (label, source, scale, _) in BODIES {
            let bits = report.meta.probe(last, label, "hull_mass")?;
            let got = u32::try_from(bits[0])
                .map(f32::from_bits)
                .unwrap_or(f32::NAN);
            let want = reference_mass(source, scale);
            if got.is_nan() || (got - want).abs() > 1e-5 * want {
                return Err(format!("{name}: body {label} mass {got}, native {want}"));
            }
            if report.meta.probe(last, label, "hull_scale")? != vec_bits(scale) {
                return Err(format!("{name}: body {label} lost its scale {scale:?}"));
            }
        }
        let diag = report.meta.probe(last, 0, "hull_diag")?;
        let [cooks, late_hulls, rebuilds, stale, late_builds] = diag[..] else {
            return Err(format!("{name}: hull diagnostics {diag:?}"));
        };
        if cooks != SOURCES || rebuilds != BUILDS - 1 || stale != 0 {
            return Err(format!(
                "{name}: {cooks} hull cooks, {rebuilds} rebuilds, {stale} stale"
            ));
        }
        let parked = request.chunk == 7;
        if parked && (late_hulls, late_builds) != (PARKED_LATE_HULLS, BUILDS) {
            return Err(format!(
                "{name}: parked pool, {late_hulls} hulls and {late_builds} builds inline"
            ));
        }
        if late_hulls > PARKED_LATE_HULLS || late_builds > BUILDS {
            return Err(format!(
                "{name}: {late_hulls} late hulls, {late_builds} late builds"
            ));
        }
    }
    let unscaled = reference_mass(A, [1.0; 3]);
    let stretched = reference_mass(A, [2.0, 0.5, 1.5]);
    if stretched < 1.4 * unscaled {
        return Err(format!(
            "the scale does not change the mass enough ({stretched} vs {unscaled})"
        ));
    }
    Ok(())
}
