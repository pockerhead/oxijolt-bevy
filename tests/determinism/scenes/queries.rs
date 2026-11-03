//! `queries`: `SpatialQuery` probes at fixed analytic origins, in `FixedUpdate` before `Prepare`
//! and after `SyncFromPhysics`, over a static compound wall (a box, a hull, a scaled box and a box
//! child), a scaled box leaf, a hull leaf, a box that is despawned at tick 40 and a dynamic stack
//! of three boxes. The wall's last child is despawned at tick 50 (the geometry keeps it until the
//! rebuild lands) and its first child detaches into a static body at tick 60. Builds have a
//! latency of 3 steps.
//!
//! Probes: the first hit of a ray from the +X end of the wall line, every hit of a ray along that
//! line, an overlap of a slab over the wall, a layer-filtered ray through the stack (moving layer
//! only), an exclusion-filtered first hit on the stack (its top box excluded), a sphere cast onto
//! open ground (one target over its whole sweep: no seam, edge or competing body) and a sphere
//! cast onto two coincident static boxes, an exact tie that goes to the lower body.

use std::num::NonZeroU32;

use bevy::ecs::schedule::ApplyDeferred;
use bevy::prelude::*;
use oxijolt::{ObjectLayer, QueryFilter, RVec3, RayCast, ShapeCast};
use oxijolt_bevy::{
    Collider, DetachCollider, JoltWorld, PhysicsStep, PhysicsSystems, RigidBody, SpatialQuery,
    SpatialQueryFilter,
};

use super::{GROUND, spawn_ground};
use crate::determinism::queries::{
    OVERLAP_NUMBERS, Observed, ObservedHit, POST, PRE, QuerySamples, RAY_NUMBERS, SHAPE_NUMBERS,
};
use crate::determinism::record::{Label, Recording, ScenePost};
use crate::determinism::{Report, Request, Scene};

/// Build latency of the scene, steps.
pub const LATENCY: u32 = 3;

const WALL: u32 = 800;
/// The wall's children along +X: a box, a hull, a box scaled (1, 2, 1) and a box.
const BOX_CHILD: u32 = 801;
const HULL_CHILD: u32 = 802;
const SCALED_CHILD: u32 = 803;
const DOOMED_CHILD: u32 = 804;
const SCALED_LEAF: u32 = 810;
const HULL_LEAF: u32 = 811;
const STACK: [u32; 3] = [820, 821, 822];
const DOOMED_BODY: u32 = 830;
/// Two coincident static boxes, spawned in this order.
const TIED: [u32; 2] = [840, 841];

const BODY_DESPAWN_TICK: u64 = 40;
const CHILD_DESPAWN_TICK: u64 = 50;
const DETACH_TICK: u64 = 60;
/// The tick whose pre-`Prepare` probes also record the native hits of the tied cast.
const TIE_WITNESS_TICK: u64 = 10;

/// The wall line: y = 1, z = 5.
const LINE_Y: f32 = 1.0;
const LINE_Z: f32 = 5.0;
/// Where the doomed body stands on the wall line.
const DOOMED_X: f32 = 12.0;
/// The stack's column.
const STACK_X: f32 = -6.0;
/// Where the tied boxes stand, and the start of the tied cast above them.
const TIED_AT: Vec3 = Vec3::new(20.0, 0.5, 10.0);
const TIED_CAST_FROM: Vec3 = Vec3::new(20.0, 4.0, 10.0);
const TIED_RADIUS: f32 = 0.3;

/// Probe ids, in the order each phase runs them, and their hit kinds.
pub const PROBES: [usize; 7] = [
    RAY_NUMBERS,
    RAY_NUMBERS,
    OVERLAP_NUMBERS,
    RAY_NUMBERS,
    RAY_NUMBERS,
    SHAPE_NUMBERS,
    SHAPE_NUMBERS,
];
const ALL_RAYS: u8 = 1;
const OVERLAP: u8 = 2;
const SPHERE_CAST: u8 = 5;
const TIED_CAST: u8 = 6;

/// Ticks from a command to its committed build (as in `compounds`).
const fn committed(tick: u64) -> u64 {
    tick + LATENCY as u64
}

pub fn latency() -> NonZeroU32 {
    NonZeroU32::new(LATENCY).expect("a non-zero latency")
}

fn cube(half: f32) -> Collider {
    Collider::cuboid(Vec3::splat(half)).expect("valid cube")
}

/// A hull of the 8 corners of a box of half extents (0.4, 0.5, 0.3).
fn hull() -> Collider {
    let mut points = Vec::new();
    for x in [-0.4, 0.4] {
        for y in [-0.5, 0.5] {
            for z in [-0.3, 0.3] {
                points.push(Vec3::new(x, y, z));
            }
        }
    }
    Collider::convex_hull(points).expect("the cheap checks pass")
}

pub fn install(app: &mut App) {
    let world = app.world_mut();
    spawn_ground(world);
    let wall = world
        .spawn((
            RigidBody::Static,
            Transform::from_xyz(0.0, 0.0, LINE_Z),
            Label(WALL),
        ))
        .id();
    let children = [
        (BOX_CHILD, cube(0.5), -3.0, Vec3::ONE),
        (HULL_CHILD, hull(), -1.0, Vec3::ONE),
        (SCALED_CHILD, cube(0.5), 1.0, Vec3::new(1.0, 2.0, 1.0)),
        (DOOMED_CHILD, cube(0.5), 3.0, Vec3::ONE),
    ];
    for (label, collider, x, scale) in children {
        world.spawn((
            collider,
            Transform::from_xyz(x, LINE_Y, 0.0).with_scale(scale),
            ChildOf(wall),
            Label(label),
        ));
    }
    world.spawn((
        RigidBody::Static,
        cube(0.5),
        Transform::from_xyz(6.0, LINE_Y, LINE_Z).with_scale(Vec3::new(2.0, 1.0, 1.0)),
        Label(SCALED_LEAF),
    ));
    world.spawn((
        RigidBody::Static,
        hull(),
        Transform::from_xyz(9.0, LINE_Y, LINE_Z),
        Label(HULL_LEAF),
    ));
    world.spawn((
        RigidBody::Static,
        cube(0.5),
        Transform::from_xyz(DOOMED_X, LINE_Y, LINE_Z),
        Label(DOOMED_BODY),
    ));
    for label in TIED {
        world.spawn((
            RigidBody::Static,
            cube(0.5),
            Transform::from_translation(TIED_AT),
            Label(label),
        ));
    }
    for (i, label) in STACK.into_iter().enumerate() {
        world.spawn((
            RigidBody::Dynamic,
            cube(0.5),
            Transform::from_xyz(STACK_X, 0.5 + i as f32, 0.0),
            Label(label),
        ));
    }
    app.init_resource::<QuerySamples>()
        .add_systems(FixedUpdate, (script, ApplyDeferred, probe_pre).chain())
        .add_systems(
            FixedPostUpdate,
            probe_post
                .after(PhysicsSystems::SyncFromPhysics)
                .in_set(ScenePost),
        );
}

fn entity_of(labelled: &Query<(Entity, &Label)>, label: u32) -> Entity {
    labelled
        .iter()
        .find(|(_, l)| l.0 == label)
        .map(|(entity, _)| entity)
        .unwrap_or_else(|| panic!("GATE broken: no entity labelled {label}"))
}

fn script(mut commands: Commands, labelled: Query<(Entity, &Label)>, step: Res<PhysicsStep>) {
    match step.get() + 1 {
        BODY_DESPAWN_TICK => commands.entity(entity_of(&labelled, DOOMED_BODY)).despawn(),
        CHILD_DESPAWN_TICK => commands
            .entity(entity_of(&labelled, DOOMED_CHILD))
            .despawn(),
        DETACH_TICK => {
            commands
                .entity(entity_of(&labelled, BOX_CHILD))
                .queue(DetachCollider {
                    motion: RigidBody::Static,
                });
        }
        _ => {}
    }
}

/// Runs every probe once, in probe order.
fn observe(
    query: &SpatialQuery,
    labelled: &Query<(Entity, &Label)>,
    phase: u8,
    samples: &mut QuerySamples,
) {
    let line = |x: f32| Vec3::new(x, LINE_Y, LINE_Z);
    let rays = |result: Result<Vec<oxijolt_bevy::RayHit>, _>| match result {
        Ok(hits) => Observed::Hits(hits.iter().map(ObservedHit::ray).collect()),
        Err(error) => Observed::Error(error),
    };
    let first = |result: Result<Option<oxijolt_bevy::RayHit>, _>| {
        rays(result.map(|hit| hit.into_iter().collect()))
    };
    let all = SpatialQueryFilter::new();
    let moving = [ObjectLayer::MOVING];
    let top = [entity_of(labelled, STACK[2])];
    let slab = Collider::cuboid(Vec3::new(4.0, 0.4, 0.4)).expect("valid slab");
    let sphere = Collider::sphere(0.3).expect("valid sphere");
    let above_stack = Vec3::new(STACK_X, 5.0, 0.0);
    let tied_sphere = Collider::sphere(TIED_RADIUS).expect("valid sphere");
    let shape = |result: Result<Option<oxijolt_bevy::ShapeHit>, _>| match result {
        Ok(hit) => Observed::Hits(hit.iter().map(ObservedHit::shape).collect()),
        Err(error) => Observed::Error(error),
    };
    let observed = [
        first(query.cast_ray(line(20.0), Dir3::NEG_X, 40.0, all)),
        rays(query.ray_hits(line(-20.0), Dir3::X, 40.0, all)),
        match query.overlaps(&slab, line(0.0), Quat::IDENTITY, all) {
            Ok(hits) => Observed::Hits(hits.iter().map(ObservedHit::overlap).collect()),
            Err(error) => Observed::Error(error),
        },
        rays(query.ray_hits(above_stack, Dir3::NEG_Y, 10.0, all.with_layers(&moving))),
        first(query.cast_ray(above_stack, Dir3::NEG_Y, 10.0, all.excluding(&top))),
        shape(query.cast_shape(
            &sphere,
            Vec3::new(20.0, 3.0, -10.0),
            Quat::IDENTITY,
            Dir3::NEG_Y,
            10.0,
            all,
        )),
        shape(query.cast_shape(
            &tied_sphere,
            TIED_CAST_FROM,
            Quat::IDENTITY,
            Dir3::NEG_Y,
            10.0,
            all,
        )),
    ];
    for (probe, observed) in (0u8..).zip(observed) {
        samples.0.push((phase, probe, observed));
    }
}

/// The pre-`Prepare` probes, after the script's commands; at the body despawn tick also the native
/// hits (no filter) on the doomed body's spot, as `(step, 0, "remnant", [hits])`, and at the tie
/// witness tick the raw body ids of the native hits (no filter) of the tied cast that share its
/// first fraction, as `(step, 0, "tied", [raw ids])`.
fn probe_pre(
    query: SpatialQuery,
    labelled: Query<(Entity, &Label)>,
    world: Res<JoltWorld>,
    step: Res<PhysicsStep>,
    mut samples: ResMut<QuerySamples>,
    mut recording: ResMut<Recording>,
) {
    observe(&query, &labelled, PRE, &mut samples);
    let tick = step.get() + 1;
    if tick == BODY_DESPAWN_TICK {
        let ray = RayCast::new(
            // From 5 m above the doomed body (x = DOOMED_X, z = LINE_Z) down to its bottom face.
            RVec3::new(12.0, 5.0, 5.0),
            oxijolt::Vec3::new(0.0, -4.5, 0.0),
        );
        let hits = world
            .cast_ray_all(&ray, &QueryFilter::new())
            .expect("GATE broken: the witness ray is valid");
        recording.probe(tick, 0, "remnant", vec![hits.len() as u64]);
    }
    if tick == TIE_WITNESS_TICK {
        let sphere = oxijolt::Shape::new_sphere(TIED_RADIUS)
            .expect("GATE broken: the witness sphere is valid");
        let cast = ShapeCast::new(
            &sphere,
            // TIED_CAST_FROM, 10 m down.
            RVec3::new(20.0, 4.0, 10.0),
            oxijolt::Quat::IDENTITY,
            oxijolt::Vec3::new(0.0, -10.0, 0.0),
        );
        let hits = world
            .cast_shape_all(&cast, &QueryFilter::new())
            .expect("GATE broken: the witness cast is valid");
        let tied = hits
            .iter()
            .filter(|hit| hit.fraction.to_bits() == hits[0].fraction.to_bits())
            .map(|hit| u64::from(hit.body.to_raw()))
            .collect();
        recording.probe(tick, 0, "tied", tied);
    }
}

fn probe_post(
    query: SpatialQuery,
    labelled: Query<(Entity, &Label)>,
    mut samples: ResMut<QuerySamples>,
) {
    observe(&query, &labelled, POST, &mut samples);
}

pub fn expected(step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND, SCALED_LEAF];
    labels.extend(STACK);
    labels.extend(TIED);
    if step >= committed(1) {
        labels.extend([WALL, HULL_LEAF]);
    }
    if step < BODY_DESPAWN_TICK {
        labels.push(DOOMED_BODY);
    }
    if step >= committed(DETACH_TICK) {
        labels.push(BOX_CHILD);
    }
    labels
}

/// Every probe of both phases, in recording order.
fn complete() -> Vec<(u8, u8)> {
    [PRE, POST]
        .into_iter()
        .flat_map(|phase| (0..PROBES.len() as u8).map(move |probe| (phase, probe)))
        .collect()
}

/// Witnesses over one substeps group, after equality: every tick holds every probe of both
/// phases exactly once and no probe fails; the despawned body's native remnant was there before `Prepare` of its
/// despawn tick while no probe named it; some multi-hit probe named at least two colliders; the
/// hull and scaled children were named; the dead child was named before its despawn and never
/// after; the detached child was named as its own body; the sphere cast hit the ground on every
/// probe once the ground is committed (all but the first tick's pre-`Prepare` probe, which sees
/// nothing); the tied cast named the first tied box on every probe once it is committed, and at
/// the tie witness tick that box's body was the lowest of at least two native hits tied at the
/// first fraction; and the two phases differ on some tick.
pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    for (request, report) in rows {
        let name = request.encode();
        let mut multi = false;
        let mut phases_differ = false;
        let mut colliders = std::collections::BTreeSet::new();
        let mut detached_own = false;
        let mut tied_body = None;
        for tick in &report.ticks {
            let probes: Vec<(u8, u8)> = tick.queries.iter().map(|q| (q.phase, q.probe)).collect();
            if probes != complete() {
                return Err(format!(
                    "GATE broken: {name}: tick {} probes {probes:?}",
                    tick.step
                ));
            }
            let (pre, post) = tick.queries.split_at(PROBES.len());
            phases_differ |= pre.iter().zip(post).any(|(a, b)| a.hits != b.hits);
            for query in &tick.queries {
                multi |= [ALL_RAYS, OVERLAP].contains(&query.probe) && query.hits.len() >= 2;
                let on_ground = matches!(
                    &query.hits[..],
                    [hit] if hit.entity == GROUND && hit.collider == GROUND
                );
                let ground_committed = tick.step > 1 || query.phase == POST;
                if query.probe == SPHERE_CAST && on_ground != ground_committed {
                    return Err(format!(
                        "{name}: the sphere cast at {} phase {} saw {:?}",
                        tick.step, query.phase, query.hits
                    ));
                }
                let on_first_tied = matches!(
                    &query.hits[..],
                    [hit] if hit.entity == TIED[0] && hit.collider == TIED[0]
                );
                if query.probe == TIED_CAST && on_first_tied != ground_committed {
                    return Err(format!(
                        "{name}: the tied cast at {} phase {} saw {:?}",
                        tick.step, query.phase, query.hits
                    ));
                }
                if query.probe == TIED_CAST && tick.step == TIE_WITNESS_TICK && query.phase == PRE {
                    tied_body = query.hits.first().map(|hit| u64::from(hit.body));
                }
                for hit in &query.hits {
                    colliders.insert(hit.collider);
                    if hit.collider == DOOMED_CHILD && tick.step >= CHILD_DESPAWN_TICK {
                        return Err(format!("{name}: the dead child named at {}", tick.step));
                    }
                    if hit.entity == DOOMED_BODY && tick.step >= BODY_DESPAWN_TICK {
                        return Err(format!("{name}: the dead body named at {}", tick.step));
                    }
                    detached_own |= hit.entity == BOX_CHILD && hit.collider == BOX_CHILD;
                }
            }
            if tick.queries.iter().any(|q| q.outcome != 0) {
                return Err(format!("{name}: a query error at {}", tick.step));
            }
        }
        let remnant = report.meta.probe(BODY_DESPAWN_TICK, 0, "remnant")?;
        if remnant != [1] {
            return Err(format!("{name}: native remnant hits {remnant:?}"));
        }
        let tied = report.meta.probe(TIE_WITNESS_TICK, 0, "tied")?;
        if tied.len() < 2 || tied_body != tied.iter().min().copied() {
            return Err(format!(
                "{name}: the tied cast named body {tied_body:?}, native tied bodies {tied:?}"
            ));
        }
        for label in [
            HULL_CHILD,
            SCALED_CHILD,
            DOOMED_CHILD,
            SCALED_LEAF,
            HULL_LEAF,
        ] {
            if !colliders.contains(&label) {
                return Err(format!("{name}: collider {label} never named"));
            }
        }
        if !(multi && phases_differ && detached_own) {
            return Err(format!(
                "{name}: multi-hit {multi}, phases differ {phases_differ}, detached {detached_own}"
            ));
        }
    }
    if Scene::Queries.ticks() < committed(DETACH_TICK) {
        return Err("GATE broken: the run ends before the detach".to_owned());
    }
    Ok(())
}
