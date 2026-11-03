//! The per-query cost of `SpatialQuery` on a settled scene: ground, 2000 resting boxes (hull and
//! scaled leaves among them), 20 static compound walls of 75 children each (hull and scaled
//! children among them), and 10% of the boxes despawned but still native (pending removal), so
//! every query filters them out.
//!
//! Rows:
//! - `ground_ray_short`: a 1 m downward `cast_ray` from 0.5 m over a gap between boxes, terrain
//!   layer only (hits the ground).
//! - `ground_sphere_cast_short`: a 1 m downward `cast_shape` of a 0.2 m sphere from a box's
//!   centre, terrain layer only and that box excluded (hits the ground).
//! - `long_cast_ray` and `long_ray_hits`: a 100 m horizontal ray along a row of 50 boxes (some
//!   pending removal), first hit and all hits.
//! - `long_sphere_cast`: a 100 m `cast_shape` of the 0.2 m sphere along the same row (first hit,
//!   derived from every hit of the cast).
//! - `overlap_sphere`: `overlaps` of a 1.4 m sphere at a box's centre (the box, its neighbours and
//!   the ground).
//! - `miss_cast_ray`: a 100 m horizontal `cast_ray` over the scene that hits nothing.
//! - `dense_ray_hits`: a vertical `ray_hits` down one column of a wall (15 children and the ground).
//! - `dense_overlap`: `overlaps` of a box covering one wall (its 75 children).
//! - `native_long_ray_all` and `native_long_cast_ray`: oxijolt's `cast_ray_all` and `cast_ray` for
//!   the long ray through the `JoltWorld` hatch, with an empty `QueryFilter` (no live-body filter,
//!   no attribution, no reduction), for comparison; `native_long_sphere_cast`: oxijolt's
//!   closest-hit `cast_shape` for the long sphere cast, the same way.
//!
//! Each row cycles through 64 probe inputs. Before timing, every input is run once and its
//! outcome checked (hit entity, hit counts); the outcome is not inspected inside the timed loop.
//! One `SystemState<(SpatialQuery, Res<JoltWorld>)>` is built once; scene creation, stepping,
//! parameter init and hull cooking stay outside the timed loop. A row is timed in batches of
//! `BATCH` calls (`BATCHES` batches after `WARMUP` untimed batches); a sample is the batch time
//! divided by `BATCH`. Percentiles are nearest rank. The clock overhead is the mean time of one
//! `Instant::now()` plus one `elapsed()` (the clock work of one batch), over a million pairs.
//!
//! Run with `cargo bench --bench spatial_queries`. The table also goes to
//! `target/bench/spatial_queries-<profile>.txt`.

use std::fmt::Write as _;
use std::hint::black_box;
use std::num::NonZeroU32;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use bevy::ecs::system::{RunSystemOnce, SystemState};
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{ObjectLayer, QueryFilter, RVec3, RayCast, Real, Shape, ShapeCast};
use oxijolt_bevy::{
    Collider, JoltEntities, JoltPlugin, JoltSettings, JoltWorld, RigidBody, SpatialQuery,
    SpatialQueryFilter,
};

type Error = Box<dyn std::error::Error>;

const ROWS: [Row; 12] = [
    Row::GroundRay,
    Row::GroundSphereCast,
    Row::LongCastRay,
    Row::LongRayHits,
    Row::LongSphereCast,
    Row::OverlapSphere,
    Row::MissCastRay,
    Row::DenseRayHits,
    Row::DenseOverlap,
    Row::NativeLongRayAll,
    Row::NativeLongCastRay,
    Row::NativeLongSphereCast,
];
const BATCH: usize = 100;
const BATCHES: usize = 1000;
const WARMUP: usize = 50;
/// Probe inputs per row, cycled by call index.
const INPUTS: usize = 64;

const GRID_X: usize = 50;
const GRID_Z: usize = 40;
const PITCH: f32 = 1.5;
const HALF: f32 = 0.25;
const WALLS: usize = 20;
const WALL_COLUMNS: usize = 5;
const WALL_ROWS: usize = 15;
/// The walls stand in a line at this z, behind the grid.
const WALL_Z: f32 = 40.0;
const WALL_PITCH: f32 = 4.0;
const TERRAIN: [ObjectLayer; 1] = [ObjectLayer::NON_MOVING];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Row {
    GroundRay,
    GroundSphereCast,
    LongCastRay,
    LongRayHits,
    LongSphereCast,
    OverlapSphere,
    MissCastRay,
    DenseRayHits,
    DenseOverlap,
    NativeLongRayAll,
    NativeLongCastRay,
    NativeLongSphereCast,
}

impl Row {
    fn name(self) -> &'static str {
        match self {
            Self::GroundRay => "ground_ray_short",
            Self::GroundSphereCast => "ground_sphere_cast_short",
            Self::LongCastRay => "long_cast_ray",
            Self::LongRayHits => "long_ray_hits",
            Self::LongSphereCast => "long_sphere_cast",
            Self::OverlapSphere => "overlap_sphere",
            Self::MissCastRay => "miss_cast_ray",
            Self::DenseRayHits => "dense_ray_hits",
            Self::DenseOverlap => "dense_overlap",
            Self::NativeLongRayAll => "native_long_ray_all",
            Self::NativeLongCastRay => "native_long_cast_ray",
            Self::NativeLongSphereCast => "native_long_sphere_cast",
        }
    }
}

fn profile() -> &'static str {
    if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    }
}

fn box_position(i: usize, j: usize) -> Vec3 {
    Vec3::new(
        (i as f32 - (GRID_X as f32 - 1.0) / 2.0) * PITCH,
        HALF,
        (j as f32 - (GRID_Z as f32 - 1.0) / 2.0) * PITCH,
    )
}

fn wall_x(k: usize) -> f32 {
    (k as f32 - (WALLS as f32 - 1.0) / 2.0) * WALL_PITCH
}

/// The child centre of wall column `c`, row `r`, in the wall's frame.
fn wall_child(c: usize, r: usize) -> Vec3 {
    Vec3::new(
        (c as f32 - (WALL_COLUMNS as f32 - 1.0) / 2.0) * 2.0 * HALF,
        HALF + r as f32 * 2.0 * HALF,
        0.0,
    )
}

fn hull_cube() -> Result<Collider, Error> {
    let mut corners = Vec::new();
    for x in [-HALF, HALF] {
        for y in [-HALF, HALF] {
            for z in [-HALF, HALF] {
                corners.push(Vec3::new(x, y, z));
            }
        }
    }
    Ok(Collider::convex_hull(corners)?)
}

/// The settled scene and the probe inputs.
struct Scene {
    ground: Entity,
    /// Every box, row-major by `j * GRID_X + i`.
    boxes: Vec<Entity>,
    walls: Vec<Entity>,
    /// Box indices despawned before measuring (their bodies are still native).
    pending: Vec<usize>,
    native_bodies: u32,
    sphere: Collider,
    /// The native shape of `sphere`, for the native sphere-cast row.
    native_sphere: Shape,
    big_sphere: Collider,
    wall_box: Collider,
}

impl Scene {
    fn live_box(&self, index: usize) -> bool {
        !self.pending.contains(&index)
    }

    /// A box index for input `k` that is not pending removal (index % 10 != 5).
    fn probe_box(&self, k: usize) -> usize {
        let i = 1 + (k * 7) % (GRID_X - 2);
        let j = 1 + (k * 5) % (GRID_Z - 2);
        let index = j * GRID_X + i;
        if self.live_box(index) {
            index
        } else {
            index + 1
        }
    }

    fn long_ray_origin(&self, k: usize) -> Vec3 {
        let mut origin = box_position(0, k % GRID_Z);
        origin.x -= 8.0;
        origin
    }
}

fn plugin_app() -> Result<App, Error> {
    let settings = JoltSettings::default().with_compound_latency(NonZeroU32::MIN);
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings)?);
    let timestep = app.world().resource::<Time<Fixed>>().timestep();
    app.insert_resource(TimeUpdateStrategy::ManualDuration(timestep));
    Ok(app)
}

fn has_body(app: &mut App, entity: Entity) -> Result<bool, Error> {
    Ok(app
        .world_mut()
        .run_system_once(move |bodies: JoltEntities| bodies.body_of(entity).is_some())
        .map_err(|e| e.to_string())?)
}

fn build(app: &mut App) -> Result<Scene, Error> {
    let cube = Collider::cuboid(Vec3::splat(HALF))?;
    let hull = hull_cube()?;
    let world = app.world_mut();
    let ground = world
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(60.0, 0.5, 60.0))?,
            Transform::from_xyz(0.0, -0.5, 0.0),
        ))
        .id();
    let mut boxes = Vec::new();
    for j in 0..GRID_Z {
        for i in 0..GRID_X {
            let index = j * GRID_X + i;
            let at = Transform::from_translation(box_position(i, j));
            let entity = match index % 10 {
                3 => world.spawn((RigidBody::Dynamic, hull.clone(), at)),
                7 => world.spawn((
                    RigidBody::Dynamic,
                    cube.clone(),
                    at.with_scale(Vec3::new(1.6, 1.0, 1.0)),
                )),
                _ => world.spawn((RigidBody::Dynamic, cube.clone(), at)),
            }
            .id();
            boxes.push(entity);
        }
    }
    let mut walls = Vec::new();
    for k in 0..WALLS {
        let wall = world
            .spawn((
                RigidBody::Static,
                Transform::from_xyz(wall_x(k), 0.0, WALL_Z),
            ))
            .id();
        for r in 0..WALL_ROWS {
            for c in 0..WALL_COLUMNS {
                let at = Transform::from_translation(wall_child(c, r));
                match (c + r) % 10 {
                    3 => world.spawn((hull.clone(), at, ChildOf(wall))),
                    7 => world.spawn((
                        cube.clone(),
                        at.with_scale(Vec3::new(1.0, 1.0, 1.5)),
                        ChildOf(wall),
                    )),
                    _ => world.spawn((cube.clone(), at, ChildOf(wall))),
                };
            }
        }
        walls.push(wall);
    }

    app.update(); // the first update only starts the clock
    let all: Vec<Entity> = boxes
        .iter()
        .chain(&walls)
        .copied()
        .chain([ground])
        .collect();
    let mut created = false;
    for _ in 0..600 {
        app.update();
        let mut every = true;
        for &entity in &all {
            if !has_body(app, entity)? {
                every = false;
                break;
            }
        }
        if every {
            created = true;
            break;
        }
    }
    if !created {
        return Err("GATE broken: not every body was created in 600 updates".into());
    }
    // Settle: the boxes rest on the ground from the start; let them fall asleep.
    for _ in 0..120 {
        app.update();
    }
    let pending: Vec<usize> = (0..boxes.len()).filter(|index| index % 10 == 5).collect();
    for &index in &pending {
        app.world_mut().despawn(boxes[index]);
    }
    // No update from here on: the despawned bodies stay native until the next Prepare.
    let native_bodies = app.world().resource::<JoltWorld>().body_count();
    let expected = (1 + boxes.len() + walls.len()) as u32;
    if native_bodies != expected {
        return Err(
            format!("GATE broken: {native_bodies} native bodies, expected {expected}").into(),
        );
    }
    Ok(Scene {
        ground,
        boxes,
        walls,
        pending,
        native_bodies,
        sphere: Collider::sphere(0.2)?,
        native_sphere: Shape::new_sphere(0.2)?,
        big_sphere: Collider::sphere(1.4)?,
        wall_box: Collider::cuboid(Vec3::new(1.2, 3.7, 0.2))?,
    })
}

/// One query of `row` for input `k`; the number of hits.
fn run(
    row: Row,
    scene: &Scene,
    query: &SpatialQuery,
    world: &JoltWorld,
    k: usize,
) -> Result<usize, Error> {
    let k = k % INPUTS;
    Ok(match row {
        Row::GroundRay => {
            let mut origin = box_position(1 + k % (GRID_X - 2), 1 + k % (GRID_Z - 2));
            origin += Vec3::new(PITCH / 2.0, 0.5 - HALF, PITCH / 2.0);
            let filter = SpatialQueryFilter::new().with_layers(&TERRAIN);
            usize::from(query.cast_ray(origin, Dir3::NEG_Y, 1.0, filter)?.is_some())
        }
        Row::GroundSphereCast => {
            let index = scene.probe_box(k);
            let own = scene.boxes[index];
            let origin = box_position(index % GRID_X, index / GRID_X);
            let filter = SpatialQueryFilter::new()
                .with_layers(&TERRAIN)
                .excluding(std::slice::from_ref(&own));
            let hit = query.cast_shape(
                &scene.sphere,
                origin,
                Quat::IDENTITY,
                Dir3::NEG_Y,
                1.0,
                filter,
            )?;
            usize::from(hit.is_some())
        }
        Row::LongCastRay => {
            let origin = scene.long_ray_origin(k);
            let hit = query.cast_ray(origin, Dir3::X, 100.0, SpatialQueryFilter::new())?;
            usize::from(hit.is_some())
        }
        Row::LongRayHits => {
            let origin = scene.long_ray_origin(k);
            query
                .ray_hits(origin, Dir3::X, 100.0, SpatialQueryFilter::new())?
                .len()
        }
        Row::LongSphereCast => {
            let origin = scene.long_ray_origin(k);
            let hit = query.cast_shape(
                &scene.sphere,
                origin,
                Quat::IDENTITY,
                Dir3::X,
                100.0,
                SpatialQueryFilter::new(),
            )?;
            usize::from(hit.is_some())
        }
        Row::OverlapSphere => {
            let index = scene.probe_box(k);
            let at = box_position(index % GRID_X, index / GRID_X);
            query
                .overlaps(
                    &scene.big_sphere,
                    at,
                    Quat::IDENTITY,
                    SpatialQueryFilter::new(),
                )?
                .len()
        }
        Row::MissCastRay => {
            let origin = Vec3::new(-50.0, 20.0, k as f32 * 0.5 - 16.0);
            let hit = query.cast_ray(origin, Dir3::X, 100.0, SpatialQueryFilter::new())?;
            usize::from(hit.is_some())
        }
        Row::DenseRayHits => {
            let wall = k % WALLS;
            let column = k % WALL_COLUMNS;
            let mut origin = wall_child(column, 0) + Vec3::new(wall_x(wall), 0.0, WALL_Z);
            origin.y = 10.0;
            query
                .ray_hits(origin, Dir3::NEG_Y, 12.0, SpatialQueryFilter::new())?
                .len()
        }
        Row::DenseOverlap => {
            let at = Vec3::new(wall_x(k % WALLS), 3.75, WALL_Z);
            query
                .overlaps(
                    &scene.wall_box,
                    at,
                    Quat::IDENTITY,
                    SpatialQueryFilter::new(),
                )?
                .len()
        }
        Row::NativeLongRayAll => world
            .cast_ray_all(&native_long_ray(scene, k), &QueryFilter::new())?
            .len(),
        Row::NativeLongCastRay => usize::from(
            world
                .cast_ray(&native_long_ray(scene, k), &QueryFilter::new())?
                .is_some(),
        ),
        Row::NativeLongSphereCast => {
            let origin = scene.long_ray_origin(k);
            let cast = ShapeCast::new(
                &scene.native_sphere,
                RVec3::new(origin.x as Real, origin.y as Real, origin.z as Real),
                oxijolt::Quat::IDENTITY,
                oxijolt::Vec3::new(100.0, 0.0, 0.0),
            );
            usize::from(world.cast_shape(&cast, &QueryFilter::new())?.is_some())
        }
    })
}

fn native_long_ray(scene: &Scene, k: usize) -> RayCast {
    let origin = scene.long_ray_origin(k);
    RayCast::new(
        RVec3::new(origin.x as Real, origin.y as Real, origin.z as Real),
        oxijolt::Vec3::new(100.0, 0.0, 0.0),
    )
}

/// Checks every input of `row` once, outside the timing; returns the total number of hits.
fn check(row: Row, scene: &Scene, query: &SpatialQuery, world: &JoltWorld) -> Result<usize, Error> {
    let mut total = 0;
    for k in 0..INPUTS {
        let hits = run(row, scene, query, world, k)?;
        let row_z = k % GRID_Z;
        let live_in_row = (0..GRID_X)
            .filter(|&i| scene.live_box(row_z * GRID_X + i))
            .count();
        let ok = match row {
            Row::GroundRay => {
                let mut origin = box_position(1 + k % (GRID_X - 2), 1 + k % (GRID_Z - 2));
                origin += Vec3::new(PITCH / 2.0, 0.5 - HALF, PITCH / 2.0);
                let filter = SpatialQueryFilter::new().with_layers(&TERRAIN);
                let hit = query.cast_ray(origin, Dir3::NEG_Y, 1.0, filter)?;
                hit.is_some_and(|hit| {
                    hit.entity == scene.ground && (hit.distance - 0.5).abs() < 1e-3
                })
            }
            Row::GroundSphereCast => {
                let index = scene.probe_box(k);
                let own = scene.boxes[index];
                let origin = box_position(index % GRID_X, index / GRID_X);
                let filter = SpatialQueryFilter::new()
                    .with_layers(&TERRAIN)
                    .excluding(std::slice::from_ref(&own));
                let hit = query.cast_shape(
                    &scene.sphere,
                    origin,
                    Quat::IDENTITY,
                    Dir3::NEG_Y,
                    1.0,
                    filter,
                )?;
                hit.is_some_and(|hit| hit.entity == scene.ground && hit.distance < HALF)
            }
            Row::LongCastRay => {
                let origin = scene.long_ray_origin(k);
                let hit = query.cast_ray(origin, Dir3::X, 100.0, SpatialQueryFilter::new())?;
                let first = (0..GRID_X)
                    .map(|i| row_z * GRID_X + i)
                    .find(|&index| scene.live_box(index))
                    .map(|index| scene.boxes[index]);
                hit.map(|hit| hit.entity) == first
            }
            Row::LongSphereCast => {
                let origin = scene.long_ray_origin(k);
                let hit = query.cast_shape(
                    &scene.sphere,
                    origin,
                    Quat::IDENTITY,
                    Dir3::X,
                    100.0,
                    SpatialQueryFilter::new(),
                )?;
                let first = (0..GRID_X)
                    .map(|i| row_z * GRID_X + i)
                    .find(|&index| scene.live_box(index))
                    .map(|index| scene.boxes[index]);
                hit.map(|hit| hit.entity) == first
            }
            Row::LongRayHits | Row::NativeLongRayAll => {
                let native = matches!(row, Row::NativeLongRayAll);
                hits == if native { GRID_X } else { live_in_row }
            }
            Row::NativeLongCastRay | Row::NativeLongSphereCast => hits == 1,
            Row::OverlapSphere => (4..=6).contains(&hits),
            Row::MissCastRay => hits == 0,
            Row::DenseRayHits => hits == WALL_ROWS + 1,
            Row::DenseOverlap => hits == WALL_ROWS * WALL_COLUMNS,
        };
        if !ok {
            return Err(format!("GATE broken: {} input {k} gave {hits} hits", row.name()).into());
        }
        total += hits;
    }
    Ok(total)
}

fn nanos(duration: Duration) -> u64 {
    u64::try_from(duration.as_nanos()).unwrap_or(u64::MAX)
}

/// Nearest-rank percentile of the sorted `samples`.
fn percentile(sorted: &[f64], p: f64) -> f64 {
    let rank = (p * sorted.len() as f64).ceil() as usize;
    sorted[rank.clamp(1, sorted.len()) - 1]
}

/// The mean time of one `Instant::now()` plus one `elapsed()`, the clock work of one batch, ns.
fn clock_overhead() -> f64 {
    const PAIRS: u32 = 1_000_000;
    let started = Instant::now();
    for _ in 0..PAIRS {
        black_box(black_box(Instant::now()).elapsed());
    }
    nanos(started.elapsed()) as f64 / f64::from(PAIRS)
}

fn main() -> Result<(), Error> {
    let mut app = plugin_app()?;
    let scene = build(&mut app)?;
    let world = app.world_mut();
    let mut state: SystemState<(SpatialQuery, Res<JoltWorld>)> = SystemState::new(world);
    let (query, jolt) = state.get(world).map_err(|e| e.to_string())?;
    let overhead = clock_overhead();

    let mut table = String::new();
    writeln!(
        table,
        "spatial_queries-{} ({} native bodies, {} pending removal, {} boxes, {} walls of {} \
         children; {BATCH} calls per batch, {BATCHES} batches after {WARMUP}; clock overhead \
         {overhead:.1} ns per batch)",
        profile(),
        scene.native_bodies,
        scene.pending.len(),
        scene.boxes.len(),
        scene.walls.len(),
        WALL_ROWS * WALL_COLUMNS,
    )?;
    writeln!(
        table,
        "{:<26} {:>10} {:>10} {:>10} {:>10}",
        "row", "hits/query", "p50 ns", "p95 ns", "max ns"
    )?;
    for row in ROWS {
        let hits = check(row, &scene, &query, &jolt)?;
        let mut samples = Vec::with_capacity(BATCHES);
        let mut call = 0;
        for batch in 0..WARMUP + BATCHES {
            let started = Instant::now();
            for _ in 0..BATCH {
                black_box(run(row, &scene, &query, &jolt, black_box(call))?);
                call += 1;
            }
            let elapsed = nanos(started.elapsed());
            if batch >= WARMUP {
                samples.push(elapsed as f64 / BATCH as f64);
            }
        }
        samples.sort_by(f64::total_cmp);
        writeln!(
            table,
            "{:<26} {:>10.2} {:>10.1} {:>10.1} {:>10.1}",
            row.name(),
            hits as f64 / INPUTS as f64,
            percentile(&samples, 0.5),
            percentile(&samples, 0.95),
            percentile(&samples, 1.0),
        )?;
        eprintln!("{} done", row.name());
    }
    println!("{table}");
    let tmp = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    let dir = tmp.parent().unwrap_or(Path::new(".")).join("bench");
    std::fs::create_dir_all(&dir)?;
    let file = dir.join(format!("spatial_queries-{}.txt", profile()));
    std::fs::write(&file, &table)?;
    println!("report: {}", file.display());
    Ok(())
}
