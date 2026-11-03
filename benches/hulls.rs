//! Convex hulls: what cooking costs, what a static compound of hull children costs against one of
//! cuboid children, and what 10k bodies cost when they share 32 hull shapes against 10k unique
//! hulls.
//!
//! Rows:
//! - `cook_native_1`, `cook_native_100`, `cook_native_1000`: N calls of oxijolt's
//!   `Shape::new_convex_hull` on one thread, each on its own cloud of 8 to 32 points, after one
//!   untimed warm-up cook (also in the policy rows).
//! - `cook_plugin_1`, `cook_plugin_100`, `cook_plugin_1000`: N dynamic bodies, each with its own
//!   hull `Collider` of the same clouds, spawned at once at compound latency 1; the updates from
//!   the spawn to the creation of every body (request, creation) and the inline (late) cooks.
//! - `policy_8`, `policy_32`, `policy_256`: one cloud of N points cooked through `Collider::cook`
//!   with the default radius and with an explicit radius; the difference is the radius policy.
//! - `compound_10k_cuboid`, `compound_10k_hull_shared`, `compound_10k_hull_unique`: one static root
//!   with 10 000 children on the same grid: cubes, hulls of 32 shared clouds, or 10 000 unique hulls.
//!   The build (spawn to body, the build span off-thread and inline, the worst `Prepare`), then 300 steady updates while
//!   100 spheres fall onto the compound and rest on it (`Prepare` and `Step` p50, p95, max).
//! - `bodies_10k_shared`, `bodies_10k_unique`: 10 000 dynamic hull bodies with the same poses and
//!   non-uniform scales and the same clouds, from 32 shared hull values or 10 000 hull values built
//!   one per body (body `i` from cloud `i % 32` in both rows), no gravity. Cold first
//!   use (spawn to every body), then every body despawned and respawned from the same values (warm
//!   reuse: created in one `Prepare`), then 100 steady updates.
//!
//! Every measured update runs exactly one fixed tick (`TimeUpdateStrategy::ManualDuration` of the
//! fixed timestep; `JoltDiagnostics::prepares` must advance by one). `Prepare` and the compound build
//! are read from the plugin's spans (`oxijolt_bevy_prepare`, `oxijolt_bevy_compound_build`) by a
//! process-wide tracing layer; `Step` is the time between two bench systems around
//! `PhysicsSystems::Step`. Percentiles are nearest rank.
//!
//! Run with `cargo bench --bench hulls`. The parent runs every row and repetition in a fresh child
//! process of this executable and prints the medians; the raw child reports go to
//! `target/bench/hulls-<profile>.txt`. The child reads `OXIJOLT_BEVY_BENCH=<row>` and writes its
//! report to `OXIJOLT_BEVY_BENCH_OUT`.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::num::NonZeroU32;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use bevy::ecs::system::RunSystemOnce;
use bevy::log::tracing::Subscriber;
use bevy::log::tracing::span::{Attributes, Id};
use bevy::log::tracing_subscriber::layer::{Context, Layer, SubscriberExt};
use bevy::log::tracing_subscriber::registry::LookupSpan;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{Shape, WorldSettings};
use oxijolt_bevy::{
    Collider, JoltDiagnostics, JoltEntities, JoltPlugin, JoltSettings, PhysicsSystems, RigidBody,
};

const SPEC_ENV: &str = "OXIJOLT_BEVY_BENCH";
const OUT_ENV: &str = "OXIJOLT_BEVY_BENCH_OUT";
const MAGIC: &str = "hullbench 1";
const ROWS: [&str; 14] = [
    "cook_native_1",
    "cook_native_100",
    "cook_native_1000",
    "cook_plugin_1",
    "cook_plugin_100",
    "cook_plugin_1000",
    "policy_8",
    "policy_32",
    "policy_256",
    "compound_10k_cuboid",
    "compound_10k_hull_shared",
    "compound_10k_hull_unique",
    "bodies_10k_shared",
    "bodies_10k_unique",
];
const REPETITIONS: usize = 5;
const CHILDREN: usize = 10_000;
const BODIES: usize = 10_000;
const SHARED: usize = 32;
const SPHERES: usize = 100;
const STEADY_COMPOUND: usize = 300;
const STEADY_BODIES: usize = 100;
const CREATE_CAP: usize = 20;
const PREPARE_SPAN: &str = "oxijolt_bevy_prepare";
const BUILD_SPAN: &str = "oxijolt_bevy_compound_build";
/// Explicit convex radius of the policy rows, m.
const RADIUS: f32 = 0.01;

type Error = Box<dyn std::error::Error>;
type Scalars = Vec<(&'static str, u64)>;

fn main() -> Result<(), Error> {
    match std::env::var(SPEC_ENV) {
        Ok(row) => {
            let out = std::env::var(OUT_ENV).map_err(|_| format!("{OUT_ENV} is not set"))?;
            let mut text = format!("{MAGIC}\nrow {row}\n");
            for (key, value) in child(&row)? {
                writeln!(text, "{key} {value}")?;
            }
            text.push_str("end\n");
            std::fs::write(out, text)?;
            Ok(())
        }
        Err(_) => parent(),
    }
}

fn profile() -> &'static str {
    if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    }
}

// ----- geometry -----

/// A deterministic cloud of `n` points around the origin, radius 0.3 to 0.4 m, from `seed`.
fn cloud(seed: usize, n: usize) -> Vec<Vec3> {
    let mut state = (seed as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
    let mut next = move || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        ((state >> 40) as f32) / (1u64 << 24) as f32
    };
    (0..n)
        .map(|_| {
            let z = 2.0 * next() - 1.0;
            let t = std::f32::consts::TAU * next();
            let r = (1.0 - z * z).sqrt();
            Vec3::new(r * t.cos(), z, r * t.sin()) * (0.3 + 0.1 * next())
        })
        .collect()
}

/// The point count of cloud `seed`: 8 to 32.
fn points_of(seed: usize) -> usize {
    8 + seed % 25
}

fn hull(seed: usize) -> Result<Collider, Error> {
    Ok(Collider::convex_hull(cloud(seed, points_of(seed)))?)
}

/// A non-uniform scale with components in 0.7..1.3, from `i`.
fn scale(i: usize) -> Vec3 {
    let f = |k: usize| 0.7 + 0.6 * (((i * k) % 97) as f32 / 96.0);
    Vec3::new(f(37), f(53), f(71))
}

/// Cell `index` of a cube grid of `side` cells per axis at `pitch`.
fn grid(index: usize, side: usize, pitch: f32) -> Vec3 {
    let (x, z, y) = (index % side, (index / side) % side, index / (side * side));
    Vec3::new(x as f32, y as f32, z as f32) * pitch
}

fn cube_side(n: usize) -> usize {
    (1..).find(|s| s * s * s >= n).unwrap_or(1)
}

// ----- child plumbing -----

#[derive(Default)]
struct Trace {
    open: BTreeMap<u64, (Instant, Duration, bool)>,
    /// Name, busy time, entered on an `AsyncComputeTaskPool` thread.
    closed: Vec<(&'static str, Duration, bool)>,
}

/// The thread name Bevy gives the `AsyncComputeTaskPool` threads (`bevy_app` 0.20.1
/// `task_pool_plugin.rs`).
const ASYNC_POOL_THREAD: &str = "Async Compute Task Pool";

struct Timing(Arc<Mutex<Trace>>);

impl<S: Subscriber + for<'a> LookupSpan<'a>> Layer<S> for Timing {
    fn on_new_span(&self, _: &Attributes<'_>, id: &Id, _: Context<'_, S>) {
        let mut trace = self.0.lock().expect("trace");
        trace
            .open
            .insert(id.into_u64(), (Instant::now(), Duration::ZERO, false));
    }

    fn on_enter(&self, id: &Id, _: Context<'_, S>) {
        let pooled = std::thread::current()
            .name()
            .is_some_and(|name| name.starts_with(ASYNC_POOL_THREAD));
        if let Some(entry) = self.0.lock().expect("trace").open.get_mut(&id.into_u64()) {
            entry.0 = Instant::now();
            entry.2 |= pooled;
        }
    }

    fn on_exit(&self, id: &Id, _: Context<'_, S>) {
        if let Some(entry) = self.0.lock().expect("trace").open.get_mut(&id.into_u64()) {
            entry.1 += entry.0.elapsed();
        }
    }

    fn on_close(&self, id: Id, ctx: Context<'_, S>) {
        let name = ctx.span(&id).map(|span| span.name());
        let mut trace = self.0.lock().expect("trace");
        if let (Some(name), Some((_, busy, pooled))) = (name, trace.open.remove(&id.into_u64())) {
            trace.closed.push((name, busy, pooled));
        }
    }
}

fn install_trace() -> Result<Arc<Mutex<Trace>>, Error> {
    let trace = Arc::new(Mutex::new(Trace::default()));
    bevy::log::tracing::subscriber::set_global_default(
        bevy::log::tracing_subscriber::registry().with(Timing(Arc::clone(&trace))),
    )?;
    Ok(trace)
}

/// The busy times of the closed spans named `name` since the last call; clears every closed span.
fn take_spans(trace: &Mutex<Trace>, name: &str) -> Vec<u64> {
    let mut t = trace.lock().expect("trace");
    let spans = t
        .closed
        .iter()
        .filter(|(n, ..)| *n == name)
        .map(|&(_, busy, _)| nanos(busy))
        .collect();
    t.closed.clear();
    spans
}

fn nanos(duration: Duration) -> u64 {
    u64::try_from(duration.as_nanos()).unwrap_or(u64::MAX)
}

/// Nearest-rank percentile of `samples` (sorted here).
fn percentile(samples: &[u64], p: f64) -> u64 {
    let mut sorted = samples.to_vec();
    sorted.sort_unstable();
    if sorted.is_empty() {
        return 0;
    }
    let rank = (p * sorted.len() as f64).ceil() as usize;
    sorted[rank.clamp(1, sorted.len()) - 1]
}

/// The `Instant`s around `PhysicsSystems::Step` of the last tick.
#[derive(Resource, Default)]
struct StepClock {
    start: Option<Instant>,
    busy: u64,
}

fn step_start(mut clock: ResMut<StepClock>) {
    clock.start = Some(Instant::now());
}

fn step_end(mut clock: ResMut<StepClock>) {
    clock.busy = clock.start.take().map_or(0, |start| nanos(start.elapsed()));
}

/// A plugin app at compound latency 1 whose every update runs one fixed tick; no update has run.
fn plugin_app(gravity: bool) -> Result<App, Error> {
    let world = if gravity {
        WorldSettings::default()
    } else {
        WorldSettings::default().gravity(oxijolt::Vec3::ZERO)
    };
    let settings = JoltSettings::new(world).with_compound_latency(NonZeroU32::MIN);
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings)?);
    let timestep = app.world().resource::<Time<Fixed>>().timestep();
    app.insert_resource(TimeUpdateStrategy::ManualDuration(timestep))
        .init_resource::<StepClock>()
        .add_systems(
            FixedPostUpdate,
            (
                step_start
                    .after(PhysicsSystems::SyncToPhysics)
                    .before(PhysicsSystems::Step),
                step_end
                    .after(PhysicsSystems::Step)
                    .before(PhysicsSystems::SyncFromPhysics),
            ),
        );
    Ok(app)
}

fn diagnostics(app: &App) -> &JoltDiagnostics {
    app.world().resource::<JoltDiagnostics>()
}

/// One measured update: (update, Prepare, Step) in ns; exactly one `Prepare` must run.
fn measured_update(app: &mut App, trace: &Mutex<Trace>) -> Result<[u64; 3], Error> {
    let prepares = diagnostics(app).prepares();
    take_spans(trace, PREPARE_SPAN);
    let started = Instant::now();
    app.update();
    let update = nanos(started.elapsed());
    let after = diagnostics(app).prepares();
    if after != prepares + 1 {
        return Err(format!("GATE broken: {} Prepares in one update", after - prepares).into());
    }
    let spans = take_spans(trace, PREPARE_SPAN);
    let [prepare] = spans[..] else {
        return Err(format!("GATE broken: {} Prepare spans in one update", spans.len()).into());
    };
    Ok([update, prepare, app.world().resource::<StepClock>().busy])
}

fn count_bodies(app: &mut App, targets: &[Entity]) -> Result<usize, Error> {
    let targets = targets.to_vec();
    app.world_mut()
        .run_system_once(move |bodies: JoltEntities| {
            targets
                .iter()
                .filter(|&&target| bodies.body_of(target).is_some())
                .count()
        })
        .map_err(|error| format!("{error:?}").into())
}

/// Measured updates until every target has a body: (updates, worst Prepare, Prepare of the
/// creating update, wall time from `since`).
fn until_created(
    app: &mut App,
    trace: &Mutex<Trace>,
    targets: &[Entity],
    since: Instant,
) -> Result<(u64, u64, u64), Error> {
    let mut worst = 0;
    for updates in 1..=CREATE_CAP {
        let [_, prepare, _] = measured_update(app, trace)?;
        worst = worst.max(prepare);
        if count_bodies(app, targets)? == targets.len() {
            return Ok((updates as u64, worst, nanos(since.elapsed())));
        }
    }
    Err(format!("GATE broken: not every body created in {CREATE_CAP} updates").into())
}

/// p50, p95 and max of the Prepare and Step columns of `samples`.
fn steady(samples: &[[u64; 3]], scalars: &mut Scalars) {
    let column = |c: usize| samples.iter().map(|s| s[c]).collect::<Vec<_>>();
    let (prepare, step) = (column(1), column(2));
    scalars.extend([
        ("steady_updates", samples.len() as u64),
        ("prepare_p50_ns", percentile(&prepare, 0.5)),
        ("prepare_p95_ns", percentile(&prepare, 0.95)),
        ("prepare_max_ns", percentile(&prepare, 1.0)),
        ("step_p50_ns", percentile(&step, 0.5)),
        ("step_p95_ns", percentile(&step, 0.95)),
        ("step_max_ns", percentile(&step, 1.0)),
    ]);
}

// ----- rows -----

fn child(row: &str) -> Result<Scalars, Error> {
    let (kind, n) = row.rsplit_once('_').ok_or("bad row")?;
    match (kind, n) {
        ("cook_native", n) => cook_native(n.parse()?),
        ("cook_plugin", n) => cook_plugin(n.parse()?),
        ("policy", n) => policy(n.parse()?),
        ("compound_10k", "cuboid") => compound(None),
        ("compound_10k_hull", "shared") => compound(Some(SHARED)),
        ("compound_10k_hull", "unique") => compound(Some(CHILDREN)),
        ("bodies_10k", "shared") => bodies(false),
        ("bodies_10k", "unique") => bodies(true),
        _ => Err(format!("unknown row {row}").into()),
    }
}

/// One untimed cook of an unrelated cloud: the first native cook of a process pays one-time costs.
fn warm_up() -> Result<(), Error> {
    let points: Vec<oxijolt::Vec3> = cloud(usize::MAX, 16).into_iter().map(Into::into).collect();
    std::hint::black_box(Shape::new_convex_hull(&points)?);
    Ok(())
}

fn cook_native(n: usize) -> Result<Scalars, Error> {
    let clouds: Vec<Vec<oxijolt::Vec3>> = (0..n)
        .map(|i| cloud(i, points_of(i)).into_iter().map(Into::into).collect())
        .collect();
    warm_up()?;
    let started = Instant::now();
    for points in &clouds {
        std::hint::black_box(Shape::new_convex_hull(points)?);
    }
    let total = nanos(started.elapsed());
    Ok(vec![
        ("hulls", n as u64),
        ("total_ns", total),
        ("per_hull_ns", total / n as u64),
    ])
}

fn cook_plugin(n: usize) -> Result<Scalars, Error> {
    let trace = install_trace()?;
    let mut app = plugin_app(false)?;
    app.update(); // starts the clock
    let started = Instant::now();
    let side = cube_side(n);
    let mut targets = Vec::with_capacity(n);
    for i in 0..n {
        let entity = app
            .world_mut()
            .spawn((
                RigidBody::Dynamic,
                hull(i)?,
                Transform::from_translation(grid(i, side, 1.0)),
            ))
            .id();
        targets.push(entity);
    }
    let spawn = nanos(started.elapsed());
    let [_, request, _] = measured_update(&mut app, &trace)?;
    let (updates, worst, total) = until_created(&mut app, &trace, &targets, started)?;
    let d = diagnostics(&app);
    Ok(vec![
        ("hulls", n as u64),
        ("spawn_ns", spawn),
        ("request_prepare_ns", request),
        ("updates_after_request", updates),
        ("creation_prepare_ns", worst),
        ("spawn_to_bodies_ns", total),
        ("hull_cooks", d.hull_cooks()),
        ("late_hull_cooks", d.late_hull_cooks()),
    ])
}

fn policy(n: usize) -> Result<Scalars, Error> {
    let points = cloud(n, n);
    let default = Collider::convex_hull(points.clone())?;
    warm_up()?;
    let started = Instant::now();
    default.cook()?;
    let default_ns = nanos(started.elapsed());
    let explicit = Collider::convex_hull_with_convex_radius(points, RADIUS)?;
    let started = Instant::now();
    explicit.cook()?;
    let explicit_ns = nanos(started.elapsed());
    Ok(vec![
        ("points", n as u64),
        ("default_ns", default_ns),
        ("explicit_ns", explicit_ns),
        ("policy_ns", explicit_ns.saturating_sub(default_ns)),
    ])
}

/// `sources` hull clouds for the children (`None`: cubes).
fn compound(sources: Option<usize>) -> Result<Scalars, Error> {
    let trace = install_trace()?;
    let mut app = plugin_app(true)?;
    app.update(); // starts the clock
    let side = cube_side(CHILDREN);
    let pitch = 1.0;
    let library: Vec<Collider> = match sources {
        None => vec![Collider::cuboid(Vec3::splat(0.4))?],
        Some(k) => (0..k).map(hull).collect::<Result<_, _>>()?,
    };
    let world = app.world_mut();
    world.spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(100.0, 0.5, 100.0))?,
        Transform::from_xyz(0.0, -1.0, 0.0),
    ));
    let started = Instant::now();
    let root = world.spawn((RigidBody::Static, Transform::default())).id();
    let shapes = library.clone();
    world.spawn_batch((0..CHILDREN).map(move |i| {
        (
            shapes[i % shapes.len()].clone(),
            Transform::from_translation(grid(i, side, pitch)),
            ChildOf(root),
        )
    }));
    let spawn = nanos(started.elapsed());
    take_spans(&trace, BUILD_SPAN);
    let (mut build_offthread, mut build_inline) = (0, 0);
    let mut worst = 0;
    let mut updates = 0;
    loop {
        updates += 1;
        let prepares = diagnostics(&app).prepares();
        app.update();
        if diagnostics(&app).prepares() != prepares + 1 {
            return Err("GATE broken: not one Prepare per update".into());
        }
        let t = trace.lock().expect("trace");
        for &(name, busy, pooled) in &t.closed {
            match name {
                BUILD_SPAN if pooled => build_offthread += nanos(busy),
                BUILD_SPAN => build_inline += nanos(busy),
                PREPARE_SPAN => worst = worst.max(nanos(busy)),
                _ => {}
            }
        }
        drop(t);
        take_spans(&trace, PREPARE_SPAN);
        if count_bodies(&mut app, &[root])? == 1 {
            break;
        }
        if updates == CREATE_CAP {
            return Err("GATE broken: the compound was not created".into());
        }
    }
    let spawn_to_body = nanos(started.elapsed());
    let late = diagnostics(&app).late_compound_builds();
    // above the highest layer of children
    let top = ((CHILDREN - 1) / (side * side)) as f32 * pitch + 1.0;
    let world = app.world_mut();
    let sphere = Collider::sphere(0.2)?;
    let mut balls = Vec::new();
    for k in 0..SPHERES {
        let at = Vec3::new(
            (k % 10) as f32 * 2.0 + 0.5,
            top,
            (k / 10) as f32 * 2.0 + 0.5,
        );
        balls.push(
            world
                .spawn((
                    RigidBody::Dynamic,
                    sphere.clone(),
                    Transform::from_translation(at),
                ))
                .id(),
        );
    }
    let mut samples = Vec::with_capacity(STEADY_COMPOUND);
    for _ in 0..STEADY_COMPOUND {
        samples.push(measured_update(&mut app, &trace)?);
    }
    if count_bodies(&mut app, &balls)? != SPHERES {
        return Err("GATE broken: a sphere has no body".into());
    }
    let mut scalars = vec![
        ("children", CHILDREN as u64),
        ("sources", sources.unwrap_or(0) as u64),
        ("spawn_ns", spawn),
        ("updates_to_body", updates as u64),
        ("build_offthread_ns", build_offthread),
        ("build_inline_ns", build_inline),
        ("creation_prepare_max_ns", worst),
        ("spawn_to_body_ns", spawn_to_body),
        ("late_builds", late),
        ("spheres", SPHERES as u64),
    ];
    steady(&samples, &mut scalars);
    Ok(scalars)
}

/// 10k bodies from 32 shared hull values or, if `unique`, from 10k hull values built
/// independently, body `i` from the same cloud as in the shared row (seed `i % 32`).
fn bodies(unique: bool) -> Result<Scalars, Error> {
    let trace = install_trace()?;
    let mut app = plugin_app(false)?;
    app.update(); // starts the clock
    let library: Vec<Collider> = if unique {
        (0..BODIES)
            .map(|i| hull(i % SHARED))
            .collect::<Result<_, _>>()?
    } else {
        (0..SHARED).map(hull).collect::<Result<_, _>>()?
    };
    let sources = library.len();
    let side = cube_side(BODIES);
    let spawn_all = |app: &mut App| -> Vec<Entity> {
        (0..BODIES)
            .map(|i| {
                app.world_mut()
                    .spawn((
                        RigidBody::Dynamic,
                        library[i % sources].clone(),
                        Transform::from_translation(grid(i, side, 1.5)).with_scale(scale(i)),
                    ))
                    .id()
            })
            .collect()
    };
    let started = Instant::now();
    let targets = spawn_all(&mut app);
    let (cold_updates, cold_worst, cold_total) =
        until_created(&mut app, &trace, &targets, started)?;
    let cooks = diagnostics(&app).hull_cooks();
    let late = diagnostics(&app).late_hull_cooks();
    for &entity in &targets {
        app.world_mut().despawn(entity);
    }
    measured_update(&mut app, &trace)?;
    if diagnostics(&app).hull_cooks() != cooks {
        return Err("GATE broken: a despawn changed the hull cooks".into());
    }
    let started = Instant::now();
    let targets = spawn_all(&mut app);
    let (warm_updates, warm_worst, warm_total) =
        until_created(&mut app, &trace, &targets, started)?;
    if diagnostics(&app).hull_cooks() != cooks {
        return Err("GATE broken: warm reuse cooked again".into());
    }
    let mut samples = Vec::with_capacity(STEADY_BODIES);
    for _ in 0..STEADY_BODIES {
        samples.push(measured_update(&mut app, &trace)?);
    }
    let mut scalars = vec![
        ("bodies", BODIES as u64),
        ("sources", sources as u64),
        ("cold_updates", cold_updates),
        ("cold_prepare_max_ns", cold_worst),
        ("cold_spawn_to_bodies_ns", cold_total),
        ("hull_cooks", cooks),
        ("late_hull_cooks", late),
        ("warm_updates", warm_updates),
        ("warm_prepare_max_ns", warm_worst),
        ("warm_spawn_to_bodies_ns", warm_total),
    ];
    steady(&samples, &mut scalars);
    Ok(scalars)
}

// ----- parent -----

fn parse(text: &str) -> Result<(String, Vec<(String, u64)>), Error> {
    let mut lines = text.lines();
    if lines.next() != Some(MAGIC) {
        return Err("GATE broken: a report without its header".into());
    }
    let row = lines
        .next()
        .and_then(|l| l.strip_prefix("row "))
        .ok_or("GATE broken: a report without its row")?
        .to_owned();
    let mut values = Vec::new();
    for line in lines {
        if line == "end" {
            return Ok((row, values));
        }
        let (key, value) = line.split_once(' ').ok_or("GATE broken: a bad line")?;
        values.push((key.to_owned(), value.parse()?));
    }
    Err("GATE broken: a truncated report".into())
}

fn parent() -> Result<(), Error> {
    let exe = std::env::current_exe()?;
    let tmp = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    std::fs::create_dir_all(&tmp)?;
    let mut raw = String::new();
    let mut runs: BTreeMap<&str, Vec<Vec<(String, u64)>>> = BTreeMap::new();
    for repetition in 0..REPETITIONS {
        for row in ROWS {
            let out = tmp.join(format!("hulls-{}.txt", std::process::id()));
            let _ = std::fs::remove_file(&out);
            let output = Command::new(&exe)
                .env(SPEC_ENV, row)
                .env(OUT_ENV, &out)
                .output()?;
            if !output.status.success() {
                return Err(format!(
                    "child {row} failed: {}\n{}",
                    output.status,
                    String::from_utf8_lossy(&output.stderr)
                )
                .into());
            }
            let text = std::fs::read_to_string(&out)
                .map_err(|e| format!("child {row} wrote no report: {e}"))?;
            let _ = std::fs::remove_file(&out);
            let (echo, values) = parse(&text)?;
            if echo != row {
                return Err(format!("GATE broken: child {row} reported {echo}").into());
            }
            writeln!(raw, "# repetition {repetition}")?;
            raw.push_str(&text);
            runs.entry(row).or_default().push(values);
            eprintln!("{row} repetition {repetition} done");
        }
    }
    let mut table = String::new();
    writeln!(
        table,
        "hulls-{} ({REPETITIONS} repetitions; median [min, max])",
        profile()
    )?;
    for row in ROWS {
        writeln!(table, "\n{row}")?;
        let reps = &runs[row];
        for (i, (key, _)) in reps[0].iter().enumerate() {
            let mut values: Vec<u64> = reps.iter().map(|r| r[i].1).collect();
            values.sort_unstable();
            let median = values[values.len() / 2];
            let (lo, hi) = (values[0], values[values.len() - 1]);
            if key.ends_with("_ns") {
                let ms = |v: u64| v as f64 / 1e6;
                writeln!(
                    table,
                    "  {key:<26} {:>10.3} ms [{:.3}, {:.3}]",
                    ms(median),
                    ms(lo),
                    ms(hi)
                )?;
            } else {
                writeln!(table, "  {key:<26} {median:>10} [{lo}, {hi}]")?;
            }
        }
    }
    println!("{table}");
    let dir = tmp.parent().unwrap_or(Path::new(".")).join("bench");
    std::fs::create_dir_all(&dir)?;
    let file = dir.join(format!("hulls-{}.txt", profile()));
    std::fs::write(&file, format!("{raw}\n{table}"))?;
    println!("raw reports: {}", file.display());
    Ok(())
}
