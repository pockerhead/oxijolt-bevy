//! Compound scale: the per-tick cost of an unchanged world of static compounds, the worst ticks while
//! such a world is created, and the cost of growing one live static compound by one child.
//!
//! Rows:
//! - `steady_50k_watched`, `steady_500k_watched`: 1217 static roots with 41 or 440 cube children
//!   each, created at once and settled (every root has its body and the compound counters stop
//!   changing for 10 updates), then 300 measured updates of the unchanged world, each with the
//!   `JoltDiagnostics::compound_children_scanned` it reported.
//! - `steady_50k_fixed`, `steady_500k_fixed`: the same with `FixedChildPoses` on every root from
//!   its spawn. The steady law: every measured update of a fixed row scans no child, and the
//!   `Prepare` p50 at 500k is at most 1.25 times the p50 at 50k plus 0.02 ms.
//! - `create_500k_watched`, `create_500k_fixed`: the same 440-children world, spawned 20 roots (and
//!   their children) per update with `World::spawn_batch`, then drained until it is settled. Each
//!   update records the spawn time, the whole update and its `Prepare`.
//! - `create_500k_bare`: the same spawn sequence and bundles without `JoltPlugin`, as the control
//!   for Bevy's own cost of the children table.
//! - `grow_1k`, `grow_4k`, `grow_16k`: one live static root with N cube children in a flat grid and
//!   100 sleeping dynamic cubes in three cohorts (`near` the added child, `far` on the opposite corner
//!   of the heap, `remote` on a separate ground beyond the speculative contact distance). One child
//!   is added; the request update, the off-thread build and the commit update are measured apart,
//!   and the sleepers that are awake right after the commit's `Prepare` (and after its `Step`) are
//!   counted per cohort.
//! - `grow_16k_natural`: as `grow_16k`, but the commit update runs right after the request update
//!   without waiting for the build.
//! - `grow_1k_inline`, `grow_4k_inline`, `grow_16k_inline`: as `grow_1k` .. `grow_16k`, with
//!   `InlineCompoundBuilds` on the root: the update that adds the child is the commit update (one
//!   `Prepare`, one inline build span, no pooled one), measured with the wake probes armed, and
//!   `JoltDiagnostics::last_inline_compound_build_duration` is recorded.
//!
//! Every measured update runs exactly one fixed tick (`TimeUpdateStrategy::ManualDuration` of the
//! fixed timestep; `JoltDiagnostics::prepares` must advance by one). `Prepare` and the compound build
//! are read from the plugin's own spans (`oxijolt_bevy_prepare`, `oxijolt_bevy_compound_build`) by a
//! process-wide tracing layer. Percentiles are nearest rank (index `ceil(p * N) - 1`).
//!
//! Run with `cargo bench --bench compound_scale`. The parent process runs every row and repetition
//! in a fresh child process of this executable and prints the tables; the raw child reports go to
//! `target/bench/compound_scale-<profile>.txt`. The child reads `OXIJOLT_BEVY_BENCH=<row>` and writes
//! its report to `OXIJOLT_BEVY_BENCH_OUT`.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::num::NonZeroU32;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use bevy::ecs::component::StorageType;
use bevy::ecs::system::RunSystemOnce;
use bevy::log::tracing::Subscriber;
use bevy::log::tracing::span::{Attributes, Id};
use bevy::log::tracing_subscriber::layer::{Context, Layer, SubscriberExt};
use bevy::log::tracing_subscriber::registry::LookupSpan;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use bevy::transform::components::TransformTreeChanged;
use oxijolt::WorldSettings;
use oxijolt_bevy::{
    Collider, FixedChildPoses, JoltDiagnostics, JoltEntities, JoltPlugin, JoltSettings, RigidBody,
};

#[path = "compound_scale/grow.rs"]
mod grow;
#[path = "compound_scale/report.rs"]
mod report;

const SPEC_ENV: &str = "OXIJOLT_BEVY_BENCH";
const OUT_ENV: &str = "OXIJOLT_BEVY_BENCH_OUT";
const ROWS: [&str; 14] = [
    "steady_50k_watched",
    "steady_500k_watched",
    "steady_50k_fixed",
    "steady_500k_fixed",
    "create_500k_watched",
    "create_500k_fixed",
    "create_500k_bare",
    "grow_1k",
    "grow_4k",
    "grow_16k",
    "grow_16k_natural",
    "grow_1k_inline",
    "grow_4k_inline",
    "grow_16k_inline",
];
const REPETITIONS: usize = 5;
const ROOTS: usize = 1217;
const ROOT_COLUMNS: usize = 35;
const ROOT_SPACING: f32 = 10.0;
const PITCH: f32 = 0.6;
const HALF: f32 = 0.25;
const SLEEPER_HALF: f32 = 0.1;
const SLEEPER_PITCH: f32 = 0.21;
const MEASURED: usize = 300;
const SETTLE_CAP: usize = 2000;
const STABLE_FOR: usize = 10;
const ROOTS_PER_UPDATE: usize = 20;
const BARE_DRAIN: usize = 15;
const PRIME_CAP: usize = 3000;
const BUILD_WAIT: Duration = Duration::from_secs(60);
const NEIGHBOURS: usize = 5;
const BUILD_SPAN: &str = "oxijolt_bevy_compound_build";
const PREPARE_SPAN: &str = "oxijolt_bevy_prepare";
const MAGIC: &str = "compoundbench 1";

const STEADY_KEYS: [&str; 15] = [
    "row",
    "children",
    "roots",
    "archetype",
    "settle_updates",
    "measured",
    "prepare_p50_ns",
    "prepare_p95_ns",
    "prepare_max_ns",
    "update_p50_ns",
    "update_p95_ns",
    "update_max_ns",
    "rebuilds_measured",
    "scanned_min",
    "scanned_max",
];
const CREATE_KEYS: [&str; 6] = [
    "row",
    "children",
    "roots",
    "archetype",
    "spawn_updates",
    "drain_updates",
];
/// Columns of a creation series line: update index, cumulative children, spawn, update, Prepare,
/// late builds in this update.
const SERIES_COLUMNS: usize = 6;
const GROW_KEYS: [&str; 30] = [
    "row",
    "children",
    "latency",
    "waited",
    "primed_updates",
    "added_child",
    "near_aabb",
    "far_aabb",
    "remote_aabb",
    "remote_margin",
    "request_prepare_ns",
    "build_offthread_ns",
    "builds_offthread",
    "build_inline_ns",
    "builds_inline",
    "commit_prepare_ns",
    "commit_update_ns",
    "rebuilds_delta",
    "late_delta",
    "near_woken",
    "near_total",
    "far_woken",
    "far_total",
    "remote_woken",
    "remote_total",
    "post_near_woken",
    "post_far_woken",
    "post_remote_woken",
    "inline_delta",
    "inline_duration_ns",
];
const TEXT_KEYS: [&str; 6] = [
    "row",
    "archetype",
    "added_child",
    "near_aabb",
    "far_aabb",
    "remote_aabb",
];

type Error = Box<dyn std::error::Error>;

fn main() -> Result<(), Error> {
    match std::env::var(SPEC_ENV) {
        Ok(spec) => {
            let out = std::env::var(OUT_ENV).map_err(|_| format!("{OUT_ENV} is not set"))?;
            let report = child(&spec)?;
            std::fs::write(out, report)?;
            Ok(())
        }
        Err(_) => report::parent(),
    }
}

fn profile() -> &'static str {
    if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    }
}

/// What a row measures.
#[derive(Clone, Copy)]
enum Spec {
    Steady {
        per_root: usize,
        fixed: bool,
    },
    Create {
        per_root: usize,
        bare: bool,
        fixed: bool,
    },
    Grow {
        children: usize,
        wait: bool,
        inline: bool,
    },
}

fn spec(row: &str) -> Result<Spec, Error> {
    Ok(match row {
        "steady_50k_watched" => Spec::Steady {
            per_root: 41,
            fixed: false,
        },
        "steady_500k_watched" => Spec::Steady {
            per_root: 440,
            fixed: false,
        },
        "steady_50k_fixed" => Spec::Steady {
            per_root: 41,
            fixed: true,
        },
        "steady_500k_fixed" => Spec::Steady {
            per_root: 440,
            fixed: true,
        },
        "create_500k_watched" => Spec::Create {
            per_root: 440,
            bare: false,
            fixed: false,
        },
        "create_500k_fixed" => Spec::Create {
            per_root: 440,
            bare: false,
            fixed: true,
        },
        "create_500k_bare" => Spec::Create {
            per_root: 440,
            bare: true,
            fixed: false,
        },
        "grow_1k" => Spec::Grow {
            children: 1000,
            wait: true,
            inline: false,
        },
        "grow_4k" => Spec::Grow {
            children: 4000,
            wait: true,
            inline: false,
        },
        "grow_16k" => Spec::Grow {
            children: 16000,
            wait: true,
            inline: false,
        },
        "grow_16k_natural" => Spec::Grow {
            children: 16000,
            wait: false,
            inline: false,
        },
        "grow_1k_inline" => Spec::Grow {
            children: 1000,
            wait: false,
            inline: true,
        },
        "grow_4k_inline" => Spec::Grow {
            children: 4000,
            wait: false,
            inline: true,
        },
        "grow_16k_inline" => Spec::Grow {
            children: 16000,
            wait: false,
            inline: true,
        },
        _ => return Err(format!("unknown row {row}").into()),
    })
}

fn keys(spec: Spec) -> &'static [&'static str] {
    match spec {
        Spec::Steady { .. } => &STEADY_KEYS,
        Spec::Create { .. } => &CREATE_KEYS,
        Spec::Grow { .. } => &GROW_KEYS,
    }
}

// ----- child -----

/// What the tracing layer recorded: open spans (last entry, busy time, entered on a pool thread)
/// and closed spans.
#[derive(Default)]
struct Trace {
    open: BTreeMap<u64, (Instant, Duration, bool)>,
    closed: Vec<Closed>,
}

/// A closed span: its name, its busy time, and whether it was entered on a thread of the
/// `AsyncComputeTaskPool` (an off-thread compound build) rather than inline.
struct Closed {
    name: &'static str,
    busy: Duration,
    pooled: bool,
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
            trace.closed.push(Closed { name, busy, pooled });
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

/// The closed spans named `name` since the last call, which clears every recorded closed span.
fn take_spans(trace: &Mutex<Trace>, name: &str) -> Vec<Duration> {
    let mut t = trace.lock().expect("trace");
    let spans = t
        .closed
        .iter()
        .filter(|c| c.name == name)
        .map(|c| c.busy)
        .collect();
    t.closed.clear();
    spans
}

fn closed_count(trace: &Mutex<Trace>, name: &str) -> usize {
    let t = trace.lock().expect("trace");
    t.closed.iter().filter(|c| c.name == name).count()
}

fn nanos(duration: Duration) -> u64 {
    u64::try_from(duration.as_nanos()).unwrap_or(u64::MAX)
}

/// Nearest-rank percentile of sorted samples.
fn percentile(sorted: &[u64], p: f64) -> u64 {
    if sorted.is_empty() {
        return 0;
    }
    let rank = (p * sorted.len() as f64).ceil() as usize;
    sorted[rank.clamp(1, sorted.len()) - 1]
}

/// An app whose every update runs exactly one fixed tick; no update has run yet.
fn base_app() -> App {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins);
    let timestep = app.world().resource::<Time<Fixed>>().timestep();
    app.insert_resource(TimeUpdateStrategy::ManualDuration(timestep));
    app
}

fn plugin_app(gravity: bool) -> Result<App, Error> {
    let world = if gravity {
        WorldSettings::default()
    } else {
        WorldSettings::default().gravity(oxijolt::Vec3::ZERO)
    };
    let settings = JoltSettings::new(world).with_compound_latency(NonZeroU32::MIN);
    let mut app = base_app();
    app.add_plugins(JoltPlugin::new(settings)?);
    Ok(app)
}

fn counters(app: &App) -> (u64, u64, u64, u64) {
    let d = app.world().resource::<JoltDiagnostics>();
    (
        d.prepares(),
        d.compound_rebuilds(),
        d.late_compound_builds(),
        d.stale_compound_builds(),
    )
}

/// One update that must run exactly one `Prepare`: (update time, Prepare span busy time).
fn measured_update(app: &mut App, trace: &Mutex<Trace>) -> Result<(u64, u64), Error> {
    let (prepares, ..) = counters(app);
    take_spans(trace, PREPARE_SPAN);
    let started = Instant::now();
    app.update();
    let update = started.elapsed();
    let (after, ..) = counters(app);
    if after != prepares + 1 {
        return Err(format!("GATE broken: {} Prepares in one update", after - prepares).into());
    }
    let spans = take_spans(trace, PREPARE_SPAN);
    let [prepare] = spans[..] else {
        return Err(format!("GATE broken: {} Prepare spans in one update", spans.len()).into());
    };
    Ok((nanos(update), nanos(prepare)))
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

fn root_position(index: usize) -> Vec3 {
    Vec3::new(
        (index % ROOT_COLUMNS) as f32 * ROOT_SPACING,
        0.0,
        (index / ROOT_COLUMNS) as f32 * ROOT_SPACING,
    )
}

/// A child's local position on a cube grid of `side` cells per axis.
fn block_position(index: usize, side: usize) -> Vec3 {
    let (x, z, y) = (index % side, (index / side) % side, index / (side * side));
    Vec3::new(x as f32, y as f32, z as f32) * PITCH
}

fn cube_side(n: usize) -> usize {
    (1..).find(|s| s * s * s >= n).unwrap_or(1)
}

/// Spawns one static root with `per_root` cube children, with `FixedChildPoses` when `fixed`;
/// returns the root and its first child.
fn spawn_block(
    world: &mut World,
    index: usize,
    per_root: usize,
    cube: &Collider,
    fixed: bool,
) -> (Entity, Entity) {
    let mut root = world.spawn((
        RigidBody::Static,
        Transform::from_translation(root_position(index)),
    ));
    if fixed {
        root.insert(FixedChildPoses);
    }
    let root = root.id();
    let side = cube_side(per_root);
    let cube = cube.clone();
    let mut children = world.spawn_batch((0..per_root).map(move |i| {
        (
            cube.clone(),
            Transform::from_translation(block_position(i, side)),
            ChildOf(root),
        )
    }));
    let first = children.next().expect("at least one child");
    drop(children);
    (root, first)
}

/// The components of `entity`'s archetype: names of the known public ones, the others by id, each
/// with its storage.
fn archetype_of(world: &World, entity: Entity) -> String {
    let components = world.components();
    let known = [
        (components.component_id::<Collider>(), "Collider"),
        (components.component_id::<Transform>(), "Transform"),
        (
            components.component_id::<GlobalTransform>(),
            "GlobalTransform",
        ),
        (
            components.component_id::<TransformTreeChanged>(),
            "TransformTreeChanged",
        ),
        (components.component_id::<ChildOf>(), "ChildOf"),
        (components.component_id::<RigidBody>(), "RigidBody"),
    ];
    let names: Vec<String> = world
        .entity(entity)
        .archetype()
        .components()
        .iter()
        .map(|&id| {
            let name = known
                .iter()
                .find(|(known, _)| *known == Some(id))
                .map_or_else(
                    || format!("internal#{}", id.index()),
                    |(_, n)| (*n).to_owned(),
                );
            let storage = match components.get_info(id).map(|info| info.storage_type()) {
                Some(StorageType::SparseSet) => "sparse",
                _ => "table",
            };
            format!("{name}:{storage}")
        })
        .collect();
    format!("{}[{}]", names.len(), names.join(","))
}

fn child(row: &str) -> Result<String, Error> {
    let (scalars, series) = match spec(row)? {
        Spec::Steady { per_root, fixed } => steady(per_root, fixed)?,
        Spec::Create {
            per_root,
            bare,
            fixed,
        } => create(per_root, bare, fixed)?,
        Spec::Grow {
            children,
            wait,
            inline,
        } => grow::grow(children, wait, inline)?,
    };
    let mut text = format!("{MAGIC}\nrow {row}\n");
    for (key, value) in scalars {
        writeln!(text, "{key} {value}")?;
    }
    text.push_str(&series);
    text.push_str("end\n");
    Ok(text)
}

type Scalars = Vec<(&'static str, String)>;

fn steady(per_root: usize, fixed: bool) -> Result<(Scalars, String), Error> {
    let trace = install_trace()?;
    let mut app = plugin_app(false)?;
    app.update(); // starts the clock
    let cube = Collider::cuboid(Vec3::splat(HALF))?;
    let mut roots = Vec::with_capacity(ROOTS);
    let mut sample = None;
    for index in 0..ROOTS {
        let (root, first) = spawn_block(app.world_mut(), index, per_root, &cube, fixed);
        roots.push(root);
        sample.get_or_insert(first);
    }
    let sample = sample.ok_or("GATE broken: no child")?;
    let settle_updates = settle(&mut app, &trace, &roots, per_root)?;
    let (_, rebuilds, ..) = counters(&app);
    let mut prepare = Vec::with_capacity(MEASURED);
    let mut update = Vec::with_capacity(MEASURED);
    let mut scanned = Vec::with_capacity(MEASURED);
    for _ in 0..MEASURED {
        let (u, p) = measured_update(&mut app, &trace)?;
        update.push(u);
        prepare.push(p);
        scanned.push(
            app.world()
                .resource::<JoltDiagnostics>()
                .compound_children_scanned(),
        );
    }
    let (_, rebuilds_after, ..) = counters(&app);
    prepare.sort_unstable();
    update.sort_unstable();
    Ok((
        vec![
            ("children", (ROOTS * per_root).to_string()),
            ("roots", ROOTS.to_string()),
            ("archetype", archetype_of(app.world(), sample)),
            ("settle_updates", settle_updates.to_string()),
            ("measured", MEASURED.to_string()),
            ("prepare_p50_ns", percentile(&prepare, 0.5).to_string()),
            ("prepare_p95_ns", percentile(&prepare, 0.95).to_string()),
            ("prepare_max_ns", percentile(&prepare, 1.0).to_string()),
            ("update_p50_ns", percentile(&update, 0.5).to_string()),
            ("update_p95_ns", percentile(&update, 0.95).to_string()),
            ("update_max_ns", percentile(&update, 1.0).to_string()),
            ("rebuilds_measured", (rebuilds_after - rebuilds).to_string()),
            (
                "scanned_min",
                scanned.iter().min().unwrap_or(&0).to_string(),
            ),
            (
                "scanned_max",
                scanned.iter().max().unwrap_or(&0).to_string(),
            ),
        ],
        String::new(),
    ))
}

/// Updates until every root has its body with `per_root` children and the compound counters did
/// not change for `STABLE_FOR` updates; returns the updates it took.
fn settle(
    app: &mut App,
    trace: &Mutex<Trace>,
    roots: &[Entity],
    per_root: usize,
) -> Result<usize, Error> {
    let mut stable = 0;
    let mut last = None;
    for updates in 1..=SETTLE_CAP {
        app.update();
        take_spans(trace, PREPARE_SPAN);
        let (_, rebuilds, late, stale) = counters(app);
        let bodies = count_bodies(app, roots)?;
        let now = (rebuilds, late, stale);
        if bodies == roots.len() && last == Some(now) {
            stable += 1;
        } else {
            stable = 0;
        }
        last = Some(now);
        if stable >= STABLE_FOR {
            let children = app.world().get::<Children>(roots[0]).map_or(0, |c| c.len());
            if children != per_root {
                return Err(format!("GATE broken: a root has {children} children").into());
            }
            return Ok(updates);
        }
    }
    Err("GATE broken: the world did not settle".into())
}

fn create(per_root: usize, bare: bool, fixed: bool) -> Result<(Scalars, String), Error> {
    let trace = install_trace()?;
    let mut app = if bare { base_app() } else { plugin_app(false)? };
    app.update(); // starts the clock
    let cube = Collider::cuboid(Vec3::splat(HALF))?;
    let mut roots = Vec::with_capacity(ROOTS);
    let mut sample = None;
    let mut series = String::new();
    let mut index = 0usize;
    let mut cumulative = 0usize;
    let mut late_before = if bare { 0 } else { counters(&app).2 };
    while roots.len() < ROOTS {
        let count = ROOTS_PER_UPDATE.min(ROOTS - roots.len());
        let started = Instant::now();
        for _ in 0..count {
            let (root, first) = spawn_block(app.world_mut(), roots.len(), per_root, &cube, fixed);
            roots.push(root);
            sample.get_or_insert(first);
        }
        let spawn = nanos(started.elapsed());
        cumulative += count * per_root;
        let (update, prepare) = if bare {
            let started = Instant::now();
            app.update();
            (nanos(started.elapsed()), 0)
        } else {
            measured_update(&mut app, &trace)?
        };
        let late = if bare { 0 } else { counters(&app).2 };
        writeln!(
            series,
            "s {index} {cumulative} {spawn} {update} {prepare} {}",
            late - late_before
        )?;
        late_before = late;
        index += 1;
    }
    let spawn_updates = index;
    if bare {
        for _ in 0..BARE_DRAIN {
            let started = Instant::now();
            app.update();
            writeln!(
                series,
                "s {index} {cumulative} 0 {} 0 0",
                nanos(started.elapsed())
            )?;
            index += 1;
        }
    } else {
        let mut stable = 0;
        let mut last = None;
        loop {
            if index - spawn_updates >= SETTLE_CAP {
                return Err("GATE broken: the world did not settle".into());
            }
            let (update, prepare) = measured_update(&mut app, &trace)?;
            let (_, rebuilds, late, stale) = counters(&app);
            writeln!(
                series,
                "s {index} {cumulative} 0 {update} {prepare} {}",
                late - late_before
            )?;
            late_before = late;
            index += 1;
            let now = (rebuilds, late, stale);
            if count_bodies(&mut app, &roots)? == roots.len() && last == Some(now) {
                stable += 1;
            } else {
                stable = 0;
            }
            last = Some(now);
            if stable >= STABLE_FOR {
                break;
            }
        }
    }
    let sample = sample.ok_or("GATE broken: no child")?;
    Ok((
        vec![
            ("children", cumulative.to_string()),
            ("roots", ROOTS.to_string()),
            ("archetype", archetype_of(app.world(), sample)),
            ("spawn_updates", spawn_updates.to_string()),
            ("drain_updates", (index - spawn_updates).to_string()),
        ],
        series,
    ))
}
