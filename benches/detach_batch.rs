//! The cost of one detach batch: a parent with its own cube and 1500 cube children, from which
//! one command, or 1000 dynamic `DetachCollider` commands queued in one update, commit in one
//! `Prepare` with one parent rebuild.
//!
//! Rows on a static parent with 1500 children: `n1` (one command), `n1000_ready` (the batch build
//! finished off-thread before the commit tick), `n1000_inline` (every `AsyncComputeTaskPool` thread
//! is parked, so the build runs inline in the commit `Prepare`) and `n1000_one_failure` (one target
//! has a zero `Mass`, so its creation fails and the parent's remainder is built inline from the
//! created outputs).
//!
//! Rows `m<members>_n<commands>[_one_failure]` run 16 commands on a static parent of 256 or 1024
//! children; the `moving_` rows run the same batches (and the 1000-command ones of 1500 children)
//! on a dynamic parent that moves and spins with gravity off, where every output's settings are
//! checked natively (`check_body`) and then one final remainder (`check_shape`). A `_one_failure`
//! row gives its middle target a zero `Mass`, which its settings check refuses. The table ends
//! with each moving row's `Prepare` median over its static counterpart's.
//!
//! Row `moving_m1500_n1000_fallback` measures the fallback: the root's own cube and the 500 kept
//! children are cubes of half 0.0005 m (1e-6 kg each), so the final remainder (5.01e-4 kg, below
//! `MIN_MASS`) is refused, and the commands run one by one. Every remainder before the last
//! holds a target cube and is accepted: 999 commits, the last command fails with
//! `RemainderRefused`; 999 remainder builds and 1000 remainder checks (the last command's
//! remainder is the final one, whose refusal is reused). It has no static counterpart.
//!
//! The breakdown comes from the plugin's own instrumentation, read by a tracing layer: the
//! `oxijolt_bevy_prepare` span of the commit update (the whole `Prepare`), the
//! `oxijolt_bevy_compound_build` span of the batch build, and the `oxijolt_bevy::detach_profile`
//! event (body creations, parent `set_shape`, inline remainder builds, native remainder and
//! settings checks, broad-phase optimisation). "rest" is `Prepare` minus those parts (and minus
//! the build when it ran inline).
//!
//! Run with `cargo bench --bench detach_batch`. The parent process runs every row and repetition in
//! a fresh child process of this executable and prints a table; the raw child reports go to
//! `target/bench/detach_batch-<profile>.txt`. The child reads `OXIJOLT_BEVY_BENCH=<row>` and writes
//! its report to `OXIJOLT_BEVY_BENCH_OUT`.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use bevy::ecs::system::RunSystemOnce;
use bevy::log::tracing::field::{Field, Visit};
use bevy::log::tracing::span::{Attributes, Id};
use bevy::log::tracing::{Event, Subscriber};
use bevy::log::tracing_subscriber::layer::{Context, Layer, SubscriberExt};
use bevy::log::tracing_subscriber::registry::LookupSpan;
use bevy::prelude::*;
use bevy::tasks::AsyncComputeTaskPool;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{QueryFilter, RVec3, RayCast, Real, WorldSettings};
use oxijolt_bevy::{
    AngularVelocity, Collider, DetachCollider, DetachError, DetachFailed, JoltDiagnostics,
    JoltEntities, JoltPlugin, JoltSettings, JoltWorld, LinearVelocity, Mass, RigidBody,
};

const SPEC_ENV: &str = "OXIJOLT_BEVY_BENCH";
const OUT_ENV: &str = "OXIJOLT_BEVY_BENCH_OUT";
const ROWS: [&str; 15] = [
    "n1",
    "n1000_ready",
    "n1000_inline",
    "n1000_one_failure",
    "m256_n16",
    "m256_n16_one_failure",
    "m1024_n16",
    "m1024_n16_one_failure",
    "moving_m256_n16",
    "moving_m256_n16_one_failure",
    "moving_m1024_n16",
    "moving_m1024_n16_one_failure",
    "moving_m1500_n1000",
    "moving_m1500_n1000_one_failure",
    "moving_m1500_n1000_fallback",
];
/// Each moving row and its static counterpart (same children, commands and failure).
const PAIRS: [(&str, &str); 6] = [
    ("moving_m256_n16", "m256_n16"),
    ("moving_m256_n16_one_failure", "m256_n16_one_failure"),
    ("moving_m1024_n16", "m1024_n16"),
    ("moving_m1024_n16_one_failure", "m1024_n16_one_failure"),
    ("moving_m1500_n1000", "n1000_ready"),
    ("moving_m1500_n1000_one_failure", "n1000_one_failure"),
];
const REPETITIONS: usize = 5;
const PITCH: f32 = 0.6;
const HALF: f32 = 0.25;
/// The half extent of the fallback row's root cube and kept children (1e-6 kg each).
const TINY_HALF: f32 = 0.0005;
const BUILD_SPAN: &str = "oxijolt_bevy_compound_build";
const PREPARE_SPAN: &str = "oxijolt_bevy_prepare";
const PROFILE_TARGET: &str = "oxijolt_bevy::detach_profile";
const KEYS: [&str; 22] = [
    "row",
    "children",
    "commands",
    "commits",
    "failures",
    "build_inline",
    "build_ns",
    "prepare_ns",
    "create_ns",
    "set_shape_ns",
    "remainder_ns",
    "check_ns",
    "checks",
    "body_check_ns",
    "body_checks",
    "fallback_commits",
    "fallback_outputs",
    "optimize_ns",
    "rest_ns",
    "step_ns",
    "update_ns",
    "created",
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

// ----- parent -----

/// One child's report, parsed.
struct Run {
    values: BTreeMap<String, String>,
}

impl Run {
    fn get(&self, key: &str) -> &str {
        self.values.get(key).map_or("", String::as_str)
    }

    /// A numeric value; `decode` checked that every key holds digits.
    fn ns(&self, key: &str) -> u64 {
        self.get(key)
            .parse()
            .unwrap_or_else(|_| panic!("GATE broken: {key} is not a decoded number"))
    }
}

fn parent() -> Result<(), Error> {
    let exe = std::env::current_exe()?;
    let tmp = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    let mut raw = String::new();
    let mut runs = Vec::new();
    for repetition in 0..REPETITIONS {
        for row in ROWS {
            let out = tmp.join(format!("detach_batch-{}.txt", std::process::id()));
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
            let run = decode(&text).map_err(|e| format!("child {row}: {e}"))?;
            if run.get("row") != row {
                return Err(format!("child {row} reported another row").into());
            }
            println!(
                "repetition {repetition} {row}: prepare {} us",
                run.ns("prepare_ns") / 1000
            );
            writeln!(raw, "# repetition {repetition}")?;
            raw.push_str(&text);
            runs.push(run);
        }
    }
    let table = summary(&runs);
    println!("\n{table}");
    let dir = tmp.parent().unwrap_or(Path::new(".")).join("bench");
    std::fs::create_dir_all(&dir)?;
    let file = dir.join(format!("detach_batch-{}.txt", profile()));
    std::fs::write(&file, format!("{raw}\n{table}"))?;
    println!("raw reports: {}", file.display());
    Ok(())
}

/// Strict codec: magic line, every key once in `KEYS` order, then `end`.
fn decode(text: &str) -> Result<Run, String> {
    let mut lines = text.lines();
    if lines.next() != Some("detachbench 1") {
        return Err("bad magic line".into());
    }
    let mut values = BTreeMap::new();
    for key in KEYS {
        let line = lines.next().ok_or_else(|| format!("missing {key}"))?;
        let value = line
            .strip_prefix(key)
            .and_then(|rest| rest.strip_prefix(' '))
            .ok_or_else(|| format!("expected {key}, got {line:?}"))?;
        if key != "row" && !(!value.is_empty() && value.bytes().all(|b| b.is_ascii_digit())) {
            return Err(format!("bad value for {key}: {value:?}"));
        }
        values.insert(key.to_owned(), value.to_owned());
    }
    if lines.next() != Some("end") || lines.next().is_some() {
        return Err("expected end as the last line".into());
    }
    Ok(Run { values })
}

/// Median and max of each column per row, in milliseconds.
fn summary(runs: &[Run]) -> String {
    let columns = [
        ("build", "build_ns"),
        ("Prepare", "prepare_ns"),
        ("creations", "create_ns"),
        ("set_shape", "set_shape_ns"),
        ("remainder", "remainder_ns"),
        ("check", "check_ns"),
        ("body check", "body_check_ns"),
        ("optimize", "optimize_ns"),
        ("rest", "rest_ns"),
        ("Step", "step_ns"),
        ("update", "update_ns"),
    ];
    let mut table = format!(
        "profile {}, {REPETITIONS} repetitions, one child process each; \
         median / max in milliseconds\n\n| row | commits | failures | build inline | checks | \
         body checks | fallback outputs |",
        profile()
    );
    for (name, _) in columns {
        write!(table, " {name} |").expect("a string");
    }
    table.push_str("\n|---|---|---|---|---|---|---|");
    table.push_str(&"---|".repeat(columns.len()));
    table.push('\n');
    let ms = |ns: u64| format!("{:.3}", ns as f64 / 1e6);
    let median = |row: &str, key: &str| {
        let mut samples: Vec<u64> = runs
            .iter()
            .filter(|r| r.get("row") == row)
            .map(|r| r.ns(key))
            .collect();
        samples.sort_unstable();
        samples.get(samples.len() / 2).copied()
    };
    for row in ROWS {
        let group: Vec<&Run> = runs.iter().filter(|r| r.get("row") == row).collect();
        let Some(first) = group.first() else {
            continue;
        };
        write!(
            table,
            "| {row} | {} | {} | {} | {} | {} | {} |",
            first.get("commits"),
            first.get("failures"),
            if first.get("build_inline") == "1" {
                "yes"
            } else {
                "no"
            },
            first.get("checks"),
            first.get("body_checks"),
            first.get("fallback_outputs"),
        )
        .expect("a string");
        for (_, key) in columns {
            let mut samples: Vec<u64> = group.iter().map(|r| r.ns(key)).collect();
            samples.sort_unstable();
            let median = samples[samples.len() / 2];
            let max = samples[samples.len() - 1];
            write!(table, " {} / {} |", ms(median), ms(max)).expect("a string");
        }
        table.push('\n');
    }
    table.push_str(
        "\n| moving row | static row | Prepare median ratio | at most 2x |\n|---|---|---|---|\n",
    );
    for (moving, fixed) in PAIRS {
        if let (Some(m), Some(f)) = (median(moving, "prepare_ns"), median(fixed, "prepare_ns")) {
            let ratio = m as f64 / f.max(1) as f64;
            let gate = if ratio <= 2.0 { "yes" } else { "no" };
            writeln!(table, "| {moving} | {fixed} | {ratio:.2} | {gate} |").expect("a string");
        }
    }
    table
}

// ----- child -----

/// What the tracing layer recorded: open spans, closed spans (name, busy time) and detach profiles.
#[derive(Default)]
struct Trace {
    open: BTreeMap<u64, (Instant, Duration)>,
    closed: Vec<(&'static str, Duration)>,
    profiles: Vec<BTreeMap<String, u64>>,
}

struct Timing(Arc<Mutex<Trace>>);

struct Fields(BTreeMap<String, u64>);

impl Visit for Fields {
    fn record_u64(&mut self, field: &Field, value: u64) {
        self.0.insert(field.name().to_owned(), value);
    }

    fn record_debug(&mut self, _: &Field, _: &dyn std::fmt::Debug) {}
}

impl<S: Subscriber + for<'a> LookupSpan<'a>> Layer<S> for Timing {
    fn on_new_span(&self, _: &Attributes<'_>, id: &Id, _: Context<'_, S>) {
        let mut trace = self.0.lock().expect("trace");
        trace
            .open
            .insert(id.into_u64(), (Instant::now(), Duration::ZERO));
    }

    fn on_enter(&self, id: &Id, _: Context<'_, S>) {
        if let Some(entry) = self.0.lock().expect("trace").open.get_mut(&id.into_u64()) {
            entry.0 = Instant::now();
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
        if let (Some(name), Some((_, busy))) = (name, trace.open.remove(&id.into_u64())) {
            trace.closed.push((name, busy));
        }
    }

    fn on_event(&self, event: &Event<'_>, _: Context<'_, S>) {
        if event.metadata().target() == PROFILE_TARGET {
            let mut fields = Fields(BTreeMap::new());
            event.record(&mut fields);
            self.0.lock().expect("trace").profiles.push(fields.0);
        }
    }
}

#[derive(Resource, Default)]
struct Failures(Vec<DetachFailed>);

fn collect_failures(mut reader: MessageReader<DetachFailed>, mut failures: ResMut<Failures>) {
    failures.0.extend(reader.read().cloned());
}

/// Parks every thread of `AsyncComputeTaskPool` for the rest of the process.
fn park_async_pool() -> Result<(), Error> {
    static PARKED: AtomicUsize = AtomicUsize::new(0);
    let pool = AsyncComputeTaskPool::get();
    let threads = pool.thread_num();
    if threads == 0 {
        return Err("GATE broken: the async compute pool has no thread".into());
    }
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
        if start.elapsed() > Duration::from_secs(10) {
            return Err("GATE broken: the async compute threads did not park".into());
        }
        std::thread::yield_now();
    }
    Ok(())
}

fn count_bodies(app: &mut App, targets: Vec<Entity>) -> Result<usize, Error> {
    let count = app
        .world_mut()
        .run_system_once(move |bodies: JoltEntities| {
            targets
                .iter()
                .filter(|&&target| bodies.body_of(target).is_some())
                .count()
        });
    count.map_err(|error| format!("{error:?}").into())
}

/// What a row runs: the children's grid (x, y, z counts), the commands, whether the parent moves,
/// whether one target's settings fail, whether the final remainder is refused (the fallback) and
/// whether the build runs inline.
struct Spec {
    grid: [usize; 3],
    commands: usize,
    moving: bool,
    failing: bool,
    fallback: bool,
    inline: bool,
}

impl Spec {
    fn of(row: &str) -> Result<Self, Error> {
        let moving = row.starts_with("moving_");
        let base = row.strip_prefix("moving_").unwrap_or(row);
        let failing = base.ends_with("_one_failure");
        let base = base.strip_suffix("_one_failure").unwrap_or(base);
        let fallback = moving && base.ends_with("_fallback");
        let base = if fallback {
            base.strip_suffix("_fallback").unwrap_or(base)
        } else {
            base
        };
        let (grid, commands) = match base {
            "n1" => ([15, 10, 10], 1),
            "n1000" | "n1000_ready" | "n1000_inline" | "m1500_n1000" => ([15, 10, 10], 1000),
            "m256_n16" => ([8, 4, 8], 16),
            "m1024_n16" => ([16, 4, 16], 16),
            _ => return Err(format!("unknown row {row}").into()),
        };
        Ok(Self {
            grid,
            commands,
            moving,
            failing,
            fallback,
            inline: base == "n1000_inline",
        })
    }

    fn children(&self) -> usize {
        self.grid.iter().product()
    }

    /// The commands expected to fail: the zero-`Mass` target, or the fallback's last command.
    fn failures(&self) -> usize {
        usize::from(self.failing || self.fallback)
    }

    /// Whether `error` is the failure this row expects.
    fn expected_error(&self, error: &DetachError) -> bool {
        if self.fallback {
            matches!(error, DetachError::RemainderRefused(_))
        } else {
            matches!(error, DetachError::Native(_))
        }
    }

    /// The native remainder checks of the commit: one final remainder for a moving parent, one
    /// per command in the fallback (the last reuses the final verdict), none for a static one.
    fn checks(&self) -> u64 {
        match (self.moving, self.fallback) {
            (false, _) => 0,
            (true, false) => 1,
            (true, true) => self.commands as u64,
        }
    }
}

fn child_position(grid: [usize; 3], index: usize) -> Vec3 {
    // y outermost, so low indices are the bottom layers.
    let [nx, _, nz] = grid;
    let (y, rest) = (index / (nx * nz), index % (nx * nz));
    let (x, z) = (rest / nz, rest % nz);
    Vec3::new(
        2.0 + x as f32 * PITCH,
        1.0 + y as f32 * PITCH,
        z as f32 * PITCH,
    )
}

fn child(row: &str) -> Result<String, Error> {
    let spec = Spec::of(row)?;
    let (commands, children_count) = (spec.commands, spec.children());
    let trace = Arc::new(Mutex::new(Trace::default()));
    bevy::log::tracing::subscriber::set_global_default(
        bevy::log::tracing_subscriber::registry().with(Timing(Arc::clone(&trace))),
    )?;
    let world = if spec.moving {
        WorldSettings::default().gravity(oxijolt::Vec3::ZERO)
    } else {
        WorldSettings::default()
    };
    let settings = JoltSettings::new(world).with_compound_latency(std::num::NonZeroU32::MIN);
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings)?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1))
        .init_resource::<Failures>()
        .add_systems(FixedLast, collect_failures);
    app.update(); // starts the clock; no tick

    let cube = Collider::cuboid(Vec3::splat(HALF))?;
    // The same collider as the targets' except in the fallback row, so the other rows build
    // exactly what they built before.
    let kept_cube = if spec.fallback {
        Collider::cuboid(Vec3::splat(TINY_HALF))?
    } else {
        cube.clone()
    };
    let root = if spec.moving {
        app.world_mut()
            .spawn((
                RigidBody::Dynamic,
                kept_cube.clone(),
                Transform::IDENTITY,
                LinearVelocity(Vec3::new(1.0, 0.5, 0.0)),
                AngularVelocity(Vec3::new(0.0, 0.5, 0.2)),
            ))
            .id()
    } else {
        app.world_mut()
            .spawn((RigidBody::Static, cube.clone(), Transform::IDENTITY))
            .id()
    };
    let children: Vec<Entity> = (0..children_count)
        .map(|index| {
            let collider = if index < children_count - commands {
                kept_cube.clone()
            } else {
                cube.clone()
            };
            app.world_mut()
                .spawn((
                    collider,
                    Transform::from_translation(child_position(spec.grid, index)),
                    ChildOf(root),
                ))
                .id()
        })
        .collect();
    // Prime: the root gets its compound body and the latest geometry.
    for _ in 0..10 {
        app.update();
    }
    if count_bodies(&mut app, vec![root])? != 1 {
        return Err("GATE broken: the root has no body".into());
    }
    // The last `commands` children by spawn order (the top layers).
    let targets: Vec<Entity> = children[children_count - commands..].to_vec();
    if spec.failing {
        app.world_mut()
            .entity_mut(targets[commands / 2])
            .insert(Mass(0.0));
        app.update();
    }
    if spec.inline {
        park_async_pool()?;
    }
    let diagnostics = |app: &App| {
        let d = app.world().resource::<JoltDiagnostics>();
        (
            d.compound_rebuilds(),
            d.late_compound_builds(),
            d.detach_fallback_commits(),
            d.detach_fallback_outputs(),
        )
    };
    let (rebuilds, late, fallbacks, fallback_outputs) = diagnostics(&app);
    let native_bodies = app.world().resource::<JoltWorld>().body_count();
    let builds_closed = |trace: &Mutex<Trace>| {
        trace
            .lock()
            .expect("trace")
            .closed
            .iter()
            .filter(|(name, _)| *name == BUILD_SPAN)
            .count()
    };
    let closed_before = builds_closed(&trace);

    // The request update: every command is validated and the batch build is requested.
    for &target in &targets {
        app.world_mut()
            .commands()
            .entity(target)
            .queue(DetachCollider {
                motion: RigidBody::Dynamic,
            });
    }
    app.update();
    if count_bodies(&mut app, targets.clone())? != 0 {
        return Err("GATE broken: a command committed in its request update".into());
    }
    if !spec.inline {
        let start = Instant::now();
        while builds_closed(&trace) == closed_before {
            if start.elapsed() > Duration::from_secs(10) {
                return Err("GATE broken: the batch build never finished off-thread".into());
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    }
    // The off-thread build of the batch, if it ran; then the commit update.
    let off_thread = {
        let mut t = trace.lock().expect("trace");
        let build = t
            .closed
            .iter()
            .filter(|(name, _)| *name == BUILD_SPAN)
            .nth(closed_before)
            .map(|(_, busy)| *busy);
        t.closed.clear();
        t.profiles.clear();
        build
    };
    let started = Instant::now();
    app.update();
    let update = started.elapsed();
    let step = app
        .world()
        .resource::<JoltDiagnostics>()
        .last_step_duration();

    let (rebuilds_after, late_after, fallbacks_after, fallback_outputs_after) = diagnostics(&app);
    let inline = spec.inline;
    if late_after - late != u64::from(inline) {
        return Err(format!("GATE broken: {} late builds", late_after - late).into());
    }
    if rebuilds_after - rebuilds != 1 {
        return Err(format!("{} publications", rebuilds_after - rebuilds).into());
    }
    let (fallbacks, fallback_outputs) = (
        fallbacks_after - fallbacks,
        fallback_outputs_after - fallback_outputs,
    );
    let expected_fallback = if spec.fallback {
        (1, commands as u64)
    } else {
        (0, 0)
    };
    if (fallbacks, fallback_outputs) != expected_fallback {
        return Err(format!("{fallbacks} fallbacks over {fallback_outputs} commands").into());
    }
    let failing = spec.failures();
    let commits = count_bodies(&mut app, targets.clone())?;
    let failed = &app.world().resource::<Failures>().0;
    let failures = failed.len();
    if commits != commands - failing || failures != failing {
        return Err(format!("{commits} commits, {failures} failures").into());
    }
    if let Some(unexpected) = failed.iter().find(|f| !spec.expected_error(&f.error)) {
        return Err(format!("unexpected failure {unexpected:?}").into());
    }
    let native_after = app.world().resource::<JoltWorld>().body_count();
    if native_after as usize != native_bodies as usize + commits {
        return Err(format!("native bodies {native_bodies} -> {native_after}").into());
    }
    // A remaining child is still hit on the parent, from below.
    let pose = app
        .world()
        .get::<Transform>(root)
        .copied()
        .ok_or("GATE broken: the root has no Transform")?;
    let at = pose.transform_point(child_position(spec.grid, 0));
    let cast = RayCast::new(
        RVec3::new(at.x as Real, -10.0, at.z as Real),
        oxijolt::Vec3::new(0.0, 20.0, 0.0),
    );
    let hit = app
        .world()
        .resource::<JoltWorld>()
        .cast_ray(&cast, &QueryFilter::new())?
        .ok_or("GATE broken: the ray missed the parent")?;
    let parent_body = app
        .world_mut()
        .run_system_once(move |bodies: JoltEntities| bodies.body_of(root))
        .map_err(|error| format!("{error:?}"))?;
    if Some(hit.body) != parent_body {
        return Err("the remaining child is not on the parent".into());
    }

    let t = trace.lock().expect("trace");
    let span = |name: &str| {
        t.closed
            .iter()
            .filter(|(n, _)| *n == name)
            .map(|(_, busy)| *busy)
            .collect::<Vec<_>>()
    };
    let prepares = span(PREPARE_SPAN);
    let [prepare] = prepares[..] else {
        return Err(format!("{} Prepare spans in the commit update", prepares.len()).into());
    };
    let inline_builds = span(BUILD_SPAN);
    if inline_builds.len() != usize::from(inline) {
        return Err(format!("{} builds in the commit update", inline_builds.len()).into());
    }
    let build = if inline {
        inline_builds[0]
    } else {
        off_thread.ok_or("GATE broken: no off-thread build")?
    };
    let [profile] = &t.profiles[..] else {
        return Err(format!("{} detach profiles in the commit update", t.profiles.len()).into());
    };
    let field = |name: &str| profile.get(name).copied().ok_or(format!("no {name}"));
    let created = field("created")?;
    if field("batches")? != 1 || created != commits as u64 {
        return Err(format!("profile {profile:?}").into());
    }
    let checks = field("checks")?;
    if checks != spec.checks() {
        return Err(format!("GATE broken: {checks} remainder checks").into());
    }
    let body_checks = field("body_checks")?;
    let expected_body_checks = if spec.moving { commands as u64 } else { 0 };
    if body_checks != expected_body_checks {
        return Err(format!("GATE broken: {body_checks} settings checks").into());
    }
    let profile_fallback = (field("fallback_commits")?, field("fallback_outputs")?);
    if profile_fallback != expected_fallback {
        return Err(format!("GATE broken: profile fallback {profile_fallback:?}").into());
    }
    let parts = [
        field("create_ns")?,
        field("set_shape_ns")?,
        field("remainder_ns")?,
        field("check_ns")?,
        field("body_check_ns")?,
        field("optimize_ns")?,
    ];
    let prepare_ns = u64::try_from(prepare.as_nanos())?;
    let inline_ns = if inline {
        u64::try_from(build.as_nanos())?
    } else {
        0
    };
    let rest = prepare_ns.saturating_sub(parts.iter().sum::<u64>() + inline_ns);
    let values = [
        row.to_owned(),
        children_count.to_string(),
        commands.to_string(),
        commits.to_string(),
        failures.to_string(),
        u8::from(inline).to_string(),
        build.as_nanos().to_string(),
        prepare_ns.to_string(),
        parts[0].to_string(),
        parts[1].to_string(),
        parts[2].to_string(),
        parts[3].to_string(),
        checks.to_string(),
        parts[4].to_string(),
        body_checks.to_string(),
        profile_fallback.0.to_string(),
        profile_fallback.1.to_string(),
        parts[5].to_string(),
        rest.to_string(),
        step.as_nanos().to_string(),
        update.as_nanos().to_string(),
        created.to_string(),
    ];
    let mut report = String::from("detachbench 1\n");
    for (key, value) in KEYS.iter().zip(values) {
        writeln!(report, "{key} {value}")?;
    }
    report.push_str("end\n");
    Ok(report)
}
