//! The cost of leaf body creation and removal in `Prepare`, and what the creation budget and the
//! broad-phase optimize threshold do to the worst tick of a 2400-body burst.
//!
//! World: 4000 static cubes (half extent 0.25 m) on an 80 x 50 grid at 0.6 m pitch, 20 m below the
//! bursts, created and optimized before the measured updates. Jolt's own gravity; nothing touches
//! during the measured ticks.
//!
//! Rows (each measured tick is one update with one fixed tick: `Prepare`, then the step):
//! - `create1`, `create2400`: one, or 2400, dynamic cubes spawned in one update, no budget.
//! - `create2400_scaled`: the same with `Transform.scale` 0.5 (each body gets a scaled shape).
//! - `create2400_budget{250,500,1000}`: the burst under `with_creation_budget(n)`; every drain tick
//!   is measured.
//! - `create2400_optimize_after1000`: the burst with `with_broad_phase_optimize_after_bodies(1000)`:
//!   the broad phase is optimized at the end of the burst `Prepare`, before the first step.
//! - `remove1`, `remove915`: one, or 915, dynamic cubes despawned in one update.
//! - `leaf_to_child1`, `leaf_to_child915`: dynamic cubes merged into a static root with
//!   `InlineCompoundBuilds` in one update (`RigidBody` removed, `ChildOf(root)` inserted): each leaf
//!   body is removed and its collider becomes a child of the root's geometry in the same `Prepare`.
//! - `idle`: nothing changes; the reference tick of the world.
//!
//! The breakdown comes from the plugin's own instrumentation, read by a tracing layer: the
//! `oxijolt_bevy_prepare` span (the whole `Prepare`) and the `oxijolt_bevy::body_profile` event
//! (`create_ns`, `remove_ns`, `optimize_ns`, `gather_ns`); the step is
//! `JoltDiagnostics::last_step_duration`.
//!
//! Run with `cargo bench --bench body_budget`. The parent process runs every row and repetition in a
//! fresh child process of this executable and prints a table; the raw child reports go to
//! `target/bench/body_budget-<profile>.txt`. The child reads `OXIJOLT_BEVY_BENCH=<row>` and writes
//! its report to `OXIJOLT_BEVY_BENCH_OUT`.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::num::NonZeroU32;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use bevy::ecs::system::RunSystemOnce;
use bevy::log::tracing::field::{Field, Visit};
use bevy::log::tracing::span::{Attributes, Id};
use bevy::log::tracing::{Event, Subscriber};
use bevy::log::tracing_subscriber::layer::{Context, Layer, SubscriberExt};
use bevy::log::tracing_subscriber::registry::LookupSpan;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::WorldSettings;
use oxijolt_bevy::{
    Collider, InlineCompoundBuilds, JoltDiagnostics, JoltEntities, JoltPlugin, JoltSettings,
    JoltWorld, RigidBody,
};

const SPEC_ENV: &str = "OXIJOLT_BEVY_BENCH";
const OUT_ENV: &str = "OXIJOLT_BEVY_BENCH_OUT";
const ROWS: [&str; 12] = [
    "create1",
    "create2400",
    "create2400_scaled",
    "create2400_budget250",
    "create2400_budget500",
    "create2400_budget1000",
    "create2400_optimize_after1000",
    "remove1",
    "remove915",
    "leaf_to_child1",
    "leaf_to_child915",
    "idle",
];
const REPETITIONS: usize = 5;
const STATICS: usize = 4000;
const PITCH: f32 = 0.6;
const HALF: f32 = 0.25;
const PREPARE_SPAN: &str = "oxijolt_bevy_prepare";
const PROFILE_TARGET: &str = "oxijolt_bevy::body_profile";
const KEYS: [&str; 15] = [
    "row",
    "ticks",
    "created",
    "removed",
    "optimizations",
    "prepare_max_ns",
    "step_first_ns",
    "worst_ns",
    "sum_ns",
    "create_ns",
    "remove_ns",
    "optimize_ns",
    "gather_max_ns",
    "gather_sum_ns",
    "prepare_first_ns",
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
    fn n(&self, key: &str) -> u64 {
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
            let out = tmp.join(format!("body_budget-{}.txt", std::process::id()));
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
                "repetition {repetition} {row}: worst tick {} us",
                run.n("worst_ns") / 1000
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
    let file = dir.join(format!("body_budget-{}.txt", profile()));
    std::fs::write(&file, format!("{raw}\n{table}"))?;
    println!("raw reports: {}", file.display());
    Ok(())
}

/// Strict codec: magic line, every key once in `KEYS` order, then `end`.
fn decode(text: &str) -> Result<Run, String> {
    let mut lines = text.lines();
    if lines.next() != Some("bodybudgetbench 1") {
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

/// The median of `key` over the runs of `row`.
fn median(runs: &[Run], row: &str, key: &str) -> Option<u64> {
    let mut samples: Vec<u64> = runs
        .iter()
        .filter(|r| r.get("row") == row)
        .map(|r| r.n(key))
        .collect();
    samples.sort_unstable();
    samples.get(samples.len() / 2).copied()
}

/// Median and max of each column per row, in milliseconds, then the derived per-body costs.
fn summary(runs: &[Run]) -> String {
    let columns = [
        ("worst tick", "worst_ns"),
        ("sum", "sum_ns"),
        ("Prepare (first)", "prepare_first_ns"),
        ("Prepare (max)", "prepare_max_ns"),
        ("step (first)", "step_first_ns"),
        ("creations", "create_ns"),
        ("removals", "remove_ns"),
        ("optimize", "optimize_ns"),
        ("gather (max)", "gather_max_ns"),
    ];
    let mut table = format!(
        "profile {}, {REPETITIONS} repetitions, one child process each; median / max in \
         milliseconds; a tick is Prepare + step\n\n| row | ticks | created | removed | optimizations |",
        profile()
    );
    for (name, _) in columns {
        write!(table, " {name} |").expect("a string");
    }
    table.push_str("\n|---|---|---|---|---|");
    table.push_str(&"---|".repeat(columns.len()));
    table.push('\n');
    let ms = |ns: u64| format!("{:.3}", ns as f64 / 1e6);
    for row in ROWS {
        let group: Vec<&Run> = runs.iter().filter(|r| r.get("row") == row).collect();
        let Some(first) = group.first() else {
            continue;
        };
        write!(
            table,
            "| {row} | {} | {} | {} | {} |",
            first.get("ticks"),
            first.get("created"),
            first.get("removed"),
            first.get("optimizations"),
        )
        .expect("a string");
        for (_, key) in columns {
            let mut samples: Vec<u64> = group.iter().map(|r| r.n(key)).collect();
            samples.sort_unstable();
            let median = samples[samples.len() / 2];
            let max = samples[samples.len() - 1];
            write!(table, " {} / {} |", ms(median), ms(max)).expect("a string");
        }
        table.push('\n');
    }
    let us = |ns: f64| format!("{:.3} us", ns / 1e3);
    let slope = |key: &str, big: &str, one: &str, n: f64| {
        median(runs, big, key)
            .zip(median(runs, one, key))
            .map(|(b, o)| (b as f64 - o as f64) / (n - 1.0))
    };
    table.push_str("\n| derived (medians) | value |\n|---|---|\n");
    if let Some(c) = median(runs, "create2400", "create_ns") {
        writeln!(
            table,
            "| native create, per body (create2400) | {} |",
            us(c as f64 / 2400.0)
        )
        .expect("a string");
    }
    if let Some(s) = slope("prepare_first_ns", "create2400", "create1", 2400.0) {
        writeln!(
            table,
            "| Prepare slope per created body (create2400 - create1) | {} |",
            us(s)
        )
        .expect("a string");
    }
    if let Some(s) = slope("worst_ns", "create2400", "create1", 2400.0) {
        writeln!(
            table,
            "| tick slope per created body (create2400 - create1) | {} |",
            us(s)
        )
        .expect("a string");
    }
    if let (Some(c), Some(p)) = (
        median(runs, "create2400", "create_ns"),
        median(runs, "create2400", "prepare_first_ns"),
    ) {
        writeln!(
            table,
            "| native share of the burst Prepare (create2400) | {:.0} % |",
            100.0 * c as f64 / p.max(1) as f64
        )
        .expect("a string");
    }
    if let Some(r) = median(runs, "remove915", "remove_ns") {
        writeln!(
            table,
            "| native remove, per body (remove915) | {} |",
            us(r as f64 / 915.0)
        )
        .expect("a string");
    }
    if let Some(s) = slope(
        "prepare_first_ns",
        "leaf_to_child915",
        "leaf_to_child1",
        915.0,
    ) {
        writeln!(
            table,
            "| Prepare slope per merged piece (leaf_to_child915 - leaf_to_child1) | {} |",
            us(s)
        )
        .expect("a string");
    }
    table
}

// ----- child -----

/// What the tracing layer recorded: open spans, closed `Prepare` spans and body profiles.
#[derive(Default)]
struct Trace {
    open: BTreeMap<u64, (Instant, Duration)>,
    prepares: Vec<Duration>,
    profiles: Vec<BTreeMap<String, u64>>,
}

struct Timing(Arc<Mutex<Trace>>);

struct Fields(BTreeMap<String, u64>);

impl Visit for Fields {
    fn record_u64(&mut self, field: &Field, value: u64) {
        self.0.insert(field.name().to_owned(), value);
    }

    fn record_bool(&mut self, field: &Field, value: bool) {
        self.0.insert(field.name().to_owned(), u64::from(value));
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
        if let (Some(name), Some((_, busy))) = (name, trace.open.remove(&id.into_u64()))
            && name == PREPARE_SPAN
        {
            trace.prepares.push(busy);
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

/// One measured tick.
#[derive(Default)]
struct Tick {
    prepare: u64,
    step: u64,
    profile: BTreeMap<String, u64>,
}

impl Tick {
    fn field(&self, name: &str) -> u64 {
        self.profile.get(name).copied().unwrap_or(0)
    }
}

/// One update with one fixed tick, measured.
fn measure(app: &mut App, trace: &Mutex<Trace>) -> Result<Tick, Error> {
    {
        let mut t = trace.lock().expect("trace");
        t.prepares.clear();
        t.profiles.clear();
    }
    app.update();
    let step = app
        .world()
        .resource::<JoltDiagnostics>()
        .last_step_duration();
    let mut t = trace.lock().expect("trace");
    let [prepare] = t.prepares[..] else {
        return Err(format!("{} Prepare spans in one update", t.prepares.len()).into());
    };
    if t.profiles.len() > 1 {
        return Err(format!("{} body profiles in one update", t.profiles.len()).into());
    }
    Ok(Tick {
        prepare: u64::try_from(prepare.as_nanos())?,
        step: u64::try_from(step.as_nanos())?,
        profile: t.profiles.pop().unwrap_or_default(),
    })
}

/// What a row runs.
struct Spec {
    kind: Kind,
    bodies: usize,
    budget: Option<u32>,
    optimize_after: Option<u32>,
    scaled: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Create,
    Remove,
    LeafToChild,
    Idle,
}

impl Spec {
    fn of(row: &str) -> Result<Self, Error> {
        let spec = |kind, bodies| Spec {
            kind,
            bodies,
            budget: None,
            optimize_after: None,
            scaled: false,
        };
        Ok(match row {
            "create1" => spec(Kind::Create, 1),
            "create2400" => spec(Kind::Create, 2400),
            "create2400_scaled" => Spec {
                scaled: true,
                ..spec(Kind::Create, 2400)
            },
            "create2400_budget250" => Spec {
                budget: Some(250),
                ..spec(Kind::Create, 2400)
            },
            "create2400_budget500" => Spec {
                budget: Some(500),
                ..spec(Kind::Create, 2400)
            },
            "create2400_budget1000" => Spec {
                budget: Some(1000),
                ..spec(Kind::Create, 2400)
            },
            "create2400_optimize_after1000" => Spec {
                optimize_after: Some(1000),
                ..spec(Kind::Create, 2400)
            },
            "remove1" => spec(Kind::Remove, 1),
            "remove915" => spec(Kind::Remove, 915),
            "leaf_to_child1" => spec(Kind::LeafToChild, 1),
            "leaf_to_child915" => spec(Kind::LeafToChild, 915),
            "idle" => spec(Kind::Idle, 0),
            _ => return Err(format!("unknown row {row}").into()),
        })
    }
}

/// The `index`-th cell of an `nx` x `nz` grid at `y`, centred on the origin.
fn cell(index: usize, nx: usize, nz: usize, y: f32) -> Vec3 {
    let (x, z) = (index % nx, (index / nx) % nz);
    Vec3::new(
        (x as f32 - nx as f32 / 2.0) * PITCH,
        y,
        (z as f32 - nz as f32 / 2.0) * PITCH,
    )
}

/// The position of the `index`-th dynamic cube: a 60 x 40 grid, 20 m above the statics.
fn piece(index: usize) -> Vec3 {
    cell(index, 60, 40, 0.0)
}

fn bodies_of(app: &mut App, entities: Vec<Entity>) -> Result<usize, Error> {
    app.world_mut()
        .run_system_once(move |bodies: JoltEntities| {
            entities
                .iter()
                .filter(|&&e| bodies.body_of(e).is_some())
                .count()
        })
        .map_err(|error| format!("{error:?}").into())
}

fn child(row: &str) -> Result<String, Error> {
    let spec = Spec::of(row)?;
    let trace = Arc::new(Mutex::new(Trace::default()));
    bevy::log::tracing::subscriber::set_global_default(
        bevy::log::tracing_subscriber::registry().with(Timing(Arc::clone(&trace))),
    )?;
    let mut settings = JoltSettings::new(WorldSettings::default());
    if let Some(n) = spec.budget {
        settings = settings.with_creation_budget(NonZeroU32::new(n).ok_or("zero budget")?);
    }
    if let Some(m) = spec.optimize_after {
        settings = settings
            .with_broad_phase_optimize_after_bodies(NonZeroU32::new(m).ok_or("zero threshold")?);
    }
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings)?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    app.update(); // starts the clock; no tick

    let cube = Collider::cuboid(Vec3::splat(HALF))?;
    for index in 0..STATICS {
        app.world_mut().spawn((
            RigidBody::Static,
            cube.clone(),
            Transform::from_translation(cell(index, 80, 50, -20.0)),
        ));
    }
    let root = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Transform::from_xyz(0.0, 5.0, 0.0),
            InlineCompoundBuilds,
        ))
        .id();
    app.world_mut().spawn((
        cube.clone(),
        Transform::from_xyz(30.0, 0.0, 0.0),
        ChildOf(root),
    ));
    let pieces: Vec<Entity> = if spec.kind == Kind::Create {
        Vec::new()
    } else {
        (0..spec.bodies)
            .map(|index| {
                app.world_mut()
                    .spawn((
                        RigidBody::Dynamic,
                        cube.clone(),
                        Transform::from_translation(piece(index)),
                    ))
                    .id()
            })
            .collect()
    };
    // Prime: every body created (under a budget the world drains first) and the broad phase
    // optimized for the statics.
    for _ in 0..5 {
        app.update();
    }
    let deferred = |app: &App| {
        app.world()
            .resource::<JoltDiagnostics>()
            .deferred_body_creations()
    };
    for _ in 0..100 {
        if deferred(&app) == 0 {
            break;
        }
        app.update();
    }
    for _ in 0..2 {
        app.update();
    }
    let primed = app.world().resource::<JoltWorld>().body_count() as usize;
    if primed != STATICS + 1 + pieces.len() {
        return Err(format!("GATE broken: {primed} bodies after priming").into());
    }
    let optimizations_before = app
        .world()
        .resource::<JoltDiagnostics>()
        .broad_phase_optimizations();

    let mut targets = Vec::new();
    match spec.kind {
        Kind::Create => {
            let scale = if spec.scaled { 0.5 } else { 1.0 };
            for index in 0..spec.bodies {
                let entity = app
                    .world_mut()
                    .spawn((
                        RigidBody::Dynamic,
                        cube.clone(),
                        Transform::from_translation(piece(index)).with_scale(Vec3::splat(scale)),
                    ))
                    .id();
                targets.push(entity);
            }
        }
        Kind::Remove => {
            for &entity in &pieces {
                app.world_mut().despawn(entity);
            }
        }
        Kind::LeafToChild => {
            // Each collider keeps its world pose: the root is at y = 5.
            for (index, &entity) in pieces.iter().enumerate() {
                let local = Transform::from_translation(piece(index) - Vec3::new(0.0, 5.0, 0.0));
                app.world_mut()
                    .entity_mut(entity)
                    .remove::<RigidBody>()
                    .insert((ChildOf(root), local));
            }
        }
        Kind::Idle => {}
    }

    // Measure until every creation is done (one tick unless budgeted).
    let mut ticks = Vec::new();
    loop {
        ticks.push(measure(&mut app, &trace)?);
        if deferred(&app) == 0 {
            break;
        }
        if ticks.len() > 100 {
            return Err("GATE broken: the burst never drained".into());
        }
    }
    if spec.kind == Kind::Create && bodies_of(&mut app, targets.clone())? != spec.bodies {
        return Err("GATE broken: not every body was created".into());
    }
    let native = app.world().resource::<JoltWorld>().body_count() as usize;
    let expected_native = match spec.kind {
        Kind::Create => primed + spec.bodies,
        Kind::Remove | Kind::LeafToChild => primed - spec.bodies,
        Kind::Idle => primed,
    };
    if native != expected_native {
        return Err(
            format!("GATE broken: {native} native bodies, expected {expected_native}").into(),
        );
    }
    if let Some(n) = spec.budget {
        let expected = spec.bodies.div_ceil(n as usize);
        if ticks.len() != expected {
            return Err(format!(
                "GATE broken: {} drain ticks, expected {expected}",
                ticks.len()
            )
            .into());
        }
    }
    let optimizations = app
        .world()
        .resource::<JoltDiagnostics>()
        .broad_phase_optimizations()
        - optimizations_before;
    if spec.optimize_after.is_some() && optimizations != 1 {
        return Err(format!("GATE broken: {optimizations} optimizations").into());
    }

    let sum = |f: &dyn Fn(&Tick) -> u64| ticks.iter().map(f).sum::<u64>();
    let max = |f: &dyn Fn(&Tick) -> u64| ticks.iter().map(f).max().unwrap_or(0);
    let created = sum(&|t| t.field("created"));
    let removed = sum(&|t| t.field("removed"));
    if spec.kind == Kind::Create && created != spec.bodies as u64 {
        return Err(format!("GATE broken: the profile counted {created} creations").into());
    }
    if matches!(spec.kind, Kind::Remove | Kind::LeafToChild) && removed != spec.bodies as u64 {
        return Err(format!("GATE broken: the profile counted {removed} removals").into());
    }
    let values = [
        row.to_owned(),
        ticks.len().to_string(),
        created.to_string(),
        removed.to_string(),
        optimizations.to_string(),
        max(&|t| t.prepare).to_string(),
        ticks[0].step.to_string(),
        max(&|t| t.prepare + t.step).to_string(),
        sum(&|t| t.prepare + t.step).to_string(),
        sum(&|t| t.field("create_ns")).to_string(),
        sum(&|t| t.field("remove_ns")).to_string(),
        sum(&|t| t.field("optimize_ns")).to_string(),
        max(&|t| t.field("gather_ns")).to_string(),
        sum(&|t| t.field("gather_ns")).to_string(),
        ticks[0].prepare.to_string(),
    ];
    let mut report = String::from("bodybudgetbench 1\n");
    for (key, value) in KEYS.iter().zip(values) {
        writeln!(report, "{key} {value}")?;
    }
    report.push_str("end\n");
    Ok(report)
}
