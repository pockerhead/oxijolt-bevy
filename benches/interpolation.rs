//! The per-frame cost of `PhysicsInterpolation`: 1000 and 10000 dynamic spheres in zero gravity,
//! spread on a grid and moving in parallel (no contacts), with and without the marker, awake and
//! asleep.
//!
//! Rows: `off_<n>` / `on_<n>` (awake, every body moves and spins) and `sleep_off_<n>` /
//! `sleep_on_<n>` (every body at rest and asleep) for n = 1000 and 10000. Before measuring, the
//! child proves the body count, the marker count, the activity of every body and that no step was
//! incomplete; after measuring, that the eased poses differ from the native ones on awake `on`
//! rows only.
//!
//! The frame script advances `Time<Virtual>` by two thirds of a timestep per update, so frames run
//! zero or one tick and the render fraction cycles through 0, 1/3 and 2/3. After 60 warmup frames,
//! 300 frames are measured. The times come from the plugin's own spans, read by a tracing layer:
//! `oxijolt_bevy_interpolation_restore` and `_ease` (once per frame, in `RunFixedMainLoop`) and
//! `_reconcile` (once per tick, in `SyncFromPhysics`), plus the whole `App::update`.
//! `TransformPlugin` is not added, so propagation is not part of the numbers.
//!
//! Run with `cargo bench --bench interpolation`. The parent runs every row and repetition in a
//! fresh child process of this executable and prints a table; the raw child reports go to
//! `target/bench/interpolation-<profile>.txt`. The child reads `OXIJOLT_BEVY_BENCH=<row>` and
//! writes its report to `OXIJOLT_BEVY_BENCH_OUT`.

use std::collections::BTreeMap;
use std::fmt::Write as _;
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
use oxijolt::WorldSettings;
use oxijolt_bevy::{
    AngularVelocity, Collider, JoltDiagnostics, JoltEntities, JoltPlugin, JoltSettings, JoltWorld,
    LinearVelocity, PhysicsInterpolation, RigidBody,
};

const SPEC_ENV: &str = "OXIJOLT_BEVY_BENCH";
const OUT_ENV: &str = "OXIJOLT_BEVY_BENCH_OUT";
const ROWS: [&str; 8] = [
    "off_1000",
    "on_1000",
    "off_10000",
    "on_10000",
    "sleep_off_1000",
    "sleep_on_1000",
    "sleep_off_10000",
    "sleep_on_10000",
];
const REPETITIONS: usize = 5;
const WARMUP: usize = 60;
const FRAMES: usize = 300;
const PITCH: f32 = 2.0;
const RADIUS: f32 = 0.2;
const RESTORE_SPAN: &str = "oxijolt_bevy_interpolation_restore";
const EASE_SPAN: &str = "oxijolt_bevy_interpolation_ease";
const RECONCILE_SPAN: &str = "oxijolt_bevy_interpolation_reconcile";
/// Per-child statistics: median, p95 and max of each series, in nanoseconds.
const SERIES: [&str; 4] = ["render", "reconcile_tick", "reconcile_frame", "update"];
const STATS: [&str; 3] = ["median", "p95", "max"];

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

/// A row's parameters: body count, marker, asleep.
fn parse_row(row: &str) -> Result<(usize, bool, bool), Error> {
    let (asleep, rest) = match row.strip_prefix("sleep_") {
        Some(rest) => (true, rest),
        None => (false, row),
    };
    let (on, count) = if let Some(count) = rest.strip_prefix("on_") {
        (true, count)
    } else if let Some(count) = rest.strip_prefix("off_") {
        (false, count)
    } else {
        return Err(format!("unknown row {row:?}").into());
    };
    Ok((count.parse()?, on, asleep))
}

// ----- parent -----

struct Run {
    row: String,
    values: BTreeMap<String, u64>,
}

impl Run {
    fn get(&self, key: &str) -> u64 {
        self.values.get(key).copied().unwrap_or(0)
    }
}

fn parent() -> Result<(), Error> {
    let exe = std::env::current_exe()?;
    let tmp = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    let mut raw = String::new();
    let mut runs = Vec::new();
    for repetition in 0..REPETITIONS {
        for row in ROWS {
            let out = tmp.join(format!("interpolation-{}.txt", std::process::id()));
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
            if run.row != row {
                return Err(format!("child {row} reported another row").into());
            }
            println!(
                "repetition {repetition} {row}: render {} us, update {} us (medians)",
                run.get("render_median") / 1000,
                run.get("update_median") / 1000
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
    let file = dir.join(format!("interpolation-{}.txt", profile()));
    std::fs::write(&file, format!("{raw}\n{table}"))?;
    println!("raw reports: {}", file.display());
    Ok(())
}

fn keys() -> Vec<String> {
    let mut keys: Vec<String> = ["bodies", "marked", "frames", "ticks"]
        .map(str::to_owned)
        .to_vec();
    for series in SERIES {
        for stat in STATS {
            keys.push(format!("{series}_{stat}"));
        }
    }
    keys
}

/// Strict codec: magic line, the row, every key once in `keys()` order, then `end`.
fn decode(text: &str) -> Result<Run, String> {
    let mut lines = text.lines();
    if lines.next() != Some("interpbench 1") {
        return Err("bad magic line".into());
    }
    let row = lines
        .next()
        .and_then(|line| line.strip_prefix("row "))
        .ok_or("missing row")?
        .to_owned();
    let mut values = BTreeMap::new();
    for key in keys() {
        let line = lines.next().ok_or_else(|| format!("missing {key}"))?;
        let value = line
            .strip_prefix(key.as_str())
            .and_then(|rest| rest.strip_prefix(' '))
            .ok_or_else(|| format!("expected {key}, got {line:?}"))?;
        let value = value
            .parse()
            .map_err(|_| format!("bad value for {key}: {value:?}"))?;
        values.insert(key, value);
    }
    if lines.next() != Some("end") || lines.next().is_some() {
        return Err("expected end as the last line".into());
    }
    Ok(Run { row, values })
}

/// Per row, the median over repetitions of each child's median and p95 and the max of its max,
/// in microseconds; then the update median of each `on` row minus its `off` row.
fn summary(runs: &[Run]) -> String {
    let us = |ns: u64| format!("{:.1}", ns as f64 / 1e3);
    let median_of = |group: &[&Run], key: &str| {
        let mut samples: Vec<u64> = group.iter().map(|r| r.get(key)).collect();
        samples.sort_unstable();
        samples[samples.len() / 2]
    };
    let mut table = format!(
        "profile {}, {REPETITIONS} repetitions of {FRAMES} frames, one child process each; \
         median / p95 / max in microseconds (median over repetitions of each child's median and \
         p95, max of the maxima)\n\n\
         | row | bodies | marked | ticks | restore + ease per frame | reconcile per tick | \
         reconcile per frame | App::update |\n|---|---|---|---|---|---|---|---|\n",
        profile()
    );
    let mut update_medians = BTreeMap::new();
    for row in ROWS {
        let group: Vec<&Run> = runs.iter().filter(|r| r.row == row).collect();
        let Some(first) = group.first() else {
            continue;
        };
        write!(
            table,
            "| {row} | {} | {} | {} |",
            first.get("bodies"),
            first.get("marked"),
            first.get("ticks")
        )
        .expect("a string");
        for series in SERIES {
            let max = group
                .iter()
                .map(|r| r.get(&format!("{series}_max")))
                .max()
                .unwrap_or(0);
            write!(
                table,
                " {} / {} / {} |",
                us(median_of(&group, &format!("{series}_median"))),
                us(median_of(&group, &format!("{series}_p95"))),
                us(max)
            )
            .expect("a string");
        }
        table.push('\n');
        update_medians.insert(row, median_of(&group, "update_median"));
    }
    table.push_str("\n| pair | App::update median, on minus off (us) |\n|---|---|\n");
    for (on, off) in [
        ("on_1000", "off_1000"),
        ("on_10000", "off_10000"),
        ("sleep_on_1000", "sleep_off_1000"),
        ("sleep_on_10000", "sleep_off_10000"),
    ] {
        if let (Some(&a), Some(&b)) = (update_medians.get(on), update_medians.get(off)) {
            let delta = a as f64 - b as f64;
            writeln!(table, "| {on} - {off} | {:.1} |", delta / 1e3).expect("a string");
        }
    }
    table
}

// ----- child -----

/// Busy time of each closed span, in closing order.
#[derive(Default)]
struct Trace {
    open: BTreeMap<u64, (Instant, Duration)>,
    closed: Vec<(&'static str, Duration)>,
}

struct Timing(Arc<Mutex<Trace>>);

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
}

#[derive(Resource, Default)]
struct Ticks(u64);

fn count_tick(mut ticks: ResMut<Ticks>) {
    ticks.0 += 1;
}

fn grid_position(index: usize, side: usize) -> Vec3 {
    let (x, rest) = (index % side, index / side);
    let (y, z) = (rest % side, rest / side);
    Vec3::new(x as f32, y as f32, z as f32) * PITCH
}

/// A native position component rounded to `f32`, as the plugin writes it.
#[allow(
    clippy::unnecessary_cast,
    reason = "`Real` is `f32` without double-precision"
)]
fn narrow(component: oxijolt::Real) -> f32 {
    component as f32
}

/// `(bodies, active, eased)`: the live bodies of the spheres, how many are awake, and how many
/// `Transform`s differ from the native pose (narrowed to `f32`).
fn census(app: &mut App, spheres: Vec<Entity>) -> Result<(usize, usize, usize), Error> {
    let census = app.world_mut().run_system_once(
        move |bodies: JoltEntities, world: Res<JoltWorld>, transforms: Query<&Transform>| {
            let (mut live, mut active, mut eased) = (0, 0, 0);
            for &sphere in &spheres {
                let Some(id) = bodies.body_of(sphere) else {
                    continue;
                };
                let Ok(body) = world.body(id) else {
                    continue;
                };
                live += 1;
                active += usize::from(body.is_active());
                let p = body.position();
                let native = Vec3::new(narrow(p.x), narrow(p.y), narrow(p.z));
                let native_rotation = Quat::from(body.rotation());
                if let Ok(transform) = transforms.get(sphere)
                    && (transform.translation != native || transform.rotation != native_rotation)
                {
                    eased += 1;
                }
            }
            (live, active, eased)
        },
    );
    census.map_err(|error| format!("{error:?}").into())
}

fn stats(mut samples: Vec<u64>) -> [u64; 3] {
    samples.sort_unstable();
    let at = |q: f64| samples[((samples.len() - 1) as f64 * q).round() as usize];
    [at(0.5), at(0.95), samples[samples.len() - 1]]
}

fn child(row: &str) -> Result<String, Error> {
    let (count, on, asleep) = parse_row(row)?;
    let trace = Arc::new(Mutex::new(Trace::default()));
    bevy::log::tracing::subscriber::set_global_default(
        bevy::log::tracing_subscriber::registry().with(Timing(Arc::clone(&trace))),
    )?;
    let settings = JoltSettings::new(WorldSettings::default().gravity(oxijolt::Vec3::ZERO));
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings)?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1))
        .init_resource::<Ticks>()
        .add_systems(FixedUpdate, count_tick);
    app.update(); // starts the clock; no tick

    let side = (count as f64).cbrt().ceil() as usize;
    let collider = Collider::sphere(RADIUS)?;
    let (linear, angular) = if asleep {
        (Vec3::ZERO, Vec3::ZERO)
    } else {
        (Vec3::new(0.5, 0.0, 0.25), Vec3::new(0.0, 1.0, 0.5))
    };
    let spheres: Vec<Entity> = (0..count)
        .map(|index| {
            let mut entity = app.world_mut().spawn((
                RigidBody::Dynamic,
                collider.clone(),
                Transform::from_translation(grid_position(index, side)),
                LinearVelocity(linear),
                AngularVelocity(angular),
            ));
            if on {
                entity.insert(PhysicsInterpolation);
            }
            entity.id()
        })
        .collect();
    // Prime: creation, then long enough for resting bodies to fall asleep (Jolt: 0.5 s).
    for _ in 0..100 {
        app.update();
    }
    let (live, active, _) = census(&mut app, spheres.clone())?;
    let expected_active = if asleep { 0 } else { count };
    if live != count || active != expected_active {
        return Err(format!("GATE broken: {live} bodies, {active} active of {count}").into());
    }
    let marked = app
        .world_mut()
        .query_filtered::<(), With<PhysicsInterpolation>>()
        .iter(app.world())
        .count();
    if marked != if on { count } else { 0 } {
        return Err(format!("GATE broken: {marked} marked bodies").into());
    }

    let timestep = app.world().resource::<Time<Fixed>>().timestep();
    app.insert_resource(TimeUpdateStrategy::ManualDuration(timestep * 2 / 3));
    for _ in 0..WARMUP {
        app.update();
    }
    trace.lock().expect("trace").closed.clear();
    let ticks_before = app.world().resource::<Ticks>().0;
    let (mut render, mut reconcile_tick, mut reconcile_frame, mut update) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for _ in 0..FRAMES {
        let started = Instant::now();
        app.update();
        update.push(u64::try_from(started.elapsed().as_nanos())?);
        let mut t = trace.lock().expect("trace");
        let (mut frame_render, mut frame_reconcile, mut restores, mut eases) = (0, 0, 0, 0);
        for &(name, busy) in &t.closed {
            let ns = u64::try_from(busy.as_nanos())?;
            match name {
                RESTORE_SPAN => {
                    frame_render += ns;
                    restores += 1;
                }
                EASE_SPAN => {
                    frame_render += ns;
                    eases += 1;
                }
                RECONCILE_SPAN => {
                    frame_reconcile += ns;
                    reconcile_tick.push(ns);
                }
                _ => {}
            }
        }
        t.closed.clear();
        if restores != 1 || eases != 1 {
            return Err(
                format!("GATE broken: {restores} restores, {eases} eases in a frame").into(),
            );
        }
        render.push(frame_render);
        reconcile_frame.push(frame_reconcile);
    }
    let ticks = app.world().resource::<Ticks>().0 - ticks_before;
    if ticks as usize != reconcile_tick.len() || ticks == 0 || ticks as usize == FRAMES {
        return Err(format!(
            "GATE broken: {ticks} ticks, {} reconciles in {FRAMES} frames",
            reconcile_tick.len()
        )
        .into());
    }
    if app.world().resource::<JoltDiagnostics>().incomplete_steps() != 0 {
        return Err("GATE broken: an incomplete step".into());
    }
    // After the measurement: a frame with a nonzero render fraction, then the census.
    while app.world().resource::<Time<Fixed>>().overstep_fraction() == 0.0 {
        app.update();
    }
    let (live, active, eased) = census(&mut app, spheres)?;
    let expected_eased = if on && !asleep { count } else { 0 };
    if live != count || active != expected_active || eased != expected_eased {
        return Err(format!(
            "GATE broken: after the run {live} bodies, {active} active, {eased} eased of {count}"
        )
        .into());
    }

    let mut report = format!("interpbench 1\nrow {row}\n");
    let mut values = vec![count as u64, marked as u64, FRAMES as u64, ticks];
    for series in [render, reconcile_tick, reconcile_frame, update] {
        values.extend(stats(series));
    }
    for (key, value) in keys().iter().zip(values) {
        writeln!(report, "{key} {value}")?;
    }
    report.push_str("end\n");
    Ok(report)
}
