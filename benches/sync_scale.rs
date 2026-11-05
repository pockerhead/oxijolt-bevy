//! The cost of the pre- and post-step plugin systems at N live bodies with k % of them awake.
//!
//! World: a static floor, `N - k%` dynamic cubes (half extent 0.25 m) resting on it on a grid at
//! 1 m pitch, and `k%` cubes falling far beside the floor from 1500 m, so exactly they stay awake.
//! Jolt's own gravity. Each row settles until only the falling cubes are awake, then measures 300
//! updates of one fixed tick each.
//!
//! Rows:
//! - `n{N}_k{k}`: N in {1000, 4000, 9000}, k in {1, 10, 100} % awake.
//! - `interp9000_k{k}`: the same at 9000 with `PhysicsInterpolation` on every cube.
//! - `churn{4000,9000}_k10`: the awake 10 % instead drop into a walled pit with a kinematic paddle
//!   turning in it, with `CollisionEventsEnabled`: contacts start and end every tick.
//! - `despawn9000_k1`: every cube has a `Friction`; 1000 resting cubes are despawned in the first
//!   measured update (30 measured).
//! - `zeroload9000_k1`: every cube has `ExternalForce(Vec3::ZERO)`.
//!
//! The breakdown comes from the plugin's own `info` spans (`PhysicsSystems` rustdoc), read by a
//! tracing layer as busy time per update; `update` is the whole `app.update()`. A span covers the
//! system's work, not Bevy's parameter fetch.
//!
//! Run with `cargo bench --bench sync_scale`. The parent process runs every row and repetition in a
//! fresh child process of this executable and prints a table; the raw child reports go to
//! `target/bench/sync_scale-<profile>.txt`. The child reads `OXIJOLT_BEVY_BENCH=<row>` and writes
//! its report to `OXIJOLT_BEVY_BENCH_OUT`.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use bevy::log::tracing::Subscriber;
use bevy::log::tracing::span::{Attributes, Id};
use bevy::log::tracing_subscriber::layer::{Context, Layer, SubscriberExt};
use bevy::log::tracing_subscriber::registry::LookupSpan;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::WorldSettings;
use oxijolt_bevy::{
    Collider, CollisionEventsEnabled, ExternalForce, Friction, JoltPlugin, JoltSettings, JoltWorld,
    PhysicsInterpolation, RigidBody,
};

const SPEC_ENV: &str = "OXIJOLT_BEVY_BENCH";
const OUT_ENV: &str = "OXIJOLT_BEVY_BENCH_OUT";
const ROWS: [&str; 16] = [
    "n1000_k1",
    "n1000_k10",
    "n1000_k100",
    "n4000_k1",
    "n4000_k10",
    "n4000_k100",
    "n9000_k1",
    "n9000_k10",
    "n9000_k100",
    "interp9000_k1",
    "interp9000_k10",
    "interp9000_k100",
    "churn4000_k10",
    "churn9000_k10",
    "despawn9000_k1",
    "zeroload9000_k1",
];
const REPETITIONS: usize = 5;
const TICKS: usize = 300;
const DESPAWN_TICKS: usize = 30;
const DESPAWNED: usize = 1000;
const HALF: f32 = 0.25;
/// The plugin spans of one update, in schedule order; `update` is the whole update.
const SPANS: [&str; 11] = [
    "oxijolt_bevy_interpolation_restore",
    "oxijolt_bevy_prepare",
    "oxijolt_bevy_sync_properties",
    "oxijolt_bevy_sync_to",
    "oxijolt_bevy_step",
    "oxijolt_bevy_sync_from",
    "oxijolt_bevy_interpolation_reconcile",
    "oxijolt_bevy_events",
    "oxijolt_bevy_breakables",
    "oxijolt_bevy_interpolation_ease",
    "update",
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

/// One child's report: `(p50, p95, max)` in ns per span, and the scene's counts.
struct Run {
    row: String,
    live: u64,
    awake: u64,
    stats: BTreeMap<String, [u64; 3]>,
}

fn parent() -> Result<(), Error> {
    let exe = std::env::current_exe()?;
    let tmp = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    let mut raw = String::new();
    let mut runs = Vec::new();
    for repetition in 0..REPETITIONS {
        for row in ROWS {
            let out = tmp.join(format!("sync_scale-{}.txt", std::process::id()));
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
                "repetition {repetition} {row}: update p50 {} us",
                run.stats["update"][0] / 1000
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
    let file = dir.join(format!("sync_scale-{}.txt", profile()));
    std::fs::write(&file, format!("{raw}\n{table}"))?;
    println!("raw reports: {}", file.display());
    Ok(())
}

/// Strict codec: magic line, `row`, `live`, `awake`, one line per span of `SPANS` in order with
/// three numbers, then `end`.
fn decode(text: &str) -> Result<Run, String> {
    let mut lines = text.lines();
    if lines.next() != Some("syncscalebench 1") {
        return Err("bad magic line".into());
    }
    let mut field = |key: &str| -> Result<String, String> {
        let line = lines.next().ok_or_else(|| format!("missing {key}"))?;
        line.strip_prefix(key)
            .and_then(|rest| rest.strip_prefix(' '))
            .map(str::to_owned)
            .ok_or_else(|| format!("expected {key}, got {line:?}"))
    };
    let row = field("row")?;
    let number = |value: String, key: &str| -> Result<u64, String> {
        value
            .parse()
            .map_err(|_| format!("bad value for {key}: {value:?}"))
    };
    let live = number(field("live")?, "live")?;
    let awake = number(field("awake")?, "awake")?;
    let mut stats = BTreeMap::new();
    for span in SPANS {
        let value = field(span)?;
        let parts: Vec<u64> = value
            .split(' ')
            .map(|part| number(part.to_owned(), span))
            .collect::<Result<_, _>>()?;
        let [p50, p95, max] = parts[..] else {
            return Err(format!("{span}: expected three numbers"));
        };
        stats.insert(span.to_owned(), [p50, p95, max]);
    }
    if lines.next() != Some("end") || lines.next().is_some() {
        return Err("expected end as the last line".into());
    }
    Ok(Run {
        row,
        live,
        awake,
        stats,
    })
}

/// Per row: the median over repetitions of each span's p50 and p95, in microseconds.
fn summary(runs: &[Run]) -> String {
    let mut table = format!(
        "profile {}, {REPETITIONS} repetitions, one child process each; per span the median over \
         repetitions of the per-update p50 / p95 busy time, in microseconds\n\n| row | live | \
         awake |",
        profile()
    );
    let short = |span: &str| span.trim_start_matches("oxijolt_bevy_").to_owned();
    for span in SPANS {
        write!(table, " {} |", short(span)).expect("a string");
    }
    table.push_str("\n|---|---|---|");
    table.push_str(&"---|".repeat(SPANS.len()));
    table.push('\n');
    for row in ROWS {
        let group: Vec<&Run> = runs.iter().filter(|r| r.row == row).collect();
        let Some(first) = group.first() else {
            continue;
        };
        write!(table, "| {row} | {} | {} |", first.live, first.awake).expect("a string");
        for span in SPANS {
            let median = |k: usize| {
                let mut samples: Vec<u64> = group.iter().map(|r| r.stats[span][k]).collect();
                samples.sort_unstable();
                samples[samples.len() / 2]
            };
            write!(
                table,
                " {:.1} / {:.1} |",
                median(0) as f64 / 1e3,
                median(1) as f64 / 1e3
            )
            .expect("a string");
        }
        table.push('\n');
    }
    table
}

// ----- child -----

/// Busy time per span name since the last take, from every thread.
#[derive(Default)]
struct Trace {
    open: BTreeMap<u64, (&'static str, Instant)>,
    busy: BTreeMap<&'static str, Duration>,
}

struct Timing(Arc<Mutex<Trace>>);

impl<S: Subscriber + for<'a> LookupSpan<'a>> Layer<S> for Timing {
    fn on_new_span(&self, attrs: &Attributes<'_>, id: &Id, _: Context<'_, S>) {
        let name = attrs.metadata().name();
        if name.starts_with("oxijolt_bevy_") {
            self.0
                .lock()
                .expect("trace")
                .open
                .insert(id.into_u64(), (name, Instant::now()));
        }
    }

    fn on_enter(&self, id: &Id, _: Context<'_, S>) {
        if let Some(entry) = self.0.lock().expect("trace").open.get_mut(&id.into_u64()) {
            entry.1 = Instant::now();
        }
    }

    fn on_exit(&self, id: &Id, _: Context<'_, S>) {
        let now = Instant::now();
        let mut trace = self.0.lock().expect("trace");
        if let Some(&(name, entered)) = trace.open.get(&id.into_u64()) {
            *trace.busy.entry(name).or_default() += now - entered;
        }
    }

    fn on_close(&self, id: Id, _: Context<'_, S>) {
        self.0.lock().expect("trace").open.remove(&id.into_u64());
    }
}

/// The kinematic paddle of the churn pit.
#[derive(Component)]
struct Paddle;

/// Turns the paddle at 2 rad/s about Y.
fn turn_paddle(mut paddles: Query<&mut Transform, With<Paddle>>, time: Res<Time<Fixed>>) {
    for mut transform in &mut paddles {
        transform.rotate_y(2.0 * time.delta_secs());
    }
}

/// What a row runs.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Plain,
    Interp,
    Churn,
    Despawn,
    ZeroLoad,
}

fn spec(row: &str) -> Result<(Kind, usize, usize), Error> {
    let (head, k) = row.split_once("_k").ok_or("bad row")?;
    let digits = head.trim_start_matches(|c: char| c.is_ascii_alphabetic());
    let kind = match &head[..head.len() - digits.len()] {
        "n" => Kind::Plain,
        "interp" => Kind::Interp,
        "churn" => Kind::Churn,
        "despawn" => Kind::Despawn,
        "zeroload" => Kind::ZeroLoad,
        other => return Err(format!("unknown row kind {other}").into()),
    };
    Ok((kind, digits.parse()?, k.parse()?))
}

fn child(row: &str) -> Result<String, Error> {
    let (kind, live, pct) = spec(row)?;
    let active = (live * pct).div_ceil(100);
    let asleep = live - active;

    let trace = Arc::new(Mutex::new(Trace::default()));
    let subscriber = bevy::log::tracing_subscriber::registry().with(Timing(Arc::clone(&trace)));
    bevy::log::tracing::subscriber::set_global_default(subscriber)?;

    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::new(
            WorldSettings::default()
                .max_bodies(16384)
                .max_body_pairs(65536)
                .max_contact_constraints(32768),
        ))?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1))
        .add_systems(FixedUpdate, turn_paddle);
    let cube = Collider::cuboid(Vec3::splat(HALF))?;
    let side = (asleep as f32).sqrt().ceil().max(1.0) as usize;
    let floor_half = side as f32 * 0.5 + 2.0;
    app.world_mut().spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(floor_half, 0.5, floor_half))?,
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));
    let resting: Vec<Entity> = {
        let batch: Vec<_> = (0..asleep)
            .map(|i| {
                let (x, z) = ((i % side) as f32, (i / side) as f32);
                (
                    RigidBody::Dynamic,
                    cube.clone(),
                    Transform::from_xyz(x - side as f32 * 0.5, HALF + 0.01, z - side as f32 * 0.5),
                    Friction(0.6),
                )
            })
            .collect();
        app.world_mut().spawn_batch(batch).collect()
    };
    let mut cubes = resting.clone();
    if kind != Kind::Churn {
        let aside = (active as f32).sqrt().ceil().max(1.0) as usize;
        let batch: Vec<_> = (0..active)
            .map(|i| {
                let (x, z) = ((i % aside) as f32 * 2.0, (i / aside) as f32 * 2.0);
                (
                    RigidBody::Dynamic,
                    cube.clone(),
                    Transform::from_xyz(x + floor_half + 10.0, 1500.0, z),
                    Friction(0.6),
                )
            })
            .collect();
        cubes.extend(app.world_mut().spawn_batch(batch));
    }
    match kind {
        Kind::Interp => {
            for &entity in &cubes {
                app.world_mut()
                    .entity_mut(entity)
                    .insert(PhysicsInterpolation);
            }
        }
        Kind::ZeroLoad => {
            for &entity in &cubes {
                app.world_mut()
                    .entity_mut(entity)
                    .insert(ExternalForce(Vec3::ZERO));
            }
        }
        Kind::Plain | Kind::Churn | Kind::Despawn => {}
    }
    let awake_now = |app: &App| {
        app.world()
            .resource::<JoltWorld>()
            .active_body_poses()
            .len()
    };
    let settled_awake = if kind == Kind::Churn { 0 } else { active };
    let mut settled = false;
    for _ in 0..2000 {
        app.update();
        if awake_now(&app) == settled_awake {
            settled = true;
            break;
        }
    }
    if !settled {
        return Err(format!(
            "GATE broken: {} awake after settling, want {settled_awake}",
            awake_now(&app)
        )
        .into());
    }
    if kind == Kind::Churn {
        // A pit beside the floor, walled, and the awake cubes on a lattice above it.
        let pit = (active as f32 / 10.0).sqrt().ceil() * 1.5;
        let centre = Vec3::new(floor_half + pit + 5.0, 0.0, 0.0);
        let wall = |at: Vec3, half: Vec3| -> Result<_, Error> {
            Ok((
                RigidBody::Static,
                Collider::cuboid(half)?,
                Transform::from_translation(centre + at),
            ))
        };
        let h = pit * 0.5;
        let walls = [
            wall(Vec3::new(0.0, -0.5, 0.0), Vec3::new(h + 0.5, 0.5, h + 0.5))?,
            wall(Vec3::new(h + 0.25, 2.0, 0.0), Vec3::new(0.25, 2.0, h))?,
            wall(Vec3::new(-h - 0.25, 2.0, 0.0), Vec3::new(0.25, 2.0, h))?,
            wall(Vec3::new(0.0, 2.0, h + 0.25), Vec3::new(h, 2.0, 0.25))?,
            wall(Vec3::new(0.0, 2.0, -h - 0.25), Vec3::new(h, 2.0, 0.25))?,
        ];
        app.world_mut().spawn_batch(walls);
        app.world_mut().spawn((
            RigidBody::Kinematic,
            Collider::cuboid(Vec3::new(h * 0.9, 0.4, 0.2))?,
            Transform::from_translation(centre + Vec3::new(0.0, 0.4, 0.0)),
            Paddle,
        ));
        let per_side = ((pit - 0.6) / 0.6).floor().max(1.0) as usize;
        let per_layer = per_side * per_side;
        let batch: Vec<_> = (0..active)
            .map(|i| {
                let layer = i / per_layer;
                let (x, z) = ((i % per_layer) % per_side, (i % per_layer) / per_side);
                let at = Vec3::new(
                    x as f32 * 0.6 - h + 0.6,
                    1.0 + layer as f32 * 0.6,
                    z as f32 * 0.6 - h + 0.6,
                );
                (
                    RigidBody::Dynamic,
                    cube.clone(),
                    Transform::from_translation(centre + at),
                    CollisionEventsEnabled,
                )
            })
            .collect();
        app.world_mut().spawn_batch(batch);
    }
    // One update unmeasured: the churn cubes are created in it.
    app.update();
    std::mem::take(&mut trace.lock().expect("trace").busy);

    let ticks = if kind == Kind::Despawn {
        for &entity in &resting[..DESPAWNED.min(resting.len())] {
            app.world_mut().despawn(entity);
        }
        DESPAWN_TICKS
    } else {
        TICKS
    };
    let mut samples: BTreeMap<&'static str, Vec<u64>> = BTreeMap::new();
    for _ in 0..ticks {
        let start = Instant::now();
        app.update();
        let whole = start.elapsed();
        let busy = std::mem::take(&mut trace.lock().expect("trace").busy);
        for span in SPANS {
            let d = if span == "update" {
                whole
            } else {
                busy.get(span).copied().unwrap_or_default()
            };
            samples
                .entry(span)
                .or_default()
                .push(u64::try_from(d.as_nanos())?);
        }
    }
    let awake = awake_now(&app);
    if kind == Kind::Churn && awake == 0 {
        return Err("GATE broken: the pile settled before the end".into());
    }
    let mut report = format!(
        "syncscalebench 1\nrow {row}\nlive {}\nawake {awake}\n",
        app.world().resource::<JoltWorld>().body_count()
    );
    for span in SPANS {
        let v = samples.get_mut(span).ok_or("no samples")?;
        v.sort_unstable();
        let p50 = v[v.len() / 2];
        let p95 = v[(v.len() * 95 / 100).min(v.len() - 1)];
        let max = v[v.len() - 1];
        writeln!(report, "{span} {p50} {p95} {max}")?;
    }
    report.push_str("end\n");
    Ok(report)
}
