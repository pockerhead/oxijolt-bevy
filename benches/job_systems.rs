//! Job systems under competing Bevy work: step time and update time of `JoltPool` (the default),
//! `BevyCompute` and `SingleThreaded` (reference), with and without compute-pool work in flight
//! while the native step runs.
//!
//! The busy load: just before `PhysicsSystems::Step`, a system spawns one fixed-work task on all
//! but one compute thread (the free thread runs the schedule, `Step` included); a system after
//! `Step` waits for them. Every task records when it ran, and a busy run fails unless, on every
//! measured tick, at least one task ran while `Step` did.
//!
//! Run with `cargo bench --bench job_systems`. The parent process runs every configuration in a
//! fresh child process of this executable, one at a time, three repetitions in rotated order, and
//! prints a table; the raw child reports go to `target/bench/job_systems-<profile>.txt`. The child
//! reads `OXIJOLT_BEVY_BENCH=<config>,<scene>,<load>` and writes its report to
//! `OXIJOLT_BEVY_BENCH_OUT`.
//!
//! Scenes run at the default 64 Hz with one fixed tick per update. After one priming update, 120
//! warm-up ticks are discarded and 600 ticks are measured. Percentiles are nearest rank on the
//! sorted samples (index `ceil(p * N) - 1`).

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{Duration, Instant};

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::tasks::{AsyncComputeTaskPool, ComputeTaskPool, IoTaskPool, Task, block_on};
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::{
    Collider, JobSystemChoice, JoltDiagnostics, JoltEntities, JoltPlugin, JoltSettings, JoltWorld,
    LinearVelocity, PhysicsSystems, RigidBody,
};

const SPEC_ENV: &str = "OXIJOLT_BEVY_BENCH";
const OUT_ENV: &str = "OXIJOLT_BEVY_BENCH_OUT";
const CONFIGS: [&str; 3] = ["jolt_pool", "bevy_compute", "single_threaded"];
const SCENES: [&str; 2] = ["pile", "wall"];
const LOADS: [&str; 2] = ["idle", "busy"];
const REPETITIONS: usize = 3;
const WARMUP: usize = 120;
const MEASURED: usize = 600;
const AWAKE_EVERY: usize = 60;
/// Xorshift iterations of one busy task; fixed work, not a time target.
const BUSY_ITERATIONS: u32 = 3_000_000;
const KEYS: [&str; 18] = [
    "config",
    "scene",
    "load",
    "jolt_workers",
    "compute_threads",
    "async_compute_threads",
    "io_threads",
    "bodies",
    "ticks",
    "step_ns",
    "update_ns",
    "overlap_ticks",
    "overlap_tasks",
    "covered_ticks",
    "busy_ticks",
    "busy_tasks",
    "busy_checksum",
    "awake",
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
    values: Vec<String>,
}

impl Run {
    fn get(&self, key: &str) -> &str {
        let index = KEYS.iter().position(|k| *k == key).expect("a key of KEYS");
        &self.values[index]
    }

    /// `[p50, p95, max]` of a `*_ns` line.
    fn stats(&self, key: &str) -> [u64; 3] {
        let mut out = [0; 3];
        for (slot, value) in out.iter_mut().zip(self.get(key).split(' ')) {
            *slot = value.parse().unwrap_or(0);
        }
        out
    }
}

fn parent() -> Result<(), Error> {
    let exe = std::env::current_exe()?;
    let tmp = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    let mut raw = String::new();
    let mut runs = Vec::new();
    for repetition in 0..REPETITIONS {
        for scene in SCENES {
            for load in LOADS {
                for k in 0..CONFIGS.len() {
                    let config = CONFIGS[(k + repetition) % CONFIGS.len()];
                    let spec = format!("{config},{scene},{load}");
                    let out = tmp.join(format!("job_systems-{}.txt", std::process::id()));
                    let _ = std::fs::remove_file(&out);
                    let output = Command::new(&exe)
                        .env(SPEC_ENV, &spec)
                        .env(OUT_ENV, &out)
                        .output()?;
                    if !output.status.success() {
                        return Err(format!(
                            "child {spec} failed: {}\n{}",
                            output.status,
                            String::from_utf8_lossy(&output.stderr)
                        )
                        .into());
                    }
                    let text = std::fs::read_to_string(&out)
                        .map_err(|e| format!("child {spec} wrote no report: {e}"))?;
                    let _ = std::fs::remove_file(&out);
                    let run = decode(&text).map_err(|e| format!("child {spec}: {e}"))?;
                    if run.get("config") != config
                        || run.get("scene") != scene
                        || run.get("load") != load
                    {
                        return Err(format!("child {spec} reported another configuration").into());
                    }
                    let measured = MEASURED.to_string();
                    if load == "busy" && run.get("overlap_ticks") != measured {
                        return Err(format!(
                            "child {spec}: the load overlapped {} of {MEASURED} steps",
                            run.get("overlap_ticks")
                        )
                        .into());
                    }
                    println!(
                        "repetition {repetition} {spec}: step {:?} ns",
                        run.stats("step_ns")
                    );
                    writeln!(raw, "# repetition {repetition}")?;
                    raw.push_str(&text);
                    runs.push(run);
                }
            }
        }
    }
    let table = summary(&runs);
    println!("\n{table}");
    let dir = tmp.parent().unwrap_or(Path::new(".")).join("bench");
    std::fs::create_dir_all(&dir)?;
    let file = dir.join(format!("job_systems-{}.txt", profile()));
    std::fs::write(&file, format!("{raw}\n{table}"))?;
    println!("raw reports: {}", file.display());
    Ok(())
}

/// Strict codec: magic line, every key once in `KEYS` order, then `end` and a final newline.
fn decode(text: &str) -> Result<Run, String> {
    let body = text.strip_suffix('\n').ok_or("no final newline")?;
    let mut lines = body.split('\n');
    if lines.next() != Some("jobbench 2") {
        return Err("bad magic".into());
    }
    let mut values = Vec::new();
    for key in KEYS {
        let line = lines.next().ok_or_else(|| format!("missing {key}"))?;
        let value = line
            .strip_prefix(key)
            .and_then(|rest| rest.strip_prefix(' '))
            .ok_or_else(|| format!("expected {key}, got {line:?}"))?;
        let well_formed = match key {
            "config" | "scene" | "load" => !value.is_empty() && !value.contains(' '),
            "step_ns" | "update_ns" => {
                value.split(' ').count() == 3 && value.split(' ').all(decimal)
            }
            "awake" => {
                value.split(',').count() == MEASURED / AWAKE_EVERY && value.split(',').all(decimal)
            }
            _ => decimal(value),
        };
        if !well_formed {
            return Err(format!("bad value for {key}: {value:?}"));
        }
        values.push(value.to_owned());
    }
    if lines.next() != Some("end") || lines.next().is_some() {
        return Err("expected end as the last line".into());
    }
    Ok(Run { values })
}

fn decimal(text: &str) -> bool {
    !text.is_empty() && text.bytes().all(|b| b.is_ascii_digit())
}

/// The p50/p95/max of each run and, per configuration, the median of the repetitions' p95s.
fn summary(runs: &[Run]) -> String {
    let mut table = format!(
        "profile {}, {WARMUP} warm-up + {MEASURED} measured ticks, {REPETITIONS} repetitions\n\
         times in microseconds; p95* = median of the repetitions' p95 (not a pooled percentile)\n\n\
         | scene | load | config | step p50 | step p95 | step max | step p95* | update p50 | update p95 | update max | update p95* | overlap ticks | overlap tasks | covered ticks | busy tasks |\n\
         |---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n",
        profile()
    );
    let us = |ns: u64| format!("{:.1}", ns as f64 / 1000.0);
    for scene in SCENES {
        for load in LOADS {
            for config in CONFIGS {
                let group: Vec<&Run> = runs
                    .iter()
                    .filter(|r| {
                        r.get("config") == config
                            && r.get("scene") == scene
                            && r.get("load") == load
                    })
                    .collect();
                let column = |key: &str, i: usize| {
                    group
                        .iter()
                        .map(|r| us(r.stats(key)[i]))
                        .collect::<Vec<_>>()
                        .join(" / ")
                };
                let median_p95 = |key: &str| {
                    let mut p95: Vec<u64> = group.iter().map(|r| r.stats(key)[1]).collect();
                    p95.sort_unstable();
                    p95.get(p95.len() / 2).map_or("-".to_owned(), |&ns| us(ns))
                };
                let joined = |key: &str| {
                    group
                        .iter()
                        .map(|r| r.get(key))
                        .collect::<Vec<_>>()
                        .join(" / ")
                };
                let _ = writeln!(
                    table,
                    "| {scene} | {load} | {config} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} |",
                    column("step_ns", 0),
                    column("step_ns", 1),
                    column("step_ns", 2),
                    median_p95("step_ns"),
                    column("update_ns", 0),
                    column("update_ns", 1),
                    column("update_ns", 2),
                    median_p95("update_ns"),
                    joined("overlap_ticks"),
                    joined("overlap_tasks"),
                    joined("covered_ticks"),
                    joined("busy_tasks"),
                );
            }
        }
    }
    table
}

// ----- child -----

/// The busy load: its tasks in flight, their completed work, and when each task of the last tick
/// ran.
#[derive(Resource, Default)]
struct BusyLoad {
    checksum: u64,
    tasks: u64,
    in_flight: Vec<Task<(u64, Instant, Instant)>>,
    windows: Vec<(Instant, Instant)>,
}

/// When the last tick entered and left `PhysicsSystems::Step`.
#[derive(Resource, Default)]
struct StepWindow {
    begin: Option<Instant>,
    end: Option<Instant>,
}

fn xorshift(seed: u64) -> u64 {
    let mut x = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
    for _ in 0..BUSY_ITERATIONS {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        x = std::hint::black_box(x);
    }
    x
}

/// Spawns one task of fixed work on every compute thread but one, just before `Step`, and returns
/// at once: the tasks run while the remaining thread runs the schedule.
fn busy_spawn(mut load: ResMut<BusyLoad>) {
    let pool = ComputeTaskPool::get();
    for seed in 0..pool.thread_num().saturating_sub(1) as u64 {
        load.in_flight.push(pool.spawn(async move {
            let start = Instant::now();
            let sum = xorshift(seed + 1);
            (sum, start, Instant::now())
        }));
    }
}

/// Waits for the tasks of this tick, after `Step`; bounded by their fixed work.
fn busy_join(mut load: ResMut<BusyLoad>) {
    for task in std::mem::take(&mut load.in_flight) {
        let (sum, start, end) = block_on(task);
        load.tasks += 1;
        load.checksum = load.checksum.wrapping_add(sum);
        load.windows.push((start, end));
    }
}

fn step_begin(mut window: ResMut<StepWindow>) {
    window.begin = Some(Instant::now());
}

fn step_end(mut window: ResMut<StepWindow>) {
    window.end = Some(Instant::now());
}

fn spawn_scene(app: &mut App, scene: &str) -> Result<(), Error> {
    let world = app.world_mut();
    world.spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(40.0, 0.5, 40.0))?,
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));
    let cube = Collider::cuboid(Vec3::splat(0.5))?;
    match scene {
        // 1000 cubes in a 10 x 10 x 10 lattice at 1.1 m pitch, the lowest layer at y = 1.
        "pile" => {
            for i in 0..10 {
                for j in 0..10 {
                    for k in 0..10 {
                        let at = Vec3::new(
                            1.1 * i as f32 - 4.95,
                            1.0 + 1.1 * j as f32,
                            1.1 * k as f32 - 4.95,
                        );
                        world.spawn((
                            RigidBody::Dynamic,
                            cube.clone(),
                            Transform::from_translation(at),
                        ));
                    }
                }
            }
        }
        // A 20 x 10 wall of touching cubes in the z = 0 plane and five cubes launched into it.
        "wall" => {
            for i in 0..20 {
                for j in 0..10 {
                    let at = Vec3::new(i as f32 - 9.5, 0.5 + j as f32, 0.0);
                    world.spawn((
                        RigidBody::Dynamic,
                        cube.clone(),
                        Transform::from_translation(at),
                    ));
                }
            }
            for n in 0..5 {
                let at = Vec3::new(3.0 * n as f32 - 6.0, 1.5 + 2.0 * n as f32, -3.0);
                world.spawn((
                    RigidBody::Dynamic,
                    cube.clone(),
                    Transform::from_translation(at),
                    LinearVelocity(Vec3::new(0.0, 0.0, 6.0)),
                ));
            }
        }
        other => return Err(format!("unknown scene {other:?}").into()),
    }
    Ok(())
}

/// `(mapped bodies, awake bodies)` among the entities with a `RigidBody`.
fn body_counts(app: &mut App) -> Result<(usize, usize), Error> {
    let counts = app
        .world_mut()
        .run_system_once(
            |map: JoltEntities, jolt: Res<JoltWorld>, bodies: Query<Entity, With<RigidBody>>| {
                let ids: Vec<_> = bodies
                    .iter()
                    .filter_map(|entity| map.body_of(entity))
                    .collect();
                let awake = ids
                    .iter()
                    .filter(|&&id| jolt.body(id).is_ok_and(|b| b.is_active()))
                    .count();
                (ids.len(), awake)
            },
        )
        .map_err(|e| e.to_string())?;
    Ok(counts)
}

/// Nearest rank: index `ceil(p * N) - 1` of the sorted samples; `[p50, p95, max]`.
fn percentiles(mut samples: Vec<Duration>) -> [u128; 3] {
    samples.sort_unstable();
    let n = samples.len();
    let rank = |p: f64| samples[((p * n as f64).ceil() as usize).max(1) - 1].as_nanos();
    [rank(0.50), rank(0.95), samples[n - 1].as_nanos()]
}

fn child(spec: &str) -> Result<String, Error> {
    let [config, scene, load] = <[&str; 3]>::try_from(spec.split(',').collect::<Vec<_>>())
        .map_err(|_| format!("bad {SPEC_ENV}: {spec:?}"))?;
    let choice = match config {
        "jolt_pool" => JobSystemChoice::default(),
        "bevy_compute" => JobSystemChoice::BevyCompute,
        "single_threaded" => JobSystemChoice::SingleThreaded,
        other => return Err(format!("unknown config {other:?}").into()),
    };
    let jolt_workers = match choice {
        JobSystemChoice::JoltPool { workers } => workers,
        _ => 0,
    };
    let busy_load = match load {
        "idle" => false,
        "busy" => true,
        other => return Err(format!("unknown load {other:?}").into()),
    };

    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default().with_jobs(choice))?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1))
        .init_resource::<BusyLoad>()
        .init_resource::<StepWindow>()
        .add_systems(
            FixedPostUpdate,
            (
                step_begin
                    .after(PhysicsSystems::SyncToPhysics)
                    .before(PhysicsSystems::Step),
                step_end
                    .after(PhysicsSystems::Step)
                    .before(PhysicsSystems::SyncFromPhysics),
            ),
        );
    if busy_load {
        if ComputeTaskPool::get().thread_num() < 2 {
            return Err("the busy load needs at least 2 compute threads".into());
        }
        app.add_systems(
            FixedPostUpdate,
            (
                busy_spawn
                    .after(PhysicsSystems::SyncToPhysics)
                    .before(step_begin),
                busy_join.after(step_end),
            ),
        );
    }
    spawn_scene(&mut app, scene)?;
    app.update(); // starts the clock; no tick

    let mut step_samples = Vec::with_capacity(MEASURED);
    let mut update_samples = Vec::with_capacity(MEASURED);
    let mut awake = Vec::new();
    let (mut overlap_ticks, mut covered_ticks, mut busy_ticks) = (0u32, 0u32, 0u32);
    let mut overlap_tasks = 0u64;
    let mut incomplete = app.world().resource::<JoltDiagnostics>().incomplete_steps();
    for tick in 0..WARMUP + MEASURED {
        *app.world_mut().resource_mut::<StepWindow>() = StepWindow::default();
        app.world_mut().resource_mut::<BusyLoad>().windows.clear();
        let started = Instant::now();
        app.update();
        let update = started.elapsed();

        let diagnostics = app.world().resource::<JoltDiagnostics>();
        if diagnostics.steps_this_frame() != 1 {
            return Err(format!(
                "tick {tick}: {} steps in one update",
                diagnostics.steps_this_frame()
            )
            .into());
        }
        if diagnostics.incomplete_steps() != incomplete {
            return Err(format!("tick {tick}: incomplete step (dropped contacts)").into());
        }
        incomplete = diagnostics.incomplete_steps();
        let step = diagnostics.last_step_duration();
        let window = app.world().resource::<StepWindow>();
        let (Some(begin), Some(end)) = (window.begin, window.end) else {
            return Err(format!("tick {tick}: step markers did not run").into());
        };
        let windows = &app.world().resource::<BusyLoad>().windows;
        if busy_load && windows.is_empty() {
            return Err(format!("tick {tick}: the busy load did not run").into());
        }
        if tick < WARMUP {
            continue;
        }
        step_samples.push(step);
        update_samples.push(update);
        if !windows.is_empty() {
            busy_ticks += 1;
            // At least one task ran while `Step` did.
            let overlapping = windows
                .iter()
                .filter(|&&(start, stop)| start < end && begin < stop)
                .count();
            if overlapping == 0 {
                return Err(format!("tick {tick}: no busy task ran during the step").into());
            }
            overlap_ticks += 1;
            overlap_tasks += overlapping as u64;
            // Every task ran from before `Step` began until after it ended.
            if windows
                .iter()
                .all(|&(start, stop)| start <= begin && end <= stop)
            {
                covered_ticks += 1;
            }
        }
        if (tick - WARMUP) % AWAKE_EVERY == AWAKE_EVERY - 1 {
            awake.push(body_counts(&mut app)?.1.to_string());
        }
    }
    let (bodies, _) = body_counts(&mut app)?;
    let load_state = app.world().resource::<BusyLoad>();
    let [s50, s95, smax] = percentiles(step_samples);
    let [u50, u95, umax] = percentiles(update_samples);
    let values = [
        config.to_owned(),
        scene.to_owned(),
        load.to_owned(),
        jolt_workers.to_string(),
        ComputeTaskPool::get().thread_num().to_string(),
        AsyncComputeTaskPool::get().thread_num().to_string(),
        IoTaskPool::get().thread_num().to_string(),
        bodies.to_string(),
        MEASURED.to_string(),
        format!("{s50} {s95} {smax}"),
        format!("{u50} {u95} {umax}"),
        overlap_ticks.to_string(),
        overlap_tasks.to_string(),
        covered_ticks.to_string(),
        busy_ticks.to_string(),
        load_state.tasks.to_string(),
        load_state.checksum.to_string(),
        awake.join(","),
    ];
    let mut report = String::from("jobbench 2\n");
    for (key, value) in KEYS.iter().zip(values) {
        writeln!(report, "{key} {value}")?;
    }
    report.push_str("end\n");
    Ok(report)
}
