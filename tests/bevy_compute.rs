//! `JobSystemChoice::BevyCompute`: a missing compute pool is a typed error, and the step finishes
//! with every compute thread blocked, because the stepping thread runs any job no pool thread
//! started at Jolt's barrier.
//!
//! No test in this binary initialises a Bevy task pool in its own process; pools exist only in
//! child processes of this binary, one configuration per child.
//!
//! The saturation child runs every schedule on a single-threaded executor: Bevy's multi-threaded
//! executor cannot run any system while every compute thread is blocked. The `bevy1` rows of law 4
//! cover a busy pool under the normal executor.

mod support;

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU8, AtomicU64, Ordering};
use std::sync::mpsc::{self, Sender};
use std::thread::ThreadId;
use std::time::{Duration, Instant};

use bevy::ecs::schedule::{Schedules, SingleThreadedExecutor};
use bevy::prelude::*;
use bevy::tasks::ComputeTaskPool;
use oxijolt_bevy::{
    Collider, JobSystemChoice, JoltDiagnostics, JoltInitError, JoltPlugin, JoltSettings,
    PhysicsStep, RigidBody, ownership_report,
};

/// The compute thread count of the saturation child: 1 or 4.
const THREADS_ENV: &str = "OXIJOLT_BEVY_SATURATION_THREADS";

/// The file the saturation child writes its report to.
const OUT_ENV: &str = "OXIJOLT_BEVY_SATURATION_OUT";

/// The ignored test that runs one saturation in a child process.
const CHILD_TEST: &str = "saturation_child";

/// Child exit code: the stepping updates with a saturated pool did not finish in time.
const STEPPING_HUNG: i32 = 3;

/// Child exit code: releasing the pool or dropping the app did not finish in time.
const CLEANUP_HUNG: i32 = 4;

/// Child exit code: building the app or saturating the pool did not finish in time.
const SETUP_HUNG: i32 = 5;

/// Child exit code: the update with a free pool, the first one that runs the adapter, did not
/// finish in time.
const FREE_UPDATE_HUNG: i32 = 6;

/// Child exit code: the update with a free pool panicked.
const FREE_UPDATE_PANICKED: i32 = 7;

/// Dynamic cubes in the saturation scene.
const CUBES: u32 = 64;

/// Physics ticks run while the pool is saturated.
const STEPS: u64 = 60;

/// How many bytes of a failed child's stdout and stderr an error quotes, from the end.
const OUTPUT_TAIL: usize = 4000;

/// The report format version.
const PROTOCOL: u32 = 2;

#[test]
fn bevy_compute_without_a_compute_pool_is_a_typed_init_error() {
    assert!(
        ComputeTaskPool::try_get().is_none(),
        "GATE broken: a compute pool exists in this process"
    );
    let Err(err) = JoltPlugin::new(JoltSettings::default().with_jobs(JobSystemChoice::BevyCompute))
    else {
        panic!("BevyCompute without a compute pool built a plugin");
    };
    assert_eq!(err, JoltInitError::NoComputeTaskPool);
    assert!(std::error::Error::source(&err).is_none());
    assert!(err.to_string().contains("TaskPoolPlugin"), "{err}");
}

// The child: build, step with a free pool, saturate, step, report.

const SETUP: u8 = 0;
const FREE_UPDATE: u8 = 1;
const SATURATING: u8 = 2;
const STEPPING: u8 = 3;
const CLEANUP: u8 = 4;
const DONE: u8 = 5;

/// The child's current phase, read by its watchdog.
static PHASE: AtomicU8 = AtomicU8::new(SETUP);

/// Exits the process with the phase's code when a phase outlives its deadline; returns once the
/// child is done. The deadline bounds a hang; it is never the verdict on a finished run.
fn start_watchdog() {
    std::thread::spawn(|| {
        let mut phase = PHASE.load(Ordering::SeqCst);
        let mut since = Instant::now();
        loop {
            std::thread::sleep(Duration::from_millis(50));
            let now = PHASE.load(Ordering::SeqCst);
            if now != phase {
                phase = now;
                since = Instant::now();
            }
            let (deadline, code) = match phase {
                SETUP | SATURATING => (120, SETUP_HUNG),
                FREE_UPDATE => (60, FREE_UPDATE_HUNG),
                STEPPING => (60, STEPPING_HUNG),
                CLEANUP => (30, CLEANUP_HUNG),
                _ => return,
            };
            if since.elapsed() > Duration::from_secs(deadline) {
                eprintln!("saturation child: phase {phase} exceeded {deadline} s");
                std::process::exit(code);
            }
        }
    });
}

/// Releases every blocked compute thread when dropped, also when the child panics.
struct Release(Vec<Sender<()>>);

impl Drop for Release {
    fn drop(&mut self) {
        for release in &self.0 {
            let _ = release.send(());
        }
    }
}

/// Blocks every one of the `n` compute threads with a task that acknowledges, from its thread,
/// that it runs, then waits for its release. Returns the guard and the acknowledged count.
fn saturate(n: usize) -> (Release, usize) {
    let pool = ComputeTaskPool::get();
    let (ack_tx, ack_rx) = mpsc::channel::<ThreadId>();
    let mut release = Release(Vec::new());
    for _ in 0..n {
        let (release_tx, release_rx) = mpsc::channel::<()>();
        release.0.push(release_tx);
        let ack_tx = ack_tx.clone();
        pool.spawn(async move {
            let _ = ack_tx.send(std::thread::current().id());
            let _ = release_rx.recv();
        })
        .detach();
    }
    let mut threads: Vec<ThreadId> = Vec::new();
    for _ in 0..n {
        let id = ack_rx
            .recv_timeout(Duration::from_secs(10))
            .unwrap_or_else(|err| panic!("GATE broken: a blocking task did not start: {err}"));
        if !threads.contains(&id) {
            threads.push(id);
        }
    }
    assert_eq!(
        threads.len(),
        n,
        "GATE broken: {n} blocking tasks run on {} distinct threads",
        threads.len()
    );
    (release, threads.len())
}

/// Runs one saturation in a child process. Not a test on its own: without its environment it
/// fails with "GATE broken", so `cargo test -- --include-ignored` fails by design.
#[test]
#[ignore = "saturation child; run only by bevy_compute_steps_with_every_compute_thread_blocked"]
fn saturation_child() {
    let n: usize = std::env::var(THREADS_ENV)
        .ok()
        .and_then(|text| text.parse().ok())
        .filter(|n| *n == 1 || *n == 4)
        .unwrap_or_else(|| panic!("GATE broken: {THREADS_ENV} must be 1 or 4"));
    let out = std::env::var(OUT_ENV).unwrap_or_else(|_| panic!("GATE broken: {OUT_ENV} unset"));
    start_watchdog();

    let mut app = support::app_from(
        support::compute_pool_plugins(Some(n)),
        JoltSettings::default().with_jobs(JobSystemChoice::BevyCompute),
    );
    let pool_threads = ComputeTaskPool::get().thread_num();
    assert_eq!(
        pool_threads, n,
        "GATE broken: the child's compute pool has {pool_threads} threads"
    );

    let ground = app
        .world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(40.0, 0.5, 40.0)).expect("valid half extents"),
            Transform::from_xyz(0.0, -0.5, 0.0),
        ))
        .id();
    let mut cubes = Vec::new();
    for i in 0..8u8 {
        for j in 0..8u8 {
            let at = Vec3::new((f32::from(i) - 3.5) * 1.5, 2.0, (f32::from(j) - 3.5) * 1.5);
            let cube = app
                .world_mut()
                .spawn((
                    RigidBody::Dynamic,
                    Collider::cuboid(Vec3::splat(0.5)).expect("valid half extents"),
                    Transform::from_translation(at),
                ))
                .id();
            cubes.push((cube, at.y));
        }
    }

    // With free threads: the bodies are created and one step runs. This update is the first to
    // run the adapter, so its hang or panic is an outcome of the code under test, not of the
    // harness; the bodies it maps are a witness the parent checks after the verdict.
    PHASE.store(FREE_UPDATE, Ordering::SeqCst);
    let free = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        support::update(&mut app, 1, 1);
    }));
    if free.is_err() {
        std::process::exit(FREE_UPDATE_PANICKED);
    }
    PHASE.store(SATURATING, Ordering::SeqCst);
    let before = app.world().resource::<PhysicsStep>().get();
    let mapped = std::iter::once(ground)
        .chain(cubes.iter().map(|&(cube, _)| cube))
        .filter(|&entity| support::body_of(&mut app, entity).is_some())
        .count();

    for (_, schedule) in app.world_mut().resource_mut::<Schedules>().iter_mut() {
        schedule.set_executor(SingleThreadedExecutor::new());
    }
    let (release, blocked) = saturate(n);

    PHASE.store(STEPPING, Ordering::SeqCst);
    for _ in 0..STEPS {
        support::update(&mut app, 1, 1);
    }

    PHASE.store(CLEANUP, Ordering::SeqCst);
    let steps = app.world().resource::<PhysicsStep>().get() - before;
    let fell = cubes
        .iter()
        .filter(|&&(cube, y)| {
            app.world()
                .get::<Transform>(cube)
                .is_some_and(|transform| transform.translation.y < y)
        })
        .count();
    let incomplete = app.world().resource::<JoltDiagnostics>().incomplete_steps();
    let consistent = ownership_report(app.world_mut()).is_some_and(|r| r.is_consistent());
    let report = Report {
        threads: n,
        blocked,
        cubes: u32::try_from(cubes.len()).expect("64 cubes"),
        mapped: u32::try_from(mapped).expect("at most 65 bodies"),
        steps,
        fell: u32::try_from(fell).expect("at most 64 cubes"),
        incomplete,
        consistent,
    };
    std::fs::write(&out, report.encode())
        .unwrap_or_else(|err| panic!("GATE broken: cannot write {out}: {err}"));
    drop(release);
    drop(app);
    PHASE.store(DONE, Ordering::SeqCst);
}

// The report codec.

/// What the saturation child observed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Report {
    /// Compute threads in the child's pool.
    threads: usize,
    /// Compute threads blocked, each acknowledged from its own thread.
    blocked: usize,
    /// Dynamic cubes in the scene.
    cubes: u32,
    /// Bodies (the ground and the cubes) mapped after the update with a free pool.
    mapped: u32,
    /// Physics steps executed during the saturated updates.
    steps: u64,
    /// Cubes below their spawn height afterwards.
    fell: u32,
    /// `JoltDiagnostics::incomplete_steps` afterwards.
    incomplete: u64,
    /// Whether the ownership report is consistent afterwards.
    consistent: bool,
}

impl Report {
    fn encode(&self) -> String {
        format!(
            "saturation {PROTOCOL}\nthreads {}\nblocked {}\ncubes {}\nmapped {}\nsteps {}\n\
             fell {}\nincomplete {}\nconsistent {}\nend\n",
            self.threads,
            self.blocked,
            self.cubes,
            self.mapped,
            self.steps,
            self.fell,
            self.incomplete,
            u8::from(self.consistent)
        )
    }

    fn decode(text: &str) -> Result<Report, String> {
        let body = text
            .strip_suffix('\n')
            .ok_or("the report does not end with a newline")?;
        let lines: Vec<&str> = body.split('\n').collect();
        let [
            magic,
            threads,
            blocked,
            cubes,
            mapped,
            steps,
            fell,
            incomplete,
            consistent,
            end,
        ] = lines[..]
        else {
            return Err(format!("expected 10 lines, got {}", lines.len()));
        };
        if magic != format!("saturation {PROTOCOL}") {
            return Err(format!("bad header {magic:?}"));
        }
        if end != "end" {
            return Err(format!("expected end, got {end:?}"));
        }
        let consistent = match field(consistent, "consistent")? {
            0 => false,
            1 => true,
            other => return Err(format!("consistent must be 0 or 1, got {other}")),
        };
        let size =
            |line, key| usize::try_from(field(line, key)?).map_err(|err| format!("{key}: {err}"));
        let small =
            |line, key| u32::try_from(field(line, key)?).map_err(|err| format!("{key}: {err}"));
        Ok(Report {
            threads: size(threads, "threads")?,
            blocked: size(blocked, "blocked")?,
            cubes: small(cubes, "cubes")?,
            mapped: small(mapped, "mapped")?,
            steps: field(steps, "steps")?,
            fell: small(fell, "fell")?,
            incomplete: field(incomplete, "incomplete")?,
            consistent,
        })
    }
}

/// The decimal value of the line `"<key> <value>"`.
fn field(line: &str, key: &str) -> Result<u64, String> {
    let value = line
        .strip_prefix(key)
        .and_then(|rest| rest.strip_prefix(' '))
        .ok_or_else(|| format!("expected {key}, got {line:?}"))?;
    if value.is_empty() || !value.bytes().all(|b| b.is_ascii_digit()) {
        return Err(format!("{key}: not a decimal: {value:?}"));
    }
    value.parse().map_err(|err| format!("{key}: {err}"))
}

// The launcher.

/// How a child process ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Outcome {
    /// The child test ran to its end (exit 0).
    Ran,
    /// The update with a free pool hung or panicked: the adapter failed before saturation.
    FreeUpdateFailed,
    /// The watchdog ended the stepping phase: the saturated step did not finish.
    SteppingHung,
    /// Anything else: a harness panic, a setup or cleanup hang, a crash.
    Harness,
}

fn classify(code: Option<i32>) -> Outcome {
    match code {
        Some(0) => Outcome::Ran,
        Some(FREE_UPDATE_HUNG | FREE_UPDATE_PANICKED) => Outcome::FreeUpdateFailed,
        Some(STEPPING_HUNG) => Outcome::SteppingHung,
        _ => Outcome::Harness,
    }
}

/// A finished child: its outcome, the report it wrote (if any) and its output tails.
struct ChildRun {
    outcome: Outcome,
    status: String,
    report: Option<String>,
    stdout: String,
    stderr: String,
}

impl ChildRun {
    /// The decoded report of a child that ran.
    fn report(&self) -> Result<Report, String> {
        let text = self.report.as_deref().ok_or_else(|| {
            format!(
                "the saturation child wrote no report\nstdout:{}",
                self.stdout
            )
        })?;
        Report::decode(text).map_err(|err| format!("saturation report: {err}"))
    }
}

/// Removes its file when dropped, also when the parent panics.
struct TempFile(PathBuf);

impl Drop for TempFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

static COUNTER: AtomicU64 = AtomicU64::new(0);

/// Runs the test `filter` of this binary in a child process with `n` compute threads.
fn run_saturation(n: usize, filter: &str) -> Result<ChildRun, String> {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"));
    std::fs::create_dir_all(dir).map_err(|err| format!("{}: {err}", dir.display()))?;
    let path = dir.join(format!(
        "saturation-{}-{}.txt",
        std::process::id(),
        COUNTER.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = std::fs::remove_file(&path);
    let file = TempFile(path);
    let exe = std::env::current_exe().map_err(|err| format!("current_exe: {err}"))?;
    let output = Command::new(exe)
        .args([filter, "--exact", "--ignored", "--test-threads=1"])
        .env(THREADS_ENV, n.to_string())
        .env(OUT_ENV, &file.0)
        .output()
        .map_err(|err| format!("saturation child did not start: {err}"))?;
    Ok(ChildRun {
        outcome: classify(output.status.code()),
        status: output.status.to_string(),
        report: std::fs::read_to_string(&file.0).ok(),
        stdout: tail(&output.stdout),
        stderr: tail(&output.stderr),
    })
}

fn tail(bytes: &[u8]) -> String {
    let text = String::from_utf8_lossy(bytes);
    let start = text.len().saturating_sub(OUTPUT_TAIL);
    let start = (start..=text.len())
        .find(|&i| text.is_char_boundary(i))
        .unwrap_or(text.len());
    text[start..].to_owned()
}

// The law and its harness checks.

#[test]
fn bevy_compute_steps_with_every_compute_thread_blocked() {
    for n in [1usize, 4] {
        let run = run_saturation(n, CHILD_TEST).unwrap_or_else(|err| panic!("GATE broken: {err}"));
        match run.outcome {
            Outcome::Ran => {}
            Outcome::FreeUpdateFailed => panic!(
                "barrier law violated: {n} free compute threads, the first update did not \
                 finish: {}\nstdout:{}\nstderr:{}",
                run.status, run.stdout, run.stderr
            ),
            Outcome::SteppingHung => panic!(
                "barrier law violated: {n} blocked compute threads, the stepping updates did not \
                 finish"
            ),
            Outcome::Harness => panic!(
                "GATE broken: the saturation child with {n} threads failed: {}\nstdout:{}\nstderr:{}",
                run.status, run.stdout, run.stderr
            ),
        }
        let report = run
            .report()
            .unwrap_or_else(|err| panic!("GATE broken: {err}"));
        if report.threads != n || report.blocked != n || report.cubes != CUBES {
            panic!("GATE broken: the child did not saturate {n} threads: {report:?}");
        }

        // The verdict.
        if report.steps != STEPS {
            panic!(
                "barrier law violated: {n} blocked threads, {} of {STEPS} steps executed",
                report.steps
            );
        }

        // Witnesses, after the verdict.
        if report.mapped != CUBES + 1 {
            panic!(
                "barrier law violated: {n} free compute threads, {} of {} bodies created",
                report.mapped,
                CUBES + 1
            );
        }
        if report.fell != CUBES {
            panic!(
                "barrier law violated: {n} blocked threads, {} of {CUBES} cubes fell",
                report.fell
            );
        }
        if report.incomplete != 0 {
            panic!(
                "barrier law violated: {n} blocked threads, {} incomplete steps",
                report.incomplete
            );
        }
        if !report.consistent {
            panic!(
                "barrier law violated: {n} blocked threads, the ownership report is inconsistent"
            );
        }
    }
}

#[test]
fn saturation_missing_child_output_is_gate_broken() {
    let run = run_saturation(1, "saturation_filter_that_matches_no_test")
        .unwrap_or_else(|err| panic!("{err}"));
    assert_eq!(run.outcome, Outcome::Ran, "{}", run.status);
    let err = run
        .report()
        .expect_err("a child that runs no test writes no report");
    assert!(err.contains("wrote no report"), "{err}");
}

#[test]
fn saturation_reports_are_validated_strictly() {
    let sample = Report {
        threads: 4,
        blocked: 4,
        cubes: 64,
        mapped: 65,
        steps: 60,
        fell: 64,
        incomplete: 0,
        consistent: true,
    };
    let text = sample.encode();
    assert_eq!(Report::decode(&text), Ok(sample));

    let rejected = [
        ("wrong magic", text.replace("saturation 2", "saturashun 2")),
        (
            "wrong protocol",
            text.replace("saturation 2", "saturation 1"),
        ),
        ("missing line", text.replace("fell 64\n", "")),
        ("missing mapped", text.replace("mapped 65\n", "")),
        (
            "reordered lines",
            text.replace("steps 60\nfell 64\n", "fell 64\nsteps 60\n"),
        ),
        ("non-decimal value", text.replace("steps 60", "steps 0x3c")),
        ("consistent 2", text.replace("consistent 1", "consistent 2")),
        ("missing end", text.replace("end\n", "")),
        ("no final newline", text.trim_end_matches('\n').to_owned()),
        ("trailing data", format!("{text}extra\n")),
        ("trailing blank line", format!("{text}\n")),
    ];
    for (case, bad) in rejected {
        assert!(
            Report::decode(&bad).is_err(),
            "{case} was accepted: {bad:?}"
        );
    }
}

#[test]
fn saturation_exit_codes_are_classified() {
    let cases = [
        (Some(0), Outcome::Ran),
        (Some(3), Outcome::SteppingHung),
        (Some(4), Outcome::Harness),
        (Some(5), Outcome::Harness),
        (Some(6), Outcome::FreeUpdateFailed),
        (Some(7), Outcome::FreeUpdateFailed),
        (Some(101), Outcome::Harness),
        (None, Outcome::Harness),
    ];
    for (code, outcome) in cases {
        assert_eq!(classify(code), outcome, "{code:?}");
    }
}
