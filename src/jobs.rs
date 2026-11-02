//! The job system a world runs Jolt's jobs on.

use std::sync::Arc;

use bevy::tasks::{ComputeTaskPool, TaskPool};
use oxijolt::{Job, JobSystem, WorldSettings};

use crate::error::JoltInitError;

/// Where Jolt runs the jobs it splits each physics step into.
///
/// Set it with [`JoltSettings::with_jobs`](crate::JoltSettings::with_jobs). It replaces any job
/// system in the `WorldSettings` given to [`JoltSettings::new`](crate::JoltSettings::new). Results
/// are bit-identical for every choice and worker count of one binary. The default is
/// [`JoltPool`](Self::JoltPool) with `available_parallelism - 1` workers, clamped to `1..=64`.
///
/// ```
/// use bevy::prelude::*;
/// use oxijolt_bevy::{JobSystemChoice, JoltPlugin, JoltSettings};
///
/// # fn main() -> Result<(), oxijolt_bevy::JoltInitError> {
/// App::new()
///     .add_plugins(MinimalPlugins)
///     .add_plugins(JoltPlugin::new(
///         JoltSettings::default().with_jobs(JobSystemChoice::BevyCompute),
///     )?);
/// # Ok(())
/// # }
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum JobSystemChoice {
    /// Jolt's own thread pool. Its OS threads compete with Bevy's task pools for cores.
    JoltPool {
        /// Jolt worker threads in addition to the thread that steps the world, `1..=64`
        /// ([`WorldSettings::MAX_WORKER_THREADS`]). A value out of range makes
        /// [`JoltPlugin::new`](crate::JoltPlugin::new) return
        /// [`JoltInitError::World`] with
        /// [`WorldError::InvalidValue`](oxijolt::WorldError::InvalidValue).
        workers: u32,
    },
    /// Jolt's jobs run as detached tasks on Bevy's `ComputeTaskPool`, so the app has one pool.
    ///
    /// The pool is resolved once, in [`JoltPlugin::new`](crate::JoltPlugin::new): add
    /// `TaskPoolPlugin` (part of `MinimalPlugins` and `DefaultPlugins`) first, or the result is
    /// [`JoltInitError::NoComputeTaskPool`]. The concurrency Jolt sees is the pool's thread count
    /// plus the stepping thread, at most 65, read once.
    ///
    /// The step stays correct and finishes with every pool thread busy: at Jolt's barrier the
    /// stepping thread runs every job no pool thread has started.
    ///
    /// Without Bevy's `multi_threaded` feature the pool runs a spawned task inline on the calling
    /// thread, so every job runs on the stepping thread: the results are the same, with no
    /// parallelism. That pool reports one thread, so the concurrency is 2. Spawning in that mode
    /// also runs other tasks pending on that thread's local executor inside Jolt's callback.
    BevyCompute,
    /// Jolt's single-threaded job system; Jolt starts no threads.
    SingleThreaded,
}

impl Default for JobSystemChoice {
    fn default() -> Self {
        Self::JoltPool {
            workers: default_workers(bevy::tasks::available_parallelism()),
        }
    }
}

/// `parallelism - 1`, clamped to `1..=MAX_WORKER_THREADS`.
fn default_workers(parallelism: usize) -> u32 {
    let max = WorldSettings::MAX_WORKER_THREADS;
    u32::try_from(parallelism.saturating_sub(1))
        .unwrap_or(max)
        .clamp(1, max)
}

/// The pool's threads and the stepping thread, capped at `MAX_CONCURRENCY`.
fn concurrency(threads: usize) -> u32 {
    u32::try_from(threads)
        .map_or(u32::MAX, |n| n.saturating_add(1))
        .min(WorldSettings::MAX_CONCURRENCY)
}

impl JobSystemChoice {
    /// Sets this choice on `world`, replacing the job system chosen there.
    pub(crate) fn apply(self, world: WorldSettings) -> Result<WorldSettings, JoltInitError> {
        Ok(match self {
            Self::JoltPool { workers } => world.worker_threads(workers),
            Self::SingleThreaded => world.single_threaded(),
            Self::BevyCompute => world.job_system(Arc::new(BevyComputeJobs::new()?)),
        })
    }
}

/// Jolt's jobs as detached tasks on Bevy's `ComputeTaskPool`.
pub(crate) struct BevyComputeJobs {
    pool: &'static TaskPool,
}

impl BevyComputeJobs {
    /// The adapter on the global compute pool, which must exist already.
    pub(crate) fn new() -> Result<Self, JoltInitError> {
        let pool: &'static ComputeTaskPool =
            ComputeTaskPool::try_get().ok_or(JoltInitError::NoComputeTaskPool)?;
        Ok(Self { pool })
    }
}

impl JobSystem for BevyComputeJobs {
    fn max_concurrency(&self) -> u32 {
        concurrency(self.pool.thread_num())
    }

    fn queue_job(&self, job: Job) {
        self.pool.spawn(async move { job.run() }).detach();
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
    use std::sync::{Barrier, Condvar, Mutex, OnceLock, mpsc};
    use std::thread::{self, ThreadId};
    use std::time::{Duration, Instant};

    use bevy::tasks::TaskPoolBuilder;

    use oxijolt::{
        BodyId, BodySettings, ContactCandidate, ContactListener, ContactManifold, ContactSettings,
        PhysicsWorld, RVec3, Real, Shape, ValidateResult, Vec3, WorldError,
    };

    use super::*;

    #[test]
    fn default_workers_follow_available_parallelism() {
        for (parallelism, workers) in [
            (0, 1),
            (1, 1),
            (2, 1),
            (3, 2),
            (8, 7),
            (65, 64),
            (66, 64),
            (usize::MAX, 64),
        ] {
            assert_eq!(default_workers(parallelism), workers, "{parallelism}");
        }
        assert_eq!(
            JobSystemChoice::default(),
            JobSystemChoice::JoltPool {
                workers: default_workers(bevy::tasks::available_parallelism())
            }
        );
    }

    #[test]
    fn bevy_compute_concurrency_is_threads_plus_one_capped() {
        for (threads, expected) in [(0, 1), (1, 2), (4, 5), (64, 65), (65, 65), (usize::MAX, 65)] {
            assert_eq!(concurrency(threads), expected, "{threads}");
        }
    }

    /// Runs every job inside `queue_job`, as Bevy's single-threaded task pool does.
    struct Inline;

    impl JobSystem for Inline {
        fn max_concurrency(&self) -> u32 {
            2
        }

        fn queue_job(&self, job: Job) {
            job.run();
        }
    }

    #[test]
    fn every_choice_overrides_the_world_job_system() {
        ComputeTaskPool::get_or_init(TaskPool::new);
        let starts = [
            ("default", WorldSettings::default()),
            (
                "worker_threads(7)",
                WorldSettings::default().worker_threads(7),
            ),
            (
                "single_threaded",
                WorldSettings::default().single_threaded(),
            ),
            (
                "job_system(Inline)",
                WorldSettings::default().job_system(Arc::new(Inline)),
            ),
        ];
        let tokens = [
            "jobs: ThreadPool(3)",
            "jobs: SingleThreaded",
            "jobs: Caller(JobSystem)",
        ];
        let choices = [
            (JobSystemChoice::JoltPool { workers: 3 }, tokens[0]),
            (JobSystemChoice::SingleThreaded, tokens[1]),
            (JobSystemChoice::BevyCompute, tokens[2]),
        ];
        for (start_name, start) in &starts {
            for (choice, expected) in choices {
                let applied = choice
                    .apply(start.clone())
                    .unwrap_or_else(|err| panic!("{choice:?} on {start_name}: {err}"));
                let text = format!("{applied:?}");
                for token in tokens {
                    assert_eq!(
                        text.contains(token),
                        token == expected,
                        "{choice:?} on {start_name}: {token:?} in {text}"
                    );
                }
            }
        }
        let zero = JobSystemChoice::JoltPool { workers: 0 }
            .apply(WorldSettings::default())
            .expect("the worker count is validated by PhysicsWorld::new");
        assert!(matches!(
            PhysicsWorld::new(zero),
            Err(WorldError::InvalidValue(_))
        ));
    }

    /// A static ground and 64 dynamic cubes (8 x 8, 1.5 m pitch) at y = 2.
    fn falling_cubes(world: &mut PhysicsWorld) -> Vec<BodyId> {
        let ground = Shape::new_box(Vec3::new(40.0, 0.5, 40.0)).expect("ground shape");
        world
            .create_body(
                &ground,
                &BodySettings::new_static().position(RVec3::new(0.0, -0.5, 0.0)),
            )
            .expect("ground body");
        let cube = Shape::new_box(Vec3::new(0.5, 0.5, 0.5)).expect("cube shape");
        let mut cubes = Vec::new();
        for i in 0..8u8 {
            for j in 0..8u8 {
                let position = RVec3::new(1.5 * Real::from(i), 2.0, 1.5 * Real::from(j));
                let settings = BodySettings::new_dynamic().position(position);
                cubes.push(world.create_body(&cube, &settings).expect("cube body"));
            }
        }
        cubes
    }

    /// Runs `steps` complete steps and asserts every cube fell.
    fn step_and_fall(world: &mut PhysicsWorld, cubes: &[BodyId], steps: usize) {
        for _ in 0..steps {
            let report = world.step(1.0 / 60.0).expect("step");
            assert!(report.is_complete(), "{report:?}");
        }
        for &id in cubes {
            let y = world.body(id).expect("cube").position().y;
            assert!(y < 2.0, "cube {id:?} at y {y}");
        }
    }

    /// The real adapter behind a counter.
    struct Counting {
        inner: BevyComputeJobs,
        queued: AtomicUsize,
    }

    impl JobSystem for Counting {
        fn max_concurrency(&self) -> u32 {
            self.inner.max_concurrency()
        }

        fn queue_job(&self, job: Job) {
            self.queued.fetch_add(1, Ordering::Relaxed);
            self.inner.queue_job(job);
        }
    }

    #[test]
    fn bevy_compute_adapter_receives_jolt_jobs() {
        ComputeTaskPool::get_or_init(TaskPool::new);
        let counting = Arc::new(Counting {
            inner: BevyComputeJobs::new().expect("the compute pool exists"),
            queued: AtomicUsize::new(0),
        });
        assert!(
            std::ptr::eq(counting.inner.pool, &**ComputeTaskPool::get()),
            "the adapter does not hold the global compute pool"
        );
        assert_eq!(
            counting.max_concurrency(),
            concurrency(ComputeTaskPool::get().thread_num())
        );
        let mut world = PhysicsWorld::new(WorldSettings::default().job_system(counting.clone()))
            .expect("world");
        let cubes = falling_cubes(&mut world);
        step_and_fall(&mut world, &cubes, 10);
        assert!(counting.queued.load(Ordering::Relaxed) > 0, "no job queued");
    }

    /// The ids of `pool`'s own threads. Each of `thread_num` tasks blocks at a barrier until all
    /// have started, so every pool thread runs exactly one of them; the stepping thread never runs
    /// one (it does not tick the pool here).
    fn pool_thread_ids(pool: &TaskPool) -> HashSet<ThreadId> {
        let threads = pool.thread_num();
        assert!(threads > 0, "GATE broken: the compute pool has no threads");
        let barrier = Arc::new(Barrier::new(threads));
        let (sender, receiver) = mpsc::channel();
        for _ in 0..threads {
            let barrier = barrier.clone();
            let sender = sender.clone();
            pool.spawn(async move {
                barrier.wait();
                let _ = sender.send(thread::current().id());
            })
            .detach();
        }
        let ids: HashSet<ThreadId> = (0..threads)
            .map(|joined| {
                receiver
                    .recv_timeout(Duration::from_secs(30))
                    .unwrap_or_else(|err| {
                        panic!("GATE broken: {joined} of {threads} compute threads joined: {err}")
                    })
            })
            .collect();
        assert_eq!(ids.len(), threads, "GATE broken: pool threads not distinct");
        ids
    }

    /// How long the stepping thread holds its job for a pool thread to run another one. Only an
    /// adapter that never uses the pool waits it out.
    const HOLD: Duration = Duration::from_secs(10);

    /// Records the threads Jolt calls the contact listener on. Jolt calls it from inside its
    /// jobs, so a call on a thread is a job that ran there.
    struct ThreadWitness {
        stepping: ThreadId,
        off_stepping: Mutex<Vec<ThreadId>>,
        recorded_off_stepping: Condvar,
        hold_until: OnceLock<Instant>,
        waited_out_hold: AtomicBool,
        /// Listener calls on any thread: zero means the scene produced no contact at all.
        calls: AtomicUsize,
    }

    impl ThreadWitness {
        fn record(&self) {
            self.calls.fetch_add(1, Ordering::Relaxed);
            let id = thread::current().id();
            let mut off_stepping = self.off_stepping.lock().expect("witness lock");
            if id != self.stepping {
                off_stepping.push(id);
                self.recorded_off_stepping.notify_all();
                return;
            }
            // Until a job has run elsewhere, the stepping thread does not finish its job, so it
            // cannot run the jobs it would leave to the pool; the pool is free to run them.
            let hold_until = *self.hold_until.get_or_init(|| Instant::now() + HOLD);
            let remaining = hold_until.saturating_duration_since(Instant::now());
            let (_held, wait) = self
                .recorded_off_stepping
                .wait_timeout_while(off_stepping, remaining, |off| off.is_empty())
                .expect("witness lock");
            if wait.timed_out() {
                self.waited_out_hold.store(true, Ordering::Relaxed);
            }
        }
    }

    impl ContactListener for ThreadWitness {
        fn contact_validate(&self, _: &ContactCandidate) -> ValidateResult {
            self.record();
            ValidateResult::AcceptAllContactsForThisBodyPair
        }

        fn contact_added(&self, _: &ContactManifold, _: &mut ContactSettings) {
            self.record();
        }

        fn contact_persisted(&self, _: &ContactManifold, _: &mut ContactSettings) {
            self.record();
        }
    }

    #[test]
    fn bevy_compute_adapter_runs_jolt_jobs_on_compute_threads() {
        // The pool type `ComputeTaskPool` wraps, owned by this test: the global pool is shared
        // with the rest of the test binary, which can keep every one of its threads busy for the
        // whole step. Its threads are identified by id, as on the global pool, whose thread names
        // depend on whoever built it first.
        let pool: &'static TaskPool =
            Box::leak(Box::new(TaskPoolBuilder::new().num_threads(2).build()));
        let pool_threads = pool_thread_ids(pool);
        let counting = Arc::new(Counting {
            inner: BevyComputeJobs { pool },
            queued: AtomicUsize::new(0),
        });
        let mut world = PhysicsWorld::new(WorldSettings::default().job_system(counting.clone()))
            .expect("world");
        let witness = Arc::new(ThreadWitness {
            stepping: thread::current().id(),
            off_stepping: Mutex::new(Vec::new()),
            recorded_off_stepping: Condvar::new(),
            hold_until: OnceLock::new(),
            waited_out_hold: AtomicBool::new(false),
            calls: AtomicUsize::new(0),
        });
        world.set_contact_listener(Some(witness.clone()));
        let cubes = falling_cubes(&mut world);
        let queued_before = counting.queued.load(Ordering::Relaxed);
        step_and_fall(&mut world, &cubes, 60);
        world.set_contact_listener(None);
        // Besides the job the stepping thread holds, the pool needs another one to run.
        let queued = counting.queued.load(Ordering::Relaxed) - queued_before;
        assert!(
            queued > 1,
            "GATE broken: the steps queued {queued} jobs through the adapter, the pool needs two"
        );
        let calls = witness.calls.load(Ordering::Relaxed);
        assert!(calls > 0, "GATE broken: no contact callback was recorded");
        let off_stepping = witness.off_stepping.lock().expect("witness lock");
        assert!(
            off_stepping.iter().any(|id| pool_threads.contains(id)),
            "no Jolt job ran on a compute pool thread; off the stepping thread: {off_stepping:?}"
        );
        assert!(
            !witness.waited_out_hold.load(Ordering::Relaxed),
            "GATE broken: a pool job ran only after HOLD; the scene left the pool none during it"
        );
    }

    #[test]
    fn inline_queue_leaves_jobs_to_the_stepping_thread() {
        let mut world = PhysicsWorld::new(WorldSettings::default().job_system(Arc::new(Inline)))
            .expect("world");
        let cubes = falling_cubes(&mut world);
        step_and_fall(&mut world, &cubes, 60);
    }
}
