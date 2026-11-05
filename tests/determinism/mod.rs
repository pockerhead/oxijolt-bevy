//! Law 4 harness: the request a child runs, the report it writes, the strict text codec between
//! them and the launcher that re-executes this test binary as a child process.
//!
//! Bevy's task pools are process-global, so every job configuration and frame chunking runs in its
//! own process. Only [`TickDigest`]s enter equality; [`Metadata`] (frames, labels, entity bits,
//! probes, diagnostics) is recorded beside them for the parent's protocol and power checks.

pub mod characters;
mod codec;
pub mod events;
pub mod joints;
pub mod queries;
pub mod record;
pub mod scenes;

pub use characters::CharacterDigest;
pub use events::EventDigest;
pub use joints::JointDigest;
pub use queries::QueryDigest;

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};

use codec::decimal;
use oxijolt_bevy::{JobSystemChoice, JoltSettings};

/// Carries the encoded [`Request`] to the child.
pub const CHILD_ENV: &str = "OXIJOLT_BEVY_LAW4_REQUEST";

/// The file the child writes its report to.
pub const OUT_ENV: &str = "OXIJOLT_BEVY_LAW4_OUT";

/// The report format version.
pub const PROTOCOL: u32 = 10;

/// The ignored test that runs one request in a child process.
pub const CHILD_TEST: &str = "law4_child";

/// How many bytes of a failed child's stdout and stderr an error quotes, from the end.
const OUTPUT_TAIL: usize = 4000;

/// One scene of the corpus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scene {
    BoxStack,
    ParallelSpawners,
    DespawnAfterEvents,
    KinematicAndTeleport,
    ForcesAndImpulses,
    DeferredColliders,
    LiveProperties,
    Joints,
    BreakableTower,
    Compounds,
    MovingCompounds,
    Hulls,
    Queries,
    InlineCompounds,
    BodyBudget,
    SleeperInputs,
    SleepSet,
    /// Characters (feature `character`): kept out of [`Scene::ALL`], run by its own law test.
    #[cfg(feature = "character")]
    Characters,
}

impl Scene {
    /// Every scene, in the order the law runs them.
    pub const ALL: [Scene; 17] = [
        Scene::BoxStack,
        Scene::ParallelSpawners,
        Scene::DespawnAfterEvents,
        Scene::KinematicAndTeleport,
        Scene::ForcesAndImpulses,
        Scene::DeferredColliders,
        Scene::LiveProperties,
        Scene::Joints,
        Scene::BreakableTower,
        Scene::Compounds,
        Scene::MovingCompounds,
        Scene::Hulls,
        Scene::Queries,
        Scene::InlineCompounds,
        Scene::BodyBudget,
        Scene::SleeperInputs,
        Scene::SleepSet,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Scene::BoxStack => "box_stack",
            Scene::ParallelSpawners => "parallel_spawners",
            Scene::DespawnAfterEvents => "despawn_after_events",
            Scene::KinematicAndTeleport => "kinematic_and_teleport",
            Scene::ForcesAndImpulses => "forces_and_impulses",
            Scene::DeferredColliders => "deferred_colliders",
            Scene::LiveProperties => "live_properties",
            Scene::Joints => "joints",
            Scene::BreakableTower => "breakable_tower",
            Scene::Compounds => "compounds",
            Scene::MovingCompounds => "moving_compounds",
            Scene::Hulls => "hulls",
            Scene::Queries => "queries",
            Scene::InlineCompounds => "inline_compounds",
            Scene::BodyBudget => "body_budget",
            Scene::SleeperInputs => "sleeper_inputs",
            Scene::SleepSet => "sleep_set",
            #[cfg(feature = "character")]
            Scene::Characters => "characters",
        }
    }

    /// Every scene this binary can run: [`Scene::ALL`] and, with the `character` feature,
    /// [`Scene::Characters`].
    pub fn every() -> Vec<Scene> {
        #[allow(unused_mut, reason = "extended only with the character feature")]
        let mut scenes = Scene::ALL.to_vec();
        #[cfg(feature = "character")]
        scenes.push(Scene::Characters);
        scenes
    }

    pub fn parse(name: &str) -> Option<Scene> {
        Scene::every()
            .into_iter()
            .find(|scene| scene.name() == name)
    }

    /// The physics ticks a child runs: a multiple of 7 (both chunk sizes divide it), at most 420.
    pub fn ticks(self) -> u64 {
        210
    }

    /// The physics steps a child runs: its ticks minus the ones it pauses.
    pub fn steps(self) -> u64 {
        self.ticks() - scenes::paused_ticks(self)
    }
}

/// The job configuration of the child's physics world. Until oxijolt can read back a world's job
/// system (pockerhead/oxijolt#10), the law cannot prove each row runs on its job system;
/// `law4_jobs_select_their_job_system_choice` checks the harness side.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Jobs {
    /// Jolt's thread pool with one worker.
    Pool1,
    /// Jolt's thread pool with four workers.
    Pool4,
    /// No worker threads: every job runs on the stepping thread.
    Single,
    /// Bevy's compute pool with one thread.
    Bevy1,
    /// Bevy's compute pool with four threads.
    Bevy4,
}

impl Jobs {
    pub const ALL: [Jobs; 5] = [
        Jobs::Pool1,
        Jobs::Pool4,
        Jobs::Single,
        Jobs::Bevy1,
        Jobs::Bevy4,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Jobs::Pool1 => "pool1",
            Jobs::Pool4 => "pool4",
            Jobs::Single => "single",
            Jobs::Bevy1 => "bevy1",
            Jobs::Bevy4 => "bevy4",
        }
    }

    pub fn parse(name: &str) -> Option<Jobs> {
        Jobs::ALL.into_iter().find(|jobs| jobs.name() == name)
    }

    /// The plugin settings of this configuration; everything else is `JoltSettings::default()`.
    pub fn settings(self) -> JoltSettings {
        JoltSettings::default().with_jobs(match self {
            Jobs::Pool1 => JobSystemChoice::JoltPool { workers: 1 },
            Jobs::Pool4 => JobSystemChoice::JoltPool { workers: 4 },
            Jobs::Single => JobSystemChoice::SingleThreaded,
            Jobs::Bevy1 | Jobs::Bevy4 => JobSystemChoice::BevyCompute,
        })
    }

    /// The compute thread count this configuration forces, `None` for the default split of
    /// [`compute_pool_plugins`](crate::support::compute_pool_plugins).
    pub fn compute_override(self) -> Option<usize> {
        match self {
            Jobs::Pool1 | Jobs::Pool4 | Jobs::Single => None,
            Jobs::Bevy1 => Some(1),
            Jobs::Bevy4 => Some(4),
        }
    }

    /// The compute threads the child's pool has: `TaskPoolOptions::with_num_threads(4)` gives 2
    /// (bevy_app 0.20.1) unless [`compute_override`](Self::compute_override) forces a count.
    pub fn compute_threads(self) -> usize {
        self.compute_override().unwrap_or(2)
    }
}

/// What one child runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    pub scene: Scene,
    pub jobs: Jobs,
    /// Fixed ticks per update: 1 or 7.
    pub chunk: u32,
    /// Empty entities spawned before the scene, so every scene `Entity` differs between rows.
    pub offset: u32,
    /// The scene's 1-ulp input perturbation (sensitivity control).
    pub perturb: bool,
    /// Collision steps per physics step: 1 or 2.
    pub substeps: u32,
    /// Every body gets `PhysicsInterpolation`; physics must not see it.
    pub interpolate: bool,
}

impl Request {
    /// The plugin settings of the child: the job configuration's, with the request's substeps, the
    /// scene's layer table, the scene's break cap, the scene's compound build latency, creation
    /// budget and broad-phase optimize policy.
    pub fn settings(&self) -> JoltSettings {
        let mut settings = self.jobs.settings().with_substeps(self.substeps);
        if let Some(layers) = scenes::layers(self.scene) {
            settings = settings.with_layers(layers);
        }
        if let Some(cap) = scenes::max_breaks_per_step(self.scene) {
            settings = settings.with_max_breaks_per_step(cap);
        }
        if let Some(latency) = scenes::compound_latency(self.scene) {
            settings = settings.with_compound_latency(latency);
        }
        if let Some(budget) = scenes::creation_budget(self.scene) {
            settings = settings.with_creation_budget(budget);
        }
        scenes::optimize_policy(self.scene, settings)
    }

    pub fn encode(&self) -> String {
        format!(
            "{},{},{},{},{},{},{}",
            self.scene.name(),
            self.jobs.name(),
            self.chunk,
            self.offset,
            u8::from(self.perturb),
            self.substeps,
            u8::from(self.interpolate)
        )
    }

    pub fn parse(text: &str) -> Result<Request, String> {
        let fields: Vec<&str> = text.split(',').collect();
        let [scene, jobs, chunk, offset, perturb, substeps, interpolate] = fields[..] else {
            return Err(format!("request {text:?}: expected 7 fields"));
        };
        let scene = Scene::parse(scene).ok_or_else(|| format!("unknown scene {scene:?}"))?;
        let jobs = Jobs::parse(jobs).ok_or_else(|| format!("unknown jobs {jobs:?}"))?;
        let chunk = match chunk {
            "1" => 1,
            "7" => 7,
            _ => return Err(format!("chunk {chunk:?} is not 1 or 7")),
        };
        let offset = u32::try_from(decimal(offset)?).map_err(|err| format!("offset: {err}"))?;
        let perturb = match perturb {
            "0" => false,
            "1" => true,
            _ => return Err(format!("perturb {perturb:?} is not 0 or 1")),
        };
        let substeps = match substeps {
            "1" => 1,
            "2" => 2,
            _ => return Err(format!("substeps {substeps:?} is not 1 or 2")),
        };
        let interpolate = match interpolate {
            "0" => false,
            "1" => true,
            _ => return Err(format!("interpolate {interpolate:?} is not 0 or 1")),
        };
        Ok(Request {
            scene,
            jobs,
            chunk,
            offset,
            perturb,
            substeps,
            interpolate,
        })
    }
}

/// The width of oxijolt's `Real` in the child binary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Precision {
    F32,
    F64,
}

impl Precision {
    pub fn current() -> Precision {
        if size_of::<oxijolt::Real>() == 8 {
            Precision::F64
        } else {
            Precision::F32
        }
    }

    fn name(self) -> &'static str {
        match self {
            Precision::F32 => "f32",
            Precision::F64 => "f64",
        }
    }
}

/// The physics state of one live body after a tick: its raw `BodyId`, native pose and velocity bits
/// and its active flag. Never an `Entity` or `user_data`. Joints have their own [`JointDigest`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BodyDigest {
    pub raw: u32,
    /// `f64::from(component).to_bits()`: exact and injective for both `Real` widths.
    pub position: [u64; 3],
    pub rotation: [u32; 4],
    pub linear: [u32; 3],
    pub angular: [u32; 3],
    pub active: bool,
}

/// Every live scene body after one tick, sorted by raw id, the tick's canonical event stream (its
/// raw batches, then its `CollisionEnd`s, then its `CollisionStart`s, then its `JointBroken`s, each
/// in message order),
/// every live labelled joint, sorted by raw id, the query scene's `SpatialQuery` results in
/// probe order, every native character, sorted by raw id, and the plugin's deferred body creations
/// and broad-phase optimization count after the tick. With [`BodyDigest`],
/// [`EventDigest`], [`JointDigest`], [`QueryDigest`] and [`CharacterDigest`] the only equality
/// data: no `Entity`, no `user_data`, no frame.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TickDigest {
    pub step: u64,
    pub bodies: Vec<BodyDigest>,
    pub events: Vec<EventDigest>,
    pub joints: Vec<JointDigest>,
    pub queries: Vec<QueryDigest>,
    pub characters: Vec<CharacterDigest>,
    /// `JoltDiagnostics::deferred_body_creations` after the tick.
    pub deferred: u64,
    /// `JoltDiagnostics::broad_phase_optimizations` after the tick.
    pub optimizations: u64,
}

/// Diagnostics the plugin reported during a child run; every one is zero in a valid run, except the
/// orphans a scene scripts ([`scenes::expected_diag`]) and the `JointBroken` messages, which must
/// equal the `BROKEN` records of the event stream.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Diag {
    pub creation_failed: u64,
    pub input_rejected: u64,
    pub removal_failed: u64,
    pub incomplete_steps: u64,
    pub joint_creation_failed: u64,
    pub joint_removal_failed: u64,
    pub joint_orphaned: u64,
    pub unsupported_breakable: u64,
    pub breakable_rejected: u64,
    pub joint_broken: u64,
}

/// A scene probe: bits of some value read at a step, for one labelled entity.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Probe {
    pub step: u64,
    pub label: u32,
    pub kind: String,
    pub bits: Vec<u64>,
}

/// What a child saw besides physics. Never compared for equality.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Metadata {
    /// `(step, frame)`: the update a tick ran in.
    pub frames: Vec<(u64, u64)>,
    /// `(step, [(label, raw)])`: the mapped labels after each tick, sorted by label.
    pub labels: Vec<(u64, Vec<(u32, u32)>)>,
    /// `(step, [(label, raw)])`: the labels mapped to a live joint after each tick, sorted by label.
    pub joint_labels: Vec<(u64, Vec<(u32, u32)>)>,
    /// `(label, Entity bits)` at the first sighting of each label.
    pub entities: Vec<(u32, u64)>,
    /// `(step, label, label)`: a contact the scene asked about.
    pub contacts: Vec<(u64, u32, u32)>,
    pub probes: Vec<Probe>,
    /// Labels in the order a scene inserted their colliders.
    pub arrival: Vec<u32>,
    /// `(step, labels)`: creation candidates in query iteration order.
    pub candidates: Vec<(u64, Vec<u32>)>,
    pub diag: Diag,
    /// Threads of the child's `ComputeTaskPool`.
    pub pool_threads: usize,
    /// Entities with `PhysicsInterpolation` at the end of the run.
    pub interpolated: u64,
    /// Updates after which some interpolated `Transform` differed from its native pose.
    pub eased_frames: u64,
}

impl Metadata {
    /// The probe of `kind` for `label` at `step`.
    pub fn probe(&self, step: u64, label: u32, kind: &str) -> Result<&[u64], String> {
        self.probes
            .iter()
            .find(|probe| probe.step == step && probe.label == label && probe.kind == kind)
            .map(|probe| probe.bits.as_slice())
            .ok_or_else(|| format!("no {kind} probe of label {label} at step {step}"))
    }

    /// The mapped `(label, raw)` pairs after `step`.
    pub fn labels_at(&self, step: u64) -> Result<&[(u32, u32)], String> {
        self.labels
            .iter()
            .find(|(at, _)| *at == step)
            .map(|(_, labels)| labels.as_slice())
            .ok_or_else(|| format!("no labels at step {step}"))
    }

    /// The raw id of `label` after `step`, `None` when it is not mapped.
    pub fn raw_of(&self, step: u64, label: u32) -> Result<Option<u32>, String> {
        Ok(self
            .labels_at(step)?
            .iter()
            .find(|(l, _)| *l == label)
            .map(|&(_, raw)| raw))
    }

    /// The labels mapped to a live joint after `step`.
    pub fn joint_labels_at(&self, step: u64) -> Result<&[(u32, u32)], String> {
        self.joint_labels
            .iter()
            .find(|(at, _)| *at == step)
            .map(|(_, labels)| labels.as_slice())
            .ok_or_else(|| format!("no joint labels at step {step}"))
    }

    /// The raw joint id of `label` after `step`, `None` when it is not mapped to a live joint.
    pub fn joint_raw_of(&self, step: u64, label: u32) -> Result<Option<u32>, String> {
        Ok(self
            .joint_labels_at(step)?
            .iter()
            .find(|(l, _)| *l == label)
            .map(|&(_, raw)| raw))
    }

    /// The frame `step` ran in.
    pub fn frame_of(&self, step: u64) -> Result<u64, String> {
        self.frames
            .iter()
            .find(|(at, _)| *at == step)
            .map(|&(_, frame)| frame)
            .ok_or_else(|| format!("no frame of step {step}"))
    }
}

/// Everything one child writes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Report {
    pub request: Request,
    pub precision: Precision,
    pub ticks: Vec<TickDigest>,
    pub meta: Metadata,
}

impl Report {
    /// The digest of `raw` after `step`.
    pub fn body(&self, step: u64, raw: u32) -> Result<&BodyDigest, String> {
        let tick = usize::try_from(step)
            .ok()
            .and_then(|step| step.checked_sub(1))
            .and_then(|index| self.ticks.get(index))
            .ok_or_else(|| format!("no tick {step}"))?;
        tick.bodies
            .iter()
            .find(|body| body.raw == raw)
            .ok_or_else(|| format!("no body {raw:08x} at tick {step}"))
    }

    /// The digest of the joint mapped to `label` after `step`.
    pub fn joint_of_label(&self, step: u64, label: u32) -> Result<&JointDigest, String> {
        let raw = self
            .meta
            .joint_raw_of(step, label)?
            .ok_or_else(|| format!("joint label {label} is not mapped at step {step}"))?;
        let tick = usize::try_from(step)
            .ok()
            .and_then(|step| step.checked_sub(1))
            .and_then(|index| self.ticks.get(index))
            .ok_or_else(|| format!("no tick {step}"))?;
        tick.joints
            .iter()
            .find(|joint| joint.raw == raw)
            .ok_or_else(|| format!("no joint {raw:08x} at tick {step}"))
    }

    /// The digest of the body mapped to `label` after `step`.
    pub fn body_of_label(&self, step: u64, label: u32) -> Result<&BodyDigest, String> {
        let raw = self
            .meta
            .raw_of(step, label)?
            .ok_or_else(|| format!("label {label} is not mapped at step {step}"))?;
        self.body(step, raw)
    }
}

/// The first physics difference between two reports: tick, then body population or raw id and
/// field, then the joints, then the event stream, then the queries. Metadata never takes part.
pub fn first_divergence(reference: &Report, other: &Report) -> Option<String> {
    if reference.ticks.len() != other.ticks.len() {
        return Some(format!(
            "tick count {} vs {}",
            reference.ticks.len(),
            other.ticks.len()
        ));
    }
    for (a, b) in reference.ticks.iter().zip(&other.ticks) {
        let step = a.step;
        if a.step != b.step {
            return Some(format!("tick {step}: step {} vs {}", a.step, b.step));
        }
        let raws = |t: &TickDigest| t.bodies.iter().map(|b| b.raw).collect::<Vec<_>>();
        if raws(a) != raws(b) {
            return Some(format!(
                "tick {step}: population {:08x?} vs {:08x?}",
                raws(a),
                raws(b)
            ));
        }
        for (x, y) in a.bodies.iter().zip(&b.bodies) {
            let raw = x.raw;
            let field = if x.position != y.position {
                format!("position {:016x?} vs {:016x?}", x.position, y.position)
            } else if x.rotation != y.rotation {
                format!("rotation {:08x?} vs {:08x?}", x.rotation, y.rotation)
            } else if x.linear != y.linear {
                format!("linear {:08x?} vs {:08x?}", x.linear, y.linear)
            } else if x.angular != y.angular {
                format!("angular {:08x?} vs {:08x?}", x.angular, y.angular)
            } else if x.active != y.active {
                format!("active {} vs {}", x.active, y.active)
            } else {
                continue;
            };
            return Some(format!("tick {step}: body {raw:08x} {field}"));
        }
        if let Some(divergence) = joints::divergence(step, &a.joints, &b.joints) {
            return Some(divergence);
        }
        if a.deferred != b.deferred {
            return Some(format!(
                "tick {step}: deferred {} vs {}",
                a.deferred, b.deferred
            ));
        }
        if a.optimizations != b.optimizations {
            return Some(format!(
                "tick {step}: optimizations {} vs {}",
                a.optimizations, b.optimizations
            ));
        }
        if a.events.len() != b.events.len() {
            return Some(format!(
                "tick {step}: event count {} vs {}",
                a.events.len(),
                b.events.len()
            ));
        }
        for (i, (x, y)) in a.events.iter().zip(&b.events).enumerate() {
            if x != y {
                return Some(format!(
                    "tick {step}: event {i} tag {} {:016x?} vs tag {} {:016x?}",
                    x.tag, x.words, y.tag, y.words
                ));
            }
        }
        if let Some(divergence) = queries::divergence(step, &a.queries, &b.queries) {
            return Some(divergence);
        }
        if let Some(divergence) = characters::divergence(step, &a.characters, &b.characters) {
            return Some(divergence);
        }
    }
    None
}

/// Removes its file when dropped, also when the parent panics.
struct TempFile(PathBuf);

impl Drop for TempFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

static COUNTER: AtomicU64 = AtomicU64::new(0);

/// Runs `request` in a child process of this test binary and returns its validated report.
pub fn run_child(request: &Request) -> Result<Report, String> {
    run_child_with_filter(request, CHILD_TEST)
}

/// [`run_child`] with the child running the test filter `filter` instead of [`CHILD_TEST`].
pub fn run_child_with_filter(request: &Request, filter: &str) -> Result<Report, String> {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"));
    std::fs::create_dir_all(dir).map_err(|err| format!("{}: {err}", dir.display()))?;
    let path = dir.join(format!(
        "law4-{}-{}.txt",
        std::process::id(),
        COUNTER.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = std::fs::remove_file(&path);
    let file = TempFile(path);
    let encoded = request.encode();
    let exe = std::env::current_exe().map_err(|err| format!("current_exe: {err}"))?;
    let output = Command::new(exe)
        .args([filter, "--exact", "--ignored", "--test-threads=1"])
        .env(CHILD_ENV, &encoded)
        .env(OUT_ENV, &file.0)
        .output()
        .map_err(|err| format!("child {encoded} did not start: {err}"))?;
    if !output.status.success() {
        return Err(format!(
            "child {encoded} failed: {}\nstdout:{}\nstderr:{}",
            output.status,
            tail(&output.stdout),
            tail(&output.stderr)
        ));
    }
    let text = std::fs::read_to_string(&file.0).map_err(|err| {
        format!(
            "child {encoded} wrote no report: {err}\nstdout:{}",
            tail(&output.stdout)
        )
    })?;
    let report = Report::decode(&text).map_err(|err| format!("child {encoded}: {err}"))?;
    if report.request != *request {
        return Err(format!(
            "child {encoded} echoed {}",
            report.request.encode()
        ));
    }
    Ok(report)
}

fn tail(bytes: &[u8]) -> String {
    let text = String::from_utf8_lossy(bytes);
    let start = text.len().saturating_sub(OUTPUT_TAIL);
    let start = (start..=text.len())
        .find(|&i| text.is_char_boundary(i))
        .unwrap_or(text.len());
    text[start..].to_owned()
}
