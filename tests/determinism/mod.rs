//! Law 4 harness: the request a child runs, the report it writes, the strict text codec between
//! them and the launcher that re-executes this test binary as a child process.
//!
//! Bevy's task pools are process-global, so every job configuration and frame chunking runs in its
//! own process. Only [`TickDigest`]s enter equality; [`Metadata`] (frames, labels, entity bits,
//! probes, diagnostics) is recorded beside them for the parent's protocol and power checks.

pub mod events;
pub mod joints;
pub mod record;
pub mod scenes;

pub use events::EventDigest;
pub use joints::JointDigest;

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};

use oxijolt_bevy::{JobSystemChoice, JoltSettings};

/// Carries the encoded [`Request`] to the child.
pub const CHILD_ENV: &str = "OXIJOLT_BEVY_LAW4_REQUEST";

/// The file the child writes its report to.
pub const OUT_ENV: &str = "OXIJOLT_BEVY_LAW4_OUT";

/// The report format version.
pub const PROTOCOL: u32 = 3;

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
}

impl Scene {
    /// Every scene, in the order the law runs them.
    pub const ALL: [Scene; 8] = [
        Scene::BoxStack,
        Scene::ParallelSpawners,
        Scene::DespawnAfterEvents,
        Scene::KinematicAndTeleport,
        Scene::ForcesAndImpulses,
        Scene::DeferredColliders,
        Scene::LiveProperties,
        Scene::Joints,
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
        }
    }

    pub fn parse(name: &str) -> Option<Scene> {
        Scene::ALL.into_iter().find(|scene| scene.name() == name)
    }

    /// The physics ticks a child runs: a multiple of 7 (both chunk sizes divide it), at most 420.
    pub fn ticks(self) -> u64 {
        210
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
}

impl Request {
    /// The plugin settings of the child: the job configuration's, with the scene's layer table.
    pub fn settings(&self) -> JoltSettings {
        let settings = self.jobs.settings();
        match scenes::layers(self.scene) {
            Some(layers) => settings.with_layers(layers),
            None => settings,
        }
    }

    pub fn encode(&self) -> String {
        format!(
            "{},{},{},{},{}",
            self.scene.name(),
            self.jobs.name(),
            self.chunk,
            self.offset,
            u8::from(self.perturb)
        )
    }

    pub fn parse(text: &str) -> Result<Request, String> {
        let fields: Vec<&str> = text.split(',').collect();
        let [scene, jobs, chunk, offset, perturb] = fields[..] else {
            return Err(format!("request {text:?}: expected 5 fields"));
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
        Ok(Request {
            scene,
            jobs,
            chunk,
            offset,
            perturb,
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
/// raw batches, then its `CollisionEnd`s, then its `CollisionStart`s, each in message order) and
/// every live labelled joint, sorted by raw id. With [`BodyDigest`], [`EventDigest`] and
/// [`JointDigest`] the only equality data: no `Entity`, no `user_data`, no frame.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TickDigest {
    pub step: u64,
    pub bodies: Vec<BodyDigest>,
    pub events: Vec<EventDigest>,
    pub joints: Vec<JointDigest>,
}

/// Diagnostics the plugin reported during a child run; every one is zero in a valid run, except the
/// orphans a scene scripts ([`scenes::expected_diag`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Diag {
    pub creation_failed: u64,
    pub input_rejected: u64,
    pub removal_failed: u64,
    pub incomplete_steps: u64,
    pub joint_creation_failed: u64,
    pub joint_removal_failed: u64,
    pub joint_orphaned: u64,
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

    pub fn encode(&self) -> String {
        let mut out = String::new();
        let n = self.ticks.len();
        let _ = writeln!(out, "law4 {PROTOCOL}");
        let _ = writeln!(out, "request {}", self.request.encode());
        let _ = writeln!(out, "precision {}", self.precision.name());
        let _ = writeln!(out, "ticks {n}");
        for tick in &self.ticks {
            let _ = writeln!(
                out,
                "tick {} {} {} {}",
                tick.step,
                tick.bodies.len(),
                tick.events.len(),
                tick.joints.len()
            );
            for b in &tick.bodies {
                let _ = write!(out, "body {:08x}", b.raw);
                for p in b.position {
                    let _ = write!(out, " {p:016x}");
                }
                for v in b.rotation.iter().chain(&b.linear).chain(&b.angular) {
                    let _ = write!(out, " {v:08x}");
                }
                let _ = writeln!(out, " {}", u8::from(b.active));
            }
            for e in &tick.events {
                let _ = write!(out, "event {} {}", e.tag, e.words.len());
                for w in &e.words {
                    let _ = write!(out, " {w:016x}");
                }
                out.push('\n');
            }
            for joint in &tick.joints {
                joints::encode(&mut out, joint);
            }
        }
        let meta = &self.meta;
        for (step, frame) in &meta.frames {
            let _ = writeln!(out, "meta frame {step} {frame}");
        }
        for (step, labels) in &meta.labels {
            let _ = write!(out, "meta labels {step} {}", labels.len());
            for (label, raw) in labels {
                let _ = write!(out, " {label}:{raw:08x}");
            }
            out.push('\n');
        }
        for (step, labels) in &meta.joint_labels {
            let _ = write!(out, "meta joints {step} {}", labels.len());
            for (label, raw) in labels {
                let _ = write!(out, " {label}:{raw:08x}");
            }
            out.push('\n');
        }
        for (label, bits) in &meta.entities {
            let _ = writeln!(out, "meta entity {label} {bits:016x}");
        }
        for (step, a, b) in &meta.contacts {
            let _ = writeln!(out, "meta contact {step} {a} {b}");
        }
        for probe in &meta.probes {
            let _ = write!(
                out,
                "meta probe {} {} {} {}",
                probe.step,
                probe.label,
                probe.kind,
                probe.bits.len()
            );
            for bits in &probe.bits {
                let _ = write!(out, " {bits:016x}");
            }
            out.push('\n');
        }
        let _ = write!(out, "meta arrival {}", meta.arrival.len());
        for label in &meta.arrival {
            let _ = write!(out, " {label}");
        }
        out.push('\n');
        for (step, labels) in &meta.candidates {
            let _ = write!(out, "meta candidates {step} {}", labels.len());
            for label in labels {
                let _ = write!(out, " {label}");
            }
            out.push('\n');
        }
        let d = meta.diag;
        let _ = writeln!(
            out,
            "meta diag {} {} {} {} {} {} {}",
            d.creation_failed,
            d.input_rejected,
            d.removal_failed,
            d.incomplete_steps,
            d.joint_creation_failed,
            d.joint_removal_failed,
            d.joint_orphaned
        );
        let _ = writeln!(out, "meta pool {}", meta.pool_threads);
        let _ = writeln!(out, "end {n}");
        out
    }

    pub fn decode(text: &str) -> Result<Report, String> {
        let mut lines = text.split('\n').enumerate().peekable();
        let mut next = |what: &str| -> Result<(usize, Vec<&str>), String> {
            match lines.next() {
                Some((at, line)) => Ok((at + 1, line.split(' ').collect())),
                None => Err(format!("report ends before {what}")),
            }
        };

        let (at, magic) = next("the magic")?;
        let protocol = PROTOCOL.to_string();
        if magic != ["law4", protocol.as_str()] {
            return Err(format!(
                "line {at}: not a law4 v{PROTOCOL} report: {magic:?}"
            ));
        }
        let (at, request) = next("the request")?;
        let request = match request[..] {
            ["request", encoded] => {
                Request::parse(encoded).map_err(|err| format!("line {at}: {err}"))?
            }
            _ => return Err(format!("line {at}: bad request record {request:?}")),
        };
        let (at, precision) = next("the precision")?;
        let precision = match precision[..] {
            ["precision", "f32"] => Precision::F32,
            ["precision", "f64"] => Precision::F64,
            _ => return Err(format!("line {at}: bad precision record {precision:?}")),
        };
        let (at, count) = next("the tick count")?;
        let n = match count[..] {
            ["ticks", n] => decimal(n).map_err(|err| format!("line {at}: {err}"))?,
            _ => return Err(format!("line {at}: bad ticks record {count:?}")),
        };

        let mut ticks = Vec::new();
        for expected in 1..=n {
            let (at, header) = next("a tick record")?;
            let (step, count, events, joint_count) = match header[..] {
                ["tick", step, count, events, joints] => (
                    decimal(step),
                    decimal(count),
                    decimal(events),
                    decimal(joints),
                ),
                _ => return Err(format!("line {at}: expected tick {expected}: {header:?}")),
            };
            let (step, count, events, joint_count) = (step?, count?, events?, joint_count?);
            if step != expected {
                return Err(format!("line {at}: tick {step}, expected {expected}"));
            }
            let mut bodies: Vec<BodyDigest> = Vec::new();
            for _ in 0..count {
                let (at, f) = next("a body record")?;
                let body = parse_body(&f).map_err(|err| format!("line {at}: {err}"))?;
                if bodies.last().is_some_and(|last| last.raw >= body.raw) {
                    return Err(format!("line {at}: raw ids not strictly increasing"));
                }
                bodies.push(body);
            }
            let mut digests = Vec::new();
            for _ in 0..events {
                let (at, f) = next("an event record")?;
                let event = parse_event(&f).map_err(|err| format!("line {at}: {err}"))?;
                digests.push(event);
            }
            let mut joint_digests: Vec<JointDigest> = Vec::new();
            for _ in 0..joint_count {
                let (at, f) = next("a joint record")?;
                let joint = joints::parse(&f).map_err(|err| format!("line {at}: {err}"))?;
                if joint_digests
                    .last()
                    .is_some_and(|last| last.raw >= joint.raw)
                {
                    return Err(format!("line {at}: joint raw ids not strictly increasing"));
                }
                joint_digests.push(joint);
            }
            ticks.push(TickDigest {
                step,
                bodies,
                events: digests,
                joints: joint_digests,
            });
        }

        let mut meta = Metadata::default();
        let (mut arrival, mut diag, mut pool) = (false, false, false);
        loop {
            let (at, f) = next("the end trailer")?;
            if f[0] == "end" {
                if f.len() != 2 || decimal(f[1])? != n {
                    return Err(format!(
                        "line {at}: end trailer {f:?} does not match {n} ticks"
                    ));
                }
                break;
            }
            if f[0] != "meta" || f.len() < 2 {
                return Err(format!(
                    "line {at}: expected a meta record or the end: {f:?}"
                ));
            }
            parse_meta(&f[1..], &mut meta, &mut arrival, &mut diag, &mut pool)
                .map_err(|err| format!("line {at}: {err}"))?;
        }
        if !(arrival && diag && pool) {
            return Err("missing arrival, diag or pool record".to_owned());
        }
        match lines.next() {
            Some((_, "")) if lines.peek().is_none() => {}
            None => return Err("report does not end with a newline".to_owned()),
            Some((at, _)) => return Err(format!("line {}: trailing data", at + 1)),
        }
        Ok(Report {
            request,
            precision,
            ticks,
            meta,
        })
    }
}

fn parse_body(f: &[&str]) -> Result<BodyDigest, String> {
    if f.len() != 16 || f[0] != "body" {
        return Err(format!("bad body record ({} fields)", f.len()));
    }
    let w32 = |i: usize| hex(f[i], 8).map(|v| v as u32);
    let w64 = |i: usize| hex(f[i], 16);
    let active = match f[15] {
        "0" => false,
        "1" => true,
        other => return Err(format!("active flag {other:?}")),
    };
    Ok(BodyDigest {
        raw: w32(1)?,
        position: [w64(2)?, w64(3)?, w64(4)?],
        rotation: [w32(5)?, w32(6)?, w32(7)?, w32(8)?],
        linear: [w32(9)?, w32(10)?, w32(11)?],
        angular: [w32(12)?, w32(13)?, w32(14)?],
        active,
    })
}

fn parse_event(f: &[&str]) -> Result<EventDigest, String> {
    if f.len() < 3 || f[0] != "event" {
        return Err(format!("bad event record {:?}", f.first()));
    }
    let tag = u8::try_from(decimal(f[1])?).map_err(|err| format!("event tag: {err}"))?;
    let n = usize::try_from(decimal(f[2])?).map_err(|err| err.to_string())?;
    if f.len() - 3 != n {
        return Err(format!(
            "{} event words where the count says {n}",
            f.len() - 3
        ));
    }
    let words = f[3..]
        .iter()
        .map(|w| hex(w, 16))
        .collect::<Result<Vec<_>, _>>()?;
    events::check(tag, &words)?;
    Ok(EventDigest { tag, words })
}

fn parse_meta(
    f: &[&str],
    meta: &mut Metadata,
    arrival: &mut bool,
    diag: &mut bool,
    pool: &mut bool,
) -> Result<(), String> {
    let counted = |from: usize| -> Result<&[&str], String> {
        let n = usize::try_from(decimal(f.get(from).copied().unwrap_or(""))?)
            .map_err(|err| err.to_string())?;
        let items = &f[from + 1..];
        if items.len() != n {
            return Err(format!("{} items where the count says {n}", items.len()));
        }
        Ok(items)
    };
    let label = |s: &str| -> Result<u32, String> {
        u32::try_from(decimal(s)?).map_err(|err| err.to_string())
    };
    match f[0] {
        "frame" if f.len() == 3 => meta.frames.push((decimal(f[1])?, decimal(f[2])?)),
        "labels" if f.len() >= 3 => {
            let step = decimal(f[1])?;
            let mut pairs = Vec::new();
            for item in counted(2)? {
                let (l, raw) = item.split_once(':').ok_or("label pair without ':'")?;
                pairs.push((label(l)?, hex(raw, 8)? as u32));
            }
            meta.labels.push((step, pairs));
        }
        "joints" if f.len() >= 3 => {
            let step = decimal(f[1])?;
            let mut pairs = Vec::new();
            for item in counted(2)? {
                let (l, raw) = item.split_once(':').ok_or("joint label pair without ':'")?;
                pairs.push((label(l)?, hex(raw, 8)? as u32));
            }
            meta.joint_labels.push((step, pairs));
        }
        "entity" if f.len() == 3 => meta.entities.push((label(f[1])?, hex(f[2], 16)?)),
        "contact" if f.len() == 4 => {
            meta.contacts
                .push((decimal(f[1])?, label(f[2])?, label(f[3])?));
        }
        "probe" if f.len() >= 5 => {
            let kind = f[3];
            if kind.is_empty() || !kind.bytes().all(|b| b.is_ascii_lowercase() || b == b'_') {
                return Err(format!("probe kind {kind:?}"));
            }
            let bits = counted(4)?
                .iter()
                .map(|b| hex(b, 16))
                .collect::<Result<_, _>>()?;
            meta.probes.push(Probe {
                step: decimal(f[1])?,
                label: label(f[2])?,
                kind: kind.to_owned(),
                bits,
            });
        }
        "arrival" if f.len() >= 2 && !*arrival => {
            meta.arrival = counted(1)?
                .iter()
                .map(|l| label(l))
                .collect::<Result<_, _>>()?;
            *arrival = true;
        }
        "candidates" if f.len() >= 3 => {
            let labels = counted(2)?
                .iter()
                .map(|l| label(l))
                .collect::<Result<_, _>>()?;
            meta.candidates.push((decimal(f[1])?, labels));
        }
        "diag" if f.len() == 8 && !*diag => {
            meta.diag = Diag {
                creation_failed: decimal(f[1])?,
                input_rejected: decimal(f[2])?,
                removal_failed: decimal(f[3])?,
                incomplete_steps: decimal(f[4])?,
                joint_creation_failed: decimal(f[5])?,
                joint_removal_failed: decimal(f[6])?,
                joint_orphaned: decimal(f[7])?,
            };
            *diag = true;
        }
        "pool" if f.len() == 2 && !*pool => {
            meta.pool_threads = usize::try_from(decimal(f[1])?).map_err(|err| err.to_string())?;
            *pool = true;
        }
        _ => return Err(format!("unknown or malformed meta record {f:?}")),
    }
    Ok(())
}

/// A non-empty run of ASCII digits.
fn decimal(s: &str) -> Result<u64, String> {
    if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
        return Err(format!("{s:?} is not a decimal number"));
    }
    s.parse().map_err(|err| format!("{s:?}: {err}"))
}

/// Exactly `width` lowercase hex digits.
fn hex(s: &str, width: usize) -> Result<u64, String> {
    if s.len() != width || !s.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f')) {
        return Err(format!("{s:?} is not {width} lowercase hex digits"));
    }
    u64::from_str_radix(s, 16).map_err(|err| format!("{s:?}: {err}"))
}

/// The first physics difference between two reports: tick, then body population or raw id and
/// field, then the joints, then the event stream. Metadata never takes part.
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
