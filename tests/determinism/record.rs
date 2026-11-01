//! The child side of law 4: builds the app for a request, records the per-tick digest and the
//! metadata, and runs the scene. The child records outcomes of the code under test; it panics only
//! on harness faults.

use std::collections::BTreeSet;

use bevy::app::{TaskPoolOptions, TaskPoolPlugin};
use bevy::prelude::*;
use bevy::tasks::ComputeTaskPool;
use oxijolt::BodyId;
use oxijolt_bevy::{
    BodyCreationFailed, BodyInputRejected, BodyRemovalFailed, JoltDiagnostics, JoltEntities,
    JoltWorld, PhysicsStep, PhysicsSystems,
};

use super::{BodyDigest, Diag, Metadata, Precision, Probe, Report, Request, TickDigest, scenes};
use crate::support;

/// The compute threads `TaskPoolOptions::with_num_threads(4)` gives (bevy_app 0.20.1).
const COMPUTE_THREADS: usize = 2;

/// A unique per-scene identity of a recorded entity. Physics never reads it.
#[derive(Component, Clone, Copy, Debug)]
pub struct Label(pub u32);

/// Updates run since the app was built (the priming update not counted).
#[derive(Resource, Default)]
pub struct Frames(pub u64);

/// Scene systems ordered after `PhysicsSystems::Events` whose effects the recorder must see.
#[derive(SystemSet, Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ScenePost;

/// What the child records, written by the recorder and the scene probes.
#[derive(Resource, Default)]
pub struct Recording {
    pub ticks: Vec<TickDigest>,
    pub meta: Metadata,
    seen: BTreeSet<u32>,
}

impl Recording {
    pub fn probe(&mut self, step: u64, label: u32, kind: &str, bits: Vec<u64>) {
        self.meta.probes.push(Probe {
            step,
            label,
            kind: kind.to_owned(),
            bits,
        });
    }
}

/// The live body of the entity labelled `label`.
pub fn body_by_label(
    labelled: &Query<(Entity, &Label)>,
    bodies: &JoltEntities,
    label: u32,
) -> Option<BodyId> {
    labelled
        .iter()
        .find(|(_, l)| l.0 == label)
        .and_then(|(entity, _)| bodies.body_of(entity))
}

/// A native position component as `f64` bits: exact and injective for both `Real` widths.
#[allow(
    clippy::useless_conversion,
    reason = "`Real` is already `f64` with double-precision"
)]
pub fn real_bits(component: oxijolt::Real) -> u64 {
    f64::from(component).to_bits()
}

/// Native pose bits: position as `f64` bits, then rotation `f32` bits.
pub fn native_pose(world: &JoltWorld, id: BodyId) -> Vec<u64> {
    match world.body(id) {
        Ok(body) => {
            let p = body.position();
            let q = body.rotation();
            let mut bits: Vec<u64> = [p.x, p.y, p.z].map(real_bits).to_vec();
            bits.extend([q.x, q.y, q.z, q.w].map(|c| u64::from(c.to_bits())));
            bits
        }
        Err(_) => Vec::new(),
    }
}

/// A `Transform`'s pose in the encoding of [`native_pose`].
pub fn transform_pose(transform: &Transform) -> Vec<u64> {
    let t = transform.translation;
    let q = transform.rotation;
    let mut bits: Vec<u64> = [t.x, t.y, t.z].map(|c| f64::from(c).to_bits()).to_vec();
    bits.extend([q.x, q.y, q.z, q.w].map(|c| u64::from(c.to_bits())));
    bits
}

/// `f32` components as `u64` bits.
pub fn vec_bits(v: [f32; 3]) -> Vec<u64> {
    v.map(|c| u64::from(c.to_bits())).to_vec()
}

/// Builds the child app: bounded pools, the request's job configuration, filler entities, the
/// recorder and the scene.
pub fn build(request: &Request) -> App {
    let plugins = MinimalPlugins.set(TaskPoolPlugin {
        task_pool_options: TaskPoolOptions::with_num_threads(4),
    });
    let mut app = support::app_from(plugins, request.jobs.settings());
    let pool_threads = ComputeTaskPool::get().thread_num();
    assert_eq!(
        pool_threads, COMPUTE_THREADS,
        "GATE broken: the child's compute pool has {pool_threads} threads"
    );
    for _ in 0..request.offset {
        app.world_mut().spawn_empty();
    }
    support::collect::<BodyCreationFailed>(&mut app);
    support::collect::<BodyInputRejected>(&mut app);
    support::collect::<BodyRemovalFailed>(&mut app);
    let mut recording = Recording::default();
    recording.meta.pool_threads = pool_threads;
    app.insert_resource(recording)
        .init_resource::<Frames>()
        .add_systems(First, count_frame)
        .add_systems(
            FixedPostUpdate,
            record.after(PhysicsSystems::Breakables).after(ScenePost),
        );
    scenes::install(&mut app, request);
    app
}

fn count_frame(mut frames: ResMut<Frames>) {
    frames.0 += 1;
}

fn record(
    labelled: Query<(Entity, &Label)>,
    bodies: JoltEntities,
    world: Res<JoltWorld>,
    step: Res<PhysicsStep>,
    frames: Res<Frames>,
    mut recording: ResMut<Recording>,
) {
    let step = step.get();
    let mut digests = Vec::new();
    let mut labels = Vec::new();
    let mut sightings = Vec::new();
    for (entity, label) in &labelled {
        if !recording.seen.contains(&label.0) {
            sightings.push((label.0, entity.to_bits()));
        }
        let Some(id) = bodies.body_of(entity) else {
            continue;
        };
        labels.push((label.0, id.to_raw()));
        match world.body(id) {
            Ok(body) => {
                let p = body.position();
                let q = body.rotation();
                let l = body.linear_velocity();
                let a = body.angular_velocity();
                digests.push(BodyDigest {
                    raw: id.to_raw(),
                    position: [p.x, p.y, p.z].map(real_bits),
                    rotation: [q.x, q.y, q.z, q.w].map(f32::to_bits),
                    linear: [l.x, l.y, l.z].map(f32::to_bits),
                    angular: [a.x, a.y, a.z].map(f32::to_bits),
                    active: body.is_active(),
                });
            }
            Err(_) => recording.probe(step, label.0, "unreadable", Vec::new()),
        }
    }
    digests.sort_by_key(|body| body.raw);
    labels.sort_unstable();
    sightings.sort_unstable();
    for (label, bits) in sightings {
        recording.seen.insert(label);
        recording.meta.entities.push((label, bits));
    }
    recording.ticks.push(TickDigest {
        step,
        bodies: digests,
    });
    recording.meta.frames.push((step, frames.0));
    recording.meta.labels.push((step, labels));
}

/// Builds and runs `request`, then collects its report.
pub fn run(request: &Request) -> Report {
    let mut app = build(request);
    let ticks = request.scene.ticks();
    let chunk = u64::from(request.chunk);
    assert_eq!(
        ticks % chunk,
        0,
        "GATE broken: ticks not a multiple of chunk"
    );
    for _ in 0..ticks / chunk {
        support::update(&mut app, request.chunk, chunk);
    }
    let step = app.world().resource::<PhysicsStep>().get();
    assert_eq!(
        step, ticks,
        "GATE broken: {step} physics steps ran, expected {ticks}"
    );
    let diag = Diag {
        creation_failed: support::collected::<BodyCreationFailed>(&app).len() as u64,
        input_rejected: support::collected::<BodyInputRejected>(&app).len() as u64,
        removal_failed: support::collected::<BodyRemovalFailed>(&app).len() as u64,
        incomplete_steps: app.world().resource::<JoltDiagnostics>().incomplete_steps(),
    };
    let mut recording = app
        .world_mut()
        .remove_resource::<Recording>()
        .expect("GATE broken: the recording is gone");
    recording.meta.diag = diag;
    Report {
        request: *request,
        precision: Precision::current(),
        ticks: recording.ticks,
        meta: recording.meta,
    }
}
