//! The child side of law 4: builds the app for a request, records the per-tick digest and the
//! metadata, and runs the scene. The child records outcomes of the code under test; it panics only
//! on harness faults.

use std::collections::{BTreeMap, BTreeSet};

use bevy::prelude::*;
use bevy::tasks::ComputeTaskPool;
use oxijolt::BodyId;
use oxijolt_bevy::{
    BodyCreationFailed, BodyInputRejected, BodyRemovalFailed, BreakableJointRejected, CollisionEnd,
    CollisionSide, CollisionStart, JointBroken, JointCreationFailed, JointImpulses, JointOrphaned,
    JointRemovalFailed, JoltDiagnostics, JoltEntities, JoltWorld, PhysicsInterpolation,
    PhysicsStep, PhysicsSystems, RigidBody, StepEvents, UnsupportedBreakable,
};

use super::{
    BodyDigest, Diag, JointDigest, Metadata, Precision, Probe, Report, Request, TickDigest, events,
    joints, queries, scenes,
};
use crate::support;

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

/// The `Transform` pose bits of every interpolated entity as the recorder saw them after the last
/// tick, when they equal the native pose.
#[derive(Resource, Default)]
struct TickPoses(BTreeMap<Entity, [u32; 7]>);

/// A `Transform`'s translation and rotation bits.
fn pose_bits(transform: &Transform) -> [u32; 7] {
    let t = transform.translation.to_array().map(f32::to_bits);
    let q = transform.rotation.to_array().map(f32::to_bits);
    [t[0], t[1], t[2], q[0], q[1], q[2], q[3]]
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

/// Builds the child app: bounded pools, the request's job configuration, an overstep of half a
/// timestep (every row; physics reads only the timestep, the render fraction is 0.5), filler
/// entities, the recorder, `PhysicsInterpolation` on every body when the request asks for it,
/// and the scene.
pub fn build(request: &Request) -> App {
    let plugins = support::compute_pool_plugins(request.jobs.compute_override());
    let mut app = support::app_from(plugins, request.settings());
    let mut fixed = app.world_mut().resource_mut::<Time<Fixed>>();
    let half = fixed.timestep() / 2;
    fixed.accumulate_overstep(half);
    let pool_threads = ComputeTaskPool::get().thread_num();
    assert_eq!(
        pool_threads,
        request.jobs.compute_threads(),
        "GATE broken: the child's compute pool has {pool_threads} threads"
    );
    for _ in 0..request.offset {
        app.world_mut().spawn_empty();
    }
    support::collect::<BodyCreationFailed>(&mut app);
    support::collect::<BodyInputRejected>(&mut app);
    support::collect::<BodyRemovalFailed>(&mut app);
    support::collect::<JointCreationFailed>(&mut app);
    support::collect::<JointRemovalFailed>(&mut app);
    support::collect::<JointOrphaned>(&mut app);
    support::collect::<UnsupportedBreakable>(&mut app);
    support::collect::<BreakableJointRejected>(&mut app);
    support::collect::<JointBroken>(&mut app);
    let mut recording = Recording::default();
    recording.meta.pool_threads = pool_threads;
    app.insert_resource(recording)
        .init_resource::<Frames>()
        .init_resource::<TickPoses>()
        .add_systems(First, count_frame)
        .add_systems(Update, count_eased)
        .add_systems(
            FixedPostUpdate,
            record.after(PhysicsSystems::Breakables).after(ScenePost),
        );
    if request.interpolate {
        // test input only: covers initial, later and detach-created bodies
        app.add_observer(|on: On<Add<RigidBody>>, mut commands: Commands| {
            commands.entity(on.entity).try_insert(PhysicsInterpolation);
        });
        #[cfg(feature = "character")]
        app.add_observer(
            |on: On<Add<oxijolt_bevy::CharacterController>>, mut commands: Commands| {
                commands.entity(on.entity).try_insert(PhysicsInterpolation);
            },
        );
    }
    scenes::install(&mut app, request);
    app
}

fn count_frame(mut frames: ResMut<Frames>) {
    frames.0 += 1;
}

/// Counts the updates after which an interpolated `Transform` differs from the pose the recorder
/// saw after the last tick.
fn count_eased(
    transforms: Query<(Entity, &Transform), With<PhysicsInterpolation>>,
    poses: Res<TickPoses>,
    mut recording: ResMut<Recording>,
) {
    let eased = transforms.iter().any(|(entity, transform)| {
        poses
            .0
            .get(&entity)
            .is_some_and(|&pose| pose != pose_bits(transform))
    });
    recording.meta.eased_frames += u64::from(eased);
}

/// Messages the recorder reads every tick.
#[derive(bevy::ecs::system::SystemParam)]
struct Messages<'w, 's> {
    batches: MessageReader<'w, 's, StepEvents>,
    starts: MessageReader<'w, 's, CollisionStart>,
    ends: MessageReader<'w, 's, CollisionEnd>,
    broken: MessageReader<'w, 's, JointBroken>,
}

/// The label of the entity with `bits`, from first sightings; `u64::MAX` for an unknown entity.
fn label_of(meta: &Metadata, entity: Entity) -> u64 {
    meta.entities
        .iter()
        .find(|&&(_, bits)| bits == entity.to_bits())
        .map_or(u64::MAX, |&(label, _)| u64::from(label))
}

fn side_entity(side: CollisionSide) -> Entity {
    match side {
        CollisionSide::Live(entity) | CollisionSide::Removed(entity) => entity,
    }
}

/// Encodes the tick's event stream: raw batches, then Ends, then Starts, then Brokens, each in
/// reader order; collider entities enter as their scene labels.
/// The side labels of each message go to `meta.probes` as `(step, index, "end_labels" or
/// "start_labels", [label1, label2])`, outside the digest.
fn record_events(
    messages: &mut Messages,
    entities: &JoltEntities,
    step: u64,
    recording: &mut Recording,
) -> Vec<events::EventDigest> {
    let mut digests: Vec<events::EventDigest> = Vec::new();
    for batch in messages.batches.read() {
        digests.extend(events::batch(batch));
    }
    let mut probes = Vec::new();
    for (index, end) in (0u32..).zip(messages.ends.read()) {
        let colliders = [end.collider1, end.collider2].map(|e| label_of(&recording.meta, e));
        digests.push(events::end(end, colliders));
        let labels =
            [end.side1, end.side2].map(|side| label_of(&recording.meta, side_entity(side)));
        probes.push((index, "end_labels", labels));
    }
    for (index, start) in (0u32..).zip(messages.starts.read()) {
        let colliders = [start.collider1, start.collider2].map(|e| label_of(&recording.meta, e));
        digests.push(events::start(start, colliders));
        let labels = [start.entity1, start.entity2].map(|entity| label_of(&recording.meta, entity));
        probes.push((index, "start_labels", labels));
    }
    for (index, kind, labels) in probes {
        recording.probe(step, index, kind, labels.to_vec());
    }
    for broken in messages.broken.read() {
        let joint = entities.joint_of(broken.joint).map(|id| id.to_raw());
        let bodies = broken
            .bodies
            .map(|entity| entities.body_of(entity).map(BodyId::to_raw));
        digests.push(events::broken(broken, joint, bodies));
    }
    digests
}

/// The digests of every labelled entity mapped to a live joint, sorted by raw id, and their
/// `(label, raw)` pairs, sorted by label. Scanned apart from the bodies: an entity can own both.
fn record_joints(
    labelled: &Query<(Entity, &Label)>,
    entities: &JoltEntities,
    impulses: &JointImpulses,
    world: &JoltWorld,
    step: u64,
    recording: &mut Recording,
) -> (Vec<JointDigest>, Vec<(u32, u32)>) {
    let mut digests = Vec::new();
    let mut labels = Vec::new();
    for (entity, label) in labelled {
        let Some(id) = entities.joint_of(entity) else {
            continue;
        };
        labels.push((label.0, id.to_raw()));
        let kind = joints::kind_code(id.kind());
        let enabled = joints::native_enabled(world, id);
        let impulse = impulses.get(entity);
        match (kind, enabled, impulse) {
            (Some(kind), Some(enabled), Some(impulse)) => digests.push(JointDigest {
                raw: id.to_raw(),
                kind,
                enabled,
                impulses: joints::impulse_bits(&impulse),
            }),
            _ => recording.probe(step, label.0, "unreadable", Vec::new()),
        }
    }
    digests.sort_by_key(|joint| joint.raw);
    labels.sort_unstable();
    (digests, labels)
}

#[allow(
    clippy::too_many_arguments,
    reason = "a Bevy system: each parameter is one system param"
)]
fn record(
    labelled: Query<(Entity, &Label)>,
    bodies: JoltEntities,
    impulses: JointImpulses,
    world: Res<JoltWorld>,
    step: Res<PhysicsStep>,
    frames: Res<Frames>,
    mut messages: Messages,
    mut recording: ResMut<Recording>,
    interpolated: Query<(Entity, &Transform), With<PhysicsInterpolation>>,
    mut poses: ResMut<TickPoses>,
    samples: Option<ResMut<queries::QuerySamples>>,
    diagnostics: Res<JoltDiagnostics>,
    #[cfg(feature = "character")] statuses: Query<&oxijolt_bevy::CharacterStatus>,
) {
    poses.0 = interpolated
        .iter()
        .map(|(entity, transform)| (entity, pose_bits(transform)))
        .collect();
    let step = step.get();
    // A tick that did not step (`PhysicsPaused`) gets no record: digests are one per step.
    if recording.ticks.last().is_some_and(|tick| tick.step == step) {
        return;
    }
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
    let (joint_digests, joint_labels) =
        record_joints(&labelled, &bodies, &impulses, &world, step, &mut recording);
    sightings.sort_unstable();
    for (label, bits) in sightings {
        recording.seen.insert(label);
        recording.meta.entities.push((label, bits));
    }
    let events = record_events(&mut messages, &bodies, step, &mut recording);
    // The query scene's observations of this tick, in probe order, labelled from every sighting
    // so far (departed entities keep their labels).
    let queries = samples.map_or_else(Vec::new, |mut samples| {
        queries::digest(std::mem::take(&mut samples.0), &recording.meta)
    });
    #[cfg(feature = "character")]
    let characters = record_characters(&labelled, &bodies, &world, &statuses);
    #[cfg(not(feature = "character"))]
    let characters = Vec::new();
    recording.ticks.push(TickDigest {
        step,
        bodies: digests,
        events,
        joints: joint_digests,
        queries,
        characters,
        deferred: diagnostics.deferred_body_creations() as u64,
        optimizations: diagnostics.broad_phase_optimizations(),
    });
    recording.meta.frames.push((step, frames.0));
    recording.meta.labels.push((step, labels));
    recording.meta.joint_labels.push((step, joint_labels));
}

/// Every native character after a tick, by raw id: its state bytes hashed, its inner body, and
/// its ground and contacts as labels of the colliders (or of the character whose inner body it is).
#[cfg(feature = "character")]
fn record_characters(
    labelled: &Query<(Entity, &Label)>,
    bodies: &JoltEntities,
    world: &JoltWorld,
    statuses: &Query<&oxijolt_bevy::CharacterStatus>,
) -> Vec<super::CharacterDigest> {
    use super::characters::{INNER_BODY, NO_LABEL, fnv1a};
    let label = |entity: Option<Entity>| {
        entity
            .and_then(|entity| labelled.get(entity).ok())
            .map_or(NO_LABEL, |(_, label)| label.0)
    };
    let word = |collider: Option<Entity>, inner_body_of: Option<Entity>| match inner_body_of {
        Some(owner) => match label(Some(owner)) {
            NO_LABEL => NO_LABEL,
            owner => INNER_BODY + owner,
        },
        None => label(collider),
    };
    let mut ids: Vec<_> = world.character_ids().collect();
    ids.sort_by_key(|id| id.to_raw());
    ids.into_iter()
        .filter_map(|id| {
            let character = world.character(id).ok()?;
            let status = bodies
                .entity_of_character(id)
                .and_then(|entity| statuses.get(entity).ok());
            let (ground, contacts) = status.map_or((NO_LABEL, Vec::new()), |status| {
                (
                    status
                        .ground()
                        .map_or(NO_LABEL, |g| word(g.collider, g.inner_body_of)),
                    status
                        .contacts()
                        .iter()
                        .map(|c| word(c.collider, c.inner_body_of))
                        .collect(),
                )
            });
            Some(super::CharacterDigest {
                raw: id.to_raw(),
                state: fnv1a(&character.save_state().to_bytes()),
                inner: character.inner_body().map_or(0, |body| body.to_raw()),
                ground,
                contacts,
            })
        })
        .collect()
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
    let steps = request.scene.steps();
    assert_eq!(
        step, steps,
        "GATE broken: {step} physics steps ran, expected {steps}"
    );
    let diag = Diag {
        creation_failed: support::collected::<BodyCreationFailed>(&app).len() as u64,
        input_rejected: support::collected::<BodyInputRejected>(&app).len() as u64,
        removal_failed: support::collected::<BodyRemovalFailed>(&app).len() as u64,
        incomplete_steps: app.world().resource::<JoltDiagnostics>().incomplete_steps(),
        joint_creation_failed: support::collected::<JointCreationFailed>(&app).len() as u64,
        joint_removal_failed: support::collected::<JointRemovalFailed>(&app).len() as u64,
        joint_orphaned: support::collected::<JointOrphaned>(&app).len() as u64,
        unsupported_breakable: support::collected::<UnsupportedBreakable>(&app).len() as u64,
        breakable_rejected: support::collected::<BreakableJointRejected>(&app).len() as u64,
        joint_broken: support::collected::<JointBroken>(&app).len() as u64,
    };
    let mut recording = app
        .world_mut()
        .remove_resource::<Recording>()
        .expect("GATE broken: the recording is gone");
    recording.meta.diag = diag;
    recording.meta.interpolated = app
        .world_mut()
        .query_filtered::<(), With<PhysicsInterpolation>>()
        .iter(app.world())
        .count() as u64;
    Report {
        request: *request,
        precision: Precision::current(),
        ticks: recording.ticks,
        meta: recording.meta,
    }
}
