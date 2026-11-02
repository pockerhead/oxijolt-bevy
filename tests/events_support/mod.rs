//! Shared harness of the law-7 App tests: a message recorder, a ground and balls, landing and sleep
//! drivers, and readers of the recorded messages and raw batches.

use bevy::prelude::*;
use oxijolt::{BodyId, CollisionEstimate, ContactEvent, SubShapeIdPair};
use oxijolt_bevy::{
    Collider, CollisionEnd, CollisionEventsEnabled, CollisionSide, CollisionStart, JoltSettings,
    PhysicsStep, PhysicsSystems, RigidBody, StepEvents,
};

use crate::support::{self, body_of, native, update};

/// The radius of every ball, in meters.
pub const RADIUS: f32 = 0.5;

/// The bound on single ticks any scripted condition (landing, sleep) needs.
pub const BOUND: u32 = 256;

/// A message with the `PhysicsStep` current when the recorder read it.
#[derive(Clone, Debug)]
pub struct Seen<M> {
    pub at: u64,
    pub message: M,
}

/// Every collision message and raw batch, read right after `PhysicsSystems::Events`.
#[derive(Resource, Default)]
pub struct Log {
    pub starts: Vec<Seen<CollisionStart>>,
    pub ends: Vec<Seen<CollisionEnd>>,
    pub raw: Vec<StepEvents>,
}

pub fn record(
    step: Res<PhysicsStep>,
    mut starts: MessageReader<CollisionStart>,
    mut ends: MessageReader<CollisionEnd>,
    mut raw: MessageReader<StepEvents>,
    mut log: ResMut<Log>,
) {
    let at = step.get();
    let seen = |message| Seen { at, message };
    log.starts.extend(starts.read().cloned().map(seen));
    log.ends
        .extend(ends.read().copied().map(|message| Seen { at, message }));
    log.raw.extend(raw.read().cloned());
}

/// A plugin app at 64 Hz with the recorder installed.
pub fn app(settings: JoltSettings) -> App {
    let mut app = support::app(settings);
    app.init_resource::<Log>()
        .add_systems(FixedPostUpdate, record.after(PhysicsSystems::Events));
    app
}

pub fn log(app: &App) -> &Log {
    app.world().resource::<Log>()
}

pub fn physics_step(app: &App) -> u64 {
    app.world().resource::<PhysicsStep>().get()
}

pub fn spawn(app: &mut App, bundle: impl Bundle, opted: bool) -> Entity {
    let mut entity = app.world_mut().spawn(bundle);
    if opted {
        entity.insert(CollisionEventsEnabled);
    }
    entity.id()
}

/// A static box whose top face is the plane y = 0.
pub fn ground(app: &mut App, opted: bool) -> Entity {
    let collider = Collider::cuboid(Vec3::new(20.0, 0.5, 20.0)).expect("valid extents");
    let bundle = (
        RigidBody::Static,
        collider,
        Transform::from_xyz(0.0, -0.5, 0.0),
    );
    spawn(app, bundle, opted)
}

pub fn ball(app: &mut App, at: Vec3, opted: bool) -> Entity {
    let collider = Collider::sphere(RADIUS).expect("valid radius");
    let bundle = (
        RigidBody::Dynamic,
        collider,
        Transform::from_translation(at),
    );
    spawn(app, bundle, opted)
}

pub fn created(app: &mut App, entity: Entity) -> BodyId {
    body_of(app, entity).expect("GATE broken: the body was not created")
}

pub fn height(app: &App, id: BodyId) -> f32 {
    let position = native(app, id)
        .expect("GATE broken: the body is not native")
        .position;
    #[allow(
        clippy::unnecessary_cast,
        reason = "Real is f32 or f64 depending on the precision feature"
    )]
    let y = position.y as f32;
    y
}

pub fn active(app: &App, id: BodyId) -> bool {
    native(app, id)
        .expect("GATE broken: the body is not native")
        .active
}

/// Single ticks until `done` holds; a harness that never gets there is GATE broken.
pub fn run_until(app: &mut App, what: &str, done: impl Fn(&App) -> bool) {
    for _ in 0..BOUND {
        if done(app) {
            return;
        }
        update(app, 1, 1);
    }
    panic!("GATE broken: {what} within {BOUND} ticks");
}

pub fn ticks(app: &mut App, n: u32) {
    for _ in 0..n {
        update(app, 1, 1);
    }
}

/// Single ticks until the ball of `id` rests on the ground (centre within 2 cm of `RADIUS`).
pub fn land(app: &mut App, id: BodyId) {
    run_until(app, "the ball did not land", |app| {
        height(app, id) <= RADIUS + 0.02
    });
}

/// Single ticks until the body sleeps, then two more (the tick of its sleep Removed and one).
pub fn sleep(app: &mut App, id: BodyId) {
    run_until(app, "the ball did not fall asleep", |app| !active(app, id));
    ticks(app, 2);
}

pub fn set_translation(app: &mut App, entity: Entity, at: Vec3) {
    app.world_mut()
        .get_mut::<Transform>(entity)
        .expect("Transform")
        .translation = at;
}

pub fn key(pair: &SubShapeIdPair) -> [u32; 4] {
    [
        pair.body1.to_raw(),
        pair.sub_shape1.to_raw(),
        pair.body2.to_raw(),
        pair.sub_shape2.to_raw(),
    ]
}

pub fn names_start(start: &CollisionStart, entity: Entity) -> bool {
    start.entity1 == entity || start.entity2 == entity
}

pub fn side_entity(side: CollisionSide) -> Entity {
    match side {
        CollisionSide::Live(entity) | CollisionSide::Removed(entity) => entity,
    }
}

pub fn names_end(end: &CollisionEnd, entity: Entity) -> bool {
    side_entity(end.side1) == entity || side_entity(end.side2) == entity
}

pub fn starts_of(app: &App, entity: Entity) -> Vec<Seen<CollisionStart>> {
    let starts = log(app).starts.iter();
    starts
        .filter(|seen| names_start(&seen.message, entity))
        .cloned()
        .collect()
}

pub fn ends_of(app: &App, entity: Entity) -> Vec<Seen<CollisionEnd>> {
    let ends = log(app).ends.iter();
    ends.filter(|seen| names_end(&seen.message, entity))
        .cloned()
        .collect()
}

pub fn joins(pair: &SubShapeIdPair, a: BodyId, b: BodyId) -> bool {
    (pair.body1, pair.body2) == (a, b) || (pair.body1, pair.body2) == (b, a)
}

/// Native Added and Removed records between the two bodies over every recorded step batch.
pub fn raw_counts(app: &App, a: BodyId, b: BodyId) -> (usize, usize) {
    let mut counts = (0, 0);
    for batch in log(app).raw.iter().filter(|batch| !batch.is_maintenance()) {
        for event in &batch.events().contacts {
            match event {
                ContactEvent::Added { manifold, .. } if joins(&manifold.pair, a, b) => {
                    counts.0 += 1
                }
                ContactEvent::Removed(pair) if joins(pair, a, b) => counts.1 += 1,
                _ => {}
            }
        }
    }
    counts
}

/// The documented raw-batch read of a native start: the step batch stamped `recorded_at`, then
/// its first Added of the pair in canonical order.
pub fn raw_added_of(
    app: &App,
    start: &CollisionStart,
) -> Option<(Vec<[Vec3; 2]>, Option<CollisionEstimate>)> {
    let batch = log(app)
        .raw
        .iter()
        .find(|batch| batch.step() == start.recorded_at && !batch.is_maintenance())?;
    batch
        .events()
        .contacts
        .iter()
        .find_map(|event| match event {
            ContactEvent::Added {
                manifold, estimate, ..
            } if event.pair() == start.pair => {
                let points = manifold
                    .points
                    .iter()
                    .map(|point| [narrow(point.point_on1), narrow(point.point_on2)])
                    .collect();
                Some((points, estimate.clone()))
            }
            _ => None,
        })
}

#[allow(
    clippy::unnecessary_cast,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
pub fn narrow(position: oxijolt::RVec3) -> Vec3 {
    Vec3::new(position.x as f32, position.y as f32, position.z as f32)
}

pub fn impulse_bits(estimate: &CollisionEstimate) -> Vec<u32> {
    estimate
        .contact_impulses
        .iter()
        .map(|i| i.to_bits())
        .collect()
}

/// A ground and a ball dropped from 1 m above it; returns after the ball landed and four more
/// ticks.
pub struct Landed {
    pub app: App,
    pub floor: Entity,
    pub ball: Entity,
    pub ball_id: BodyId,
}

pub fn landed(floor_opted: bool, ball_opted: bool) -> Landed {
    let mut app = app(JoltSettings::default());
    let floor = ground(&mut app, floor_opted);
    let ball = ball(&mut app, Vec3::new(0.0, 1.5, 0.0), ball_opted);
    update(&mut app, 1, 1);
    created(&mut app, floor);
    let ball_id = created(&mut app, ball);
    land(&mut app, ball_id);
    ticks(&mut app, 4);
    Landed {
        app,
        floor,
        ball,
        ball_id,
    }
}

/// The ball's only Start so far.
pub fn only_start(app: &App, ball: Entity) -> Seen<CollisionStart> {
    let starts = starts_of(app, ball);
    assert_eq!(starts.len(), 1, "one Start for the landing: {starts:?}");
    starts[0].clone()
}
