//! Shared harness of the sleep-request law: the held-awake pile, requests queued from outside or
//! from a fixed system, outcome and event collection and native activity reads.

#![allow(
    dead_code,
    reason = "each sleep-request test uses a subset of the helpers"
)]

use bevy::prelude::*;
use oxijolt::{ActivationEvent, BodyId};
use oxijolt_bevy::{
    AngularVelocity, Collider, CollisionEnd, CollisionStart, Damping, JointBroken, JoltSettings,
    JoltWorld, PhysicsStep, PhysicsSystems, RigidBody, SleepBodies, SleepOutcome, StepEvents,
};

use crate::support::{self, body_of, collect, collected, native};

/// Every behaviour row runs at these substep counts.
pub const SUBSTEPS: [u32; 2] = [1, 2];

/// A plugin app at 64 Hz and `substeps` that records outcomes, raw batches, collision and break
/// messages, and the number of awake bodies right before each step.
pub fn app(substeps: u32) -> App {
    let mut app = support::app(JoltSettings::default().with_substeps(substeps));
    collect::<SleepOutcome>(&mut app);
    collect::<StepEvents>(&mut app);
    collect::<CollisionStart>(&mut app);
    collect::<CollisionEnd>(&mut app);
    collect::<JointBroken>(&mut app);
    app.init_resource::<ActiveBeforeStep>().add_systems(
        FixedPostUpdate,
        record_active_before_step
            .after(PhysicsSystems::Characters)
            .before(PhysicsSystems::Step),
    );
    app
}

/// The number of awake bodies right before each step, in tick order.
#[derive(Resource, Default)]
pub struct ActiveBeforeStep(pub Vec<usize>);

fn record_active_before_step(jolt: Res<JoltWorld>, mut record: ResMut<ActiveBeforeStep>) {
    record.0.push(jolt.active_body_poses().len());
}

/// The awake-body count right before the last tick's step.
pub fn active_before_last_step(app: &App) -> usize {
    *app.world()
        .resource::<ActiveBeforeStep>()
        .0
        .last()
        .expect("GATE broken: no tick recorded")
}

/// One update that runs exactly one fixed tick.
pub fn tick(app: &mut App) {
    support::update(app, 1, 1);
}

/// Queues a request from outside the schedule; the next tick that steps applies it.
pub fn request(app: &mut App, bodies: Vec<Entity>) {
    app.world_mut().commands().queue(SleepBodies { bodies });
    app.world_mut().flush();
}

/// Every outcome so far.
pub fn outcomes(app: &App) -> Vec<SleepOutcome> {
    collected::<SleepOutcome>(app).to_vec()
}

/// The only outcome so far.
pub fn only_outcome(app: &App) -> SleepOutcome {
    let all = outcomes(app);
    assert_eq!(all.len(), 1, "outcomes: {all:?}");
    all[0].clone()
}

/// The current `PhysicsStep`.
pub fn step_count(app: &App) -> u64 {
    app.world().resource::<PhysicsStep>().get()
}

/// The live body of `entity`.
pub fn id(app: &mut App, entity: Entity) -> BodyId {
    body_of(app, entity).expect("GATE broken: the body was not created")
}

/// Whether the body of `entity` is awake.
pub fn active(app: &mut App, entity: Entity) -> bool {
    let id = id(app, entity);
    native(app, id)
        .expect("GATE broken: the body is not native")
        .active
}

/// The entities of `entities` whose bodies are awake.
pub fn awake_of(app: &mut App, entities: &[Entity]) -> Vec<Entity> {
    entities
        .iter()
        .copied()
        .filter(|&entity| active(app, entity))
        .collect()
}

/// Whether the step batch of step `step` holds `Deactivated` for one of the bodies.
pub fn deactivated_in_step(app: &App, step: u64, bodies: &[BodyId]) -> bool {
    collected::<StepEvents>(app)
        .iter()
        .filter(|batch| batch.step() == step && !batch.is_maintenance())
        .any(|batch| {
            bodies.iter().any(|&id| {
                batch
                    .events()
                    .activations
                    .contains(&ActivationEvent::Deactivated(id))
            })
        })
}

/// A unit cube collider (half extent 0.5 m, 1000 kg).
pub fn unit() -> Collider {
    Collider::cuboid(Vec3::splat(0.5)).expect("a valid cube")
}

/// A sphere collider of radius `radius`.
pub fn ball(radius: f32) -> Collider {
    Collider::sphere(radius).expect("a valid sphere")
}

/// The static ground: half extents (5, 0.5, 5), top at y = 0.
pub fn ground(app: &mut App) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(5.0, 0.5, 5.0)).expect("a valid ground"),
            Transform::from_xyz(0.0, -0.5, 0.0),
        ))
        .id()
}

/// A dynamic sphere of radius 0.5 at `at`, spinning at 5 rad/s about +Y with no damping. Its
/// contact point below it does not slide, so it never falls asleep.
pub fn spinner(app: &mut App, at: Vec3) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Dynamic,
            ball(0.5),
            Transform::from_translation(at),
            AngularVelocity(Vec3::new(0.0, 5.0, 0.0)),
            Damping::ZERO,
        ))
        .id()
}

/// A dynamic unit cube at `at` with `extra`.
pub fn cube(app: &mut App, at: Vec3, extra: impl Bundle) -> Entity {
    app.world_mut()
        .spawn((
            RigidBody::Dynamic,
            unit(),
            Transform::from_translation(at),
            extra,
        ))
        .id()
}

/// The held-awake pile: three unit cubes side by side on the ground at x = -1, 0, 1, a unit cube
/// on the middle one and a spinner on that cube.
#[derive(Clone, Copy, Debug)]
pub struct Pile {
    pub ground: Entity,
    pub row: [Entity; 3],
    pub top: Entity,
    pub spinner: Entity,
}

impl Pile {
    /// The dynamic bodies, the spinner last.
    pub fn bodies(&self) -> Vec<Entity> {
        vec![
            self.row[0],
            self.row[1],
            self.row[2],
            self.top,
            self.spinner,
        ]
    }

    /// The dynamic bodies without the left row cube (the member a test removes).
    pub fn rest(&self) -> Vec<Entity> {
        vec![self.row[1], self.row[2], self.top, self.spinner]
    }
}

/// Spawns the [`Pile`] with `extra` on every dynamic body.
pub fn pile_with(app: &mut App, extra: impl Bundle + Clone) -> Pile {
    let ground = ground(app);
    let row = [-1.0, 0.0, 1.0].map(|x| cube(app, Vec3::new(x, 0.5, 0.0), extra.clone()));
    let top = cube(app, Vec3::new(0.0, 1.5, 0.0), extra.clone());
    let spinner = spinner(app, Vec3::new(0.0, 2.5, 0.0));
    app.world_mut().entity_mut(spinner).insert(extra);
    Pile {
        ground,
        row,
        top,
        spinner,
    }
}

/// Spawns the [`Pile`].
pub fn pile(app: &mut App) -> Pile {
    pile_with(app, ())
}

/// Spawns the pile and runs `warm` ticks, asserting that every pile body is awake at each.
pub fn warm_pile(app: &mut App, warm: usize) -> Pile {
    let pile = pile(app);
    for tick_index in 0..warm {
        tick(app);
        let bodies = pile.bodies();
        let asleep = bodies.len() - awake_of(app, &bodies).len();
        assert_eq!(
            asleep, 0,
            "GATE broken: a pile body slept at tick {tick_index}"
        );
    }
    pile
}
