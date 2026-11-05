//! `sleep_set`: sleep requests. Pile A (three cubes in a row, one on the middle, a spinning
//! sphere on top that never sleeps) is held awake and put to sleep by a request at tick 60; a
//! request at tick 61 is refused for a static post and a kinematic platform and drops a member
//! despawned at tick 60; a ball dropped on the resting pile B at tick 90 wakes it, and a request
//! for B (with the ball) queued inside a `PhysicsPaused` window waits for the first tick that
//! steps; a request for the resting pile C at tick 120 has one member despawned in the same
//! `FixedUpdate` (its removal wakes the rest in `Prepare`, the request then puts them to sleep);
//! a ball dropped on A at tick 150 wakes it again (the request zeroed the spin, so it then settles).

use bevy::prelude::*;
use oxijolt_bevy::{
    AngularVelocity, Collider, Damping, JoltEntities, JoltWorld, LinearVelocity, PhysicsPaused,
    PhysicsSystems, RigidBody, SleepBodies, SleepOutcome, SleepRefusal,
};

use super::{GROUND, cube, row, spawn_ground};
use crate::determinism::record::{Label, Recording, ScenePost};
use crate::determinism::{Jobs, Report, Request, Scene};

/// Pile A: three row cubes, the top cube, the spinner.
const A: [u32; 5] = [1, 2, 3, 4, 5];
/// Pile B: three row cubes and the top cube; the ball dropped on it joins its request.
const B: [u32; 4] = [11, 12, 13, 14];
const BALL_B: u32 = 15;
/// Pile C: three row cubes (the last one is despawned with the request) and the top cube.
const C: [u32; 4] = [21, 22, 23, 24];
const C_DESPAWNED: u32 = 23;
const POST: u32 = 31;
const PLATFORM: u32 = 32;
/// A cube despawned at [`GONE_TICK`] and named in the refused request after it.
const GONE: u32 = 33;
const BALL_A: u32 = 41;

const REQUEST_A_TICK: u64 = 60;
const GONE_TICK: u64 = 60;
const REFUSED_TICK: u64 = 61;
const DROP_B_TICK: u64 = 90;
/// The paused ticks: `PAUSE.0..PAUSE.1`; the request for B is queued at `PAUSE.0 + 1`.
const PAUSE: (u64, u64) = (100, 104);
const REQUEST_C_TICK: u64 = 120;
const DROP_A_TICK: u64 = 150;

/// The ticks that do not step.
pub const PAUSED_TICKS: u64 = PAUSE.1 - PAUSE.0;

/// Probe kinds: `[awake bodies, live bodies]` of a pile after each tick, and one outcome:
/// `[0 for Ok or 1 for Err, despawned count, refusal codes...]`.
const PILE: &str = "pile";
const OUTCOME: &str = "outcome";

/// Probe labels of the three piles.
const PILE_A: u32 = 100;
const PILE_B: u32 = 101;
const PILE_C: u32 = 102;

/// Fixed ticks run so far; the scene's clock, since `PhysicsStep` stands still while paused.
#[derive(Resource, Default)]
struct Tick(u64);

/// The scene's entities by label, including the balls once spawned.
#[derive(Resource, Default)]
struct Members(Vec<(u32, Entity)>);

impl Members {
    fn of(&self, labels: &[u32]) -> Vec<Entity> {
        labels
            .iter()
            .filter_map(|label| self.0.iter().find(|(l, _)| l == label).map(|&(_, e)| e))
            .collect()
    }
}

/// Spawns a pile: row cubes at `x - 1`, `x`, `x + 1` on the ground and the top cube on the
/// middle one, labelled `labels[0..4]`.
fn spawn_pile(world: &mut World, x: f32, labels: &[u32], members: &mut Members) {
    let at = [
        Vec3::new(x - 1.0, 0.5, 0.0),
        Vec3::new(x, 0.5, 0.0),
        Vec3::new(x + 1.0, 0.5, 0.0),
        Vec3::new(x, 1.5, 0.0),
    ];
    for (&label, at) in labels.iter().zip(at) {
        let entity = world
            .spawn((
                RigidBody::Dynamic,
                cube(),
                Transform::from_translation(at),
                Label(label),
            ))
            .id();
        members.0.push((label, entity));
    }
}

fn ball(label: u32, at: Vec3) -> impl Bundle {
    (
        RigidBody::Dynamic,
        Collider::sphere(0.25).expect("valid ball"),
        Transform::from_translation(at),
        LinearVelocity(Vec3::new(0.0, -2.0, 0.0)),
        Label(label),
    )
}

pub fn install(app: &mut App) {
    let mut members = Members::default();
    let world = app.world_mut();
    spawn_ground(world);
    spawn_pile(world, 0.0, &A[..4], &mut members);
    let spinner = world
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.5).expect("valid spinner"),
            Transform::from_xyz(0.0, 2.5, 0.0),
            AngularVelocity(Vec3::new(0.0, 5.0, 0.0)),
            Damping::ZERO,
            Label(A[4]),
        ))
        .id();
    members.0.push((A[4], spinner));
    spawn_pile(world, 10.0, &B, &mut members);
    spawn_pile(world, 20.0, &C, &mut members);
    let post = world
        .spawn((
            RigidBody::Static,
            cube(),
            Transform::from_xyz(-14.0, 0.5, 0.0),
            Label(POST),
        ))
        .id();
    let platform = world
        .spawn((
            RigidBody::Kinematic,
            cube(),
            Transform::from_xyz(-10.0, 2.0, 0.0),
            Label(PLATFORM),
        ))
        .id();
    let gone = world
        .spawn((
            RigidBody::Dynamic,
            cube(),
            Transform::from_xyz(0.0, 0.5, 10.0),
            Label(GONE),
        ))
        .id();
    members
        .0
        .extend([(POST, post), (PLATFORM, platform), (GONE, gone)]);
    app.insert_resource(members)
        .init_resource::<Tick>()
        .add_systems(FixedUpdate, drive)
        .add_systems(
            FixedPostUpdate,
            (
                outcome_probe
                    .after(PhysicsSystems::SyncToPhysics)
                    .before(PhysicsSystems::Step),
                pile_probe
                    .after(PhysicsSystems::Breakables)
                    .in_set(ScenePost),
            ),
        );
}

/// The scripted requests, despawns, drops and the pause, in `FixedUpdate` of their tick.
fn drive(
    mut commands: Commands,
    mut tick: ResMut<Tick>,
    mut members: ResMut<Members>,
    mut paused: ResMut<PhysicsPaused>,
) {
    tick.0 += 1;
    let tick = tick.0;
    if tick == PAUSE.0 {
        paused.0 = true;
    }
    if tick == PAUSE.1 {
        paused.0 = false;
    }
    if tick == GONE_TICK {
        let gone = members.of(&[GONE]);
        commands.entity(gone[0]).despawn();
    }
    match tick {
        REQUEST_A_TICK => {
            let bodies = members.of(&A);
            commands.queue(SleepBodies { bodies });
        }
        REFUSED_TICK => {
            let bodies = members.of(&[POST, PLATFORM, GONE]);
            commands.queue(SleepBodies { bodies });
        }
        DROP_B_TICK => {
            let ball = commands
                .spawn(ball(BALL_B, Vec3::new(10.0, 2.27, 0.0)))
                .id();
            members.0.push((BALL_B, ball));
        }
        t if t == PAUSE.0 + 1 => {
            let bodies = members.of(&[B[0], B[1], B[2], B[3], BALL_B]);
            commands.queue(SleepBodies { bodies });
        }
        REQUEST_C_TICK => {
            let bodies = members.of(&C);
            commands.queue(SleepBodies { bodies });
            let despawned = members.of(&[C_DESPAWNED]);
            commands.entity(despawned[0]).despawn();
        }
        DROP_A_TICK => {
            let ball = commands
                .spawn(ball(BALL_A, Vec3::new(-1.0, 1.27, 0.0)))
                .id();
            members.0.push((BALL_A, ball));
        }
        _ => {}
    }
}

/// The scene's own reading of every outcome, by tick and index within the tick.
fn outcome_probe(
    mut outcomes: MessageReader<SleepOutcome>,
    tick: Res<Tick>,
    mut recording: ResMut<Recording>,
) {
    for (index, outcome) in (0u32..).zip(outcomes.read()) {
        let mut bits = vec![
            u64::from(outcome.result.is_err()),
            outcome.despawned.len() as u64,
        ];
        if let Err(err) = &outcome.result {
            bits.extend(
                err.refused
                    .iter()
                    .map(|refused| refusal_code(refused.reason)),
            );
        }
        recording.probe(tick.0, index, OUTCOME, bits);
    }
}

fn refusal_code(reason: SleepRefusal) -> u64 {
    match reason {
        SleepRefusal::NoBody => 1,
        SleepRefusal::Static => 2,
        SleepRefusal::Kinematic => 3,
        SleepRefusal::Character => 4,
        _ => 5,
    }
}

/// The awake and live body counts of each pile at the end of the tick.
fn pile_probe(
    members: Res<Members>,
    bodies: JoltEntities,
    world: Res<JoltWorld>,
    tick: Res<Tick>,
    mut recording: ResMut<Recording>,
) {
    let piles: [(u32, Vec<u32>); 3] = [
        (PILE_A, A.to_vec()),
        (PILE_B, vec![B[0], B[1], B[2], B[3], BALL_B]),
        (PILE_C, C.to_vec()),
    ];
    for (pile, labels) in piles {
        let (mut awake, mut live) = (0, 0);
        for entity in members.of(&labels) {
            if let Some(id) = bodies.body_of(entity)
                && let Ok(body) = world.body(id)
            {
                live += 1;
                awake += u64::from(body.is_active());
            }
        }
        recording.probe(tick.0, pile, PILE, vec![awake, live]);
    }
}

/// The physics step after fixed tick `tick`.
fn step_of(tick: u64) -> u64 {
    if tick < PAUSE.0 {
        tick
    } else {
        tick.saturating_sub(PAUSED_TICKS).max(PAUSE.0 - 1)
    }
}

pub fn expected(step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND, POST, PLATFORM];
    labels.extend(A);
    labels.extend(B);
    labels.extend(C.iter().filter(|&&label| label != C_DESPAWNED));
    if step < step_of(GONE_TICK) {
        labels.push(GONE);
    }
    if step >= step_of(DROP_B_TICK) {
        labels.push(BALL_B);
    }
    if step < step_of(REQUEST_C_TICK) {
        labels.push(C_DESPAWNED);
    }
    if step >= step_of(DROP_A_TICK) {
        labels.push(BALL_A);
    }
    labels
}

/// `[awake, live]` of `pile` after `tick`.
fn pile_at(report: &Report, tick: u64, pile: u32) -> Result<[u64; 2], String> {
    match report.meta.probe(tick, pile, PILE)? {
        &[awake, live] => Ok([awake, live]),
        other => Err(format!("pile {pile} probe at {tick}: {other:?}")),
    }
}

fn expect_pile(
    report: &Report,
    ticks: impl IntoIterator<Item = u64>,
    pile: u32,
    what: &str,
    holds: impl Fn([u64; 2]) -> bool,
) -> Result<(), String> {
    for tick in ticks {
        let state = pile_at(report, tick, pile)?;
        if !holds(state) {
            return Err(format!(
                "pile {pile} at tick {tick}: [awake, live] {state:?}, expected {what}"
            ));
        }
    }
    Ok(())
}

pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    let report = row(rows, Jobs::Pool1, 1)?;
    let last = report.meta.probes.iter().map(|p| p.step).max().unwrap_or(0);
    let outcomes: Vec<(u64, u32, &[u64])> = report
        .meta
        .probes
        .iter()
        .filter(|p| p.kind == OUTCOME)
        .map(|p| (p.step, p.label, p.bits.as_slice()))
        .collect();
    let expected: [(u64, u32, &[u64]); 4] = [
        (REQUEST_A_TICK, 0, &[0, 0]),
        (REFUSED_TICK, 0, &[1, 1, 2, 3]),
        (PAUSE.1, 0, &[0, 0]),
        (REQUEST_C_TICK, 0, &[0, 1]),
    ];
    if outcomes != expected {
        return Err(format!(
            "outcomes (tick, index, [err, despawned, refusals]) {outcomes:?}, expected {expected:?}"
        ));
    }
    // A: held awake by its spinner until the request, asleep until the ball, awake after it.
    expect_pile(report, 1..REQUEST_A_TICK, PILE_A, "all awake", |s| {
        s == [5, 5]
    })?;
    expect_pile(
        report,
        REQUEST_A_TICK..DROP_A_TICK,
        PILE_A,
        "all asleep",
        |s| s == [0, 5],
    )?;
    // The request zeroed the spinner's spin, so once woken the pile settles and sleeps again on
    // its own after half a second (32 ticks) at rest.
    expect_pile(
        report,
        DROP_A_TICK + 2..DROP_A_TICK + 20,
        PILE_A,
        "awake",
        |s| s[0] > 0,
    )?;
    // B: asleep on its own before the ball, woken by it, awake through the pause, asleep from
    // the first tick that steps after it.
    expect_pile(report, [DROP_B_TICK - 1], PILE_B, "all asleep", |s| {
        s == [0, 4]
    })?;
    expect_pile(report, PAUSE.0 - 1..PAUSE.1, PILE_B, "awake", |s| s[0] > 0)?;
    expect_pile(report, PAUSE.1..=last, PILE_B, "all asleep", |s| {
        s == [0, 5]
    })?;
    // C: asleep on its own before the request; the despawn's removal wakes the rest in
    // `Prepare`, the request then puts them to sleep.
    expect_pile(report, [REQUEST_C_TICK - 1], PILE_C, "all asleep", |s| {
        s == [0, 4]
    })?;
    expect_pile(report, REQUEST_C_TICK..=last, PILE_C, "all asleep", |s| {
        s == [0, 3]
    })?;
    if last != Scene::SleepSet.ticks() {
        return Err(format!("the last probe is at tick {last}"));
    }
    Ok(())
}
