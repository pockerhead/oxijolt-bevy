//! `characters` (feature `character`): four characters on a static ground. `HERO` (inner body)
//! pushes a dynamic heap of three boxes; `RUNNER` (`StableId`) walks over an inline static
//! compound of four tiles and through a wall its filter excludes; at tick 3 two unordered systems
//! spawn `WALKER` (`StableId`) and `GUARD` (inner body) while the last tile is detached in the same
//! `Prepare`; at tick 60 a tile under the runner's path is despawned; at tick 100 the runner is
//! teleported behind the hero and runs into its inner body; at tick 170, after the events, the
//! hero is despawned.
//!
//! The hero and the runner get their components at install time in a fixed order, but on two
//! empty entities handed out by the row's offset parity, so the `Entity` order of the two flips
//! between rows while their spawn order stays.

use bevy::prelude::*;
use oxijolt::ObjectLayer;
use oxijolt_bevy::{
    CharacterController, CharacterCreationFailed, CharacterFilter, CharacterInputRejected,
    CharacterLiveChangeUnsupported, CharacterVelocity, Collider, DetachCollider,
    InlineCompoundBuilds, PhysicsStep, PhysicsSystems, RigidBody, StableId,
};

use super::{GROUND, spawn_ground};
use crate::determinism::characters::INNER_BODY;
use crate::determinism::record::{Label, Recording, ScenePost};
use crate::determinism::{Report, Request};
use crate::support;

const HERO: u32 = 1;
const RUNNER: u32 = 2;
const WALKER: u32 = 3;
const GUARD: u32 = 4;
const ROOT: u32 = 10;
/// Tiles `TILE + k` at x = 0.5 + k.
const TILE: u32 = 11;
const TILES: u32 = 4;
const GAP: u32 = TILE + 2;
const DETACHED: u32 = TILE + 3;
const HEAP: u32 = 20;
const WALL: u32 = 30;

const SPAWN_TICK: u64 = 3;
const GAP_TICK: u64 = 60;
const TELEPORT_TICK: u64 = 100;
const DESPAWN_TICK: u64 = 170;

const HALF_HEIGHT: f32 = 0.5;
const RADIUS: f32 = 0.3;

fn controller() -> CharacterController {
    CharacterController::default().with_shape_offset(Vec3::new(0.0, HALF_HEIGHT + RADIUS, 0.0))
}

fn capsule() -> Collider {
    Collider::capsule(HALF_HEIGHT, RADIUS).expect("valid capsule")
}

pub fn install(app: &mut App, request: &Request) {
    support::collect::<CharacterCreationFailed>(app);
    support::collect::<CharacterInputRejected>(app);
    support::collect::<CharacterLiveChangeUnsupported>(app);
    let world = app.world_mut();
    spawn_ground(world);
    // Two empty entities, handed to the hero and the runner in an order that depends on the row;
    // the hero's components always arrive first.
    let slots = [world.spawn_empty().id(), world.spawn_empty().id()];
    let (hero, runner) = if request.offset.is_multiple_of(2) {
        (slots[0], slots[1])
    } else {
        (slots[1], slots[0])
    };
    world.entity_mut(hero).insert((
        controller()
            .with_max_strength(1500.0)
            .with_inner_body(Some(ObjectLayer::MOVING)),
        capsule(),
        Transform::from_xyz(0.0, 0.0, 0.0),
        CharacterVelocity(Vec3::new(1.0, 0.0, 0.0)),
        Label(HERO),
    ));
    let wall = world
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(0.1, 1.0, 1.0)).expect("valid wall"),
            Transform::from_xyz(1.8, 1.0, 3.0),
            Label(WALL),
        ))
        .id();
    world.entity_mut(runner).insert((
        controller(),
        capsule(),
        Transform::from_xyz(0.0, 0.1, 3.0),
        CharacterVelocity(Vec3::new(1.2, 0.0, 0.0)),
        CharacterFilter::default().excluding(wall),
        StableId(7),
        Label(RUNNER),
    ));
    for i in 0..3 {
        world.spawn((
            RigidBody::Dynamic,
            Collider::cuboid(Vec3::splat(0.25)).expect("valid box"),
            Transform::from_xyz(2.0, 0.25 + 0.5 * i as f32, 0.0),
            Label(HEAP + i),
        ));
    }
    let root = world
        .spawn((
            RigidBody::Static,
            Transform::from_xyz(0.0, 0.0, 3.0),
            InlineCompoundBuilds,
            Label(ROOT),
        ))
        .id();
    for k in 0..TILES {
        world.spawn((
            Collider::cuboid(Vec3::new(0.5, 0.05, 1.0)).expect("valid tile"),
            Transform::from_xyz(0.5 + k as f32, 0.05, 0.0),
            ChildOf(root),
            Label(TILE + k),
        ));
    }
    app.add_systems(FixedUpdate, (spawn_walker, spawn_guard, script))
        .add_systems(
            FixedPostUpdate,
            (despawn_hero, probe)
                .chain()
                .after(PhysicsSystems::Events)
                .in_set(ScenePost),
        );
}

fn tick(step: &PhysicsStep) -> u64 {
    step.get() + 1
}

/// One of two unordered spawners of tick 3.
fn spawn_walker(mut commands: Commands, step: Res<PhysicsStep>) {
    if tick(&step) == SPAWN_TICK {
        commands.spawn((
            controller(),
            capsule(),
            Transform::from_xyz(0.0, 0.0, -3.0),
            CharacterVelocity(Vec3::new(0.5, 0.0, 0.0)),
            StableId(5),
            Label(WALKER),
        ));
    }
}

/// The other spawner of tick 3.
fn spawn_guard(mut commands: Commands, step: Res<PhysicsStep>) {
    if tick(&step) == SPAWN_TICK {
        commands.spawn((
            controller().with_inner_body(Some(ObjectLayer::MOVING)),
            capsule(),
            Transform::from_xyz(0.0, 0.0, -5.0),
            Label(GUARD),
        ));
    }
}

fn entity_of(labelled: &Query<(Entity, &Label)>, label: u32) -> Option<Entity> {
    labelled
        .iter()
        .find(|(_, l)| l.0 == label)
        .map(|(entity, _)| entity)
}

/// The detach of tick 3, the gap of tick 60, the teleport of tick 100.
fn script(
    mut commands: Commands,
    labelled: Query<(Entity, &Label)>,
    mut runners: Query<(&mut Transform, &mut CharacterVelocity)>,
    step: Res<PhysicsStep>,
) {
    let tick = tick(&step);
    if tick == SPAWN_TICK
        && let Some(tile) = entity_of(&labelled, DETACHED)
    {
        commands.entity(tile).queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    }
    if tick == GAP_TICK
        && let Some(tile) = entity_of(&labelled, GAP)
    {
        commands.entity(tile).despawn();
    }
    if tick == TELEPORT_TICK
        && let Some(runner) = entity_of(&labelled, RUNNER)
        && let Ok((mut transform, mut velocity)) = runners.get_mut(runner)
    {
        transform.translation = Vec3::new(0.5, 0.0, 0.0);
        velocity.0 = Vec3::new(3.0, 0.0, 0.0);
    }
}

/// After the events of tick 170: the hero goes; its character is removed at the next `Prepare`.
fn despawn_hero(mut commands: Commands, labelled: Query<(Entity, &Label)>, step: Res<PhysicsStep>) {
    if step.get() == DESPAWN_TICK
        && let Some(hero) = entity_of(&labelled, HERO)
    {
        commands.entity(hero).despawn();
    }
}

/// Per tick: the runner's translation bits, and the character messages so far.
fn probe(
    labelled: Query<(&Label, &Transform)>,
    step: Res<PhysicsStep>,
    created: Res<support::Collected<CharacterCreationFailed>>,
    rejected: Res<support::Collected<CharacterInputRejected>>,
    changes: Res<support::Collected<CharacterLiveChangeUnsupported>>,
    mut recording: ResMut<Recording>,
) {
    let step = step.get();
    for (label, transform) in &labelled {
        if label.0 == RUNNER {
            let bits = transform
                .translation
                .to_array()
                .map(|v| u64::from(v.to_bits()));
            recording.probe(step, RUNNER, "runner", bits.to_vec());
        }
    }
    let messages = (created.0.len() + rejected.0.len() + changes.0.len()) as u64;
    recording.probe(step, 0, "character_messages", vec![messages]);
}

/// The bodies labelled after `step`: the ground, the root, the heap, the wall, and the detached
/// tile from tick 3 on.
pub fn expected(step: u64) -> Vec<u32> {
    let mut labels = vec![GROUND, ROOT, HEAP, HEAP + 1, HEAP + 2, WALL];
    if step >= SPAWN_TICK {
        labels.push(DETACHED);
    }
    labels
}

fn x_of(report: &Report, step: u64, label: u32) -> Result<f64, String> {
    Ok(f64::from_bits(
        report.body_of_label(step, label)?.position[0],
    ))
}

/// The power of the scene, checked after the equality verdict.
pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    // Entity order of hero and runner flips between rows.
    let mut orders = Vec::new();
    for (request, report) in rows {
        let index = |label: u32| {
            report
                .meta
                .entities
                .iter()
                .find(|(l, _)| *l == label)
                .map(|&(_, bits)| bits as u32)
                .ok_or_else(|| format!("{}: no entity of label {label}", request.encode()))
        };
        orders.push(index(HERO)? < index(RUNNER)?);
    }
    if !(orders.contains(&true) && orders.contains(&false)) {
        return Err(format!(
            "the hero/runner entity order never flips: {orders:?}"
        ));
    }
    let reference = &rows[0].1;
    for tick in &reference.ticks {
        let messages = reference.meta.probe(tick.step, 0, "character_messages")?;
        if messages != [0] {
            return Err(format!(
                "character messages {messages:?} by step {}",
                tick.step
            ));
        }
    }
    let at = |step: u64| {
        reference
            .ticks
            .get(step as usize - 1)
            .ok_or_else(|| format!("no tick {step}"))
    };
    // Four characters from tick 3; the hero's stays native until the Prepare after its despawn.
    for (step, count) in [
        (1, 2),
        (SPAWN_TICK, 4),
        (DESPAWN_TICK, 4),
        (DESPAWN_TICK + 1, 3),
    ] {
        let seen = at(step)?.characters.len();
        if seen != count {
            return Err(format!(
                "{seen} characters after step {step}, expected {count}"
            ));
        }
    }
    // The detach output takes its BodyId before the guard's inner body in the same Prepare.
    let hero_inner = at(1)?
        .characters
        .iter()
        .find(|c| c.inner != 0)
        .map(|c| c.inner)
        .ok_or("no inner body at step 1")?;
    let guard_inner = at(SPAWN_TICK)?
        .characters
        .iter()
        .map(|c| c.inner)
        .find(|&inner| inner != 0 && inner != hero_inner)
        .ok_or("no guard inner body")?;
    let detached = reference
        .meta
        .raw_of(SPAWN_TICK, DETACHED)?
        .ok_or("the detached tile has no body")?;
    let index = |raw: u32| raw & 0x7f_ffff;
    if index(detached) >= index(guard_inner) {
        return Err(format!(
            "detach output {detached:08x} not before the guard's inner body {guard_inner:08x}"
        ));
    }
    // The runner stood on tiles, never on the gap after it went, and ran into the hero's inner
    // body; it went through the excluded wall.
    let grounds: Vec<(u64, u32)> = reference
        .ticks
        .iter()
        .flat_map(|t| t.characters.iter().map(move |c| (t.step, c.ground)))
        .collect();
    if !grounds
        .iter()
        .any(|&(_, g)| (TILE..TILE + TILES).contains(&g))
    {
        return Err("no character stood on a tile".to_owned());
    }
    if grounds.iter().any(|&(step, g)| step > GAP_TICK && g == GAP) {
        return Err("a character stood on the despawned tile".to_owned());
    }
    let touched = reference.ticks.iter().any(|t| {
        t.characters
            .iter()
            .any(|c| c.contacts.contains(&(INNER_BODY + HERO)))
    });
    if !touched {
        return Err("nothing touched the hero's inner body".to_owned());
    }
    let runner_x =
        f32::from_bits(reference.meta.probe(TELEPORT_TICK - 1, RUNNER, "runner")?[0] as u32);
    // The wall's face at x = 1.7 would stop the capsule (radius 0.3) at x = 1.4.
    if runner_x < 1.6 {
        return Err(format!("the runner is at x {runner_x} before the teleport"));
    }
    // The hero pushed the heap.
    let last = reference.ticks.len() as u64;
    let moved = x_of(reference, last, HEAP)? - x_of(reference, 1, HEAP)?;
    if moved < 0.3 {
        return Err(format!("the heap moved {moved} m"));
    }
    Ok(())
}
