//! `sleeper_inputs`: a row of resting cubes that fall asleep, then get one input each at a fixed
//! tick: a `Transform` write, a velocity write, an impulse, a `Friction` insert and removal, a
//! `Mass` insert and removal, a velocity write inside a `PhysicsPaused` window, a kinematic target
//! written inside that window (on a kinematic cube and on a kinematic detach output of a static
//! compound), and a `Disabled` window with a pose and a `Friction` edit inside. With `perturb`,
//! the written velocity is 1 ulp larger.

use bevy::ecs::entity_disabling::Disabled;
use bevy::ecs::query::Allow;
use bevy::prelude::*;
use oxijolt_bevy::{
    DetachCollider, ExternalImpulse, Friction, InlineCompoundBuilds, JoltEntities, JoltWorld,
    LinearVelocity, Mass, PhysicsPaused, PhysicsSystems, RigidBody,
};

use super::{GROUND, cube, row, spawn_ground};
use crate::determinism::record::{
    Label, Recording, body_by_label, native_pose, transform_pose, vec_bits,
};
use crate::determinism::{Jobs, Report, Request};

const TELEPORTED: u32 = 1;
const VELOCITY: u32 = 2;
const KICKED: u32 = 3;
const FRICTION: u32 = 4;
const MASS: u32 = 5;
const PAUSED_VELOCITY: u32 = 6;
const KINEMATIC: u32 = 7;
const DISABLED: u32 = 8;
const ROOT: u32 = 20;
const KEPT: u32 = 21;
const OUTPUT: u32 = 22;

const DETACH_TICK: u64 = 30;
const TELEPORT_TICK: u64 = 90;
const VELOCITY_TICK: u64 = 100;
const IMPULSE_TICK: u64 = 110;
const FRICTION_TICKS: [u64; 2] = [115, 125];
const MASS_TICKS: [u64; 2] = [120, 140];
/// The paused ticks: `PAUSE.0..PAUSE.1`; the targets and the velocity are written at `PAUSE.0 + 1`.
const PAUSE: (u64, u64) = (150, 154);
const DISABLED_TICKS: [u64; 3] = [170, 172, 176];

/// The ticks that do not step.
pub const PAUSED_TICKS: u64 = PAUSE.1 - PAUSE.0;

const WRITTEN_VELOCITY: Vec3 = Vec3::new(1.0, 0.0, 0.0);
const PAUSED_WRITE: Vec3 = Vec3::new(0.0, 0.0, 1.5);
const IMPULSE: Vec3 = Vec3::new(0.0, 500.0, 0.0);
const KINEMATIC_STEP: Vec3 = Vec3::new(0.5, 0.0, 0.0);

/// Fixed ticks run so far; the scene's clock, since `PhysicsStep` stands still while paused.
#[derive(Resource, Default)]
struct Tick(u64);

/// The perturbed velocity write of the control row.
#[derive(Resource)]
struct Perturb(bool);

fn at(label: u32) -> Transform {
    Transform::from_xyz(3.0 * label as f32, 0.5, 0.0)
}

pub fn install(app: &mut App, perturb: bool) {
    let world = app.world_mut();
    spawn_ground(world);
    for label in [
        TELEPORTED,
        VELOCITY,
        KICKED,
        FRICTION,
        MASS,
        PAUSED_VELOCITY,
        DISABLED,
    ] {
        world.spawn((RigidBody::Dynamic, cube(), at(label), Label(label)));
    }
    world.spawn((
        RigidBody::Kinematic,
        cube(),
        Transform::from_xyz(3.0 * KINEMATIC as f32, 2.0, 0.0),
        Label(KINEMATIC),
    ));
    let root = world
        .spawn((
            RigidBody::Static,
            Transform::from_xyz(40.0, 2.0, 0.0),
            InlineCompoundBuilds,
            Label(ROOT),
        ))
        .id();
    for (k, label) in [KEPT, OUTPUT].into_iter().enumerate() {
        world.spawn((
            cube(),
            Transform::from_xyz(2.0 * k as f32, 0.0, 0.0),
            ChildOf(root),
            Label(label),
        ));
    }
    app.insert_resource(Perturb(perturb))
        .init_resource::<Tick>()
        .add_systems(FixedUpdate, drive)
        .add_systems(
            FixedPostUpdate,
            (
                asleep_probe
                    .after(PhysicsSystems::Prepare)
                    .before(PhysicsSystems::SyncToPhysics),
                applied_probe
                    .after(PhysicsSystems::SyncToPhysics)
                    .before(PhysicsSystems::Step),
            ),
        );
}

/// The scripted inputs, written in `FixedUpdate` of their tick.
#[allow(
    clippy::type_complexity,
    reason = "one query over every scripted input"
)]
fn drive(
    mut commands: Commands,
    mut bodies: Query<
        (Entity, &Label, &mut Transform, Option<&mut LinearVelocity>),
        Allow<Disabled>,
    >,
    mut tick: ResMut<Tick>,
    perturb: Res<Perturb>,
    mut paused: ResMut<PhysicsPaused>,
    mut recording: ResMut<Recording>,
) {
    tick.0 += 1;
    let tick = tick.0;
    if tick == PAUSE.0 {
        paused.0 = true;
    }
    if tick == PAUSE.1 {
        paused.0 = false;
    }
    for (entity, label, mut transform, linear) in &mut bodies {
        let mut entity = commands.entity(entity);
        match (label.0, tick) {
            (OUTPUT, DETACH_TICK) => {
                entity.queue(DetachCollider {
                    motion: RigidBody::Kinematic,
                });
            }
            (TELEPORTED, TELEPORT_TICK) => {
                transform.translation.z = 0.75;
                recording.probe(tick, TELEPORTED, "written", transform_pose(&transform));
            }
            (VELOCITY, VELOCITY_TICK) => {
                let mut v = WRITTEN_VELOCITY;
                if perturb.0 {
                    v.x = f32::from_bits(v.x.to_bits() + 1);
                }
                if let Some(mut linear) = linear {
                    linear.0 = v;
                }
                recording.probe(tick, VELOCITY, "written", vec_bits(v.to_array()));
            }
            (KICKED, IMPULSE_TICK) => {
                entity.insert(ExternalImpulse(IMPULSE));
            }
            (FRICTION, t) if t == FRICTION_TICKS[0] => {
                entity.insert(Friction(0.9));
            }
            (FRICTION, t) if t == FRICTION_TICKS[1] => {
                entity.remove::<Friction>();
            }
            (MASS, t) if t == MASS_TICKS[0] => {
                entity.insert(Mass(10.0));
            }
            (MASS, t) if t == MASS_TICKS[1] => {
                entity.remove::<Mass>();
            }
            (PAUSED_VELOCITY, t) if t == PAUSE.0 + 1 => {
                if let Some(mut linear) = linear {
                    linear.0 = PAUSED_WRITE;
                }
            }
            (KINEMATIC | OUTPUT, t) if t == PAUSE.0 + 1 => {
                transform.translation += KINEMATIC_STEP;
            }
            (DISABLED, t) if t == DISABLED_TICKS[0] => {
                entity.insert(Disabled);
            }
            (DISABLED, t) if t == DISABLED_TICKS[1] => {
                transform.translation.z = 0.4;
                entity.insert(Friction(0.7));
            }
            (DISABLED, t) if t == DISABLED_TICKS[2] => {
                entity.remove::<Disabled>();
            }
            _ => {}
        }
    }
}

/// The labels whose sleep is checked at `tick`: each written body in its write tick, the body
/// hidden by `Disabled` one tick before it is hidden.
fn asleep_at(tick: u64) -> &'static [u32] {
    match tick {
        TELEPORT_TICK => &[TELEPORTED],
        VELOCITY_TICK => &[VELOCITY],
        IMPULSE_TICK => &[KICKED],
        t if t == FRICTION_TICKS[0] => &[FRICTION],
        t if t == MASS_TICKS[0] => &[MASS],
        t if t == PAUSE.0 + 1 => &[PAUSED_VELOCITY, KINEMATIC, OUTPUT],
        t if t == DISABLED_TICKS[0] - 1 => &[DISABLED],
        _ => &[],
    }
}

/// Whether each checked body is asleep right before `SyncToPhysics`.
fn asleep_probe(
    labelled: Query<(Entity, &Label)>,
    bodies: JoltEntities,
    world: Res<JoltWorld>,
    tick: Res<Tick>,
    mut recording: ResMut<Recording>,
) {
    for &label in asleep_at(tick.0) {
        if let Some(id) = body_by_label(&labelled, &bodies, label)
            && let Ok(body) = world.body(id)
        {
            recording.probe(tick.0, label, "active", vec![u64::from(body.is_active())]);
        }
    }
}

/// The native value each input should have set, right after `SyncToPhysics`.
fn applied_probe(
    labelled: Query<(Entity, &Label)>,
    bodies: JoltEntities,
    world: Res<JoltWorld>,
    tick: Res<Tick>,
    mut recording: ResMut<Recording>,
) {
    let tick = tick.0;
    let probes: &[(u32, &str)] = match tick {
        TELEPORT_TICK => &[(TELEPORTED, "pose")],
        VELOCITY_TICK => &[(VELOCITY, "linear")],
        IMPULSE_TICK => &[(KICKED, "linear")],
        t if FRICTION_TICKS.contains(&t) => &[(FRICTION, "friction")],
        t if MASS_TICKS.contains(&t) => &[(MASS, "mass")],
        t if t == PAUSE.1 - 1 || t == PAUSE.1 => &[
            (PAUSED_VELOCITY, "linear"),
            (KINEMATIC, "linear"),
            (OUTPUT, "linear"),
        ],
        t if t == DISABLED_TICKS[2] => &[(DISABLED, "pose"), (DISABLED, "friction")],
        _ => &[],
    };
    for &(label, kind) in probes {
        let Some(id) = body_by_label(&labelled, &bodies, label) else {
            continue;
        };
        let bits = match kind {
            "pose" => native_pose(&world, id),
            _ => match world.body(id) {
                Ok(body) => match kind {
                    "linear" => {
                        let v = body.linear_velocity();
                        vec_bits([v.x, v.y, v.z])
                    }
                    "friction" => vec![u64::from(body.friction().to_bits())],
                    _ => vec![u64::from(body.mass().unwrap_or(0.0).to_bits())],
                },
                Err(_) => Vec::new(),
            },
        };
        recording.probe(tick, label, kind, bits);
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
    let mut labels = vec![
        GROUND,
        TELEPORTED,
        VELOCITY,
        KICKED,
        FRICTION,
        MASS,
        PAUSED_VELOCITY,
        KINEMATIC,
        ROOT,
    ];
    let hidden = step_of(DISABLED_TICKS[0])..step_of(DISABLED_TICKS[2]);
    if !hidden.contains(&step) {
        labels.push(DISABLED);
    }
    if step >= DETACH_TICK {
        labels.push(OUTPUT);
    }
    labels
}

fn f32_of(bits: &[u64], index: usize) -> Result<f32, String> {
    let word = bits.get(index).ok_or("short probe")?;
    Ok(f32::from_bits(
        u32::try_from(*word).map_err(|e| e.to_string())?,
    ))
}

pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    let meta = &row(rows, Jobs::Pool1, 1)?.meta;
    for tick in 1..=DISABLED_TICKS[0] {
        for &label in asleep_at(tick) {
            if meta.probe(tick, label, "active")? != [0] {
                return Err(format!("label {label} is awake at tick {tick}"));
            }
        }
    }
    let written = meta.probe(TELEPORT_TICK, TELEPORTED, "written")?;
    if meta.probe(TELEPORT_TICK, TELEPORTED, "pose")? != written {
        return Err("the sleeper's pose was not applied".to_owned());
    }
    if meta.probe(VELOCITY_TICK, VELOCITY, "linear")?
        != meta.probe(VELOCITY_TICK, VELOCITY, "written")?
    {
        return Err("the sleeper's velocity was not applied".to_owned());
    }
    if f32_of(meta.probe(IMPULSE_TICK, KICKED, "linear")?, 1)? < 0.4 {
        return Err("the sleeper's impulse was not applied".to_owned());
    }
    let friction = |tick| f32_of(meta.probe(tick, FRICTION, "friction")?, 0);
    if friction(FRICTION_TICKS[0])? != 0.9 || friction(FRICTION_TICKS[1])? != Friction::default().0
    {
        return Err("the friction insert or removal was not applied".to_owned());
    }
    let mass = |tick| f32_of(meta.probe(tick, MASS, "mass")?, 0);
    if mass(MASS_TICKS[0])? != 10.0 || (mass(MASS_TICKS[1])? - 125.0 * 8.0).abs() > 0.5 {
        return Err(format!(
            "the mass insert or removal was not applied: {} {}",
            mass(MASS_TICKS[0])?,
            mass(MASS_TICKS[1])?
        ));
    }
    for (label, axis) in [(PAUSED_VELOCITY, 2), (KINEMATIC, 0), (OUTPUT, 0)] {
        let paused = f32_of(meta.probe(PAUSE.1 - 1, label, "linear")?, axis)?;
        let resumed = f32_of(meta.probe(PAUSE.1, label, "linear")?, axis)?;
        if paused != 0.0 || resumed <= 0.0 {
            return Err(format!(
                "label {label}: velocity {paused} on the last paused tick, {resumed} after"
            ));
        }
    }
    let pose = meta.probe(DISABLED_TICKS[2], DISABLED, "pose")?;
    let z = f64::from_bits(*pose.get(2).ok_or("short pose")?);
    if (z - 0.4).abs() > 1e-6
        || f32_of(meta.probe(DISABLED_TICKS[2], DISABLED, "friction")?, 0)? != 0.7
    {
        return Err(format!(
            "the edits made while disabled were not applied: z {z}"
        ));
    }
    Ok(())
}
