//! `live_properties`: one body per property, each changed live on its own tick, on the same native
//! body: friction of a pushed cube sliding on the ground, the gravity scale of an undamped falling
//! cube, the mass of a falling cube under a persistent force, the object layer of a resting cube
//! (to a layer that collides with nothing), the collision group of a cube resting on a plate (to a
//! sub group the plate's sub group does not collide with), and the sensor flag of a resting cube.
//! The world uses the scene's own layer table, set through `JoltSettings::with_layers`.

use bevy::prelude::*;
use oxijolt::{
    BroadPhaseLayer, CollisionGroup as JoltGroup, CollisionLayers, GroupFilterTableBuilder,
    ObjectLayer,
};
use oxijolt_bevy::{
    Collider, CollisionGroup, CollisionLayer, Damping, ExternalForce, Friction, GravityScale,
    JoltEntities, JoltWorld, Mass, PhysicsStep, PhysicsSystems, RigidBody, Sensor,
};

use super::{GROUND, cube, row, spawn_ground};
use crate::determinism::record::{Label, Recording, body_by_label};
use crate::determinism::{Jobs, Report, Request};

const SLIDER: u32 = 1;
const FALLER: u32 = 2;
const HEAVY: u32 = 3;
const GHOST: u32 = 4;
const GROUPED: u32 = 5;
const PLATE: u32 = 6;
const SENSOR: u32 = 7;

/// Object layer 2 of [`layers`]: collides with nothing.
const GHOST_LAYER: ObjectLayer = ObjectLayer::new(2);

/// The tick each property changes on. None is the first tick of a 7-tick frame, so a change
/// applied only on such ticks would land later in the chunked rows.
const FRICTION_TICK: u64 = 40;
const GRAVITY_TICK: u64 = 80;
const MASS_TICK: u64 = 110;
const LAYER_TICK: u64 = 140;
const GROUP_TICK: u64 = 170;
const SENSOR_TICK: u64 = 195;

const FRICTION: f32 = 1.0;
const GRAVITY_SCALE: f32 = 0.5;
const MASS: f32 = 250.0;
/// Pushes the slider along x: above the default friction (0.2 · 1000 kg · 9.81 m/s²), below
/// [`FRICTION`]'s, and far below the force that tips the cube over.
const PUSH: Vec3 = Vec3::new(2500.0, 0.0, 0.0);
/// The persistent force on the heavy cube, N.
const HEAVY_FORCE: Vec3 = Vec3::new(500.0, 0.0, 0.0);

/// The height of the plate's top face, m.
const PLATE_TOP: f32 = 10.0;

/// Relative error allowed on a mass read back from Jolt's inverse mass.
const MASS_TOLERANCE: f64 = 1e-6;

/// `|Δv_after / Δv_before - GRAVITY_SCALE|` allowed for the faller's per-tick gain.
const GRAVITY_TOLERANCE: f64 = 1e-4;

/// Three object layers on two broad-phase layers: ground (non-moving), moving and ghost; the
/// ground-moving and moving-moving pairs collide, the ghost layer collides with nothing.
pub fn layers() -> CollisionLayers {
    let mut layers = CollisionLayers::new(2);
    let ground = layers.add_object_layer(BroadPhaseLayer::NON_MOVING);
    let moving = layers.add_object_layer(BroadPhaseLayer::MOVING);
    let ghost = layers.add_object_layer(BroadPhaseLayer::MOVING);
    assert_eq!(ghost, GHOST_LAYER, "GATE broken: the ghost layer index");
    layers
        .enable_collision(ground, moving)
        .enable_collision(moving, moving);
    layers
}

/// The groups of the scene, all in group 0 of one table of three sub groups. Jolt never lets one
/// sub group of a group collide with itself; sub group 0 collides with 1 but not with 2.
#[derive(Resource)]
struct Groups {
    /// The plate's.
    plate: JoltGroup,
    /// The grouped cube's at spawn: collides with the plate.
    resting: JoltGroup,
    /// The grouped cube's from the group tick on: passes through the plate.
    apart: JoltGroup,
}

impl Groups {
    fn new() -> Self {
        let mut builder = GroupFilterTableBuilder::new(3).expect("three sub groups");
        builder.disable_collision(0, 2).expect("sub groups 0 and 2");
        let table = builder.build();
        Self {
            plate: JoltGroup::new(&table, 0, 0).expect("sub group 0"),
            resting: JoltGroup::new(&table, 0, 1).expect("sub group 1"),
            apart: JoltGroup::new(&table, 0, 2).expect("sub group 2"),
        }
    }
}

pub fn install(app: &mut App) {
    let groups = Groups::new();
    let world = app.world_mut();
    spawn_ground(world);
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        Transform::from_xyz(-30.0, 0.5, 0.0),
        ExternalForce(PUSH),
        Label(SLIDER),
    ));
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        Transform::from_xyz(-15.0, 200.0, 0.0),
        Damping::ZERO,
        Label(FALLER),
    ));
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        Transform::from_xyz(0.0, 150.0, 0.0),
        ExternalForce(HEAVY_FORCE),
        Label(HEAVY),
    ));
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        Transform::from_xyz(10.0, 0.5, 0.0),
        Label(GHOST),
    ));
    world.spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(1.0, 0.25, 1.0)).expect("valid plate"),
        Transform::from_xyz(20.0, PLATE_TOP - 0.25, 0.0),
        CollisionGroup(groups.plate.clone()),
        Label(PLATE),
    ));
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        Transform::from_xyz(20.0, PLATE_TOP + 0.5, 0.0),
        CollisionGroup(groups.resting.clone()),
        Label(GROUPED),
    ));
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        Transform::from_xyz(30.0, 0.5, 0.0),
        Label(SENSOR),
    ));
    app.insert_resource(groups)
        .add_systems(FixedUpdate, drive)
        .add_systems(
            FixedPostUpdate,
            property_probe
                .after(PhysicsSystems::SyncToPhysics)
                .before(PhysicsSystems::Step),
        );
}

/// The scripted property changes, each on its tick, before `SyncToPhysics` of that tick.
fn drive(
    mut commands: Commands,
    bodies: Query<(Entity, &Label)>,
    groups: Res<Groups>,
    step: Res<PhysicsStep>,
) {
    let tick = step.get() + 1;
    for (entity, label) in &bodies {
        let mut entity = commands.entity(entity);
        match label.0 {
            SLIDER if tick == FRICTION_TICK => {
                entity.insert(Friction(FRICTION));
            }
            FALLER if tick == GRAVITY_TICK => {
                entity.insert(GravityScale(GRAVITY_SCALE));
            }
            HEAVY if tick == MASS_TICK => {
                entity.insert(Mass(MASS));
            }
            GHOST if tick == LAYER_TICK => {
                entity.insert(CollisionLayer(GHOST_LAYER));
            }
            GROUPED if tick == GROUP_TICK => {
                entity.insert(CollisionGroup(groups.apart.clone()));
            }
            SENSOR if tick == SENSOR_TICK => {
                entity.insert(Sensor);
            }
            _ => {}
        }
    }
}

/// The changed field of each body, read natively after `SyncToPhysics` on the tick before its
/// change and on its change tick: `(label, kind)` probes of one value each.
fn property_probe(
    labelled: Query<(Entity, &Label)>,
    bodies: JoltEntities,
    world: Res<JoltWorld>,
    groups: Res<Groups>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let tick = step.get() + 1;
    let fields = [
        (SLIDER, "friction", FRICTION_TICK),
        (FALLER, "gravity_scale", GRAVITY_TICK),
        (HEAVY, "mass", MASS_TICK),
        (GHOST, "layer", LAYER_TICK),
        (GROUPED, "group", GROUP_TICK),
        (SENSOR, "sensor", SENSOR_TICK),
    ];
    for (label, kind, at) in fields {
        if tick != at - 1 && tick != at {
            continue;
        }
        let Some(body) =
            body_by_label(&labelled, &bodies, label).and_then(|id| world.body(id).ok())
        else {
            continue;
        };
        let bits = match kind {
            "friction" => u64::from(body.friction().to_bits()),
            "gravity_scale" => u64::from(body.gravity_factor().unwrap_or(f32::NAN).to_bits()),
            "mass" => u64::from(body.mass().unwrap_or(f32::NAN).to_bits()),
            "layer" => u64::from(body.object_layer().get()),
            "group" => u64::from(body.collision_group_is(Some(&groups.apart))),
            _ => u64::from(body.is_sensor()),
        };
        recording.probe(tick, label, kind, vec![bits]);
    }
}

pub fn expected(_step: u64) -> Vec<u32> {
    vec![GROUND, SLIDER, FALLER, HEAVY, GHOST, GROUPED, PLATE, SENSOR]
}

fn f32_bits(value: f32) -> u64 {
    u64::from(value.to_bits())
}

fn f32_value(bits: u64) -> f64 {
    f64::from(f32::from_bits(bits as u32))
}

/// The faller's vertical velocity after `step`, m/s.
fn fall_speed(report: &Report, step: u64) -> Result<f64, String> {
    let linear = report.body_of_label(step, FALLER)?.linear;
    Ok(f64::from(f32::from_bits(linear[1])))
}

/// The height of `label` after `step`, m.
fn height(report: &Report, step: u64, label: u32) -> Result<f64, String> {
    Ok(f64::from_bits(
        report.body_of_label(step, label)?.position[1],
    ))
}

pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    let reference = row(rows, Jobs::Pool1, 1)?;
    let meta = &reference.meta;
    // (label, kind, change tick, value before, value after)
    let changes = [
        (
            SLIDER,
            "friction",
            FRICTION_TICK,
            f32_bits(0.2),
            f32_bits(FRICTION),
        ),
        (
            FALLER,
            "gravity_scale",
            GRAVITY_TICK,
            f32_bits(1.0),
            f32_bits(GRAVITY_SCALE),
        ),
        (HEAVY, "mass", MASS_TICK, f32_bits(1000.0), f32_bits(MASS)),
        (
            GHOST,
            "layer",
            LAYER_TICK,
            u64::from(ObjectLayer::MOVING.get()),
            u64::from(GHOST_LAYER.get()),
        ),
        (GROUPED, "group", GROUP_TICK, 0, 1),
        (SENSOR, "sensor", SENSOR_TICK, 0, 1),
    ];
    for (label, kind, at, before, after) in changes {
        let was = meta.probe(at - 1, label, kind)?;
        let now = meta.probe(at, label, kind)?;
        // Jolt stores the inverse mass, so the mass reads back within an ulp or two.
        let matches = |bits: &[u64], expected: u64| match (kind, bits) {
            ("mass", &[bits]) => {
                let (value, expected) = (f32_value(bits), f32_value(expected));
                ((value - expected) / expected).abs() <= MASS_TOLERANCE
            }
            _ => bits == [expected],
        };
        if !matches(was, before) || !matches(now, after) {
            return Err(format!(
                "{kind} of label {label}: {was:x?} before tick {at} and {now:x?} on it, \
                 expected [{before:x}] and [{after:x}]"
            ));
        }
    }
    // Under Jolt's gravity alone (no contact, no damping) the per-tick gain scales with the factor.
    let gain = |step: u64| -> Result<f64, String> {
        Ok(fall_speed(reference, step)? - fall_speed(reference, step - 1)?)
    };
    let (before, after) = (gain(GRAVITY_TICK - 10)?, gain(GRAVITY_TICK + 10)?);
    if before >= 0.0 || (after / before - f64::from(GRAVITY_SCALE)).abs() > GRAVITY_TOLERANCE {
        return Err(format!(
            "gravity scale {GRAVITY_SCALE}: per-tick gain {before} before, {after} after"
        ));
    }
    let last = reference.request.scene.ticks();
    for (label, rest, at) in [
        (GHOST, 0.5, LAYER_TICK),
        (GROUPED, f64::from(PLATE_TOP) + 0.5, GROUP_TICK),
    ] {
        let (resting, end) = (
            height(reference, at - 1, label)?,
            height(reference, last, label)?,
        );
        if (resting - rest).abs() > 0.05 || end > rest - 1.0 {
            return Err(format!(
                "label {label} rests at {resting} before tick {at} and is at {end} at the end"
            ));
        }
    }
    Ok(())
}
