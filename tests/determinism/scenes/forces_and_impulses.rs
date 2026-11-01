//! `forces_and_impulses`: four free-falling cubes far apart (no contacts in the whole run) driven by
//! a persistent force switched off at tick 100, a persistent torque, two impulses and two velocity
//! writes.

use bevy::prelude::*;
use oxijolt_bevy::{
    AngularVelocity, ExternalForce, ExternalImpulse, ExternalTorque, JoltEntities, JoltWorld,
    LinearVelocity, PhysicsStep, PhysicsSystems, RigidBody,
};

use super::{GROUND, cube, row, spawn_ground};
use crate::determinism::record::{Label, Recording, body_by_label, vec_bits};
use crate::determinism::{Jobs, Report, Request};

const FORCED: u32 = 1;
const TORQUED: u32 = 2;
const KICKED: u32 = 3;
const SET: u32 = 4;

const FORCE: Vec3 = Vec3::new(1000.0, 0.0, 0.0);
const FORCE_OFF_TICK: u64 = 100;
const TORQUE: Vec3 = Vec3::new(0.0, 100.0, 0.0);
const IMPULSE: Vec3 = Vec3::new(500.0, 0.0, 0.0);
const IMPULSE_TICKS: [u64; 2] = [10, 50];
const LINEAR_TICK: u64 = 30;
const LINEAR: Vec3 = Vec3::new(1.5, 0.25, -0.75);
const ANGULAR_TICK: u64 = 40;
const ANGULAR: Vec3 = Vec3::new(0.0, 2.0, 0.5);

/// `|Δv - impulse/mass|` allowed at an impulse tick, m/s.
const IMPULSE_TOLERANCE: f64 = 1e-5;

pub fn install(app: &mut App) {
    let world = app.world_mut();
    spawn_ground(world);
    let at = |i: u32| Transform::from_xyz(5.0 * i as f32, 100.0, 0.0);
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        at(0),
        ExternalForce(FORCE),
        Label(FORCED),
    ));
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        at(1),
        ExternalTorque(TORQUE),
        Label(TORQUED),
    ));
    world.spawn((RigidBody::Dynamic, cube(), at(2), Label(KICKED)));
    world.spawn((RigidBody::Dynamic, cube(), at(3), Label(SET)));
    app.add_systems(FixedUpdate, (drive, impulse_probe))
        .add_systems(
            FixedPostUpdate,
            (
                velocity_probe::<true>
                    .after(PhysicsSystems::Prepare)
                    .before(PhysicsSystems::SyncToPhysics),
                velocity_probe::<false>
                    .after(PhysicsSystems::SyncToPhysics)
                    .before(PhysicsSystems::Step),
            ),
        );
}

/// The scripted inputs; velocity writes are recorded as `written` probes.
#[allow(
    clippy::type_complexity,
    reason = "one query over every scripted input"
)]
fn drive(
    mut commands: Commands,
    mut bodies: Query<(
        Entity,
        &Label,
        Option<&mut ExternalForce>,
        &mut LinearVelocity,
        &mut AngularVelocity,
    )>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let tick = step.get() + 1;
    for (entity, label, mut force, mut linear, mut angular) in &mut bodies {
        match label.0 {
            FORCED if tick == FORCE_OFF_TICK => {
                if let Some(force) = force.as_mut() {
                    force.0 = Vec3::ZERO;
                }
            }
            KICKED if IMPULSE_TICKS.contains(&tick) => {
                commands.entity(entity).insert(ExternalImpulse(IMPULSE));
            }
            SET if tick == LINEAR_TICK => {
                linear.0 = LINEAR;
                recording.probe(tick, SET, "written_linear", vec_bits(LINEAR.to_array()));
            }
            SET if tick == ANGULAR_TICK => {
                angular.0 = ANGULAR;
                recording.probe(tick, SET, "written_angular", vec_bits(ANGULAR.to_array()));
            }
            _ => {}
        }
    }
}

/// The kicked cube's `ExternalImpulse` one tick after each impulse.
fn impulse_probe(
    bodies: Query<(&Label, &ExternalImpulse)>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let tick = step.get() + 1;
    for (label, impulse) in &bodies {
        if label.0 == KICKED && IMPULSE_TICKS.iter().any(|&at| tick == at + 1) {
            recording.probe(tick, KICKED, "impulse", vec_bits(impulse.0.to_array()));
        }
    }
}

/// Native velocities around `SyncToPhysics`: `PRE` probes run before it, the others after it.
fn velocity_probe<const PRE: bool>(
    labelled: Query<(Entity, &Label)>,
    bodies: JoltEntities,
    world: Res<JoltWorld>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let tick = step.get() + 1;
    let mut wanted: Vec<(u32, &str)> = Vec::new();
    if IMPULSE_TICKS.contains(&tick) {
        wanted.push((KICKED, if PRE { "pre_linear" } else { "linear" }));
        if !PRE {
            wanted.push((KICKED, "mass"));
        }
    }
    if !PRE {
        if tick == LINEAR_TICK {
            wanted.push((SET, "linear"));
        }
        if tick == ANGULAR_TICK {
            wanted.push((SET, "angular"));
        }
        if (FORCE_OFF_TICK - 1..=FORCE_OFF_TICK + 1).contains(&tick) {
            wanted.push((FORCED, "linear"));
        }
    }
    for (label, kind) in wanted {
        let Some(body) =
            body_by_label(&labelled, &bodies, label).and_then(|id| world.body(id).ok())
        else {
            continue;
        };
        let bits = match kind {
            "angular" => {
                let a = body.angular_velocity();
                vec_bits([a.x, a.y, a.z])
            }
            "mass" => vec![u64::from(body.mass().unwrap_or(f32::NAN).to_bits())],
            _ => {
                let l = body.linear_velocity();
                vec_bits([l.x, l.y, l.z])
            }
        };
        recording.probe(tick, label, kind, bits);
    }
}

pub fn expected(_step: u64) -> Vec<u32> {
    vec![GROUND, FORCED, TORQUED, KICKED, SET]
}

fn floats(bits: &[u64]) -> Vec<f64> {
    bits.iter()
        .map(|&b| f64::from(f32::from_bits(b as u32)))
        .collect()
}

pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    let reference = row(rows, Jobs::Pool1, 1)?;
    let meta = &reference.meta;
    for at in IMPULSE_TICKS {
        let mass = floats(meta.probe(at, KICKED, "mass")?)[0];
        let before = floats(meta.probe(at, KICKED, "pre_linear")?);
        let after = floats(meta.probe(at, KICKED, "linear")?);
        let expected = f64::from(IMPULSE.x) / mass;
        let delta = after[0] - before[0];
        if (delta - expected).abs() > IMPULSE_TOLERANCE {
            return Err(format!("impulse at {at}: dv {delta}, expected {expected}"));
        }
        if meta.probe(at + 1, KICKED, "impulse")? != [0, 0, 0] {
            return Err(format!("impulse not consumed after {at}"));
        }
    }
    if meta.probe(LINEAR_TICK, SET, "linear")? != meta.probe(LINEAR_TICK, SET, "written_linear")? {
        return Err("the linear velocity write did not reach Jolt as written".to_owned());
    }
    if meta.probe(ANGULAR_TICK, SET, "angular")?
        != meta.probe(ANGULAR_TICK, SET, "written_angular")?
    {
        return Err("the angular velocity write did not reach Jolt as written".to_owned());
    }
    let vx = |at: u64| meta.probe(at, FORCED, "linear").map(|bits| floats(bits)[0]);
    let (v99, v100, v101) = (
        vx(FORCE_OFF_TICK - 1)?,
        vx(FORCE_OFF_TICK)?,
        vx(FORCE_OFF_TICK + 1)?,
    );
    if v100 <= v99 || v101 > v100 {
        return Err(format!(
            "force switched off at {FORCE_OFF_TICK}: vx {v99}, {v100}, {v101}"
        ));
    }
    let last = reference.request.scene.ticks();
    let spin = |at: u64| -> Result<f64, String> {
        let angular = reference.body_of_label(at, TORQUED)?.angular;
        Ok(angular
            .iter()
            .map(|&b| f64::from(f32::from_bits(b)).powi(2))
            .sum::<f64>()
            .sqrt())
    };
    if spin(last)? <= spin(10)? {
        return Err("the torqued cube does not spin up".to_owned());
    }
    Ok(())
}
