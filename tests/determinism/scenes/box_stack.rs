//! `box_stack`: a 10 x 5 wall of cubes on the ground, a cube thrown into it and a lone cube aside
//! that must fall asleep. With `perturb`, the thrown cube's x velocity is 1 ulp larger. The wall
//! and the thrown cube report collisions; the sleeper opts in at tick [`OPT_IN`] while asleep on
//! the ground, which synthesizes a start.

use std::collections::BTreeMap;

use bevy::prelude::*;
use oxijolt_bevy::{
    CollisionEventsEnabled, JoltEntities, JoltWorld, LinearVelocity, PhysicsStep, PhysicsSystems,
    RigidBody,
};

use super::{GROUND, cube, row, spawn_ground};
use crate::determinism::events::{ESTIMATED, NOT_RECORDED, START};
use crate::determinism::record::{Label, Recording};
use crate::determinism::{Jobs, Report, Request};

const COLUMNS: u32 = 10;
const ROWS: u32 = 5;
const THROWN: u32 = 60;
const SLEEPER: u32 = 70;
/// The tick in whose `FixedUpdate` the sleeper gets [`CollisionEventsEnabled`].
const OPT_IN: u64 = 150;

fn wall_label(column: u32, row: u32) -> u32 {
    1 + column + COLUMNS * row
}

pub fn install(app: &mut App, perturb: bool) {
    let world = app.world_mut();
    spawn_ground(world);
    for row in 0..ROWS {
        for column in 0..COLUMNS {
            world.spawn((
                RigidBody::Dynamic,
                cube(),
                Transform::from_xyz(column as f32, 0.5 + row as f32, 0.0),
                Label(wall_label(column, row)),
                CollisionEventsEnabled,
            ));
        }
    }
    let vx = if perturb {
        f32::from_bits(4.0f32.to_bits() + 1)
    } else {
        4.0
    };
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        Transform::from_xyz(-3.0, 1.5, 0.0),
        LinearVelocity(Vec3::new(vx, 1.0, 0.0)),
        Label(THROWN),
        CollisionEventsEnabled,
    ));
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        Transform::from_xyz(-8.0, 0.5, 3.0),
        Label(SLEEPER),
    ));
    app.add_systems(FixedUpdate, opt_in_sleeper).add_systems(
        FixedPostUpdate,
        contact_probe
            .after(PhysicsSystems::SyncFromPhysics)
            .before(PhysicsSystems::Events),
    );
}

fn opt_in_sleeper(
    mut commands: Commands,
    labelled: Query<(Entity, &Label)>,
    step: Res<PhysicsStep>,
) {
    if step.get() + 1 == OPT_IN {
        for (entity, label) in &labelled {
            if label.0 == SLEEPER {
                commands.entity(entity).insert(CollisionEventsEnabled);
            }
        }
    }
}

/// Records the lowest wall label the thrown cube touched in this tick's step, if any.
fn contact_probe(
    labelled: Query<(Entity, &Label)>,
    bodies: JoltEntities,
    world: Res<JoltWorld>,
    step: Res<PhysicsStep>,
    mut recording: ResMut<Recording>,
) {
    let ids: BTreeMap<u32, _> = labelled
        .iter()
        .filter_map(|(entity, label)| Some((label.0, bodies.body_of(entity)?)))
        .collect();
    let Some(&thrown) = ids.get(&THROWN) else {
        return;
    };
    let touched = ids.iter().find(|&(&label, &id)| {
        label <= COLUMNS * ROWS && matches!(world.were_bodies_in_contact(thrown, id), Ok(true))
    });
    if let Some((&label, _)) = touched {
        recording.meta.contacts.push((step.get(), THROWN, label));
    }
}

pub fn expected(_step: u64) -> Vec<u32> {
    let mut labels: Vec<u32> = (0..ROWS)
        .flat_map(|row| (0..COLUMNS).map(move |column| wall_label(column, row)))
        .collect();
    labels.extend([GROUND, THROWN, SLEEPER]);
    labels
}

pub fn witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    let reference = &rows[0].1;
    if reference.meta.contacts.is_empty() {
        return Err("the thrown cube never touched the wall".to_owned());
    }
    let last = reference.request.scene.ticks();
    if !reference.body_of_label(1, SLEEPER)?.active {
        return Err("the sleeper is not active at tick 1".to_owned());
    }
    if reference.body_of_label(last, SLEEPER)?.active {
        return Err(format!("the sleeper is still active at tick {last}"));
    }
    event_witnesses(rows)
}

/// The event stream had power: a tick inside a 7-tick frame reports several starts (so their order
/// within the tick is observable), a native start carries an impulse estimate, and the sleeper's
/// opt-in while asleep synthesized its start.
fn event_witnesses(rows: &[(Request, Report)]) -> Result<(), String> {
    let reference = &rows[0].1;
    let chunked = row(rows, Jobs::Pool1, 7)?;
    let starts = |tick: &crate::determinism::TickDigest| {
        tick.events
            .iter()
            .filter(|event| event.tag == START)
            .cloned()
            .collect::<Vec<_>>()
    };
    let mut inside = false;
    for tick in chunked.ticks.iter().skip(1) {
        let same_frame =
            chunked.meta.frame_of(tick.step - 1)? == chunked.meta.frame_of(tick.step)?;
        if same_frame && starts(tick).len() >= 2 {
            inside = true;
            break;
        }
    }
    if !inside {
        return Err("no tick after the first of its 7-tick frame has two starts".to_owned());
    }
    let estimated = reference.ticks.iter().flat_map(starts).any(|start| {
        start.impact() == ESTIMATED && start.normal_impulse().is_some_and(|impulse| impulse > 0.0)
    });
    if !estimated {
        return Err("no native start carries a positive normal impulse".to_owned());
    }
    let sleeper = reference
        .meta
        .raw_of(OPT_IN - 1, SLEEPER)?
        .ok_or("the sleeper is not mapped before the opt-in")?;
    if reference.body(OPT_IN - 1, sleeper)?.active {
        return Err(format!("the sleeper is active at tick {}", OPT_IN - 1));
    }
    let tick = &reference.ticks[(OPT_IN - 1) as usize];
    let synthesized: Vec<_> = starts(tick)
        .into_iter()
        .filter(|start| start.impact() == NOT_RECORDED)
        .collect();
    let [start] = synthesized.as_slice() else {
        return Err(format!(
            "tick {OPT_IN} has {} synthesized starts, expected 1",
            synthesized.len()
        ));
    };
    if !start.bodies().contains(&sleeper) || start.step() != OPT_IN {
        return Err(format!(
            "the synthesized start {start:?} is not the sleeper's at {OPT_IN}"
        ));
    }
    Ok(())
}
