//! `box_stack`: a 10 x 5 wall of cubes on the ground, a cube thrown into it and a lone cube aside
//! that must fall asleep. With `perturb`, the thrown cube's x velocity is 1 ulp larger.

use std::collections::BTreeMap;

use bevy::prelude::*;
use oxijolt_bevy::{
    JoltEntities, JoltWorld, LinearVelocity, PhysicsStep, PhysicsSystems, RigidBody,
};

use super::{GROUND, cube, spawn_ground};
use crate::determinism::record::{Label, Recording};
use crate::determinism::{Report, Request};

const COLUMNS: u32 = 10;
const ROWS: u32 = 5;
const THROWN: u32 = 60;
const SLEEPER: u32 = 70;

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
    ));
    world.spawn((
        RigidBody::Dynamic,
        cube(),
        Transform::from_xyz(-8.0, 0.5, 3.0),
        Label(SLEEPER),
    ));
    app.add_systems(
        FixedPostUpdate,
        contact_probe
            .after(PhysicsSystems::SyncFromPhysics)
            .before(PhysicsSystems::Events),
    );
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
    Ok(())
}
