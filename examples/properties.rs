//! Body properties, headless: a custom layer table set with `JoltSettings::with_layers`, every
//! property component on some body, and live changes on the same native body.
//!
//! - A crate carries `Friction`, `Restitution`, `Damping` and `Mass`; a ball `GravityScale` and
//!   `Ccd`; a static trigger `Sensor`; two overlapping cubes `CollisionGroup`s whose sub groups do
//!   not collide.
//! - After the bodies settle, the crate's mass changes and a piece of debris moves to a "ghost"
//!   layer that collides with nothing, so it falls through the ground. Both keep their `BodyId`.
//!
//! Prints the settings read back through the getters. Exits with an error if a property did not
//! reach Jolt, a body was recreated, or the debris did not fall through.

use std::error::Error;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::oxijolt::{
    BodyId, BroadPhaseLayer, CollisionGroup as Group, CollisionLayers, GroupFilterTableBuilder,
    MotionQuality,
};
use oxijolt_bevy::{
    Ccd, Collider, CollisionGroup, CollisionLayer, Damping, Friction, GravityScale, JoltEntities,
    JoltPlugin, JoltSettings, JoltWorld, Mass, Restitution, RigidBody, Sensor,
};

const SETTLE_UPDATES: u32 = 16;
const FALL_UPDATES: u32 = 8;

fn main() -> Result<(), Box<dyn Error>> {
    // Object layers: ground (non-moving broad phase), moving, and ghost, which collides with nothing.
    let mut layers = CollisionLayers::new(2);
    let ground_layer = layers.add_object_layer(BroadPhaseLayer::NON_MOVING);
    let moving = layers.add_object_layer(BroadPhaseLayer::MOVING);
    let ghost = layers.add_object_layer(BroadPhaseLayer::MOVING);
    layers
        .enable_collision(ground_layer, moving)
        .enable_collision(moving, moving);
    let settings = JoltSettings::default().with_substeps(2).with_layers(layers);
    println!(
        "jobs {:?}, substeps {}, {} object layers on {} broad-phase layers",
        settings.jobs(),
        settings.substeps(),
        settings.layers().object_layer_count(),
        settings.layers().broad_phase_layer_count()
    );

    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(settings)?)
        // Eight fixed ticks (64 Hz) per update, independent of the wall clock.
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(8));

    // Jolt never lets one sub group of a group collide with itself; sub groups 0 and 1 of this
    // table do not collide either.
    let mut table = GroupFilterTableBuilder::new(2)?;
    table.disable_collision(0, 1)?;
    let table = table.build();
    let groups = [Group::new(&table, 0, 0)?, Group::new(&table, 0, 1)?];
    let cube = Collider::cuboid(Vec3::splat(0.5))?;

    let world = app.world_mut();
    world.spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(20.0, 0.5, 20.0))?,
        Transform::from_xyz(0.0, -0.5, 0.0),
        CollisionLayer(ground_layer),
    ));
    let crate_ = world
        .spawn((
            RigidBody::Dynamic,
            cube.clone(),
            Transform::from_xyz(-4.0, 0.5, 0.0),
            Friction(0.8),
            Restitution(0.3),
            Damping {
                linear: 0.1,
                angular: 0.2,
            },
            Mass(20.0),
        ))
        .id();
    let ball = world
        .spawn((
            RigidBody::Dynamic,
            Collider::sphere(0.2)?,
            Transform::from_xyz(-2.0, 3.0, 0.0),
            GravityScale(0.1),
            Ccd,
        ))
        .id();
    let trigger = world
        .spawn((
            RigidBody::Static,
            cube.clone(),
            Transform::from_xyz(0.0, 0.5, 4.0),
            Sensor,
        ))
        .id();
    // Overlapping on purpose: their sub groups let them pass through each other.
    let grouped = groups.clone().map(|group| {
        world
            .spawn((
                RigidBody::Dynamic,
                cube.clone(),
                Transform::from_xyz(2.0, 0.5, 0.0),
                CollisionGroup(group),
            ))
            .id()
    });
    let debris = world
        .spawn((
            RigidBody::Dynamic,
            cube,
            Transform::from_xyz(4.0, 0.5, 0.0),
            CollisionLayer(moving),
        ))
        .id();

    app.update(); // starts the clock; no tick runs
    for _ in 0..SETTLE_UPDATES {
        app.update();
    }
    let crate_id = body_of(&mut app, crate_)?;
    let ball_id = body_of(&mut app, ball)?;
    let trigger_id = body_of(&mut app, trigger)?;
    let grouped_ids = [
        body_of(&mut app, grouped[0])?,
        body_of(&mut app, grouped[1])?,
    ];
    let debris_id = body_of(&mut app, debris)?;
    {
        let jolt = app.world().resource::<JoltWorld>();
        let body = jolt.body(crate_id)?;
        check(body.friction() == 0.8, "crate friction")?;
        check(body.restitution() == 0.3, "crate restitution")?;
        check(body.linear_damping() == Some(0.1), "crate linear damping")?;
        check(body.angular_damping() == Some(0.2), "crate angular damping")?;
        check(near(body.mass(), 20.0), "crate mass")?;
        let body = jolt.body(ball_id)?;
        check(body.gravity_factor() == Some(0.1), "ball gravity factor")?;
        check(
            body.motion_quality() == Some(MotionQuality::LinearCast),
            "ball motion quality",
        )?;
        check(jolt.body(trigger_id)?.is_sensor(), "trigger sensor flag")?;
        for (id, group) in grouped_ids.iter().zip(&groups) {
            check(
                jolt.body(*id)?.collision_group_is(Some(group)),
                "cube collision group",
            )?;
        }
        check(
            jolt.body(debris_id)?.object_layer() == moving,
            "debris layer",
        )?;
    }

    // Live changes: applied in the next fixed tick to the same native bodies.
    app.world_mut().entity_mut(crate_).insert(Mass(5.0));
    app.world_mut()
        .entity_mut(debris)
        .insert(CollisionLayer(ghost));
    for _ in 0..FALL_UPDATES {
        app.update();
    }
    check(body_of(&mut app, crate_)? == crate_id, "crate BodyId kept")?;
    check(
        body_of(&mut app, debris)? == debris_id,
        "debris BodyId kept",
    )?;
    let jolt = app.world().resource::<JoltWorld>();
    check(
        near(jolt.body(crate_id)?.mass(), 5.0),
        "crate mass after the change",
    )?;
    let debris_body = jolt.body(debris_id)?;
    check(debris_body.object_layer() == ghost, "debris ghost layer")?;
    let height = debris_body.position().y;
    check(height < -1.0, "debris fell through the ground")?;
    println!("crate mass 20 -> 5 kg, debris on the ghost layer at y = {height:.2} m, same BodyIds");
    Ok(())
}

/// The live body of `entity`, through `JoltEntities`.
fn body_of(app: &mut App, entity: Entity) -> Result<BodyId, Box<dyn Error>> {
    app.world_mut()
        .run_system_once(move |bodies: JoltEntities| bodies.body_of(entity))
        .map_err(|err| err.to_string())?
        .ok_or_else(|| format!("{entity} has no body").into())
}

/// Jolt stores the inverse mass, so a mass reads back within a few ulps.
fn near(mass: Option<f32>, expected: f32) -> bool {
    mass.is_some_and(|mass| ((mass - expected) / expected).abs() < 1e-5)
}

fn check(ok: bool, what: &str) -> Result<(), Box<dyn Error>> {
    if ok {
        Ok(())
    } else {
        Err(format!("{what} does not hold").into())
    }
}
