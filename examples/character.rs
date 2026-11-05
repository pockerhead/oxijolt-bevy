//! A character, headless (feature `character`): a hero walks over rounded stairs, passes through
//! a building compound whose layer its filter leaves out, pushes dynamic debris with a
//! `max_strength` high enough for it, jumps, and runs into a static rubble heap on its own object
//! layer, which it collides with and stands on. It prints what it stands on: entity, collider and
//! layer. Its controller follows Jolt's character sample: gravity is integrated here, not by the
//! plugin.
//!
//! Run with `cargo run --example character --features character`.

use std::error::Error;

use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{BroadPhaseLayer, CollisionLayers, GroundState, ObjectLayer};
use oxijolt_bevy::{
    CharacterController, CharacterFilter, CharacterStatus, CharacterVelocity, Collider,
    CollisionLayer, JoltPlugin, JoltSettings, PhysicsSystems, RigidBody,
};

const GRAVITY: f32 = -9.81;
const DT: f32 = 1.0 / 64.0;

/// The object layers of the scene.
#[derive(Resource, Clone, Copy)]
struct Layers {
    ground: ObjectLayer,
    building: ObjectLayer,
    rubble: ObjectLayer,
    debris: ObjectLayer,
}

/// The hero's wish: walk along +x, jump once.
#[derive(Component)]
struct Hero {
    speed: f32,
    jump_at: u32,
    ticks: u32,
}

/// Jolt's sample: on the ground the vertical velocity is the ground's (when not moving up), in the
/// air the last one; gravity is added every tick, then the wish.
fn control(mut heroes: Query<(&mut Hero, &CharacterStatus, &mut CharacterVelocity)>) {
    for (mut hero, status, mut velocity) in &mut heroes {
        hero.ticks += 1;
        let mut vertical = velocity.0.y;
        if status.ground_state() == GroundState::OnGround && vertical <= 0.0 {
            vertical = status.ground_velocity().y;
        }
        if hero.ticks == hero.jump_at && status.ground_state() == GroundState::OnGround {
            vertical = 4.0;
        }
        vertical += GRAVITY * DT;
        velocity.0 = Vec3::new(hero.speed, vertical, 0.0);
    }
}

/// Prints what the hero stands on every 32 ticks.
fn report(heroes: Query<(&Transform, &CharacterStatus), With<Hero>>, names: Query<&Name>) {
    for (transform, status) in &heroes {
        if status.step() % 32 != 0 {
            continue;
        }
        let name = |entity: Option<Entity>| {
            entity
                .and_then(|entity| names.get(entity).ok())
                .map_or("-", Name::as_str)
                .to_owned()
        };
        let ground = status.ground();
        println!(
            "step {:3}: x {:5.2} y {:5.2} {:?} on {} / {} (layer {:?}), {} contacts",
            status.step(),
            transform.translation.x,
            transform.translation.y,
            status.ground_state(),
            name(ground.and_then(|g| g.entity)),
            name(ground.and_then(|g| g.collider)),
            ground.and_then(|g| g.layer).map(ObjectLayer::get),
            status.contacts().len(),
        );
    }
}

fn layer_table() -> (CollisionLayers, Layers) {
    let mut table = CollisionLayers::new(2);
    let ground = table.add_object_layer(BroadPhaseLayer::new(0));
    let building = table.add_object_layer(BroadPhaseLayer::new(0));
    let rubble = table.add_object_layer(BroadPhaseLayer::new(0));
    let debris = table.add_object_layer(BroadPhaseLayer::new(1));
    for static_layer in [ground, building, rubble] {
        table.enable_collision(static_layer, debris);
    }
    table.enable_collision(debris, debris);
    let layers = Layers {
        ground,
        building,
        rubble,
        debris,
    };
    (table, layers)
}

fn main() -> Result<(), Box<dyn Error>> {
    let (table, layers) = layer_table();
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default().with_layers(table))?)
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(8))
        .insert_resource(layers)
        .add_systems(FixedUpdate, control)
        .add_systems(FixedPostUpdate, report.after(PhysicsSystems::Events));

    let world = app.world_mut();
    world.spawn((
        Name::new("ground"),
        RigidBody::Static,
        Collider::cuboid(Vec3::new(40.0, 0.5, 10.0))?,
        Transform::from_xyz(0.0, -0.5, 0.0),
        CollisionLayer(layers.ground),
    ));
    // Rounded stairs (boxes have Jolt's default convex radius): 0.2 m steps from x = 2.
    for i in 0..3 {
        let height = 0.2 * (i + 1) as f32;
        world.spawn((
            Name::new(format!("step {i}")),
            RigidBody::Static,
            Collider::cuboid(Vec3::new(0.25, height / 2.0, 2.0))?,
            Transform::from_xyz(2.25 + 0.5 * i as f32, height / 2.0, 0.0),
            CollisionLayer(layers.ground),
        ));
    }
    // A building compound the hero walks through: its layer is not in the hero's filter.
    let building = world
        .spawn((
            Name::new("building"),
            RigidBody::Static,
            Transform::from_xyz(6.0, 0.0, 0.0),
            CollisionLayer(layers.building),
        ))
        .id();
    for i in 0..3 {
        world.spawn((
            Name::new(format!("building block {i}")),
            Collider::cuboid(Vec3::new(0.5, 0.5, 2.0))?,
            Transform::from_xyz(0.0, 0.5 + i as f32, 0.0),
            ChildOf(building),
        ));
    }
    // Debris the hero pushes: 0.4 m boxes of 64 kg; friction holds each with about 125 N.
    for i in 0..2 {
        world.spawn((
            Name::new(format!("debris {i}")),
            RigidBody::Dynamic,
            Collider::cuboid(Vec3::splat(0.2))?,
            Transform::from_xyz(8.0, 0.2 + 0.4 * i as f32, 0.0),
            CollisionLayer(layers.debris),
        ));
    }
    // A static rubble heap on its own layer: the hero collides with it.
    let heap = world
        .spawn((
            Name::new("rubble heap"),
            RigidBody::Static,
            Transform::from_xyz(12.0, 0.0, 0.0),
            CollisionLayer(layers.rubble),
        ))
        .id();
    for (i, (x, y)) in [(0.0, 0.4), (0.6, 0.4), (0.3, 1.2)].into_iter().enumerate() {
        world.spawn((
            Name::new(format!("rubble {i}")),
            Collider::cuboid(Vec3::splat(0.4))?,
            Transform::from_xyz(x, y, 0.0),
            ChildOf(heap),
        ));
    }
    world.spawn((
        Name::new("hero"),
        Hero {
            speed: 2.0,
            jump_at: 300,
            ticks: 0,
        },
        CharacterController::default()
            .with_shape_offset(Vec3::new(0.0, 0.9, 0.0))
            .with_max_strength(800.0),
        Collider::capsule(0.6, 0.3)?,
        Transform::from_xyz(0.0, 0.0, 0.0),
        CharacterFilter::default().with_layers([layers.ground, layers.rubble, layers.debris]),
    ));

    app.update(); // the first update only starts the clock
    for _ in 0..48 {
        app.update(); // 48 updates of 8 ticks: six seconds
    }
    Ok(())
}
