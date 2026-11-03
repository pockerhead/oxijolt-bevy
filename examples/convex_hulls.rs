//! Convex hull colliders, headless.
//!
//! - A small library of convex cells (the pieces of a block cut into three) is made once:
//!   `Collider::convex_hull(points)` keeps the points and cooks the native hull later. Every body
//!   and compound child of a cell is a clone of the library value and shares one native hull;
//!   each scales it by its own `Transform.scale`, non-uniform and mirrored scales included.
//! - The first use of a cell in a world waits `JoltSettings::compound_latency` physics steps while
//!   the hull cooks on `AsyncComputeTaskPool`, also when `Collider::cook` already cooked it; once a
//!   world has waited for a cell, later bodies of it are created in the next `Prepare`.
//! - A static block of the three cells (compound children) is built with its hulls cooked inside
//!   the compound build; `DetachCollider` turns one scaled cell into its own dynamic body, which
//!   keeps the cell's scale and the mass of the scaled hull.
//! - Bad input is a typed `ColliderError`: too few points at construction, a flat set when cooked.
//!
//! Exits with an error unless every step behaves as described.

use std::error::Error;
use std::num::NonZeroU32;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::oxijolt::{ConvexHullError, Shape, ShapeError};
use oxijolt_bevy::{
    Collider, ColliderError, DetachCollider, JoltDiagnostics, JoltEntities, JoltPlugin,
    JoltSettings, JoltWorld, PhysicsStep, RigidBody,
};

/// Physics steps a hull's first use in a world waits.
const LATENCY: u32 = 2;

/// The three cells of a unit block: the slab below y = -0.2, and the rest cut in two by a
/// slanted plane.
fn cells() -> [Vec<Vec3>; 3] {
    let low = vec![
        Vec3::new(-0.5, -0.5, -0.5),
        Vec3::new(0.5, -0.5, -0.5),
        Vec3::new(-0.5, -0.5, 0.5),
        Vec3::new(0.5, -0.5, 0.5),
        Vec3::new(-0.5, -0.2, -0.5),
        Vec3::new(0.5, -0.2, -0.5),
        Vec3::new(-0.5, -0.2, 0.5),
        Vec3::new(0.5, -0.2, 0.5),
    ];
    let left = vec![
        Vec3::new(-0.5, -0.2, -0.5),
        Vec3::new(0.1, -0.2, -0.5),
        Vec3::new(-0.5, -0.2, 0.5),
        Vec3::new(0.3, -0.2, 0.5),
        Vec3::new(-0.5, 0.5, -0.5),
        Vec3::new(-0.1, 0.5, -0.5),
        Vec3::new(-0.5, 0.5, 0.5),
        Vec3::new(0.1, 0.5, 0.5),
    ];
    let right = vec![
        Vec3::new(0.1, -0.2, -0.5),
        Vec3::new(0.5, -0.2, -0.5),
        Vec3::new(0.3, -0.2, 0.5),
        Vec3::new(0.5, -0.2, 0.5),
        Vec3::new(-0.1, 0.5, -0.5),
        Vec3::new(0.5, 0.5, -0.5),
        Vec3::new(0.1, 0.5, 0.5),
        Vec3::new(0.5, 0.5, 0.5),
    ];
    [low, left, right]
}

/// The mass, kg, of `points`' hull at `scale`, computed by oxijolt without the plugin.
fn native_mass(points: &[Vec3], scale: Vec3) -> Result<f32, ShapeError> {
    let points: Vec<_> = points.iter().map(|&p| p.into()).collect();
    let hull = Shape::new_convex_hull(&points)?;
    Ok(Shape::new_scaled(&hull, scale.into())?
        .mass_properties()
        .mass)
}

fn step(app: &App) -> u64 {
    app.world().resource::<PhysicsStep>().get()
}

fn body_mass(app: &mut App, entity: Entity) -> Option<f32> {
    let id = app
        .world_mut()
        .run_system_once(move |bodies: JoltEntities| bodies.body_of(entity))
        .ok()??;
    app.world().resource::<JoltWorld>().body(id).ok()?.mass()
}

/// Runs one-tick updates until `entity` has a body, at most `limit`; returns the `PhysicsStep` of
/// the `Prepare` that created it.
fn created_at(app: &mut App, entity: Entity, limit: u32) -> Result<u64, Box<dyn Error>> {
    for _ in 0..limit {
        let before = step(app);
        app.update();
        if body_mass(app, entity).is_some() {
            return Ok(before);
        }
    }
    Err(format!("{entity} got no body in {limit} steps").into())
}

fn main() -> Result<(), Box<dyn Error>> {
    // Bad input is typed: too few points at construction, a flat set when cooked.
    match Collider::convex_hull(vec![Vec3::ZERO, Vec3::X, Vec3::Y]) {
        Err(ColliderError::Shape(ShapeError::ConvexHull(ConvexHullError::TooFewPoints))) => {
            println!("three points: too few for a hull");
        }
        other => return Err(format!("three points gave {other:?}").into()),
    }
    let flat = Collider::convex_hull(vec![Vec3::ZERO, Vec3::X, Vec3::Z, Vec3::new(1.0, 0.0, 1.0)])?;
    match flat.cook() {
        Err(error) => println!("a flat set: {error}"),
        Ok(()) => return Err("a flat set cooked".into()),
    }

    let points = cells();
    let mut library = Vec::new();
    for cell in &points {
        library.push(Collider::convex_hull(cell.clone())?);
    }
    // Cooking ahead moves the cost out of a later inline fallback; it does not make the first
    // body of a cell appear sooner.
    library[0].cook()?;

    let latency = NonZeroU32::new(LATENCY).ok_or("zero latency")?;
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(
            JoltSettings::default().with_compound_latency(latency),
        )?)
        .insert_resource(Time::<Fixed>::from_hz(64.0))
        // One fixed tick (64 Hz) per update, independent of the wall clock.
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));

    let world = app.world_mut();
    world.spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(20.0, 0.5, 20.0))?,
        Transform::from_xyz(0.0, -0.5, 0.0),
    ));
    let stretch = Vec3::new(2.0, 0.5, 1.0);
    let stretched = world
        .spawn((
            RigidBody::Dynamic,
            library[0].clone(),
            Transform::from_xyz(-4.0, 2.0, 0.0).with_scale(stretch),
        ))
        .id();
    let mirror = Vec3::new(-1.0, 1.0, 1.0);
    world.spawn((
        RigidBody::Dynamic,
        library[1].clone(),
        Transform::from_xyz(4.0, 2.0, 0.0).with_scale(mirror),
    ));
    // A static block of the three cells, 1.5 times as wide as the unit block.
    let block_scale = Vec3::new(1.5, 1.0, 1.0);
    let block = world
        .spawn((RigidBody::Static, Transform::from_xyz(0.0, 1.0, 4.0)))
        .id();
    let mut cells_of_block = Vec::new();
    for cell in &library {
        let child = world
            .spawn((
                cell.clone(),
                Transform::from_scale(block_scale),
                ChildOf(block),
            ))
            .id();
        cells_of_block.push(child);
    }

    app.update(); // the first update only starts the clock
    let first = created_at(&mut app, stretched, 10)?;
    println!("first use of a cell: created in the Prepare of physics step {first}");
    if first != u64::from(LATENCY) {
        return Err(format!("a cooked cell waited until step {first}, not {LATENCY}").into());
    }
    let want = native_mass(&points[0], stretch)?;
    let got = body_mass(&mut app, stretched).ok_or("no mass")?;
    println!("stretched cell: native mass {got} kg (scaled hull {want} kg)");
    if (got - want).abs() > 1e-5 * want {
        return Err("the stretched cell's mass is not the scaled hull's".into());
    }

    // The world has waited for every cell now: a clone is created in the next Prepare.
    let clone = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            library[2].clone(),
            Transform::from_xyz(0.0, 3.0, 0.0).with_scale(Vec3::new(0.5, 1.2, 0.8)),
        ))
        .id();
    let before = step(&app);
    let at = created_at(&mut app, clone, 1)?;
    println!("a ready cell: created in the Prepare of physics step {at}");
    if at != before {
        return Err("a ready cell waited".into());
    }
    let cooks = app.world().resource::<JoltDiagnostics>().hull_cooks();
    println!("hull cooks in this world: {cooks}");
    if cooks != 3 {
        return Err(format!("{cooks} hull cooks for three cells").into());
    }

    // Detach the block's first cell: it keeps its scale and the scaled hull's mass.
    let piece = cells_of_block[0];
    app.world_mut()
        .commands()
        .entity(piece)
        .queue(DetachCollider {
            motion: RigidBody::Dynamic,
        });
    created_at(&mut app, piece, 10)?;
    let scale = app.world().get::<Transform>(piece).map(|t| t.scale);
    let want = native_mass(&points[0], block_scale)?;
    let got = body_mass(&mut app, piece).ok_or("no mass")?;
    println!("detached cell: scale {scale:?}, native mass {got} kg (scaled hull {want} kg)");
    if scale != Some(block_scale) || (got - want).abs() > 1e-5 * want {
        return Err("the detached cell lost its scale".into());
    }
    Ok(())
}
