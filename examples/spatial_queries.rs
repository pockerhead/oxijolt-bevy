//! Spatial queries, headless.
//!
//! - A ground probe: a walker (a kinematic sphere hovering over the terrain) casts a small sphere
//!   straight down every tick. The probe starts inside the walker, so without a filter its closest
//!   hit is the walker itself at distance 0; with `SpatialQueryFilter::with_layers` (the terrain's
//!   object layer) and `excluding` (the walker's own entity) it finds the ground below.
//! - A laser: `SpatialQuery::cast_ray` from the walker towards a static compound wall reports the
//!   first hit with its point, normal and distance, the wall entity and the wall block (compound
//!   child) it hit.
//! - `ray_hits` lists every collider along the laser, one hit per collider, in body and sub-shape
//!   order.
//!
//! Exits with an error unless every step behaves as described.

use std::error::Error;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt_bevy::oxijolt::ObjectLayer;
use oxijolt_bevy::{
    Collider, JoltEntities, JoltPlugin, JoltSettings, RigidBody, ShapeHit, SpatialQuery,
    SpatialQueryError, SpatialQueryFilter,
};

/// The walker's centre, m: its sphere (radius 0.5) hovers 0.1 m over the ground at y = 0.
const WALKER: Vec3 = Vec3::new(0.0, 0.6, 0.0);
const PROBE_RADIUS: f32 = 0.2;
/// How far the probe looks down, m.
const PROBE_LENGTH: f32 = 1.0;
/// Half extent of a wall block, m.
const BLOCK: f32 = 0.5;
/// The wall's near face, m along +X.
const WALL_X: f32 = 5.0;

/// The ground probe: the closest hit of a sphere cast down from the walker's centre.
fn ground_probe(
    app: &mut App,
    filter: impl Fn(&Entity) -> SpatialQueryFilter<'_> + Send + Sync + 'static,
    walker: Entity,
) -> Result<Option<ShapeHit>, Box<dyn Error>> {
    let probe = Collider::sphere(PROBE_RADIUS)?;
    let hit = app
        .world_mut()
        .run_system_once(move |query: SpatialQuery| {
            query.cast_shape(
                &probe,
                WALKER,
                Quat::IDENTITY,
                Dir3::NEG_Y,
                PROBE_LENGTH,
                filter(&walker),
            )
        })
        .map_err(|error| error.to_string())??;
    Ok(hit)
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(JoltPlugin::new(JoltSettings::default())?)
        // One fixed tick per update, independent of the wall clock.
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1));

    let world = app.world_mut();
    // Static bodies are on `ObjectLayer::NON_MOVING` unless they carry a `CollisionLayer`.
    let ground = world
        .spawn((
            RigidBody::Static,
            Collider::cuboid(Vec3::new(20.0, 0.5, 20.0))?,
            Transform::from_xyz(0.0, -0.5, 0.0),
        ))
        .id();
    let walker = world
        .spawn((
            RigidBody::Kinematic,
            Collider::sphere(0.5)?,
            Transform::from_translation(WALKER),
        ))
        .id();
    // A wall of three blocks stacked at x = 5.5: the laser at the walker's height meets the
    // lowest block, whose centre is at y = 0.5.
    let wall = world
        .spawn((
            RigidBody::Static,
            Transform::from_xyz(WALL_X + BLOCK, 0.0, 0.0),
        ))
        .id();
    let mut blocks = Vec::new();
    for level in 0..3 {
        let y = BLOCK + 2.0 * BLOCK * level as f32;
        blocks.push(
            world
                .spawn((
                    Collider::cuboid(Vec3::splat(BLOCK))?,
                    Transform::from_xyz(0.0, y, 0.0),
                    ChildOf(wall),
                ))
                .id(),
        );
    }

    app.update(); // the first update only starts the clock
    let mut built = false;
    for _ in 0..10 {
        app.update();
        let has_body = app
            .world_mut()
            .run_system_once(move |bodies: JoltEntities| bodies.body_of(wall).is_some())
            .map_err(|error| error.to_string())?;
        if has_body {
            built = true;
            break;
        }
    }
    if !built {
        return Err("the wall got no body in 10 updates".into());
    }

    // Without a filter the probe starts inside the walker and reports it.
    let unfiltered = ground_probe(&mut app, |_| SpatialQueryFilter::new(), walker)?
        .ok_or("the unfiltered probe hit nothing")?;
    println!(
        "unfiltered probe: {} at distance {}",
        unfiltered.entity, unfiltered.distance
    );
    if unfiltered.entity != walker || unfiltered.distance != 0.0 {
        return Err("the unfiltered probe did not report the walker at distance 0".into());
    }

    // The terrain layer and the walker's own body excluded: the ground, 0.4 m below the probe.
    static TERRAIN: [ObjectLayer; 1] = [ObjectLayer::NON_MOVING];
    let hit = ground_probe(
        &mut app,
        |walker| {
            SpatialQueryFilter::new()
                .with_layers(&TERRAIN)
                .excluding(std::slice::from_ref(walker))
        },
        walker,
    )?
    .ok_or("the ground probe hit nothing")?;
    println!(
        "ground probe: {} at distance {:.3} m, point {:.3}, normal {:.3}",
        hit.entity, hit.distance, hit.point, hit.normal
    );
    let expected = WALKER.y - PROBE_RADIUS;
    if hit.entity != ground || (hit.distance - expected).abs() > 1e-3 || hit.normal.y < 0.999 {
        return Err(
            format!("the ground probe gave {hit:?}, not the ground at {expected} m").into(),
        );
    }

    // The laser: the first hit from the walker's centre along +X, the walker excluded.
    let laser = app
        .world_mut()
        .run_system_once(move |query: SpatialQuery| {
            let filter = SpatialQueryFilter::new().excluding(std::slice::from_ref(&walker));
            let first = query.cast_ray(WALKER, Dir3::X, 50.0, filter)?;
            let all = query.ray_hits(WALKER, Dir3::X, 50.0, filter)?;
            Ok::<_, SpatialQueryError>((first, all))
        })
        .map_err(|error| error.to_string())??;
    let (first, all) = laser;
    let first = first.ok_or("the laser hit nothing")?;
    println!(
        "laser: {} block {} at distance {:.3} m, point {:.3}, normal {:.3}",
        first.entity, first.collider, first.distance, first.point, first.normal
    );
    let expected = WALL_X - WALKER.x;
    if first.entity != wall
        || first.collider != blocks[0]
        || (first.distance - expected).abs() > 1e-4
        || (first.point - Vec3::new(WALL_X, WALKER.y, 0.0)).length() > 1e-4
        || first.normal.x > -0.999
    {
        return Err(format!("the laser gave {first:?}, not the lowest wall block").into());
    }
    // The laser passes through the lowest block only: one collider along it.
    println!("laser crosses {} collider(s)", all.len());
    if all != [first] {
        return Err(format!("ray_hits gave {all:?}, not the laser's hit alone").into());
    }

    println!("spatial queries: ok");
    Ok(())
}
