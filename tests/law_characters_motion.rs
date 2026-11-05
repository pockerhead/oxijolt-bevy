//! Characters, motion: scenes measured first by a probe and pinned here as observations of this
//! binary (Jolt 5.6 through oxijolt f17f220), not generalised. Resting depth, stairs, slopes,
//! stick to floor, pushing dynamic debris against standing on static heaps (rows per motion
//! type), the inner body, the layer filter and compounds edited every tick. Push, filter and
//! compound rows run at 1 and 2 collision steps.
//!
//! Geometry is rounded (Jolt's default convex radius of boxes): walk stairs is unreliable on
//! sharp edges (oxijolt's character study).

#![cfg(feature = "character")]

mod characters_support;
mod support;

use std::error::Error;
use std::num::NonZeroU32;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use oxijolt::{ExtendedUpdateSettings, GroundState, ObjectLayer, Vec3 as JoltVec3};
use oxijolt_bevy::{
    CharacterFilter, CharacterUpdateSettings, Collider, CollisionEnd, CollisionEventsEnabled,
    CollisionLayer, CollisionStart, Friction, InlineCompoundBuilds, JoltSettings, RigidBody,
    SpatialQuery, SpatialQueryFilter,
};

use characters_support::{
    HALF_HEIGHT, RADIUS, Walk, capsule, controller, install_walk, layers, position, ramp, scene,
    slab, spawn_character, status,
};
use support::{collect, collected, update};

type TestResult = Result<(), Box<dyn Error>>;

fn run(app: &mut App, ticks: u32) {
    let mut left = ticks;
    while left > 0 {
        let k = left.min(10);
        update(app, k, u64::from(k));
        left -= k;
    }
}

fn walker(app: &mut App, at: Vec3, horizontal: Vec3, extra: impl Bundle) -> Entity {
    spawn_character(app, at, (Walk::new(horizontal), extra))
}

fn step_up(height: f32) -> CharacterUpdateSettings {
    CharacterUpdateSettings(
        ExtendedUpdateSettings::default().walk_stairs_step_up(JoltVec3::new(0.0, height, 0.0)),
    )
}

#[test]
fn a_capsule_rests_on_the_floor_top() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    install_walk(&mut app);
    let entity = walker(&mut app, Vec3::new(0.0, 0.3, 0.0), Vec3::ZERO, ());
    run(&mut app, 60);
    // Observed: the feet settle on the analytic top (y = 0) within 1e-4 m; Jolt keeps the
    // padding (0.02 m) inside its contact distance, it does not lift the shape off the floor.
    let y = position(&app, entity).y;
    assert!(y.abs() < 1e-4, "resting at {y}");
    assert_eq!(status(&app, entity).ground_state(), GroundState::OnGround);
    Ok(())
}

/// A walker at 2 m/s toward a rounded block of `height` starting at x = 1, after 90 ticks.
fn stairs(height: f32, up: f32) -> Vec3 {
    let (mut app, _) = scene(JoltSettings::default());
    install_walk(&mut app);
    slab(
        &mut app,
        Vec3::new(3.0, height / 2.0, 0.0),
        Vec3::new(2.0, height / 2.0, 3.0),
    );
    let entity = walker(&mut app, Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0), step_up(up));
    run(&mut app, 90);
    position(&app, entity)
}

#[test]
fn walk_stairs_climbs_a_step_and_not_a_wall() -> TestResult {
    // Blocked means the capsule's side at the block's face: x <= 1 - radius (+ rounding).
    let blocked = |at: Vec3| at.x < 1.0 - RADIUS + 0.05 && at.y.abs() < 1e-3;
    let climbed = stairs(0.25, 0.4);
    assert!(
        climbed.x > 2.0 && (climbed.y - 0.25).abs() < 1e-3,
        "{climbed}"
    );
    // Sabotage row: no step up, the same step blocks. 0.25 m is above the edge climb without
    // stairs, about r (1 - cos max_slope) = 0.11 m (0.1 m is climbed, 0.15 m is not: probe).
    let no_step_up = stairs(0.25, 0.0);
    assert!(blocked(no_step_up), "{no_step_up}");
    let wall = stairs(0.8, 0.4);
    assert!(blocked(wall), "{wall}");
    Ok(())
}

#[test]
fn a_walkable_slope_is_climbed_and_a_steep_one_is_slid_down() -> TestResult {
    let (mut app, _) = scene(JoltSettings::default());
    install_walk(&mut app);
    ramp(
        &mut app,
        Vec3::new(0.5, 0.0, 0.0),
        30.0_f32.to_radians(),
        8.0,
    );
    let entity = walker(&mut app, Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0), ());
    for _ in 0..12 {
        run(&mut app, 10);
        assert_eq!(status(&app, entity).ground_state(), GroundState::OnGround);
    }
    assert!(position(&app, entity).y > 1.0, "{}", position(&app, entity));

    // 60 degrees, above the 50-degree default: spawned on it and walking up, the character
    // stands on steep ground and slides down; from the floor it does not climb at all.
    let (mut app, _) = scene(JoltSettings::default());
    install_walk(&mut app);
    ramp(
        &mut app,
        Vec3::new(0.5, 0.0, 0.0),
        60.0_f32.to_radians(),
        8.0,
    );
    let on_slope = walker(
        &mut app,
        Vec3::new(1.5, 1.8, 0.0),
        Vec3::new(2.0, 0.0, 0.0),
        (),
    );
    let from_floor = walker(
        &mut app,
        Vec3::new(0.0, 0.0, 2.0),
        Vec3::new(2.0, 0.0, 0.0),
        (),
    );
    let start = position(&app, on_slope).y;
    run(&mut app, 20);
    assert_eq!(
        status(&app, on_slope).ground_state(),
        GroundState::OnSteepGround
    );
    assert!(position(&app, on_slope).y < start, "no net climb");
    run(&mut app, 60);
    assert!(position(&app, from_floor).y.abs() < 1e-3);
    assert!(position(&app, on_slope).y.abs() < 1e-3, "slid to the floor");
    Ok(())
}

/// Unsupported ticks of a walker going down a 20-degree ramp at 4 m/s.
fn down_the_ramp(step_down: f32) -> u32 {
    let (mut app, _) = scene(JoltSettings::default());
    install_walk(&mut app);
    let angle = 20.0_f32.to_radians();
    ramp(&mut app, Vec3::ZERO, angle, 10.0);
    let top = Vec3::new(8.0 * angle.cos(), 8.0 * angle.sin() + 0.05, 0.0);
    let settings = CharacterUpdateSettings(
        ExtendedUpdateSettings::default()
            .stick_to_floor_step_down(JoltVec3::new(0.0, -step_down, 0.0)),
    );
    let entity = walker(&mut app, top, Vec3::ZERO, settings);
    run(&mut app, 30);
    assert_eq!(
        status(&app, entity).ground_state(),
        GroundState::OnGround,
        "GATE broken: not standing on the ramp"
    );
    app.world_mut()
        .get_mut::<Walk>(entity)
        .expect("GATE broken: no walker")
        .horizontal = Vec3::new(-4.0, 0.0, 0.0);
    let mut unsupported = 0;
    for _ in 0..25 {
        run(&mut app, 1);
        if status(&app, entity).ground_state() != GroundState::OnGround {
            unsupported += 1;
        }
    }
    assert!(
        position(&app, entity).x < 6.5,
        "GATE broken: it did not walk down"
    );
    unsupported
}

#[test]
fn stick_to_floor_keeps_a_fast_walker_on_a_ramp_down() -> TestResult {
    assert_eq!(down_the_ramp(0.5), 0);
    // Sabotage row: no step down, the walker leaves the ramp (24 of 25 ticks observed).
    assert!(down_the_ramp(0.0) > 0);
    Ok(())
}

const BOX: f32 = 0.25;

/// A heap of three stacked boxes (0.5 m, 125 kg each, friction 0.5) at x = 1 as three bodies of
/// `motion`, and a walker at 1 m/s toward it with `strength`; the mean box position and the
/// walker after 120 ticks.
fn push_heap(motion: RigidBody, strength: f32, substeps: u32) -> (Vec3, Vec3) {
    let (mut app, _) = scene(JoltSettings::default().with_substeps(substeps));
    install_walk(&mut app);
    let boxes: Vec<Entity> = (0..3)
        .map(|i| {
            app.world_mut()
                .spawn((
                    motion,
                    Collider::cuboid(Vec3::splat(BOX)).expect("valid box"),
                    Friction(0.5),
                    Transform::from_xyz(1.0, BOX + 2.0 * BOX * i as f32, 0.0),
                ))
                .id()
        })
        .collect();
    let hero = app
        .world_mut()
        .spawn((
            controller().with_max_strength(strength),
            capsule(),
            Transform::default(),
            Walk::new(Vec3::new(1.0, 0.0, 0.0)),
        ))
        .id();
    run(&mut app, 120);
    let mean = boxes.iter().map(|&b| position(&app, b)).sum::<Vec3>() / 3.0;
    (mean, position(&app, hero))
}

#[test]
fn a_dynamic_heap_is_pushed_only_with_enough_strength() -> TestResult {
    for substeps in [1, 2] {
        // Observed thresholds: 300 N moves nothing, 600 N pushes the heap (the capsule touches
        // all three boxes, Jolt clamps each contact impulse to strength * dt).
        let (mean, hero) = push_heap(RigidBody::Dynamic, 600.0, substeps);
        assert!(
            mean.x > 1.5,
            "substeps {substeps}: heap at {mean}, hero {hero}"
        );
        assert!(
            hero.x > 1.0 - BOX - RADIUS + 0.2,
            "substeps {substeps}: {hero}"
        );
        for strength in [0.0, 300.0] {
            let (mean, hero) = push_heap(RigidBody::Dynamic, strength, substeps);
            assert!((mean.x - 1.0).abs() < 0.01, "{strength} N: heap at {mean}");
            assert!(
                hero.x < 1.0 - BOX - RADIUS + 0.01,
                "{strength} N: hero {hero}"
            );
        }
    }
    Ok(())
}

#[test]
fn static_and_kinematic_heaps_block_with_any_strength() -> TestResult {
    for motion in [RigidBody::Static, RigidBody::Kinematic] {
        for substeps in [1, 2] {
            let (mean, hero) = push_heap(motion, 3000.0, substeps);
            assert!(
                (mean - Vec3::new(1.0, 3.0 * BOX, 0.0)).length() < 1e-4,
                "{motion:?}"
            );
            assert!(hero.x < 1.0 - BOX - RADIUS + 0.01, "{motion:?}: {hero}");
        }
    }
    Ok(())
}

/// A heap compound of `motion` (the same three boxes as children of one root) at x = 1, z.
fn heap_compound(app: &mut App, motion: RigidBody, z: f32) -> (Entity, Vec<Entity>) {
    let root = app
        .world_mut()
        .spawn((
            motion,
            Transform::from_xyz(1.0, 0.0, z),
            InlineCompoundBuilds,
        ))
        .id();
    let children = (0..3)
        .map(|i| {
            app.world_mut()
                .spawn((
                    Collider::cuboid(Vec3::splat(BOX)).expect("valid box"),
                    Transform::from_xyz(0.0, BOX + 2.0 * BOX * i as f32, 0.0),
                    ChildOf(root),
                ))
                .id()
        })
        .collect();
    (root, children)
}

#[test]
fn a_heap_compound_blocks_or_is_pushed_by_motion_type_and_is_stood_on() -> TestResult {
    for motion in [RigidBody::Static, RigidBody::Kinematic, RigidBody::Dynamic] {
        let (mut app, _) = scene(JoltSettings::default());
        install_walk(&mut app);
        let (heap, _) = heap_compound(&mut app, motion, 0.0);
        // A second heap in its own lane, only stood on.
        let (stood, children) = heap_compound(&mut app, motion, 5.0);
        if motion == RigidBody::Dynamic {
            app.world_mut().entity_mut(heap).insert(Friction(0.5));
        }
        let pusher = app
            .world_mut()
            .spawn((
                controller().with_max_strength(3000.0),
                capsule(),
                Transform::default(),
                Walk::new(Vec3::new(1.0, 0.0, 0.0)),
            ))
            .id();
        // Dropped onto the top box from above.
        let stander = walker(&mut app, Vec3::new(1.0, 2.5, 5.0), Vec3::ZERO, ());
        run(&mut app, 120);
        let moved = position(&app, heap).x - 1.0;
        if motion == RigidBody::Dynamic {
            assert!(moved > 0.3, "{motion:?}: the heap moved {moved}");
        } else {
            assert_eq!(moved, 0.0, "{motion:?}");
            assert!(
                position(&app, pusher).x < 1.0 - BOX - RADIUS + 0.01,
                "{motion:?}"
            );
        }
        let status = status(&app, stander);
        assert_eq!(status.ground_state(), GroundState::OnGround, "{motion:?}");
        let ground = status.ground().ok_or("no ground")?;
        assert_eq!(ground.entity, Some(stood), "{motion:?}");
        assert_eq!(
            ground.collider,
            Some(children[2]),
            "{motion:?}: the top box"
        );
    }
    Ok(())
}

#[test]
fn an_inner_body_carries_debris_and_its_removal_lets_it_fall() -> TestResult {
    for inner in [true, false] {
        let (mut app, ground) = scene(JoltSettings::default());
        collect::<CollisionStart>(&mut app);
        collect::<CollisionEnd>(&mut app);
        let mut hero = controller();
        if inner {
            hero = hero.with_inner_body(Some(ObjectLayer::MOVING));
        }
        let character = app
            .world_mut()
            .spawn((hero, capsule(), Transform::default()))
            .id();
        let debris = app
            .world_mut()
            .spawn((
                RigidBody::Dynamic,
                Collider::cuboid(Vec3::splat(0.2)).expect("valid box"),
                Transform::from_xyz(0.0, 3.0, 0.0),
                CollisionEventsEnabled,
            ))
            .id();
        run(&mut app, 180);
        let top = 2.0 * (HALF_HEIGHT + RADIUS);
        let y = position(&app, debris).y;
        if !inner {
            // Without an inner body nothing stops the box: it lands on the floor.
            assert!(y < 0.25, "{y}");
            continue;
        }
        // Observed: at rest 1.82 m, the capsule top plus the box's half extent.
        assert!(y > top + 0.15 && y < top + 0.25, "{y}");
        assert!(collected::<CollisionStart>(&app).is_empty());
        app.world_mut().despawn(character);
        run(&mut app, 120);
        assert!(position(&app, debris).y < 0.25);
        // The only messages: the box meeting the floor. The inner body never shows up.
        let starts = collected::<CollisionStart>(&app);
        assert!(!starts.is_empty());
        assert!(
            starts
                .iter()
                .all(|s| [s.entity1, s.entity2].contains(&ground))
        );
        assert!(collected::<CollisionEnd>(&app).is_empty());
    }
    Ok(())
}

/// The layer scene: a `pass` wall at x = 1.5 and a `block` wall at x = 3.5 across lane z = 0, a
/// `debris` box at x = 1.5 in lane z = 4, a floor of `ground`.
struct LayerScene {
    app: App,
    pass: Entity,
    block: Entity,
    debris: Entity,
}

fn layer_scene(substeps: u32) -> (LayerScene, characters_support::Layers) {
    let layers = layers();
    let settings = JoltSettings::default()
        .with_layers(layers.table.clone())
        .with_substeps(substeps);
    let mut app = characters_support::app(settings);
    let wall = |app: &mut App, x: f32, layer: ObjectLayer| {
        app.world_mut()
            .spawn((
                RigidBody::Static,
                Collider::cuboid(Vec3::new(0.25, 1.0, 1.5)).expect("valid box"),
                Transform::from_xyz(x, 1.0, 0.0),
                CollisionLayer(layer),
            ))
            .id()
    };
    app.world_mut().spawn((
        RigidBody::Static,
        Collider::cuboid(Vec3::new(30.0, 0.5, 30.0)).expect("valid box"),
        Transform::from_xyz(0.0, -0.5, 0.0),
        CollisionLayer(layers.ground),
    ));
    let pass = wall(&mut app, 1.5, layers.pass);
    let block = wall(&mut app, 3.5, layers.block);
    let debris = app
        .world_mut()
        .spawn((
            RigidBody::Dynamic,
            Collider::cuboid(Vec3::splat(BOX)).expect("valid box"),
            Transform::from_xyz(1.5, BOX, 4.0),
            CollisionLayer(layers.debris),
        ))
        .id();
    (
        LayerScene {
            app,
            pass,
            block,
            debris,
        },
        layers,
    )
}

#[test]
fn the_layer_filter_passes_blocks_and_pushes() -> TestResult {
    for substeps in [1, 2] {
        let (mut scene, layers) = layer_scene(substeps);
        install_walk(&mut scene.app);
        let filter =
            CharacterFilter::default().with_layers([layers.block, layers.debris, layers.ground]);
        let walls = walker(
            &mut scene.app,
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            filter.clone(),
        );
        let pusher = scene
            .app
            .world_mut()
            .spawn((
                controller().with_max_strength(3000.0),
                capsule(),
                Transform::from_xyz(0.0, 0.0, 4.0),
                Walk::new(Vec3::new(1.0, 0.0, 0.0)),
                filter.clone(),
            ))
            .id();
        run(&mut scene.app, 200);
        let at = position(&scene.app, walls);
        // Through the `pass` wall (x 1.25..1.75), stopped by the `block` wall's face at 3.25.
        assert!(
            at.x > 2.0 && at.x < 3.25 - RADIUS + 0.01,
            "substeps {substeps}: {at}"
        );
        let contacts = status(&scene.app, walls);
        assert!(
            contacts
                .contacts()
                .iter()
                .any(|c| c.entity == Some(scene.block) && c.layer == Some(layers.block))
        );
        assert!(
            contacts
                .contacts()
                .iter()
                .all(|c| c.entity != Some(scene.pass))
        );
        assert!(position(&scene.app, scene.debris).x > 2.0, "pushed");
        assert!(position(&scene.app, pusher).x > 1.5);

        // Excluding the block entity takes effect on the next stepping tick.
        let x = at.x;
        scene
            .app
            .world_mut()
            .entity_mut(walls)
            .insert(filter.clone().excluding(scene.block));
        run(&mut scene.app, 1);
        assert!(position(&scene.app, walls).x > x, "substeps {substeps}");
        run(&mut scene.app, 120);
        assert!(
            position(&scene.app, walls).x > 3.75,
            "through the block wall"
        );
    }
    Ok(())
}

/// The collider a ray straight down from 1 m above `at` hits first, through `SpatialQuery`.
fn collider_below(app: &mut App, at: Vec3) -> Option<(Entity, Entity)> {
    app.world_mut()
        .run_system_once(move |query: SpatialQuery| {
            query
                .cast_ray(
                    at + Vec3::Y,
                    Dir3::NEG_Y,
                    1.5,
                    SpatialQueryFilter::default(),
                )
                .ok()
                .flatten()
                .map(|hit| (hit.entity, hit.collider))
        })
        .expect("SpatialQuery is available")
}

fn parent_of(app: &App, entity: Entity) -> Option<Entity> {
    app.world().get::<ChildOf>(entity).map(ChildOf::parent)
}

#[test]
fn a_compound_edited_every_tick_is_named_by_its_current_children() -> TestResult {
    for substeps in [1, 2] {
        let mut app = characters_support::app(JoltSettings::default().with_substeps(substeps));
        install_walk(&mut app);
        let root = app
            .world_mut()
            .spawn((
                RigidBody::Static,
                Transform::default(),
                InlineCompoundBuilds,
            ))
            .id();
        let tile = |app: &mut App, x: f32| {
            app.world_mut()
                .spawn((
                    Collider::cuboid(Vec3::new(0.5, 0.5, 2.0)).expect("valid box"),
                    Transform::from_xyz(x, -0.5, 0.0),
                    ChildOf(root),
                ))
                .id()
        };
        let mut tiles: Vec<(f32, Entity)> = (0..12)
            .map(|i| (i as f32 - 3.0, tile(&mut app, i as f32 - 3.0)))
            .collect();
        let hero = walker(
            &mut app,
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            (),
        );
        run(&mut app, 2);
        let mut checked = 0;
        for tick in 0..80 {
            let x = position(&app, hero).x;
            if tick % 2 == 0 {
                // Despawn the oldest tile not near the hero: every later child moves down one
                // compound index, the one under the feet too.
                let far = tiles.iter().position(|(at, _)| (at - x).abs() > 1.5);
                if let Some(index) = far {
                    let (at, entity) = tiles.remove(index);
                    app.world_mut().despawn(entity);
                    tiles.push((at, Entity::PLACEHOLDER));
                }
            } else if let Some(slot) = tiles.iter_mut().find(|(_, e)| *e == Entity::PLACEHOLDER) {
                // And put it back as a new child, the last in the compound.
                slot.1 = tile(&mut app, slot.0);
            }
            run(&mut app, 1);
            let status = status(&app, hero);
            let ground = status.ground().ok_or("GATE broken: the hero fell")?;
            let collider = ground.collider.ok_or("no collider under the feet")?;
            assert_eq!(ground.entity, Some(root), "tick {tick}");
            assert_eq!(
                parent_of(&app, collider),
                Some(root),
                "tick {tick}: a live member"
            );
            // The ray goes down through the contact point, away from tile seams.
            let contact = status.ground_position();
            let seam = (contact.x + 0.5 - (contact.x + 0.5).round()).abs();
            if seam < 0.01 {
                continue;
            }
            let below = collider_below(&mut app, contact);
            assert_eq!(
                below,
                Some((root, collider)),
                "tick {tick}: ray and readback agree"
            );
            for contact in status.contacts() {
                if let Some(collider) = contact.collider {
                    assert_eq!(parent_of(&app, collider), Some(root), "tick {tick}");
                }
            }
            checked += 1;
        }
        assert!(checked > 60, "GATE broken: {checked} ticks checked");
    }
    Ok(())
}

#[test]
fn a_despawned_child_under_the_feet_is_no_collider_until_the_rebuild() -> TestResult {
    let latency = NonZeroU32::new(3).ok_or("GATE broken")?;
    let mut app = characters_support::app(JoltSettings::default().with_compound_latency(latency));
    install_walk(&mut app);
    let root = app
        .world_mut()
        .spawn((RigidBody::Static, Transform::default()))
        .id();
    let tiles: Vec<Entity> = (0..3)
        .map(|i| {
            app.world_mut()
                .spawn((
                    Collider::cuboid(Vec3::new(0.5, 0.5, 2.0)).expect("valid box"),
                    Transform::from_xyz(i as f32 - 1.0, -0.5, 0.0),
                    ChildOf(root),
                ))
                .id()
        })
        .collect();
    let hero = walker(&mut app, Vec3::new(0.0, 0.0, 0.0), Vec3::ZERO, ());
    run(&mut app, 20);
    let ground = status(&app, hero)
        .ground()
        .copied()
        .ok_or("GATE broken: no ground")?;
    assert_eq!(
        (ground.entity, ground.collider),
        (Some(root), Some(tiles[1])),
        "GATE broken: not on the middle tile"
    );
    app.world_mut().despawn(tiles[1]);
    let mut none = 0;
    for tick in 0..20 {
        run(&mut app, 1);
        let status = status(&app, hero);
        let Some(ground) = status.ground() else {
            continue;
        };
        match ground.collider {
            None => none += 1,
            Some(collider) => {
                assert_ne!(collider, tiles[1], "tick {tick}");
                assert_eq!(parent_of(&app, collider), Some(root), "tick {tick}");
            }
        }
    }
    assert!(none > 0, "GATE broken: the latency window never showed");
    // After the rebuild the gap opens: the hero falls through it.
    assert!(position(&app, hero).y < -0.1, "{}", position(&app, hero));
    Ok(())
}
