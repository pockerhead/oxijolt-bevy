//! Law 9 for characters: eased poses never reach Jolt (no spurious teleport); the history shifts on
//! every executed tick, with the cached pose when the character was not updated, so a held or
//! refused character renders still; a teleport resets it; `PhysicsPaused` freezes the render; a
//! turn is an input that keeps the history.

#![cfg(feature = "character")]

mod characters_support;
mod interpolation_support;
mod support;

use bevy::prelude::*;
use oxijolt::ObjectLayer;
use oxijolt_bevy::{
    CharacterFilter, CharacterInputRejected, CharacterVelocity, Collider, JoltSettings, JoltWorld,
    PhysicsInterpolation, PhysicsStep, PhysicsSystems, RigidBody,
};

use characters_support::{capsule, character_of, controller};
use interpolation_support::{
    Pose, STEP_NS, alpha, assert_near, assert_render, bits, blend, cube, frame, mixed_script,
    narrow, narrow_rotation, oracle, rendered, rendered_bits, set_physics_paused, steps, track,
    zero_gravity,
};
use support::{collect, collected, ticks};

/// The native positions of every character after `Characters`, one entry per tick.
#[derive(Resource, Default)]
struct NativeLog(Vec<Vec<[u32; 3]>>);

#[allow(
    clippy::unnecessary_cast,
    reason = "Real is f32 or f64 depending on the precision feature"
)]
fn log_native(jolt: Res<JoltWorld>, mut log: ResMut<NativeLog>) {
    let mut ids: Vec<_> = jolt.character_ids().collect();
    ids.sort_by_key(|id| id.to_raw());
    let poses = ids
        .into_iter()
        .filter_map(|id| jolt.character(id).ok())
        .map(|c| {
            let p = c.position();
            [p.x as f32, p.y as f32, p.z as f32].map(f32::to_bits)
        })
        .collect();
    log.0.push(poses);
}

fn app() -> App {
    app_with(zero_gravity())
}

fn app_with(settings: JoltSettings) -> App {
    let mut app = interpolation_support::app(settings);
    collect::<CharacterInputRejected>(&mut app);
    app.init_resource::<NativeLog>().add_systems(
        FixedPostUpdate,
        log_native
            .after(PhysicsSystems::Characters)
            .before(PhysicsSystems::Step),
    );
    app
}

fn hero(app: &mut App, interpolate: bool, velocity: Vec3) -> Entity {
    let mut entity = app.world_mut().spawn((
        controller(),
        capsule(),
        Transform::from_xyz(0.0, 1.0, 0.0),
        CharacterVelocity(velocity),
    ));
    if interpolate {
        entity.insert(PhysicsInterpolation);
    }
    entity.id()
}

#[test]
fn law_9_characters_eased_values_never_reach_jolt() {
    let mut on = app();
    let mut off = app();
    let velocity = Vec3::new(1.0, 0.25, -0.5);
    let eased = hero(&mut on, true, velocity);
    hero(&mut off, false, velocity);
    let mut eased_frames = 0;
    for _ in 0..4 {
        for ns in mixed_script() {
            let ran = frame(&mut on, ns);
            assert_eq!(frame(&mut off, ns), ran);
            let authoritative = on.world().resource::<NativeLog>().0.last().cloned();
            if authoritative.is_some_and(|poses| poses[..] != [rendered_bits(&on, eased).0]) {
                eased_frames += 1;
            }
        }
    }
    assert_eq!(
        on.world().resource::<NativeLog>().0,
        off.world().resource::<NativeLog>().0,
        "native poses per tick with interpolation on"
    );
    assert!(collected::<CharacterInputRejected>(&on).is_empty());
    assert!(eased_frames > 0, "GATE broken: no frame was eased");
}

#[test]
fn law_9_characters_history_shifts_on_every_executed_tick() {
    let mut app = app();
    let entity = hero(&mut app, true, Vec3::new(1.0, 0.0, 0.0));
    for _ in 0..3 {
        frame(&mut app, STEP_NS);
    }
    assert_eq!(
        alpha(&app),
        0.0,
        "GATE broken: whole-step frames have an overstep"
    );
    // At fraction 0 the render is the previous tick's pose, one step behind.
    let authoritative = app
        .world()
        .resource::<NativeLog>()
        .0
        .last()
        .cloned()
        .expect("GATE broken: no tick");
    let behind = rendered(&app, entity);
    assert_ne!(
        bits(behind).0,
        authoritative[0],
        "the history moved with the update"
    );
    // A tick that steps but refuses the update: the history shifts with the unchanged pose.
    app.world_mut()
        .entity_mut(entity)
        .insert(CharacterFilter::default().with_layers([ObjectLayer::new(77)]));
    frame(&mut app, STEP_NS);
    assert_eq!(collected::<CharacterInputRejected>(&app).len(), 1);
    assert_eq!(
        rendered(&app, entity).0.to_array().map(f32::to_bits),
        authoritative[0],
        "an executed tick without an update shifts: the render is the still pose"
    );
}

/// How a moving character stops moving natively.
#[derive(Clone, Copy, Debug)]
enum Stop {
    /// Every update is refused (an unknown filter layer).
    Refused,
    /// The character is held (its `Collider` removed).
    Held,
}

/// Moves a hero for three ticks, stops it by `stop`, then renders twelve frames of a third of a
/// step: from the first tick after the stop on, every frame shows the native pose.
fn render_after(stop: Stop) {
    let mut app = app();
    let entity = hero(&mut app, true, Vec3::new(1.0, 0.0, 0.0));
    for _ in 0..3 {
        frame(&mut app, STEP_NS);
    }
    let mut entity_mut = app.world_mut().entity_mut(entity);
    match stop {
        Stop::Refused => {
            entity_mut.insert(CharacterFilter::default().with_layers([ObjectLayer::new(77)]));
        }
        Stop::Held => {
            entity_mut.remove::<Collider>();
        }
    }
    let mut ticked = false;
    let mut checked = Vec::new();
    for _ in 0..12 {
        let ran = frame(&mut app, steps(1, 3));
        ticked |= ran > 0;
        if ticked {
            checked.push((alpha(&app), rendered(&app, entity).0));
        }
    }
    let native = app.world().resource::<NativeLog>().0.clone();
    let still = native.last().cloned().expect("GATE broken: no tick");
    assert!(
        native[native.len() - 3..]
            .iter()
            .all(|poses| *poses == still),
        "GATE broken: {stop:?} did not stop the character natively"
    );
    assert!(
        checked.iter().any(|&(a, _)| a > 0.2 && a < 0.8),
        "GATE broken: {stop:?} has no fractional frame after the stop: {checked:?}"
    );
    for &(a, translation) in &checked {
        assert_eq!(
            [translation.to_array().map(f32::to_bits)],
            still[..],
            "{stop:?}: the render moves at fraction {a} while the character stands: {checked:?}"
        );
    }
    let rejected = collected::<CharacterInputRejected>(&app).len();
    match stop {
        Stop::Refused => assert_eq!(rejected, 1, "GATE broken: the update was not refused"),
        Stop::Held => assert_eq!(rejected, 0, "GATE broken: {rejected} rejections"),
    }
}

#[test]
fn law_9_characters_refused_or_held_render_still_at_every_fraction() {
    render_after(Stop::Refused);
    render_after(Stop::Held);
}

#[test]
fn law_9_characters_teleport_resets_and_pause_freezes() {
    let mut app = app();
    let entity = hero(&mut app, true, Vec3::new(1.0, 0.0, 0.0));
    for _ in 0..3 {
        frame(&mut app, STEP_NS);
    }
    // A teleport (with zero velocity, so the update keeps the pose): no blend from the old pose.
    let target = Vec3::new(5.0, 1.0, 2.0);
    app.world_mut().entity_mut(entity).insert((
        Transform::from_translation(target),
        CharacterVelocity(Vec3::ZERO),
    ));
    frame(&mut app, steps(3, 2));
    assert!(alpha(&app) > 0.0);
    assert_eq!(rendered(&app, entity).0, target);

    // Moving again, then paused: the render freezes from the first paused frame on.
    app.world_mut()
        .entity_mut(entity)
        .insert(CharacterVelocity(Vec3::new(0.0, 0.0, 1.0)));
    for _ in 0..3 {
        frame(&mut app, steps(1, 3));
    }
    set_physics_paused(&mut app, true);
    frame(&mut app, steps(1, 3));
    let frozen = rendered_bits(&app, entity);
    for ns in [steps(1, 3), steps(2, 3), steps(5, 4), 0] {
        frame(&mut app, ns);
        assert_eq!(rendered_bits(&app, entity), frozen);
    }
    assert!(character_of(&mut app, entity).is_some());
}

/// The yaw a turning entity gets per tick, radians.
const YAW: f32 = 0.01;

/// Turned by [`YAW`] every tick in `FixedUpdate`, through its `Transform`; a kinematic body also
/// moves 1 m/s along +X there, as a character with that velocity does.
#[derive(Component)]
struct Turn;

fn turn(mut turning: Query<(&mut Transform, Has<RigidBody>), With<Turn>>) {
    for (mut transform, body) in &mut turning {
        transform.rotation = Quat::from_rotation_y(YAW) * transform.rotation;
        if body {
            transform.translation.x += 1.0 / 64.0;
        }
    }
}

/// The test's own history of the native pose of the one character, shifted on every tick whose
/// step ran.
#[derive(Resource, Default)]
struct CharacterTrack {
    last_step: u64,
    history: Option<(Pose, Pose)>,
}

fn track_character(
    jolt: Res<JoltWorld>,
    step: Res<PhysicsStep>,
    mut track: ResMut<CharacterTrack>,
) {
    if step.get() == track.last_step {
        return;
    }
    track.last_step = step.get();
    let mut ids = jolt.character_ids();
    let (Some(id), None) = (ids.next(), ids.next()) else {
        panic!("GATE broken: not exactly one character");
    };
    let character = jolt
        .character(id)
        .expect("GATE broken: no native character");
    let pose = (
        narrow(character.position()),
        narrow_rotation(character.rotation()),
    );
    let prev = track.history.map_or(pose, |(_, curr)| curr);
    track.history = Some((prev, pose));
}

/// A hero walking at 1 m/s and turned every tick renders the blend of its last two native poses
/// at every fraction, translation and rotation, as a kinematic body driven the same way does.
#[test]
fn law_9_characters_a_turn_every_tick_is_eased_like_a_kinematic_body() {
    for substeps in [1, 2] {
        let mut app = app_with(zero_gravity().with_substeps(substeps));
        app.init_resource::<CharacterTrack>().add_systems(
            FixedPostUpdate,
            track_character.after(PhysicsSystems::SyncFromPhysics),
        );
        app.add_systems(FixedUpdate, turn);
        let hero = hero(&mut app, true, Vec3::new(1.0, 0.0, 0.0));
        app.world_mut().entity_mut(hero).insert(Turn);
        let kinematic = app
            .world_mut()
            .spawn((
                RigidBody::Kinematic,
                cube(0.2),
                Transform::from_xyz(0.0, 5.0, 0.0),
                PhysicsInterpolation,
                Turn,
            ))
            .id();
        track(&mut app, kinematic);
        for _ in 0..3 {
            frame(&mut app, STEP_NS);
        }
        let mut fractional = 0;
        for _ in 0..30 {
            frame(&mut app, steps(1, 3));
            let a = alpha(&app);
            if !(0.1..0.9).contains(&a) {
                continue;
            }
            fractional += 1;
            let what = format!("substeps {substeps}, fraction {a}");
            let (prev, curr) = app
                .world()
                .resource::<CharacterTrack>()
                .history
                .expect("GATE broken: no character history");
            assert!(
                prev.0 != curr.0 && prev.1 != curr.1,
                "GATE broken: {what}: the hero did not walk and turn in the last tick"
            );
            assert_render(&app, kinematic, &format!("kinematic, {what}"));
            let kinematic_curr = oracle(&app).tracks[&kinematic].curr;
            assert_ne!(
                rendered(&app, kinematic).0,
                kinematic_curr.0,
                "GATE broken: {what}: the kinematic body is not eased"
            );
            let render = rendered(&app, hero);
            assert_near(render, blend(prev, curr, a), &format!("hero, {what}"));
            assert!(
                render.0 != curr.0 && render.1 != curr.1,
                "hero, {what}: the render is the last pose, not eased"
            );
        }
        assert!(
            fractional >= 10,
            "GATE broken: substeps {substeps}: {fractional} fractional frames"
        );
    }
}

/// A turn on `PhysicsPaused` ticks is kept: the `Transform` and Jolt hold every turn, the render
/// shows it at once, and the translation stays frozen at its eased value.
#[test]
fn law_9_characters_a_turn_while_paused_is_kept_and_the_translation_stays_frozen() {
    let mut app = app();
    app.add_systems(FixedUpdate, turn);
    let entity = hero(&mut app, true, Vec3::new(1.0, 0.0, 0.0));
    for _ in 0..3 {
        frame(&mut app, STEP_NS);
    }
    frame(&mut app, steps(1, 3));
    set_physics_paused(&mut app, true);
    frame(&mut app, steps(1, 3));
    let frozen = rendered(&app, entity).0;
    let (first, authoritative) = {
        let log = &app.world().resource::<NativeLog>().0;
        (log[0][0], log[log.len() - 1][0])
    };
    assert!(
        first != authoritative && frozen.to_array().map(f32::to_bits) != authoritative,
        "GATE broken: the hero did not move, or the frozen render is not eased"
    );
    app.world_mut().entity_mut(entity).insert(Turn);
    let before = ticks(&app);
    for _ in 0..12 {
        frame(&mut app, steps(1, 3));
    }
    let turns = ticks(&app) - before;
    assert!(turns >= 3, "GATE broken: {turns} paused ticks");
    let mut expected = Quat::IDENTITY;
    for _ in 0..turns {
        expected = Quat::from_rotation_y(YAW) * expected;
    }
    let render = rendered(&app, entity);
    assert_eq!(render.0, frozen, "the paused translation moved");
    assert_eq!(
        render.1.to_array().map(f32::to_bits),
        expected.to_array().map(f32::to_bits),
        "the turns of {turns} paused ticks are not all kept"
    );
    let id = character_of(&mut app, entity).expect("GATE broken: no character");
    let native = narrow_rotation(
        app.world()
            .resource::<JoltWorld>()
            .character(id)
            .expect("GATE broken: no native character")
            .rotation(),
    );
    assert_eq!(native, expected, "Jolt does not hold the last turn");
    assert!(collected::<CharacterInputRejected>(&app).is_empty());
}
