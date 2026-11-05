//! Law 3, bodies: no orphan Jolt bodies. After every update, D5 clauses 1-4 hold: every native body
//! has exactly one record and every record its native body; every live record's entity is alive and
//! holds the matching handle; a body waiting for removal is hidden from `JoltEntities`; and no body
//! queued for removal before an executed `Prepare` is still pending after it.

mod support;

use std::error::Error;

use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use oxijolt::{BodyError, BodySettings, PhysicsWorld, Shape, ShapeError, WorldSettings};
use oxijolt_bevy::{
    AngularVelocity, BodyCreationError, BodyCreationFailed, Collider, JoltDiagnostics,
    JoltSettings, JoltWorld, LinearVelocity, PhysicsPaused, PhysicsStep, RigidBody, StableId,
    ownership_report,
};
use support::{assert_d5, body_of, collect, collected, entity_of, is_native};

type TestResult = Result<(), Box<dyn Error>>;

/// An app with the clause-4 probes installed.
fn law_app(settings: JoltSettings) -> App {
    let mut app = support::app(settings);
    support::d5_probes(&mut app);
    app
}

/// One update of `k` timesteps that must run `expected` ticks, then the D5 check.
fn step(app: &mut App, k: u32, expected: u64) {
    support::update(app, k, expected);
    assert_d5(app);
}

fn ball(at: Vec3) -> (RigidBody, Collider, Transform) {
    (
        RigidBody::Dynamic,
        Collider::sphere(0.5).expect("valid radius"),
        Transform::from_translation(at),
    )
}

/// A ball stretched along Y by `stretch`: a sphere scales only uniformly, so its creation is
/// refused.
fn stretched_ball(at: Vec3, stretch: f32) -> (RigidBody, Collider, Transform) {
    let (motion, collider, transform) = ball(at);
    (motion, collider, transform.with_scale(stretched(stretch)))
}

fn stretched(stretch: f32) -> Vec3 {
    Vec3::new(1.0, stretch, 1.0)
}

/// The refusal of a stretched ball.
fn invalid_scale(stretch: f32) -> BodyCreationError {
    BodyCreationError::InvalidScale {
        scale: stretched(stretch),
        error: ShapeError::InvalidValue("scale is not valid for this shape"),
    }
}

fn spawn_ball(app: &mut App, at: Vec3) -> Entity {
    app.world_mut().spawn(ball(at)).id()
}

fn pending(app: &mut App) -> Vec<(Entity, oxijolt::BodyId)> {
    ownership_report(app.world_mut())
        .expect("GATE broken: no JoltWorld")
        .pending_bodies
}

fn settled(app: &mut App) -> bool {
    ownership_report(app.world_mut())
        .expect("GATE broken: no JoltWorld")
        .is_settled()
}

fn body_count(app: &App) -> u32 {
    app.world().resource::<JoltWorld>().body_count()
}

fn set_virtual_paused(app: &mut App, paused: bool) {
    let mut time = app.world_mut().resource_mut::<Time<Virtual>>();
    if paused {
        time.pause();
    } else {
        time.unpause();
    }
}

#[test]
fn despawn_while_virtual_paused_stays_pending_and_hidden() -> TestResult {
    let mut app = law_app(JoltSettings::default());
    let entity = spawn_ball(&mut app, Vec3::Y * 10.0);
    step(&mut app, 1, 1);
    let id = body_of(&mut app, entity).ok_or("body not created")?;

    set_virtual_paused(&mut app, true);
    app.world_mut().despawn(entity);
    for _ in 0..3 {
        step(&mut app, 1, 0);
        assert!(is_native(&app, id));
        assert_eq!(pending(&mut app), [(entity, id)]);
        assert_eq!(entity_of(&mut app, id), None);
    }

    set_virtual_paused(&mut app, false);
    step(&mut app, 1, 1);
    assert!(!is_native(&app, id));
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn zero_tick_updates_keep_pending_hidden() -> TestResult {
    let mut app = law_app(JoltSettings::default());
    let entity = spawn_ball(&mut app, Vec3::Y * 10.0);
    step(&mut app, 1, 1);
    let id = body_of(&mut app, entity).ok_or("body not created")?;

    app.world_mut().despawn(entity);
    for _ in 0..3 {
        step(&mut app, 0, 0);
        assert!(is_native(&app, id));
        assert_eq!(pending(&mut app), [(entity, id)]);
        assert_eq!(entity_of(&mut app, id), None);
    }
    step(&mut app, 1, 1);
    assert!(!is_native(&app, id));
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn physics_paused_prepare_removes_and_creates() -> TestResult {
    let mut app = law_app(JoltSettings::default());
    let old = spawn_ball(&mut app, Vec3::Y * 10.0);
    step(&mut app, 1, 1);
    let old_id = body_of(&mut app, old).ok_or("body not created")?;

    app.insert_resource(PhysicsPaused(true));
    app.world_mut().despawn(old);
    let new = spawn_ball(&mut app, Vec3::X * 5.0);
    step(&mut app, 1, 1);
    assert!(!is_native(&app, old_id));
    let new_id = body_of(&mut app, new).ok_or("body not created while paused")?;
    assert!(is_native(&app, new_id));
    assert_eq!(app.world().resource::<PhysicsStep>().get(), 1);
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn removing_rigid_body_removes_the_body_and_readd_creates_a_new_one() -> TestResult {
    let mut app = law_app(JoltSettings::default());
    let entity = spawn_ball(&mut app, Vec3::Y * 10.0);
    step(&mut app, 1, 1);
    let id = body_of(&mut app, entity).ok_or("body not created")?;

    app.world_mut()
        .commands()
        .entity(entity)
        .remove::<RigidBody>();
    app.world_mut().flush();
    assert_eq!(body_of(&mut app, entity), None);
    assert_eq!(pending(&mut app), [(entity, id)]);
    assert_eq!(entity_of(&mut app, id), None);
    assert_d5(&mut app);

    step(&mut app, 1, 1);
    assert!(!is_native(&app, id));
    assert!(settled(&mut app));
    assert_eq!(body_of(&mut app, entity), None);

    app.world_mut()
        .entity_mut(entity)
        .insert(RigidBody::Dynamic);
    step(&mut app, 1, 1);
    let new_id = body_of(&mut app, entity).ok_or("re-added body not created")?;
    assert_ne!(new_id, id);
    assert_eq!(new_id.index(), id.index());
    assert_eq!(new_id.sequence(), id.sequence().wrapping_add(1));
    Ok(())
}

#[test]
fn remove_and_readd_rigid_body_in_one_update_creates_a_new_body() -> TestResult {
    let mut app = law_app(JoltSettings::default());
    let entity = spawn_ball(&mut app, Vec3::Y * 10.0);
    step(&mut app, 1, 1);
    let id = body_of(&mut app, entity).ok_or("body not created")?;

    app.world_mut().entity_mut(entity).remove::<RigidBody>();
    app.world_mut()
        .entity_mut(entity)
        .insert(RigidBody::Dynamic);
    assert_eq!(body_of(&mut app, entity), None);
    assert_eq!(pending(&mut app), [(entity, id)]);
    step(&mut app, 1, 1);
    let new_id = body_of(&mut app, entity).ok_or("re-added body not created")?;
    assert_ne!(new_id, id);
    assert_eq!(new_id.index(), id.index());
    assert!(!is_native(&app, id));
    assert_eq!(body_count(&app), 1);
    Ok(())
}

#[test]
fn body_is_created_once_both_components_are_present() -> TestResult {
    let mut app = law_app(JoltSettings::default());
    let collider_first = app
        .world_mut()
        .spawn((Collider::sphere(0.5)?, Transform::default()))
        .id();
    let body_first = app.world_mut().spawn(RigidBody::Dynamic).id();
    step(&mut app, 1, 1);
    assert_eq!(body_count(&app), 0);
    assert_eq!(body_of(&mut app, collider_first), None);
    assert_eq!(body_of(&mut app, body_first), None);

    app.world_mut()
        .entity_mut(collider_first)
        .insert(RigidBody::Dynamic);
    step(&mut app, 1, 1);
    assert!(body_of(&mut app, collider_first).is_some());
    assert_eq!(body_count(&app), 1);

    app.world_mut()
        .entity_mut(body_first)
        .insert(Collider::sphere(0.5)?);
    step(&mut app, 1, 1);
    assert!(body_of(&mut app, body_first).is_some());
    assert_eq!(body_count(&app), 2);
    Ok(())
}

#[test]
fn create_withdrawn_before_first_prepare_never_reaches_jolt() -> TestResult {
    let mut app = law_app(JoltSettings::default());
    let despawned = spawn_ball(&mut app, Vec3::ZERO);
    app.world_mut().despawn(despawned);
    let stripped = spawn_ball(&mut app, Vec3::X * 5.0);
    app.world_mut().entity_mut(stripped).remove::<RigidBody>();
    step(&mut app, 1, 1);
    assert_eq!(body_count(&app), 0);
    assert!(settled(&mut app));

    // Index 0 was never used: the first body ever created gets sequence 1 at index 0.
    let entity = spawn_ball(&mut app, Vec3::Y * 10.0);
    step(&mut app, 1, 1);
    let id = body_of(&mut app, entity).ok_or("body not created")?;
    assert_eq!(id.to_raw(), 1 << 23);
    Ok(())
}

#[test]
fn creation_order_ignores_entity_allocation() -> TestResult {
    // Spawn order, not entity allocation order, decides: e2 gets its components first.
    let order = |stable: [Option<u64>; 2]| -> Result<(App, Entity, Entity), Box<dyn Error>> {
        let mut app = law_app(JoltSettings::default());
        let e1 = app.world_mut().spawn_empty().id();
        let e2 = app.world_mut().spawn_empty().id();
        assert!(e1.index() < e2.index());
        app.world_mut()
            .run_system_once(move |mut commands: Commands| {
                commands.entity(e2).insert(ball(Vec3::X * 2.0));
                commands.entity(e1).insert(ball(Vec3::X * 4.0));
                for (entity, stable) in [(e1, stable[0]), (e2, stable[1])] {
                    if let Some(stable) = stable {
                        commands.entity(entity).insert(StableId(stable));
                    }
                }
            })
            .map_err(|err| err.to_string())?;
        step(&mut app, 1, 1);
        Ok((app, e1, e2))
    };

    let (mut app, e1, e2) = order([None, None])?;
    assert_eq!(body_of(&mut app, e2).map(|id| id.index()), Some(0));
    assert_eq!(body_of(&mut app, e1).map(|id| id.index()), Some(1));
    assert!(
        app.world()
            .resource::<JoltDiagnostics>()
            .duplicate_stable_ids()
            .is_empty()
    );

    let (mut app, e1, e2) = order([Some(0), None])?;
    assert_eq!(body_of(&mut app, e1).map(|id| id.index()), Some(0));
    assert_eq!(body_of(&mut app, e2).map(|id| id.index()), Some(1));

    let (mut app, e1, e2) = order([Some(5), Some(5)])?;
    assert_eq!(
        app.world()
            .resource::<JoltDiagnostics>()
            .duplicate_stable_ids(),
        [(StableId(5), vec![e2, e1])]
    );
    assert_eq!(body_of(&mut app, e2).map(|id| id.index()), Some(0));
    assert_eq!(body_of(&mut app, e1).map(|id| id.index()), Some(1));
    Ok(())
}

#[test]
fn creation_failure_is_typed_and_retried_only_after_an_input_change() -> TestResult {
    let mut app = law_app(JoltSettings::new(WorldSettings::default().max_bodies(1)));
    collect::<BodyCreationFailed>(&mut app);
    let first = spawn_ball(&mut app, Vec3::ZERO);
    let second = spawn_ball(&mut app, Vec3::X * 5.0);
    step(&mut app, 1, 1);
    assert!(body_of(&mut app, first).is_some());
    let failures = collected::<BodyCreationFailed>(&app);
    assert_eq!(failures.len(), 1);
    assert_eq!(failures[0].entity, second);
    assert_eq!(
        failures[0].error,
        BodyCreationError::Native(BodyError::TooManyBodies)
    );

    for _ in 0..5 {
        step(&mut app, 1, 1);
        assert_eq!(collected::<BodyCreationFailed>(&app).len(), 1);
        assert_eq!(body_of(&mut app, second), None);
    }

    app.world_mut().despawn(first);
    app.world_mut()
        .get_mut::<Transform>(second)
        .ok_or("no Transform")?
        .translation
        .x += 1.0;
    step(&mut app, 1, 1);
    assert!(body_of(&mut app, second).is_some());
    assert_eq!(collected::<BodyCreationFailed>(&app).len(), 1);
    Ok(())
}

#[test]
fn unsupported_scale_and_child_bodies_are_rejected_until_corrected() -> TestResult {
    let mut app = law_app(JoltSettings::default());
    collect::<BodyCreationFailed>(&mut app);
    let errors = |app: &App| -> Vec<(Entity, BodyCreationError)> {
        collected::<BodyCreationFailed>(app)
            .iter()
            .map(|failure| (failure.entity, failure.error))
            .collect()
    };

    let scaled = app.world_mut().spawn(stretched_ball(Vec3::ZERO, 2.0)).id();
    step(&mut app, 1, 1);
    let rejected = [(scaled, invalid_scale(2.0))];
    assert_eq!(errors(&app), rejected);
    for _ in 0..2 {
        step(&mut app, 1, 1);
        assert_eq!(errors(&app), rejected);
    }
    assert_eq!(body_count(&app), 0);
    app.world_mut()
        .get_mut::<Transform>(scaled)
        .ok_or("no Transform")?
        .scale = Vec3::ONE;
    step(&mut app, 1, 1);
    assert!(body_of(&mut app, scaled).is_some());

    let parent = app.world_mut().spawn(Transform::default()).id();
    let child = app
        .world_mut()
        .spawn((ball(Vec3::X * 5.0), ChildOf(parent)))
        .id();
    step(&mut app, 1, 1);
    step(&mut app, 1, 1);
    assert_eq!(errors(&app)[1..], [(child, BodyCreationError::NotRoot)]);
    assert_eq!(body_of(&mut app, child), None);
    app.world_mut().entity_mut(child).remove::<ChildOf>();
    step(&mut app, 1, 1);
    assert!(body_of(&mut app, child).is_some());
    assert_eq!(errors(&app).len(), 2);

    let again = app
        .world_mut()
        .spawn(stretched_ball(Vec3::X * 10.0, 3.0))
        .id();
    step(&mut app, 1, 1);
    assert_eq!(errors(&app).len(), 3);
    app.world_mut().entity_mut(again).remove::<RigidBody>();
    app.world_mut().entity_mut(again).insert(RigidBody::Dynamic);
    step(&mut app, 1, 1);
    step(&mut app, 1, 1);
    let scale_three = (again, invalid_scale(3.0));
    assert_eq!(errors(&app)[2..], [scale_three, scale_three]);
    Ok(())
}

/// The entity a user system in `Update` despawns, after the physics of the frame.
#[derive(Resource, Default)]
struct DespawnInUpdate(Option<Entity>);

fn despawn_in_update(mut target: ResMut<DespawnInUpdate>, mut commands: Commands) {
    if let Some(entity) = target.0.take() {
        commands.entity(entity).despawn();
    }
}

#[test]
fn despawn_after_physics_is_hidden_until_the_next_prepare() -> TestResult {
    let mut app = law_app(JoltSettings::default());
    app.init_resource::<DespawnInUpdate>()
        .add_systems(Update, despawn_in_update);
    let entity = spawn_ball(&mut app, Vec3::Y * 10.0);
    step(&mut app, 1, 1);
    let id = body_of(&mut app, entity).ok_or("body not created")?;

    app.insert_resource(DespawnInUpdate(Some(entity)));
    step(&mut app, 1, 1);
    assert!(app.world().get_entity(entity).is_err());
    assert!(is_native(&app, id));
    assert_eq!(pending(&mut app), [(entity, id)]);
    assert_eq!(entity_of(&mut app, id), None);

    step(&mut app, 1, 1);
    assert!(!is_native(&app, id));
    assert!(settled(&mut app));
    Ok(())
}

#[test]
fn stale_and_foreign_ids_map_to_none() -> TestResult {
    let mut app = law_app(JoltSettings::default());
    let first = spawn_ball(&mut app, Vec3::ZERO);
    step(&mut app, 1, 1);
    let old = body_of(&mut app, first).ok_or("body not created")?;
    app.world_mut().despawn(first);
    step(&mut app, 1, 1);
    let second = spawn_ball(&mut app, Vec3::ZERO);
    step(&mut app, 1, 1);
    let new = body_of(&mut app, second).ok_or("body not created")?;
    assert_eq!(new.index(), old.index());
    assert_ne!(new, old);
    assert_eq!(entity_of(&mut app, old), None);
    assert_eq!(entity_of(&mut app, new), Some(second));

    let mut bare = PhysicsWorld::new(WorldSettings::default())?;
    let foreign = bare.create_body(&Shape::new_sphere(0.5)?, &BodySettings::new_dynamic())?;
    assert_eq!(foreign.index(), new.index());
    assert_eq!(entity_of(&mut app, foreign), None);
    Ok(())
}

/// xorshift64, so the sequences are reproducible without a dependency.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
}

#[derive(Clone, Copy, Debug)]
enum Op {
    Spawn(RigidBody),
    Despawn,
    RemoveRigidBody,
    ReAdd,
    ToggleVirtualPause,
    TogglePhysicsPause,
    Update(u32),
}

#[derive(Default)]
struct Coverage {
    live_despawns: u32,
    paused_despawns: u32,
    re_adds: u32,
    zero_tick_updates: u32,
}

#[derive(Default)]
struct Scene {
    with_body: Vec<Entity>,
    without_body: Vec<Entity>,
    virtual_paused: bool,
    physics_paused: bool,
    spawned: u32,
}

fn random_op(rng: &mut Rng) -> Op {
    match rng.below(12) {
        0 => Op::Spawn(RigidBody::Static),
        1 => Op::Spawn(RigidBody::Dynamic),
        2 => Op::Spawn(RigidBody::Kinematic),
        3 | 4 => Op::Despawn,
        5 => Op::RemoveRigidBody,
        6 => Op::ReAdd,
        7 => Op::ToggleVirtualPause,
        8 => Op::TogglePhysicsPause,
        _ => Op::Update([0, 1, 3, 7][rng.below(4)]),
    }
}

fn apply(app: &mut App, scene: &mut Scene, rng: &mut Rng, op: Op, coverage: &mut Coverage) {
    match op {
        Op::Spawn(motion) => {
            scene.spawned += 1;
            let at = Vec3::new(3.0 * scene.spawned as f32, 0.0, 0.0);
            let entity = app
                .world_mut()
                .spawn((
                    motion,
                    Collider::sphere(0.5).expect("valid radius"),
                    Transform::from_translation(at),
                ))
                .id();
            scene.with_body.push(entity);
        }
        Op::Despawn => {
            let total = scene.with_body.len() + scene.without_body.len();
            if total == 0 {
                return;
            }
            let pick = rng.below(total);
            let entity = if pick < scene.with_body.len() {
                scene.with_body.swap_remove(pick)
            } else {
                scene.without_body.swap_remove(pick - scene.with_body.len())
            };
            if body_of(app, entity).is_some() {
                coverage.live_despawns += 1;
                if scene.virtual_paused {
                    coverage.paused_despawns += 1;
                }
            }
            app.world_mut().despawn(entity);
        }
        Op::RemoveRigidBody => {
            if scene.with_body.is_empty() {
                return;
            }
            let entity = scene
                .with_body
                .swap_remove(rng.below(scene.with_body.len()));
            app.world_mut().entity_mut(entity).remove::<RigidBody>();
            scene.without_body.push(entity);
        }
        Op::ReAdd => {
            if scene.without_body.is_empty() {
                return;
            }
            let entity = scene
                .without_body
                .swap_remove(rng.below(scene.without_body.len()));
            app.world_mut()
                .entity_mut(entity)
                .insert(RigidBody::Dynamic);
            scene.with_body.push(entity);
            coverage.re_adds += 1;
        }
        Op::ToggleVirtualPause => {
            scene.virtual_paused = !scene.virtual_paused;
            set_virtual_paused(app, scene.virtual_paused);
        }
        Op::TogglePhysicsPause => {
            scene.physics_paused = !scene.physics_paused;
            app.insert_resource(PhysicsPaused(scene.physics_paused));
        }
        Op::Update(k) => {
            let expected = if scene.virtual_paused {
                0
            } else {
                u64::from(k)
            };
            if expected == 0 {
                coverage.zero_tick_updates += 1;
            }
            step(app, k, expected);
        }
    }
}

#[test]
fn seeded_sequences_keep_the_no_orphans_law() {
    let prefix = [
        Op::Spawn(RigidBody::Dynamic),
        Op::Spawn(RigidBody::Static),
        Op::Spawn(RigidBody::Kinematic),
        Op::Spawn(RigidBody::Dynamic),
        Op::Update(1),
        Op::Despawn,
        Op::RemoveRigidBody,
        Op::Update(1),
        Op::ReAdd,
        Op::Update(0),
        Op::ToggleVirtualPause,
        Op::Despawn,
        Op::Update(1),
        Op::ToggleVirtualPause,
        Op::Update(1),
        Op::TogglePhysicsPause,
        Op::Spawn(RigidBody::Dynamic),
        Op::Update(1),
        Op::TogglePhysicsPause,
        Op::Update(3),
        Op::Update(7),
    ];
    let mut coverage = Coverage::default();
    for seed in 1..=8u64 {
        let mut app = law_app(JoltSettings::default());
        let mut scene = Scene::default();
        let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        for i in 0..80 {
            let op = prefix
                .get(i)
                .copied()
                .unwrap_or_else(|| random_op(&mut rng));
            apply(&mut app, &mut scene, &mut rng, op, &mut coverage);
        }
        set_virtual_paused(&mut app, false);
        app.insert_resource(PhysicsPaused(false));
        step(&mut app, 1, 1);
        assert!(settled(&mut app), "seed {seed}: not settled at the end");
    }
    assert!(
        coverage.live_despawns >= 10,
        "GATE broken: {} live despawns",
        coverage.live_despawns
    );
    assert!(
        coverage.paused_despawns >= 3,
        "GATE broken: {} despawns while virtual-paused",
        coverage.paused_despawns
    );
    assert!(
        coverage.re_adds >= 5,
        "GATE broken: {} re-adds",
        coverage.re_adds
    );
    assert!(
        coverage.zero_tick_updates >= 5,
        "GATE broken: {} zero-tick updates",
        coverage.zero_tick_updates
    );
}

/// The creation error for the missing-input `mask`: bit 0 `Transform`, bit 1 `LinearVelocity`,
/// bit 2 `AngularVelocity`.
fn missing(mask: u8) -> BodyCreationError {
    BodyCreationError::MissingComponents {
        transform: mask & 1 != 0,
        linear_velocity: mask & 2 != 0,
        angular_velocity: mask & 4 != 0,
    }
}

/// Removes the creation inputs of `mask` from `entity`.
fn remove_inputs(app: &mut App, entity: Entity, mask: u8) {
    let mut entity = app.world_mut().entity_mut(entity);
    if mask & 1 != 0 {
        entity.remove::<Transform>();
    }
    if mask & 2 != 0 {
        entity.remove::<LinearVelocity>();
    }
    if mask & 4 != 0 {
        entity.remove::<AngularVelocity>();
    }
}

#[test]
fn missing_creation_inputs_are_a_typed_failure_for_every_motion_type() -> TestResult {
    let mut app = law_app(JoltSettings::default());
    collect::<BodyCreationFailed>(&mut app);
    let mut cases = Vec::new();
    for motion in [RigidBody::Static, RigidBody::Dynamic, RigidBody::Kinematic] {
        for mask in 1..=7u8 {
            let i = u16::try_from(cases.len())?;
            let transform = Transform::from_xyz(3.0 * f32::from(i), 5.0, 0.0);
            let entity = app
                .world_mut()
                .spawn((motion, Collider::sphere(0.5)?, transform))
                .id();
            remove_inputs(&mut app, entity, mask);
            cases.push((entity, motion, mask, transform));
        }
    }
    let failures = |app: &App| -> Vec<(Entity, BodyCreationError)> {
        collected::<BodyCreationFailed>(app)
            .iter()
            .map(|failure| (failure.entity, failure.error))
            .collect()
    };

    step(&mut app, 1, 1);
    let mut expected: Vec<(Entity, BodyCreationError)> = cases
        .iter()
        .map(|&(entity, _, mask, _)| (entity, missing(mask)))
        .collect();
    let mut seen = failures(&app);
    seen.sort_by_key(|&(entity, _)| entity);
    expected.sort_by_key(|&(entity, _)| entity);
    assert_eq!(seen, expected);
    for &(entity, ..) in &cases {
        assert_eq!(body_of(&mut app, entity), None);
    }
    assert_eq!(body_count(&app), 0);

    step(&mut app, 3, 3);
    assert_eq!(failures(&app).len(), cases.len());

    let &(partial, _, _, partial_transform) = cases
        .iter()
        .find(|&&(_, motion, mask, _)| motion == RigidBody::Dynamic && mask == 7)
        .ok_or("GATE broken: no dynamic mask-7 case")?;
    app.world_mut()
        .entity_mut(partial)
        .insert(partial_transform);
    step(&mut app, 1, 1);
    assert_eq!(
        failures(&app)[cases.len()..],
        [(partial, missing(6))],
        "only the partially restored entity is reported again"
    );

    for &(entity, _, mask, transform) in &cases {
        let mut entity_mut = app.world_mut().entity_mut(entity);
        if mask & 1 != 0 && entity != partial {
            entity_mut.insert(transform);
        }
        if mask & 2 != 0 {
            entity_mut.insert(LinearVelocity(Vec3::ZERO));
        }
        if mask & 4 != 0 {
            entity_mut.insert(AngularVelocity(Vec3::ZERO));
        }
    }
    step(&mut app, 1, 1);
    for &(entity, ..) in &cases {
        assert!(
            body_of(&mut app, entity).is_some(),
            "{entity} has no body after its inputs came back"
        );
    }
    assert_eq!(body_count(&app), 21);
    assert_eq!(failures(&app).len(), cases.len() + 1);
    Ok(())
}

#[test]
fn missing_creation_inputs_follow_both_pauses() -> TestResult {
    let mut app = law_app(JoltSettings::default());
    collect::<BodyCreationFailed>(&mut app);

    app.insert_resource(PhysicsPaused(true));
    let first = spawn_ball(&mut app, Vec3::Y * 5.0);
    remove_inputs(&mut app, first, 1);
    step(&mut app, 1, 1);
    let failures = collected::<BodyCreationFailed>(&app);
    assert_eq!(failures.len(), 1, "Prepare runs while physics is paused");
    assert_eq!((failures[0].entity, failures[0].error), (first, missing(1)));

    app.insert_resource(PhysicsPaused(false));
    set_virtual_paused(&mut app, true);
    let second = spawn_ball(&mut app, Vec3::new(5.0, 5.0, 0.0));
    remove_inputs(&mut app, second, 2);
    for _ in 0..3 {
        step(&mut app, 1, 0);
        assert_eq!(collected::<BodyCreationFailed>(&app).len(), 1);
    }
    set_virtual_paused(&mut app, false);
    step(&mut app, 1, 1);
    let failures = collected::<BodyCreationFailed>(&app);
    assert_eq!(failures.len(), 2);
    assert_eq!(
        (failures[1].entity, failures[1].error),
        (second, missing(2))
    );
    assert_eq!(body_count(&app), 0);
    Ok(())
}

/// Characters in seeded sequences: spawn (with and without an inner body), despawn, controller
/// removal and re-add, a `RigidBody` taking over, a live collider swap and a live setting edit,
/// both pauses. After every update D5 holds with the character clauses, and the native characters
/// are exactly the live handles.
#[cfg(feature = "character")]
#[test]
fn seeded_character_sequences_keep_the_no_orphans_law() {
    use oxijolt_bevy::{CharacterController, JoltEntities};

    fn controller(inner: bool) -> CharacterController {
        CharacterController::default()
            .with_shape_offset(Vec3::new(0.0, 0.8, 0.0))
            .with_inner_body(inner.then_some(oxijolt::ObjectLayer::MOVING))
    }

    fn live_handles(app: &mut App, entities: &[Entity]) -> usize {
        let entities = entities.to_vec();
        app.world_mut()
            .run_system_once(move |map: JoltEntities| {
                entities
                    .iter()
                    .filter(|&&e| map.character_of(e).is_some())
                    .count()
            })
            .expect("JoltEntities is available")
    }

    let mut removals = 0u32;
    let mut paused_removals = 0u32;
    for seed in 1..=8u64 {
        let mut app = law_app(JoltSettings::default());
        let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        let mut entities: Vec<Entity> = Vec::new();
        let mut virtual_paused = false;
        let mut physics_paused = false;
        for i in 0..80u32 {
            // A live collider swap and a live setting edit at fixed op indices, before the seeded
            // op: no draw from `rng`, so the seeded sequences stay as they were.
            if i >= 4 && !entities.is_empty() {
                let entity = entities[i as usize % entities.len()];
                let mut entity = app.world_mut().entity_mut(entity);
                if i % 7 == 5 {
                    // Applied, or refused where it does not fit.
                    let radius = [0.25, 0.3, 0.4][i as usize % 3];
                    entity.insert(Collider::capsule(0.5, radius).expect("valid capsule"));
                }
                if i % 11 == 6
                    && let Some(edited) = entity
                        .get::<CharacterController>()
                        .map(|c| c.with_mass(50.0 + i as f32))
                {
                    entity.insert(edited);
                }
            }
            let op = if i < 4 { i as usize } else { rng.below(10) };
            match op {
                0..=2 => {
                    let at = Vec3::new(2.0 * i as f32, 1.0, 0.0);
                    let entity = app
                        .world_mut()
                        .spawn((
                            controller(op == 1),
                            Collider::capsule(0.5, 0.3).expect("valid capsule"),
                            Transform::from_translation(at),
                        ))
                        .id();
                    entities.push(entity);
                }
                3 | 4 if !entities.is_empty() => {
                    let entity = entities.swap_remove(rng.below(entities.len()));
                    if live_handles(&mut app, &[entity]) == 1 {
                        removals += 1;
                        paused_removals += u32::from(virtual_paused);
                    }
                    app.world_mut().despawn(entity);
                }
                5 if !entities.is_empty() => {
                    let entity = entities[rng.below(entities.len())];
                    let mut entity = app.world_mut().entity_mut(entity);
                    if entity.contains::<CharacterController>() {
                        entity.remove::<CharacterController>();
                    } else {
                        entity.insert(controller(rng.below(2) == 0));
                    }
                }
                6 if !entities.is_empty() => {
                    let entity = entities[rng.below(entities.len())];
                    let mut entity = app.world_mut().entity_mut(entity);
                    if entity.contains::<RigidBody>() {
                        entity.remove::<RigidBody>();
                    } else {
                        entity.insert(RigidBody::Kinematic);
                    }
                }
                7 => {
                    virtual_paused = !virtual_paused;
                    set_virtual_paused(&mut app, virtual_paused);
                }
                8 => {
                    physics_paused = !physics_paused;
                    app.insert_resource(PhysicsPaused(physics_paused));
                }
                _ => {
                    let k = [0, 1, 3][rng.below(3)];
                    step(&mut app, k, if virtual_paused { 0 } else { u64::from(k) });
                    if !virtual_paused && k > 0 {
                        let native = app.world().resource::<JoltWorld>().character_count();
                        let live = live_handles(&mut app, &entities);
                        assert_eq!(native as usize, live, "seed {seed}, op {i}");
                    }
                }
            }
        }
        set_virtual_paused(&mut app, false);
        app.insert_resource(PhysicsPaused(false));
        step(&mut app, 1, 1);
        assert!(settled(&mut app), "seed {seed}: not settled at the end");
    }
    assert!(removals >= 10, "GATE broken: {removals} live despawns");
    assert!(
        paused_removals >= 2,
        "GATE broken: {paused_removals} despawns while virtual-paused"
    );
}
