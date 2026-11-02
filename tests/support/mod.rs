//! Shared harness of the law tests: an app built the way users build it, tick-counted updates and
//! read-only probes of the ownership contract.

#![allow(dead_code, reason = "each law uses a subset of the shared helpers")]

use std::time::Duration;

use bevy::app::{PluginGroupBuilder, TaskPoolOptions, TaskPoolPlugin};
use bevy::ecs::system::RunSystemOnce;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use oxijolt::{AnyConstraintId, BodyId, Quat, RVec3, Vec3 as JoltVec3};
use oxijolt_bevy::{
    DistanceJoint, FixedJoint, GearJoint, HingeJoint, JointImpulse, JointImpulses, JoltEntities,
    JoltPlugin, JoltSettings, JoltWorld, PhysicsSystems, PointJoint, PulleyJoint,
    RackAndPinionJoint, SixDofJoint, SliderJoint, ownership_report,
};

/// The fixed rate of every law: Bevy's default, 64 Hz.
pub const HZ: f64 = 64.0;

/// The physics timestep at 64 Hz, exactly representable.
pub const DT: f32 = 1.0 / 64.0;

/// Fixed ticks run so far, counted in `FixedUpdate`.
#[derive(Resource, Default)]
pub struct Ticks(pub u64);

fn count_tick(mut ticks: ResMut<Ticks>) {
    ticks.0 += 1;
}

/// A `MinimalPlugins` app with the plugin at 64 Hz and the clock started: the first update only
/// records the start instant and runs no tick.
pub fn app(settings: JoltSettings) -> App {
    app_from(MinimalPlugins, settings)
}

/// [`app`] built on `plugins` instead of `MinimalPlugins` (bounded task pools, say).
pub fn app_from(plugins: impl PluginGroup, settings: JoltSettings) -> App {
    let mut app = App::new();
    app.add_plugins(plugins)
        .add_plugins(JoltPlugin::new(settings).expect("the law's settings are valid"))
        .insert_resource(Time::<Fixed>::from_hz(HZ))
        .insert_resource(TimeUpdateStrategy::FixedTimesteps(1))
        .init_resource::<Ticks>()
        .add_systems(FixedUpdate, count_tick);
    app.update();
    assert_eq!(ticks(&app), 0, "GATE broken: the first update ran a tick");
    app
}

/// `MinimalPlugins` with a total pool budget of 4 threads; `Some(n)` forces exactly `n` compute
/// threads.
pub fn compute_pool_plugins(compute: Option<usize>) -> PluginGroupBuilder {
    let mut options = TaskPoolOptions::with_num_threads(4);
    if let Some(n) = compute {
        options.compute.min_threads = n;
        options.compute.max_threads = n;
    }
    MinimalPlugins.set(TaskPoolPlugin {
        task_pool_options: options,
    })
}

/// Fixed ticks run so far.
pub fn ticks(app: &App) -> u64 {
    app.world().resource::<Ticks>().0
}

/// One update that advances real time by `k` fixed timesteps and must run `expected` ticks.
pub fn update(app: &mut App, k: u32, expected: u64) {
    assert!(k <= 14, "GATE broken: chunk above max_delta");
    app.insert_resource(TimeUpdateStrategy::FixedTimesteps(k));
    let before = ticks(app);
    app.update();
    assert_eq!(ticks(app) - before, expected, "ticks in an update of {k}");
}

/// One update with a fixed `timestep` (for invalid-dt cases); real time advances by one timestep.
pub fn update_with_timestep(app: &mut App, timestep: Duration, expected: u64) {
    app.world_mut()
        .resource_mut::<Time<Virtual>>()
        .set_max_delta(Duration::from_secs(5));
    app.world_mut()
        .resource_mut::<Time<Fixed>>()
        .set_timestep(timestep);
    app.insert_resource(TimeUpdateStrategy::FixedTimesteps(1));
    let before = ticks(app);
    app.update();
    assert_eq!(
        ticks(app) - before,
        expected,
        "ticks with timestep {timestep:?}"
    );
}

/// The live body of `entity`, through `JoltEntities`.
pub fn body_of(app: &mut App, entity: Entity) -> Option<BodyId> {
    app.world_mut()
        .run_system_once(move |bodies: JoltEntities| bodies.body_of(entity))
        .expect("JoltEntities is available")
}

/// The entity of the live body `id`, through `JoltEntities`.
pub fn entity_of(app: &mut App, id: BodyId) -> Option<Entity> {
    app.world_mut()
        .run_system_once(move |bodies: JoltEntities| bodies.entity_of(id))
        .expect("JoltEntities is available")
}

/// The native state of a body, read through the `JoltWorld` hatch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NativeState {
    pub position: RVec3,
    pub rotation: Quat,
    pub linear: JoltVec3,
    pub angular: JoltVec3,
    pub active: bool,
}

/// The native state of `id`, `None` when the world has no such body.
pub fn native(app: &App, id: BodyId) -> Option<NativeState> {
    let body = app.world().resource::<JoltWorld>().body(id).ok()?;
    Some(NativeState {
        position: body.position(),
        rotation: body.rotation(),
        linear: body.linear_velocity(),
        angular: body.angular_velocity(),
        active: body.is_active(),
    })
}

/// Whether the world holds the body natively (live or waiting for removal).
pub fn is_native(app: &App, id: BodyId) -> bool {
    app.world().resource::<JoltWorld>().contains_body(id)
}

/// Every message of type `M` seen after each tick, collected by [`collect`].
#[derive(Resource)]
pub struct Collected<M: Message>(pub Vec<M>);

fn collect_messages<M: Message + Clone>(
    mut reader: MessageReader<M>,
    mut collected: ResMut<Collected<M>>,
) {
    collected.0.extend(reader.read().cloned());
}

/// Collects every `M` message after the physics sets of each tick.
pub fn collect<M: Message + Clone>(app: &mut App) {
    app.insert_resource(Collected::<M>(Vec::new())).add_systems(
        FixedPostUpdate,
        collect_messages::<M>.after(PhysicsSystems::Breakables),
    );
}

/// The `M` messages collected so far.
pub fn collected<M: Message>(app: &App) -> &[M] {
    &app.world().resource::<Collected<M>>().0
}

/// The live joint of `entity`, through `JoltEntities`.
pub fn joint_of(app: &mut App, entity: Entity) -> Option<AnyConstraintId> {
    app.world_mut()
        .run_system_once(move |joints: JoltEntities| joints.joint_of(entity))
        .expect("JoltEntities is available")
}

/// The entity of the live joint `id`, through `JoltEntities`.
pub fn entity_of_joint(app: &mut App, id: AnyConstraintId) -> Option<Entity> {
    app.world_mut()
        .run_system_once(move |joints: JoltEntities| joints.entity_of_joint(id))
        .expect("JoltEntities is available")
}

/// The impulse readout of the joint of `entity`, through `JointImpulses`.
pub fn impulse(app: &mut App, entity: Entity) -> Option<JointImpulse> {
    app.world_mut()
        .run_system_once(move |impulses: JointImpulses| impulses.get(entity))
        .expect("JointImpulses is available")
}

/// Every native constraint, ascending raw id.
pub fn native_joints(app: &App) -> Vec<AnyConstraintId> {
    let mut ids: Vec<AnyConstraintId> = app
        .world()
        .resource::<JoltWorld>()
        .constraint_ids()
        .collect();
    ids.sort_by_key(|id| id.to_raw());
    ids
}

/// Entities with at least one joint component.
type AnyJointComponent = Or<(
    With<FixedJoint>,
    With<PointJoint>,
    With<HingeJoint>,
    With<SliderJoint>,
    With<DistanceJoint>,
    With<SixDofJoint>,
    With<PulleyJoint>,
    With<GearJoint>,
    With<RackAndPinionJoint>,
)>;

/// D5 clause 4 measured around every `Prepare`: the bodies pending before it and those of them
/// still pending after it, and every joint still pending after it.
#[derive(Resource, Default)]
pub struct ClauseFour {
    pending_before: Vec<BodyId>,
    violations: Vec<String>,
}

fn before_prepare(world: &mut World) {
    let report = ownership_report(world).expect("GATE broken: no JoltWorld");
    world.resource_mut::<ClauseFour>().pending_before =
        report.pending_bodies.iter().map(|&(_, id)| id).collect();
}

fn after_prepare(world: &mut World) {
    let report = ownership_report(world).expect("GATE broken: no JoltWorld");
    let mut clause = world.resource_mut::<ClauseFour>();
    let before = std::mem::take(&mut clause.pending_before);
    for (entity, id) in report.pending_bodies {
        if before.contains(&id) {
            clause.violations.push(format!(
                "clause 4: body {id:?} of {entity} queued before Prepare is still pending"
            ));
        }
    }
    // Public tests have no foreign blocker: every joint removal succeeds in its `Prepare`.
    for (entity, id) in report.pending_joints {
        clause.violations.push(format!(
            "clause 4: joint {id:?} of {entity} is still pending after Prepare"
        ));
    }
}

/// Installs the clause-4 probes before and after `Prepare`.
pub fn d5_probes(app: &mut App) {
    app.init_resource::<ClauseFour>().add_systems(
        FixedPostUpdate,
        (
            before_prepare.before(PhysicsSystems::Prepare),
            after_prepare
                .after(PhysicsSystems::Prepare)
                .before(PhysicsSystems::SyncToPhysics),
        ),
    );
}

/// Every violation of D5 clauses 1-4 right now (clause 4 since the last call), for bodies and
/// joints.
pub fn check_d5(app: &mut App) -> Vec<String> {
    let mut violations = Vec::new();
    let report = ownership_report(app.world_mut()).expect("GATE broken: no JoltWorld");
    if !report.is_consistent() {
        violations.push(format!("clauses 1-3: {report:?}"));
    }
    for &(entity, id) in &report.pending_bodies {
        if entity_of(app, id).is_some() {
            violations.push(format!("clause 3: pending {id:?} maps to an entity"));
        }
        if body_of(app, entity) == Some(id) {
            violations.push(format!("clause 3: {entity} still maps to pending {id:?}"));
        }
    }
    let mut bodies = app
        .world_mut()
        .query_filtered::<Entity, With<oxijolt_bevy::RigidBody>>();
    let entities: Vec<Entity> = bodies.iter(app.world()).collect();
    for entity in entities {
        if let Some(id) = body_of(app, entity) {
            if entity_of(app, id) != Some(entity) {
                violations.push(format!("clause 2: {id:?} does not map back to {entity}"));
            }
            if !is_native(app, id) {
                violations.push(format!("clause 1: live {id:?} of {entity} is not native"));
            }
        }
    }
    for &(entity, id) in &report.pending_joints {
        if entity_of_joint(app, id).is_some() {
            violations.push(format!("clause 3: pending joint {id:?} maps to an entity"));
        }
        if joint_of(app, entity) == Some(id) {
            violations.push(format!(
                "clause 3: {entity} still maps to pending joint {id:?}"
            ));
        }
    }
    let mut joints = app
        .world_mut()
        .query_filtered::<Entity, AnyJointComponent>();
    let entities: Vec<Entity> = joints.iter(app.world()).collect();
    for entity in entities {
        if let Some(id) = joint_of(app, entity) {
            if entity_of_joint(app, id) != Some(entity) {
                violations.push(format!(
                    "clause 2: joint {id:?} does not map back to {entity}"
                ));
            }
            if !app.world().resource::<JoltWorld>().contains_constraint(id) {
                violations.push(format!(
                    "clause 1: live joint {id:?} of {entity} is not native"
                ));
            }
        }
    }
    if let Some(mut clause) = app.world_mut().get_resource_mut::<ClauseFour>() {
        violations.append(&mut clause.violations);
    }
    violations
}

/// Asserts D5 clauses 1-4.
pub fn assert_d5(app: &mut App) {
    let violations = check_d5(app);
    assert!(violations.is_empty(), "D5 violated: {violations:#?}");
}
